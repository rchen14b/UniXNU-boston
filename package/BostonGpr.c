/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * BostonGpr.c - see BostonGpr.h. The receive ring and the command wait follow UniXNU-asteroids package/AsteroidsAudioProbe.cpp
 * (dspState, dspReceive, nextAnswer, command; filipnavara/UniXNU-asteroids 1913e0d, BSD-2-Clause-Patent), in C, with a wait that cannot
 * miss a wakeup (the wait is asserted before the ring is looked at, as BostonAdsp.cpp's waitEvents does) and a deadline on every wait.
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <kern/sched_prim.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <sys/systm.h>
#include <string.h>
#include <IOKit/IOLib.h>
#include "ShengAdsp.h"
#include "ShengGpr.h"
#include "BostonGpr.h"

extern volatile int32_t native_adsp_stats[16];   /* BostonAdsp.cpp: [0] 0 = the DSP host was never started */

#define RING 48u
#define MESSAGE 128u                             /* every answer the audio path waits for is well under this */
#define INTENT_SIZE 512u
#define INTENT_COUNT 20u

struct slot {uint32_t length; uint8_t data[MESSAGE];};

volatile int32_t boston_gpr_stats[8];

static ShengAdspChannel *channel;
static IOSimpleLock *ring_lock;
static struct slot *ring;
static volatile uint32_t ring_head, ring_count;
static volatile uint32_t up;
static uint32_t token;

/* ---- the DSP thread's side: copy and wake, nothing else ---- */
static void dsp_state(void *context, int is_up)
{
    (void)context;
    __atomic_store_n(&up, is_up ? 1u : 0u, __ATOMIC_RELEASE);
    if (is_up) boston_gpr_stats[7] = boston_gpr_stats[7] + 1;
    boston_gpr_stats[0] = (boston_gpr_stats[0] & ~2) | (is_up ? 2 : 0);
    thread_wakeup((event_t)&ring_count);
}

static void dsp_receive(void *context, const uint8_t *data, uint32_t length)
{
    (void)context;
    IOSimpleLockLock(ring_lock);
    if (ring_count < RING) {
        struct slot *s = &ring[(ring_head + ring_count) % RING];
        s->length = length < MESSAGE ? length : MESSAGE;
        memcpy(s->data, data, s->length);
        ring_count = ring_count + 1;
    } else {
        boston_gpr_stats[4] = boston_gpr_stats[4] + 1;
    }
    IOSimpleLockUnlock(ring_lock);
    thread_wakeup((event_t)&ring_count);
}

static const ShengAdspClient client = {dsp_state, dsp_receive};

int boston_gpr_register(void)
{
    if (channel) return 0;
    if (!ring_lock) ring_lock = IOSimpleLockAlloc();
    if (!ring) ring = IOMallocData(sizeof(struct slot) * RING);
    if (!ring_lock || !ring) return -12;
    /* initiator 0: the DSP opens adsp_apps and we answer (sheng, asteroids, ruan). The DSP host refuses before boston_adsp_start()
     * (no client lock yet); right after it the call succeeds even though the host thread has not set its first stage yet. */
    channel = sheng_adsp_channel("adsp_apps", INTENT_SIZE, INTENT_COUNT, 0, &client, NULL);
    if (!channel) return native_adsp_stats[0] ? -12 : -2;
    boston_gpr_stats[0] |= 1;
    return 0;
}

int boston_gpr_is_up(void) {return channel && __atomic_load_n(&up, __ATOMIC_ACQUIRE);}

/* Sleeps until the ring or the channel state changes, or the deadline; never misses a wakeup. */
static void wait_until(uint64_t deadline, int for_up)
{
    assert_wait_deadline((event_t)&ring_count, THREAD_UNINT, deadline);
    if (for_up ? __atomic_load_n(&up, __ATOMIC_ACQUIRE) != 0 : __atomic_load_n(&ring_count, __ATOMIC_ACQUIRE) != 0) {
        clear_wait(current_thread(), THREAD_AWAKENED);
        return;
    }
    thread_block(THREAD_CONTINUE_NULL);
}

int boston_gpr_wait_up(uint32_t ms)
{
    uint64_t deadline;
    if (!channel) return 0;
    clock_interval_to_deadline(ms, kMillisecondScale, &deadline);
    while (!boston_gpr_is_up() && mach_absolute_time() < deadline) wait_until(deadline, 1);
    return boston_gpr_is_up();
}

int boston_gpr_send(const uint8_t *packet, uint32_t length)
{
    if (!channel || !length) return -2;
    const int rc = sheng_adsp_send(channel, packet, length);
    if (rc) boston_gpr_stats[3] = boston_gpr_stats[3] + 1;
    else boston_gpr_stats[2] = boston_gpr_stats[2] + 1;
    return rc;
}

int boston_gpr_next(ArAnswer *a, uint32_t ms)
{
    uint64_t deadline;
    if (!ring_lock || !ring) return 0;
    clock_interval_to_deadline(ms, kMillisecondScale, &deadline);
    for (;;) {
        uint8_t data[MESSAGE];
        uint32_t length = 0;
        IOSimpleLockLock(ring_lock);
        if (ring_count) {
            const struct slot *s = &ring[ring_head];
            length = s->length;
            memcpy(data, s->data, length);
            ring_head = (ring_head + 1) % RING;
            ring_count = ring_count - 1;
        }
        IOSimpleLockUnlock(ring_lock);
        if (length) {
            if (ar_parse(data, length, a) == ArBad) {boston_gpr_stats[6] = boston_gpr_stats[6] + 1; continue;}
            boston_gpr_stats[1] = boston_gpr_stats[1] + 1;
            boston_gpr_stats[5] = (int32_t)a->opcode;
            return 1;
        }
        if (mach_absolute_time() >= deadline) return 0;
        wait_until(deadline, 0);
    }
}

void boston_gpr_flush(void)
{
    if (!ring_lock) return;
    IOSimpleLockLock(ring_lock);
    ring_head = 0;
    ring_count = 0;
    IOSimpleLockUnlock(ring_lock);
}

uint32_t boston_gpr_token(void) {return ++token & 0x0fffffffu;}

int boston_gpr_command(const uint8_t *packet, uint32_t length, uint32_t opcode, uint32_t ms, ArAnswer *answer, BostonGprOther other, void *ctx)
{
    ArAnswer a;
    uint64_t deadline;
    if (!boston_gpr_is_up()) return -2;
    if (!length || boston_gpr_send(packet, length)) return -1;
    clock_interval_to_deadline(ms, kMillisecondScale, &deadline);
    for (;;) {
        const uint64_t now = mach_absolute_time();
        if (now >= deadline) return -60;
        uint64_t left = 0;
        absolutetime_to_nanoseconds(deadline - now, &left);
        if (!boston_gpr_next(&a, (uint32_t)(left / 1000000) + 1)) continue;
        int match = 0;
        if (opcode == AR_OP_MEM_MAP && a.opcode == AR_OP_MEM_MAP_DONE) {
            if (answer) *answer = a;
            return 0;
        }
        if (a.opcode == GPR_OP_BASIC_RESULT && a.result_opcode == opcode) match = 1;
        if ((a.opcode == AR_OP_PRM_REQUEST_DONE && opcode == AR_OP_PRM_REQUEST) || (a.opcode == AR_OP_PRM_RELEASE_DONE && opcode == AR_OP_PRM_RELEASE))
            match = 1;
        if (match) {
            if (answer) *answer = a;
            return (int)(a.status & 0x7fffffffu);
        }
        if (other) other(ctx, &a);
    }
}
