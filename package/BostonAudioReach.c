/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * BostonAudioReach.c - boston's speaker path through the audio DSP (milestone M3 of the audio plan: a test tone from the kernel alone).
 * Three USB-console stages (BostonAudio.c), each on one kernel thread "boston-audio"; the console returns at once and the details go to
 * the log as "boston audio: ..." lines, the outcome to `audio`:
 *
 *   audio gpr               the DSP's packet router on "adsp_apps" (BostonGpr.c): the channel up, the graph manager's GET_SPF_STATE
 *                           until it says ready, and one packet to the PRM with an opcode it does not have (any answer shows the PRM
 *                           is reachable). No hardware is touched.
 *   audio tone [db] [both]  M3: a 750 Hz tone, db dB below full scale (default and loudest 30, boot-args below), for at most 1.5 s, on
 *                           the bottom speaker (AW88261 0x34) or with `both` also the earpiece (0x35). In order:
 *                             amplifiers: both answer as AW88261; the chosen ones prepared with the Music profile (powered down,
 *                               muted, -90 dB); the other one checked powered down
 *                             DSP: "adsp_apps" up, the framework ready
 *                             apps SMMU: the DSP's audio stream 0x1801 passes through (SmmuBypass.h; Gunyah emulates the SMMU:
 *                               plain LDR/STR only, never an SMR without VALID, so it stays so until the next boot)
 *                             the period buffer: 64 KiB at 0x8bf00000 (mpss_region, which nothing uses: the modem is never started;
 *                               below the Wi-Fi window at 0x8c000000), the DSP's address PA | (0x1801 & 0xf) << 32
 *                             PRM: the LPASS core vote (block 1). Nothing in LPASS/LPI is read or written before its answer says 0:
 *                               an LPI access without it resets the SoC (the ruan port's rbu24)
 *                             LPI pins (0x3440000 + 0x1000 n): gpio6 SCK, 8 SD0, 9 SD1 CFG 0x2c8 VALUE 2, gpio7 WS CFG 0x009 VALUE 0
 *                               (live DT quin_mi2s_pinctrl aud_active: sck/sd0/sd1 active, ws sleep), the values found kept
 *                             PRM: the speaker I2S bit clock 0x108 at 3.072 MHz (48 kHz x 32 bits x 2), attribute couple-no, root 0
 *                             graphs: device 0x4005 = I2S sink 0x6051 on {LPAIF_VA, primary, SD0, WS internal} at 48 kHz 32-bit
 *                               stereo; stream 0x4001 = shared memory 0x6001 -> PCM decoder 0x6002 -> converter 0x6003 (16 -> 32
 *                               bit); the buffer mapped; PREPARE and START, device first
 *                             4 periods of silence (10 ms each), then the amplifiers started (they need the bit clock), then the tone
 *                               with 20 ms fades, then 8 periods of silence; every sample through a hard limiter at the ceiling level
 *                             teardown, always, in reverse: amplifiers stopped and checked powered down, STOP stream then device,
 *                               CLOSE, UNMAP, the pins as found, the clock released, the core vote released
 *   audio stop              asks a running stage to stop; when none runs, runs the teardown for whatever is still held and powers
 *                           both amplifiers down.
 * Every wait has a deadline. Boot-args (all optional): boston-audio-db=N (default level, dB below full scale), boston-audio-ceiling-db=N
 * (the loudest allowed, default 30, never less than 12), boston-audio-tone-ms=N (at most 1500), boston-audio-amp-db=N (the amplifiers
 * below their Music level, default 0), boston-audio-pa=0x... (the period buffer), boston-audio-prm-port=N (default 7, boston's driver).
 *
 * The flow follows UniXNU-asteroids package/AsteroidsAudioProbe.cpp (filipnavara/UniXNU-asteroids 1913e0d, BSD-2-Clause-Patent:
 * openGraphs, startOutput/stopOutput, prmVotes, setupSmmu, setupBuffer, playTone) and the ruan port's RuanAudio.cpp dataPath; the
 * boston values are the audio plan's section 6 (vendor_dlkm, libagm, the ACDB and the live DT; GPL modules: facts only).
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>
#include <stdarg.h>
#include <string.h>
#include <IOKit/IOLib.h>
#include "ShengGpr.h"
#include "ShengAudioReach.h"
#include "SmmuBypass.h"
#include "BostonGpr.h"
#include "BostonAw88261.h"
#include "BostonTone.h"
#if __has_include("BostonAwProfile.h")
#include "BostonAwProfile.h"   /* scripts/prepare-boston-aw88261.py -> .cache/boston-audio/ (from aw882xx_acf.bin; never in git) */
#define HAVE_PROFILE 1
#else
#define HAVE_PROFILE 0
#endif

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_wcomb(vm_offset_t phys_addr, vm_size_t size);
extern kern_return_t kernel_thread_start(thread_continue_t continuation, void *parameter, thread_t *new_thread);
extern volatile int32_t native_adsp_stats[16];   /* BostonAdsp.cpp: [3] the DSP's SMP2P bits (bit 0 fatal; -1 no item) */
/* BostonAudio.c: the amplifiers' bus (bit-banged gpio24/25), one transaction per call, serialized there */
int boston_audio_i2c_read(uint8_t address, uint8_t reg, uint16_t *value);
int boston_audio_i2c_write(uint8_t address, uint8_t reg, uint16_t value);

#define LPI_PHYS        0x03446000ULL   /* LPI TLMM 0x3440000 + 0x1000 * 6: gpio6..9 */
#define LPI_SIZE        0x4000u
#define SMMU_PHYS       0x15000000ULL
#define SMMU_SIZE       0xd0000u
#define AUDIO_SID       0x1801u         /* msm-audio-ion iommus <&apps_smmu 0x1801 0>, sid mask 0xf */
#define BUFFER_PA       0x8bf00000ULL
#define BUFFER_BYTES    0x10000u
#define WIFI_WINDOW     0x8c000000ULL   /* BostonWifiModule.cpp kWindowDefault: never overlapped */
#define RATE            48000u
#define CHANNELS        2u
#define DEVICE_BITS     32u
#define IBIT_HZ         (RATE * DEVICE_BITS * 2u)      /* 3,072,000 */
#define PERIOD_FRAMES   480u                           /* 10 ms */
#define PERIOD_BYTES    (PERIOD_FRAMES * CHANNELS * 2u)
#define SLOTS           8u
#define IN_FLIGHT       4u
#define LEAD_PERIODS    4u
#define TAIL_PERIODS    8u
#define RAMP_FRAMES     960u                           /* 20 ms */
#define CMD_MS          2000u
#define STALL_MS        500u                           /* no buffer back for this long: the DSP stopped playing */
#define CHECK_PERIODS   25u                            /* the amplifiers' status every 250 ms */
#define WRITE_TOKEN     0x40000000u

/* What is held, for the teardown (and [15] of the stats after it: what could not be given back). */
enum {
    HeldCore = 1, HeldPins = 2, HeldClock = 4, HeldDevice = 8, HeldStream = 16, HeldMap = 32, HeldStarted = 64, HeldAmps = 128,
};
enum {RunGpr = 1, RunTone = 2, RunStop = 3};

/* [0] stage (negative: the one that failed), [1] the last DSP status or error, [2] periods sent, [3] periods returned, [4] map handle,
 * [5] PRM: core vote status | clock status << 8 (0xff no answer), [6] SMMU: 1 | slot << 8 | bank << 16 when passing through, negative
 * error, [7]/[8] SYSST of 0x34/0x35 at the end, [9] their 0x04 (0x34 low half, 0x35 high half), [10] samples the limiter changed,
 * [11] the largest sample sent, [12] buffers the DSP returned with an error, [13] amplifier transfers that failed, [14] ms the stage
 * took, [15] what is still held after the teardown (Held* bits) */
volatile int32_t boston_audio_stats[16];
char boston_audio_text[160];

static struct {
    volatile uint32_t busy, stop;
    uint32_t run, held, handle, use, inflight;
    uint64_t pa, dsp;
    vm_offset_t buffer, lpi, smmu;
    uint32_t pins_found[4][2];
    unsigned db, requested, ceiling, tone_ms, amp_db, prm_port;
    int smmu_done;
    AwAmp amp[2];                  /* [0] 0x34 bottom speaker (aw_dev_1), [1] 0x35 earpiece (aw_dev_0) */
} g;

/* ---- the log ---- */
static void say(const char *format, ...) __attribute__((format(printf, 1, 2)));
static void say(const char *format, ...)
{
    char line[200];
    va_list ap;
    va_start(ap, format);
    vsnprintf(line, sizeof line, format, ap);
    va_end(ap);
    printf("boston audio: %s\n", line);
}
static void stage(int s) {boston_audio_stats[0] = s;}
static int failed(int s, int code, const char *why)
{
    boston_audio_stats[0] = -s;
    boston_audio_stats[1] = code;
    snprintf(boston_audio_text, sizeof boston_audio_text, "failed at %d (%d): %s", s, code, why);
    say("FAILED at stage %d (%d): %s", s, code, why);
    return 0;
}
static uint64_t now_ms(void) {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns / 1000000;}

/* ---- the amplifiers' bus ---- */
static int bus_read(void *ctx, uint8_t address, uint8_t reg, uint16_t *value) {(void)ctx; return boston_audio_i2c_read(address, reg, value) ? -1 : 0;}
static int bus_write(void *ctx, uint8_t address, uint8_t reg, uint16_t value) {(void)ctx; return boston_audio_i2c_write(address, reg, value) ? -1 : 0;}
static void bus_sleep(void *ctx, unsigned ms) {(void)ctx; IOSleep(ms);}
static void bus_say(void *ctx, const char *line) {(void)ctx; printf("boston audio: %s\n", line);}
static const AwBus bus = {NULL, bus_read, bus_write, bus_sleep, bus_say};

static void amps_init(void)
{
    g.amp[0].address = 0x34;
    g.amp[1].address = 0x35;
#if HAVE_PROFILE
    /* the file's device numbers are Android's sound-channels: aw_dev_1 is 0x34, aw_dev_0 is 0x35 */
    g.amp[0].profile = boston_aw_music[1]; g.amp[0].count = BOSTON_AW_MUSIC_COUNT;
    g.amp[1].profile = boston_aw_music[0]; g.amp[1].count = BOSTON_AW_MUSIC_COUNT;
#endif
}

/* Both amplifiers' status into the stats; returns the number that report something wrong (or do not answer). */
static int amps_check(const char *when)
{
    int bad = 0;
    for (unsigned i = 0; i < 2; ++i) {
        AwAmp *a = &g.amp[i];
        const int rc = aw_check(&bus, a);
        if (rc) bad++;
        boston_audio_stats[7 + i] = rc < 0 ? -1 : a->status;
        say("amp %#x %s: %s, SYSST %#06x, 0x04 %#06x%s", a->address, when, a->started ? "running" : "stopped", a->status, a->sysctrl_now,
            rc < 0 ? ": NO ANSWER" : rc ? (a->started ? ": FAULT" : ": NOT POWERED DOWN") : "");
    }
    boston_audio_stats[9] = (int32_t)((uint32_t)g.amp[0].sysctrl_now | (uint32_t)g.amp[1].sysctrl_now << 16);
    boston_audio_stats[13] = (int32_t)(g.amp[0].failures + g.amp[1].failures);
    return bad;
}

/* Both stopped and powered down; tried for every amplifier, used or not. */
static void amps_down(void)
{
    for (unsigned i = 0; i < 2; ++i) {
        AwAmp *a = &g.amp[i];
        if (a->started) (void)aw_stop(&bus, a);
        if (aw_check(&bus, a) != 0) (void)aw_power_down(&bus, a);
    }
    if (amps_check("after the stop") == 0) g.held &= ~HeldAmps;
}

/* ---- DSP answers that arrive while a command waits: buffers coming back ---- */
static void on_answer(void *ctx, const ArAnswer *a)
{
    (void)ctx;
    if (a->opcode == AR_OP_WRITE_DONE) {
        if (g.inflight) g.inflight--;
        boston_audio_stats[3] = boston_audio_stats[3] + 1;
        if (a->status) {boston_audio_stats[12] = boston_audio_stats[12] + 1; boston_audio_stats[1] = (int32_t)a->status;}
    } else if (a->opcode == GPR_OP_BASIC_RESULT && a->status) {
        say("DSP: command %#x answered status %u (late)", a->result_opcode, a->status);
    }
}

static int apm(const uint8_t *packet, uint32_t length, uint32_t opcode, ArAnswer *answer)
{
    ArAnswer local;
    return boston_gpr_command(packet, length, opcode, CMD_MS, answer ? answer : &local, on_answer, NULL);
}

/* The DSP runs: its channel is up and it has not reported a fatal error. A DSP that died took its votes with it, so LPASS and LPI
 * registers must not be touched then (the core vote may be gone). */
static int dsp_alive(void) {const int32_t slave = native_adsp_stats[3]; return boston_gpr_is_up() && slave != -1 && !(slave & 1);}

/* The DSP answered (whatever the status): the request is settled. Otherwise (no answer, not sent, channel down) it may still hold. */
static int answered(int rc) {return rc != -60 && rc != -1 && rc != -2;}

static const char *status_name(int rc)
{
    switch (rc) {
    case 0: return "ok";
    case -60: return "no answer";
    case -1: return "send refused";
    case -2: return "channel down";
    case 1: return "AR_EFAILED";
    case 2: return "AR_EBADPARAM";
    case 3: return "AR_EUNSUPPORTED";
    case 5: return "AR_EUNEXPECTED";
    case 7: return "AR_ENORESOURCE";
    case 9: return "AR_EALREADY";
    case 10: return "AR_ENOTREADY";
    default: return "error";
    }
}

/* ---- the DSP's framework and PRM ---- */
static int spf_ready(void)
{
    uint8_t b[GPR_MAX_PACKET];
    int32_t last = -60;
    for (unsigned query = 0; query < 20 && !g.stop; ++query) {
        const GprPacket q = {.dst_domain = GPR_DOMAIN_ADSP, .src_domain = GPR_DOMAIN_APPS, .src_port = BOSTON_GPR_PORT, .dst_port = GPR_PORT_APM,
                             .token = boston_gpr_token(), .opcode = GPR_OP_APM_GET_SPF_STATE};
        if (boston_gpr_send(b, gpr_encode(b, sizeof b, &q, NULL, 0))) return -1;
        const uint64_t end = now_ms() + 500;
        ArAnswer a;
        int got = 0;
        while (!got && now_ms() < end) {
            if (!boston_gpr_next(&a, 100)) continue;
            if (a.opcode == GPR_OP_APM_SPF_STATE) {
                last = (int32_t)a.status;
                if (a.status == 1) {say("APM: GET_SPF_STATE -> 1 (ready), query %u", query + 1); return 0;}
                got = 1;
            } else if (a.opcode == GPR_OP_BASIC_RESULT && a.result_opcode == GPR_OP_APM_GET_SPF_STATE) {
                last = (int32_t)a.status | 0x1000;
                got = 1;
            } else {
                on_answer(NULL, &a);
            }
        }
        IOSleep(250);
    }
    say("APM: not ready after 20 queries (last %#x: 0x1000 | status = refused, -60 = no answer)", (unsigned)last);
    return last ? last : -60;
}

static int prm_core(int enable)
{
    uint8_t b[GPR_MAX_PACKET];
    const uint32_t n = ar_prm_vote(b, sizeof b, g.prm_port, boston_gpr_token(), AR_HW_MACRO, enable);
    const int rc = apm(b, n, enable ? AR_OP_PRM_REQUEST : AR_OP_PRM_RELEASE, NULL);
    say("PRM: LPASS core vote (block 1) %s: %s (%d)", enable ? "request" : "release", status_name(rc), rc);
    return rc;
}

static int prm_clock(int enable)
{
    uint8_t b[GPR_MAX_PACKET];
    const uint32_t n = ar_prm_clock_attr(b, sizeof b, g.prm_port, boston_gpr_token(), AR_CLK_SPEAKER_I2S_IBIT, enable ? IBIT_HZ : 0,
                                         AR_CLK_ATTR_COUPLE_NO);
    const int rc = apm(b, n, enable ? AR_OP_PRM_REQUEST : AR_OP_PRM_RELEASE, NULL);
    say("PRM: speaker I2S bit clock %#x %s %u Hz: %s (%d)", AR_CLK_SPEAKER_I2S_IBIT, enable ? "at" : "release, was", IBIT_HZ, status_name(rc), rc);
    return rc;
}

/* ---- the apps SMMU: the DSP's audio stream in pass-through (as BostonWifiModule.cpp does for 0x4c0/0x4c1) ---- */
static uint32_t smmu_rd(void *ctx, unsigned o)
{
    uint32_t v;
    __asm__ volatile("ldr %w0, [%1]" : "=r"(v) : "r"((uintptr_t)ctx + o) : "memory");
    return v;
}
static void smmu_wr(void *ctx, unsigned o, uint32_t v)
{
    __asm__ volatile("str %w0, [%1]" : : "r"(v), "r"((uintptr_t)ctx + o) : "memory");
    __asm__ volatile("dsb sy" ::: "memory");
}
static void smmu_describe(const struct smmu_io *io, const char *when)
{
    unsigned count = smmu_rd(io->ctx, 0x20) & 255, found = 0;
    if (count > 128) count = 128;
    for (unsigned i = 0; i < count; ++i) {
        const uint32_t smr = smmu_rd(io->ctx, 0x800 + 4 * i);
        if (!(smr & 0x80000000u) || ((smr ^ AUDIO_SID) & 0xffff & ~((smr >> 16) & 0x7fff))) continue;
        say("smmu %s: stream %#x smr[%u] = %#010x s2cr = %#010x", when, AUDIO_SID, i, smr, smmu_rd(io->ctx, 0xc00 + 4 * i));
        found++;
    }
    if (!found) say("smmu %s: no stream-match group for %#x", when, AUDIO_SID);
}
static int setup_smmu(void)
{
    if (g.smmu_done) return 1;
    if (!g.smmu) g.smmu = ml_io_map(SMMU_PHYS, SMMU_SIZE);
    if (!g.smmu) return 0;
    const struct smmu_io io = {(void *)g.smmu, smmu_rd, smmu_wr};
    smmu_describe(&io, "before");
    const struct smmu_plan plan = smmu_plan_bypass(&io, AUDIO_SID, g.pa, BUFFER_BYTES);
    /* The UFS driver leaves the top bank in pass-through at boot (BostonWifiModule.cpp's streams found it so: bank 76), so only a free
     * stream-match group is written (GR0). Setting the bank up itself would write GR1 and a context bank, which Gunyah has answered
     * with an abort on this SoC (UsbDebugHw.h): refused unless boston-audio-smmu-bank=1. */
    uint32_t allow_bank = 1;   /* boston 2026-12-14: BostonWifiModule.cpp set this very bank (76) up on three boots with no abort; =0 refuses */
    (void)PE_parse_boot_argn("boston-audio-smmu-bank", &allow_bank, sizeof allow_bank);
    const char *e = plan.error ? plan.error : (!plan.bank_ready && !allow_bank) ? "the pass-through bank is not set up (boston-audio-smmu-bank=1 sets it)"
                                                                              : smmu_configure_bypass(&io, &plan, AUDIO_SID);
    if (e && plan.slot != 0xffffffffu && !strcmp(e, "conflicting stream mapping") &&
        smmu_rd(io.ctx, 0x800 + 4 * plan.slot) == (0x80000000u | AUDIO_SID)) {
        /* An exact group the boot chain left on a translating bank of its own: pointed at the pass-through bank instead, as
         * BostonWifiModule.cpp does, but only when that bank reads as a pass-through bank (SCTLR 0, CBAR S1_TRANS_S2_BYPASS, VA64). */
        const uint32_t idr1 = smmu_rd(io.ctx, 0x24), banks = idr1 & 255, pages = 1u << (((idr1 >> 28) & 7) + 1), bank = banks - 1;
        const uint32_t sctlr = smmu_rd(io.ctx, (pages + bank) * 4096u), cbar = smmu_rd(io.ctx, 0x1000 + 4 * bank), cba2r = smmu_rd(io.ctx, 0x1800 + 4 * bank);
        if (banks >= 2 && sctlr == 0 && cbar == 0x10000 && cba2r == 1) {
            const uint32_t old = smmu_rd(io.ctx, 0xc00 + 4 * plan.slot);
            smmu_wr(io.ctx, 0xc00 + 4 * plan.slot, bank);
            const uint32_t now = smmu_rd(io.ctx, 0xc00 + 4 * plan.slot);
            say("smmu: stream %#x: smr[%u] moved from s2cr %#x to %#x (pass-through bank %u)", AUDIO_SID, plan.slot, old, now, bank);
            if (now == bank) e = NULL;
        }
    }
    smmu_describe(&io, "after");
    if (e) {
        say("smmu: stream %#x: %s (slot %u bank %u)", AUDIO_SID, e, plan.slot, plan.bank);
        boston_audio_stats[6] = -1;
        return 0;
    }
    say("smmu: stream %#x passes through (smr[%u] -> bank %u%s%s); it stays so until the next boot", AUDIO_SID, plan.slot, plan.bank,
        plan.reuse ? ", kept" : "", plan.bank_ready ? ", bank already pass-through" : "");
    boston_audio_stats[6] = (int32_t)(1u | (plan.slot & 0xff) << 8 | (plan.bank & 0xff) << 16);
    g.smmu_done = 1;
    return 1;
}

/* ---- the period buffer (write-combined: what the CPU writes is in memory after a barrier) ---- */
static int setup_buffer(void)
{
    uint64_t pa = BUFFER_PA;
    (void)PE_parse_boot_argn("boston-audio-pa", &pa, sizeof pa);
    if ((pa & 0xfff) || pa + BUFFER_BYTES > 0x100000000ULL || (pa < WIFI_WINDOW + 0x2000000ULL && pa + BUFFER_BYTES > WIFI_WINDOW) ||
        (pa >= 0x8bc00000ULL && pa < 0x8be00000ULL)) {
        say("buffer: %#llx refused (alignment, 4 GiB, the Wi-Fi window or the PAS metadata pages)", (unsigned long long)pa);
        return 0;
    }
    if (g.buffer && g.pa != pa) return 0;
    if (!g.buffer) g.buffer = ml_io_map_wcomb((vm_offset_t)pa, BUFFER_BYTES);
    if (!g.buffer) return 0;
    g.pa = pa;
    g.dsp = pa | (uint64_t)(AUDIO_SID & 0xf) << 32;
    volatile uint64_t *w = (volatile uint64_t *)g.buffer;
    for (uint32_t i = 0; i < BUFFER_BYTES / 8; ++i) w[i] = 0;
    __asm__ volatile("dsb sy" ::: "memory");
    say("buffer: %u KiB at %#llx, the DSP's address %#llx", BUFFER_BYTES / 1024, (unsigned long long)g.pa, (unsigned long long)g.dsp);
    return 1;
}

/* ---- LPI pins (only while the core vote is held) ---- */
static volatile uint32_t *lpi_reg(unsigned i, unsigned offset) {return (volatile uint32_t *)(g.lpi + 0x1000u * i + offset);}
static int pins_set(void)
{
    /* gpio6 SCK, 7 WS, 8 SD0, 9 SD1: CFG [1:0] pull, [5:2] function, [8:6] drive (mA / 2 - 1), [9] output; VALUE bit 1 the level */
    static const uint32_t active[4][2] = {{0x2c8, 0x2}, {0x009, 0x0}, {0x2c8, 0x2}, {0x2c8, 0x2}};
    if (!(g.held & HeldCore) || !dsp_alive()) return 0;
    if (!g.lpi) g.lpi = ml_io_map(LPI_PHYS, LPI_SIZE);
    if (!g.lpi) return 0;
    for (unsigned i = 0; i < 4; ++i) {g.pins_found[i][0] = *lpi_reg(i, 0); g.pins_found[i][1] = *lpi_reg(i, 4);}
    g.held |= HeldPins;
    for (unsigned i = 0; i < 4; ++i) {*lpi_reg(i, 4) = active[i][1]; *lpi_reg(i, 0) = active[i][0];}
    __asm__ volatile("dsb sy" ::: "memory");
    for (unsigned i = 0; i < 4; ++i)
        say("lpi gpio%u: found cfg %#x value %#x, now cfg %#x value %#x", 6 + i, g.pins_found[i][0], g.pins_found[i][1], *lpi_reg(i, 0), *lpi_reg(i, 4));
    return 1;
}
static void pins_restore(void)
{
    if (!(g.held & HeldPins) || !(g.held & HeldCore) || !g.lpi) return;
    for (unsigned i = 0; i < 4; ++i) {*lpi_reg(i, 0) = g.pins_found[i][0]; *lpi_reg(i, 4) = g.pins_found[i][1] & 2u;}
    __asm__ volatile("dsb sy" ::: "memory");
    g.held &= ~HeldPins;
    say("lpi gpio6-9: back as found");
}

/* ---- graphs ---- */
static int graphs_open(void)
{
    uint8_t b[GPR_MAX_PACKET];
    ArAnswer a;
    int rc;
    const ArFormat stream = {RATE, 16, CHANNELS}, device = {RATE, DEVICE_BITS, CHANNELS};
    const ArI2s port = {AR_I2S_PRIMARY, AR_I2S_SD0, AR_LPAIF_VA};
    if ((rc = apm(b, ar_open_speaker_device(b, sizeof b, BOSTON_GPR_PORT, boston_gpr_token()), AR_OP_GRAPH_OPEN, NULL))) {say("APM: open device graph: %s (%d)", status_name(rc), rc); return failed(40, rc, "device graph open");}
    g.held |= HeldDevice;
    if ((rc = apm(b, ar_config_speaker_device(b, sizeof b, BOSTON_GPR_PORT, boston_gpr_token(), &device, &port), AR_OP_SET_CFG, NULL))) {say("APM: I2S {LPAIF_VA, primary, SD0, WS internal} 48 kHz 32-bit stereo: %s (%d)", status_name(rc), rc); return failed(41, rc, "I2S config");}
    if ((rc = apm(b, ar_open_playback_stream(b, sizeof b, BOSTON_GPR_PORT, boston_gpr_token()), AR_OP_GRAPH_OPEN, NULL))) {say("APM: open stream graph: %s (%d)", status_name(rc), rc); return failed(42, rc, "stream graph open");}
    g.held |= HeldStream;
    if ((rc = apm(b, ar_config_playback_stream(b, sizeof b, BOSTON_GPR_PORT, boston_gpr_token(), &stream, &device), AR_OP_SET_CFG, NULL))) {say("APM: decoder/converter formats: %s (%d)", status_name(rc), rc); return failed(43, rc, "stream formats");}
    if ((rc = apm(b, ar_config_playback_shmem(b, sizeof b, BOSTON_GPR_PORT, boston_gpr_token(), &stream), AR_OP_SET_CFG, NULL))) {say("APM: shared memory media format: %s (%d)", status_name(rc), rc); return failed(44, rc, "shared memory format");}
    if ((rc = apm(b, ar_map(b, sizeof b, BOSTON_GPR_PORT, boston_gpr_token(), g.dsp, BUFFER_BYTES), AR_OP_MEM_MAP, &a))) {say("APM: map %#llx: %s (%d)", (unsigned long long)g.dsp, status_name(rc), rc); return failed(45, rc, "buffer map");}
    g.handle = a.handle;
    g.held |= HeldMap;
    boston_audio_stats[4] = (int32_t)g.handle;
    say("APM: graphs open and configured (device 0x4005 I2S LPAIF_VA primary SD0 48 kHz/32/2, stream 0x4001 16-bit), buffer handle %#x", g.handle);
    return 1;
}

static int graphs(uint32_t opcode)
{
    uint8_t b[GPR_MAX_PACKET];
    /* up: the device first; down: the stream first */
    const int down = opcode == AR_OP_GRAPH_STOP || opcode == AR_OP_GRAPH_CLOSE;
    const uint32_t order[2] = {down ? AR_SG_PLAY : AR_SG_SPEAKER, down ? AR_SG_SPEAKER : AR_SG_PLAY};
    int worst = 0;
    for (unsigned i = 0; i < 2; ++i) {
        const uint32_t sg = order[i];
        if (opcode == AR_OP_GRAPH_CLOSE && !(g.held & (sg == AR_SG_PLAY ? HeldStream : HeldDevice))) continue;
        const int rc = apm(b, ar_graph_command(b, sizeof b, BOSTON_GPR_PORT, boston_gpr_token(), opcode, sg), opcode, NULL);
        const char *name = opcode == AR_OP_GRAPH_PREPARE ? "PREPARE" : opcode == AR_OP_GRAPH_START ? "START" : opcode == AR_OP_GRAPH_STOP ? "STOP" : "CLOSE";
        say("APM: %s %#x: %s (%d)", name, sg, status_name(rc), rc);
        if (opcode == AR_OP_GRAPH_START) g.held |= HeldStarted;   /* sent: the teardown stops it whatever the answer */
        if (opcode == AR_OP_GRAPH_CLOSE && answered(rc)) g.held &= ~(sg == AR_SG_PLAY ? HeldStream : HeldDevice);
        if (rc && (!worst || !answered(rc))) worst = rc;   /* a missing answer outranks a refusal */
    }
    return worst;
}

/* ---- the tone ---- */
static int submit(uint32_t n, uint32_t tone_periods)
{
    uint8_t b[GPR_MAX_PACKET];
    int16_t pcm[PERIOD_FRAMES * CHANNELS];
    const int32_t amplitude = boston_tone_amplitude(g.db), limit = boston_tone_amplitude(g.ceiling);
    int32_t peak = boston_audio_stats[11];
    const uint64_t length = (uint64_t)tone_periods * PERIOD_FRAMES;
    /* periods before LEAD_PERIODS and after the tone are silence: frame `length` and beyond is silence in boston_tone_fill */
    const uint64_t first = n < LEAD_PERIODS ? length : (uint64_t)(n - LEAD_PERIODS) * PERIOD_FRAMES;
    const uint32_t clamped = boston_tone_fill(pcm, PERIOD_FRAMES, first, length, RAMP_FRAMES, amplitude, limit, &peak);
    boston_audio_stats[10] = boston_audio_stats[10] + (int32_t)clamped;
    boston_audio_stats[11] = peak;
    if (peak > limit) return -3;   /* cannot happen after the limiter: refuse to send rather than trust it */
    const uint32_t slot = n % SLOTS;
    volatile uint64_t *to = (volatile uint64_t *)(g.buffer + slot * PERIOD_BYTES);
    const uint64_t *from = (const uint64_t *)(const void *)pcm;
    for (uint32_t i = 0; i < PERIOD_BYTES / 8; ++i) to[i] = from[i];
    __asm__ volatile("dsb sy" ::: "memory");
    if (boston_gpr_send(b, ar_write(b, sizeof b, BOSTON_GPR_PORT, WRITE_TOKEN | n, g.dsp + slot * PERIOD_BYTES, g.handle, PERIOD_BYTES))) return -1;
    g.inflight++;
    boston_audio_stats[2] = boston_audio_stats[2] + 1;
    return 0;
}

static int play(void)
{
    const uint32_t tone_periods = g.tone_ms / 10, periods = LEAD_PERIODS + tone_periods + TAIL_PERIODS;
    uint32_t sent = 0;
    g.inflight = 0;
    int rc;
    while (sent < LEAD_PERIODS) if ((rc = submit(sent++, tone_periods))) return failed(50, rc, "the first buffers were refused");
    stage(51);
    /* the bit clock runs: the amplifiers start now (PLL lock needs it) */
    for (unsigned i = 0; i < 2; ++i) {
        if (!(g.use & (1u << i))) continue;
        if ((rc = aw_start(&bus, &g.amp[i], g.amp_db * 8))) return failed(51, rc, i ? "amplifier 0x35 did not start" : "amplifier 0x34 did not start");
    }
    stage(52);
    say("tone: 750 Hz at -%u dBFS (peak %d, limiter at -%u dBFS = %d) for %u ms on %s", g.db, boston_tone_amplitude(g.db), g.ceiling,
        boston_tone_amplitude(g.ceiling), tone_periods * 10, g.use == 3 ? "0x34 and 0x35" : "0x34 (bottom speaker)");
    uint64_t progress = now_ms();
    uint32_t returned = (uint32_t)boston_audio_stats[3], checked = 0;
    while ((uint32_t)boston_audio_stats[3] < periods) {
        if (g.stop) {say("tone: stop asked after %u periods", (uint32_t)boston_audio_stats[3]); return 1;}
        while (sent < periods && g.inflight < IN_FLIGHT)
            if ((rc = submit(sent++, tone_periods))) return failed(52, rc, rc == -3 ? "the limiter check" : "a buffer was refused");
        ArAnswer a;
        if (boston_gpr_next(&a, 50)) on_answer(NULL, &a);
        if ((uint32_t)boston_audio_stats[3] != returned) {returned = (uint32_t)boston_audio_stats[3]; progress = now_ms();}
        else if (now_ms() - progress > STALL_MS) return failed(53, boston_audio_stats[3], "the DSP stopped returning buffers");
        if (returned >= checked + CHECK_PERIODS) {
            checked = returned;
            if (amps_check("while playing")) return failed(54, -1, "an amplifier reports a fault (or one meant to be off is not)");
        }
        if (boston_audio_stats[12] > 4) return failed(55, boston_audio_stats[1], "the DSP returns buffers with errors");
    }
    stage(56);
    say("tone: done, %d periods sent, %d returned, limiter changed %d samples, peak %d", boston_audio_stats[2], boston_audio_stats[3],
        boston_audio_stats[10], boston_audio_stats[11]);
    return 1;
}

/* ---- teardown: whatever is held, in reverse; every step bounded; safe to run again ---- */
static void teardown(void)
{
    uint8_t b[GPR_MAX_PACKET];
    amps_down();
    const int dsp = dsp_alive();
    if (!dsp && (g.held & ~(uint32_t)HeldAmps))
        say("teardown: the DSP is not running (channel %s, SMP2P %#x): its graphs, map, clock and vote are not released, and the LPI pins "
            "are not touched (the core vote may be gone)", boston_gpr_is_up() ? "up" : "down", (unsigned)native_adsp_stats[3]);
    if (dsp && (g.held & HeldStarted)) {if (answered(graphs(AR_OP_GRAPH_STOP))) g.held &= ~HeldStarted;}
    if (dsp && (g.held & (HeldStream | HeldDevice))) (void)graphs(AR_OP_GRAPH_CLOSE);
    if (dsp && (g.held & HeldMap)) {
        const int rc = apm(b, ar_unmap(b, sizeof b, BOSTON_GPR_PORT, boston_gpr_token(), g.handle), AR_OP_MEM_UNMAP, NULL);
        say("APM: unmap %#x: %s (%d)", g.handle, status_name(rc), rc);
        if (answered(rc)) g.held &= ~HeldMap;
    }
    /* as Linux: the clock goes with hw_free, then the pins back (shutdown), then the core vote (the pin controller's suspend) */
    if (dsp && (g.held & HeldClock)) {if (answered(prm_clock(0))) g.held &= ~HeldClock;}
    if (dsp) pins_restore();
    if (dsp && !(g.held & HeldPins) && (g.held & HeldCore)) {if (answered(prm_core(0))) g.held &= ~HeldCore;}
    boston_audio_stats[15] = (int32_t)g.held;
    if (g.held) say("teardown: STILL HELD %#x (1 core vote, 2 pins, 4 clock, 8 device graph, 16 stream graph, 32 map, 64 started, 128 amps): `audio stop` tries again", g.held);
    else say("teardown: everything released; amplifiers powered down");
}

/* ---- the stages ---- */
static void run_gpr(void)
{
    stage(10);
    const int reg = boston_gpr_register();
    if (reg) {failed(10, reg, reg == -2 ? "the DSP host was not started: `audio adsp` first" : "no channel slot"); return;}
    if (!boston_gpr_wait_up(3000)) {failed(10, -60, "adsp_apps not up in 3 s (was the DSP booted by this build's `audio adsp`?)"); return;}
    stage(11);
    const int spf = spf_ready();
    if (spf) {failed(11, spf, "the APM did not say ready"); return;}
    stage(12);
    /* the PRM ping: an opcode the PRM does not have; it touches nothing, and any answer shows the PRM is reachable */
    uint8_t b[GPR_MAX_PACKET];
    const GprPacket q = {.dst_domain = GPR_DOMAIN_ADSP, .src_domain = GPR_DOMAIN_APPS, .src_port = g.prm_port, .dst_port = AR_PRM_IID,
                         .token = boston_gpr_token(), .opcode = 0x01001fffu};
    const uint32_t header[4] = {0, 0, 0, 0};   /* an APM command header: in-band, no payload (nothing out of band to look up) */
    if (boston_gpr_send(b, gpr_encode(b, sizeof b, &q, header, sizeof header))) {failed(12, -1, "PRM ping refused"); return;}
    ArAnswer a;
    const uint64_t end = now_ms() + 1000;
    int heard = 0;
    while (!heard && now_ms() < end)
        if (boston_gpr_next(&a, 100) && (a.src_port == AR_PRM_IID || (a.opcode == GPR_OP_BASIC_RESULT && a.result_opcode == q.opcode))) heard = 1;
    if (heard) {
        say("PRM ping: answered from port %u: opcode %#x for %#x, status %u (%s)", a.src_port, a.opcode, a.result_opcode, a.status,
            status_name((int)(a.status & 0x7fffffffu)));
        snprintf(boston_audio_text, sizeof boston_audio_text, "gpr ok: APM ready, PRM answers (status %u)", a.status);
    } else {
        say("PRM ping: no answer in 1 s (the PRM may drop opcodes it does not have; `audio tone` uses real requests)");
        snprintf(boston_audio_text, sizeof boston_audio_text, "gpr ok: APM ready; PRM ping unanswered");
    }
    stage(13);
}

static int run_tone(void)
{
    stage(20);
#if !HAVE_PROFILE
    return failed(20, -2, "no Music profile built in: scripts/prepare-boston-aw88261.py, then rebuild");
#else
    say("tone: profile %s; level -%u dBFS (ceiling -%u), %u ms, amplifiers %u dB below Music, PRM port %u", BOSTON_AW_PROFILE_SOURCE,
        g.db, g.ceiling, g.tone_ms, g.amp_db, g.prm_port);
#endif
    if (g.requested < g.ceiling) say("tone: -%u dBFS asked is louder than the ceiling: played at -%u dBFS", g.requested, g.ceiling);
    /* amplifiers: both must be AW88261s; the chosen ones prepared (powered down), the other one powered down */
    for (unsigned i = 0; i < 2; ++i) {
        AwAmp *a = &g.amp[i];
        if (aw_identify(&bus, a)) {
            say("amp %#x: chip id %#06x (%s)", a->address, a->id, a->id ? "not an AW88261" : "no answer");
            return failed(21, -2, "an amplifier does not answer as an AW88261");
        }
    }
    g.held |= HeldAmps;
    for (unsigned i = 0; i < 2; ++i) {
        AwAmp *a = &g.amp[i];
        if (!(g.use & (1u << i))) {
            if (aw_check(&bus, a) != 0 && aw_power_down(&bus, a)) return failed(21, -11, "the unused amplifier is not powered down");
            continue;
        }
        const int rc = aw_prepare(&bus, a);
        if (rc) return failed(21, rc, "amplifier prepare");
    }
    if (amps_check("prepared")) return failed(21, -1, "amplifier status after prepare");
    stage(22);
    /* the DSP */
    const int reg = boston_gpr_register();
    if (reg) return failed(30, reg, reg == -2 ? "the DSP host was not started: `audio adsp` first" : "no channel slot");
    if (!boston_gpr_wait_up(3000)) return failed(30, -60, "adsp_apps not up");
    boston_gpr_flush();
    const int spf = spf_ready();
    if (spf) return failed(30, spf, "the APM did not say ready");
    if (g.stop) return 1;
    stage(31);
    if (!setup_buffer()) return failed(31, -12, "the period buffer");
    stage(32);
    if (!setup_smmu()) return failed(32, boston_audio_stats[6], "SMMU pass-through for 0x1801");
    stage(33);
    /* the LPASS core vote first: nothing in LPI before its answer says 0 */
    if (!dsp_alive()) return failed(33, -5, "the DSP is not running");
    int rc = prm_core(1);
    boston_audio_stats[5] = rc == -60 ? 0xff : (rc & 0xff);
    if (rc == 0 || rc == -60) g.held |= HeldCore;   /* no answer: maybe held, released in the teardown */
    if (rc) return failed(33, rc, "LPASS core vote");
    stage(34);
    if (!pins_set()) return failed(34, -12, "LPI pins");
    stage(35);
    rc = prm_clock(1);
    boston_audio_stats[5] |= (rc == -60 ? 0xff : (rc & 0xff)) << 8;
    if (rc == 0 || rc == -60) g.held |= HeldClock;
    if (rc) return failed(35, rc, "the speaker I2S bit clock");
    if (g.stop) return 1;
    stage(40);
    if (!graphs_open()) return 0;
    stage(46);
    if ((rc = graphs(AR_OP_GRAPH_PREPARE))) return failed(46, rc, "PREPARE");
    if ((rc = graphs(AR_OP_GRAPH_START))) return failed(47, rc, "START");
    stage(50);
    if (g.stop) return 1;
    return play();
}

static void worker(void *param, wait_result_t wr)
{
    (void)param; (void)wr;
    thread_set_thread_name(current_thread(), "boston-audio");
    const uint64_t began = now_ms();
    const uint32_t run = g.run;
    if (run == RunGpr) {
        run_gpr();
    } else {
        int ok = 1;
        if (run == RunTone) ok = run_tone();
        else {say("stop: tearing down whatever is held (%#x) and powering both amplifiers down", g.held); g.held |= HeldAmps;}
        teardown();
        if (ok && boston_audio_stats[0] >= 0) {
            stage(run == RunTone ? (g.stop ? 58 : 59) : 60);
            snprintf(boston_audio_text, sizeof boston_audio_text, "%s; still held %#x", run == RunTone ? (g.stop ? "tone stopped early" : "tone played") :
                     "stopped", g.held);
        }
    }
    boston_audio_stats[14] = (int32_t)(now_ms() - began);
    say("%s: stage %d, %d ms | %s", run == RunGpr ? "gpr" : run == RunTone ? "tone" : "stop", boston_audio_stats[0], boston_audio_stats[14],
        boston_audio_text);
    __atomic_store_n(&g.busy, 0u, __ATOMIC_RELEASE);
}

static int start(uint32_t run)
{
    if (__atomic_exchange_n(&g.busy, 1u, __ATOMIC_ACQ_REL)) return -16;
    g.stop = 0;
    g.run = run;
    if (!g.amp[0].address) amps_init();
    for (unsigned i = 0; i < 16; ++i) if (i != 6 && i != 15) boston_audio_stats[i] = 0;
    boston_audio_text[0] = 0;
    thread_t thread;
    if (kernel_thread_start(worker, NULL, &thread) != KERN_SUCCESS) {__atomic_store_n(&g.busy, 0u, __ATOMIC_RELEASE); return -7;}
    thread_deallocate(thread);
    return 0;
}

/* ---- the console's side (BostonAudio.c) ---- */
int boston_audio_busy(void) {return __atomic_load_n(&g.busy, __ATOMIC_ACQUIRE) != 0;}

int boston_audio_gpr_start(void) {return start(RunGpr);}

/* db: dB below full scale (0: the default); both: also the earpiece amplifier. */
int boston_audio_tone_start(unsigned db, int both)
{
    if (boston_audio_busy()) return -16;
    if (g.held & ~(uint32_t)HeldAmps) return -114;   /* an earlier run could not give everything back: `audio stop` first */
    g.ceiling = 30;
    (void)PE_parse_boot_argn("boston-audio-ceiling-db", &g.ceiling, sizeof g.ceiling);
    if (g.ceiling < 12) g.ceiling = 12;
    unsigned level = 30;
    (void)PE_parse_boot_argn("boston-audio-db", &level, sizeof level);
    if (db) level = db;
    g.requested = level;
    g.db = level < g.ceiling ? g.ceiling : level > 100 ? 100 : level;
    g.tone_ms = 1500;
    (void)PE_parse_boot_argn("boston-audio-tone-ms", &g.tone_ms, sizeof g.tone_ms);
    if (g.tone_ms > 1500) g.tone_ms = 1500;
    if (g.tone_ms < 100) g.tone_ms = 100;
    g.amp_db = 0;
    (void)PE_parse_boot_argn("boston-audio-amp-db", &g.amp_db, sizeof g.amp_db);
    if (g.amp_db > 90) g.amp_db = 90;
    g.prm_port = BOSTON_GPR_PRM_PORT;
    (void)PE_parse_boot_argn("boston-audio-prm-port", &g.prm_port, sizeof g.prm_port);
    g.use = both ? 3u : 1u;
    return start(RunTone);
}

/* 1: asked the running stage to stop; 0: a teardown started; negative: could not start one. */
int boston_audio_stop(void)
{
    if (boston_audio_busy()) {g.stop = 1; return 1;}
    if (!g.prm_port) g.prm_port = BOSTON_GPR_PRM_PORT;
    return start(RunStop);
}

/* One status line for `audio`. */
void boston_audio_path_status(char *out, size_t size)
{
    const volatile int32_t *s = boston_audio_stats;
    snprintf(out, size, "[usb] AUDIO path: %s stage %d err %d | periods %d/%d map %#x prm %#x smmu %#x | amps SYSST %#x/%#x ctl %#x | limiter %d peak %d "
             "dsp-errors %d i2c-fail %d | %d ms held %#x | gpr %#x in %d out %d drop %d | %s\r\n", boston_audio_busy() ? "RUNNING" : "idle", s[0], s[1],
             s[2], s[3], s[4], s[5], s[6], s[7], s[8], s[9], s[10], s[11], s[12], s[13], s[14], s[15], boston_gpr_stats[0], boston_gpr_stats[1],
             boston_gpr_stats[2], boston_gpr_stats[4], boston_audio_text);
}
