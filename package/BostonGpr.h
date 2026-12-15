/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * BostonGpr.h - boston's client of the audio DSP's packet router (GPR) on the GLINK channel "adsp_apps" (live DT glink-edge lpass:
 * qcom,intents <0x200 0x14>: 20 intents of 512 bytes). The DSP opens the channel itself as soon as GLINK is up, and BostonAdsp.cpp's
 * GLINK only answers an OPEN for a channel registered before it arrives, so boston_gpr_register() runs with `audio adsp`, right after
 * the DSP host's start (BostonAudio.c). Answers arrive on the DSP thread and are copied into a ring; the one audio worker thread takes
 * them from it (one user at a time: not reentrant).
 */
#ifndef BOSTON_GPR_H
#define BOSTON_GPR_H
#include <stdint.h>
#include "ShengAudioReach.h"
#ifdef __cplusplus
extern "C" {
#endif

#define BOSTON_GPR_PORT 0x2001u      /* our APM port (apps domain 3): every APM answer comes back to it */
#define BOSTON_GPR_PRM_PORT 7u       /* the port boston's own audio_prm driver sends PRM requests from (vendor_dlkm); boot-arg
                                        boston-audio-prm-port overrides it (UniXNU-asteroids uses 2, the PRM's own) */

/* [0] 1 registered | 2 up, [1] answers in, [2] packets sent, [3] sends refused, [4] answers dropped (ring full), [5] the last opcode
 * in, [6] packets that were not GPR, [7] times the channel came up */
extern volatile int32_t boston_gpr_stats[8];

/* Registers "adsp_apps" with the DSP host (once). 0 done (or done before); -2 the DSP host has not been started (`audio adsp`); -12 no
 * channel slot or memory. */
int boston_gpr_register(void);
/* Waits up to ms for the channel to be up; 1 up, 0 not. */
int boston_gpr_wait_up(uint32_t ms);
int boston_gpr_is_up(void);
/* Queues one packet; 0 queued, negative refused (queue full, channel absent). */
int boston_gpr_send(const uint8_t *packet, uint32_t length);
/* The next answer, waiting up to ms: 1 one (parsed into *a), 0 none in time. Packets that do not parse are counted and skipped. */
int boston_gpr_next(ArAnswer *a, uint32_t ms);
/* Drops every answer waiting (between independent stages). */
void boston_gpr_flush(void);
/* A fresh token for a command. */
uint32_t boston_gpr_token(void);
/* Sends a command and waits up to ms for its answer: the basic result for `opcode`, the PRM done for a PRM request or release, the
 * handle for a map (in *answer). Other answers that arrive meanwhile go to other(ctx, answer) (may be null: dropped). Returns the
 * DSP's status (0 success, a positive AudioReach error), -60 when no answer came, -1 when the send was refused, -2 channel down. */
typedef void (*BostonGprOther)(void *ctx, const ArAnswer *answer);
int boston_gpr_command(const uint8_t *packet, uint32_t length, uint32_t opcode, uint32_t ms, ArAnswer *answer, BostonGprOther other, void *ctx);

#ifdef __cplusplus
}
#endif
#endif
