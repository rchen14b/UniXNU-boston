/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * BostonTone.h - the M3 test tone and its limiter, integer only (the kernel is built with -mgeneral-regs-only): a 750 Hz sine (64
 * samples a cycle at 48 kHz, the table of UniXNU-asteroids AsteroidsAudioProbe.cpp kSine), a level in whole dB below full scale, a
 * linear fade at both ends, and a hard limiter that every sample passes on its way to the DSP. Pure; host-tested by
 * package/tests/audioreach_host.c.
 */
#ifndef BOSTON_TONE_H
#define BOSTON_TONE_H
#include <stdint.h>

#define BOSTON_TONE_RATE 48000u
#define BOSTON_TONE_HZ 750u
#define BOSTON_TONE_CYCLE 64u   /* BOSTON_TONE_RATE / BOSTON_TONE_HZ */

static const int16_t boston_tone_sine[BOSTON_TONE_CYCLE] = {
    0, 3212, 6393, 9512, 12539, 15446, 18204, 20787, 23170, 25329, 27245, 28898, 30273, 31356, 32137, 32609,
    32767, 32609, 32137, 31356, 30273, 28898, 27245, 25329, 23170, 20787, 18204, 15446, 12539, 9512, 6393, 3212,
    0, -3212, -6393, -9512, -12539, -15446, -18204, -20787, -23170, -25329, -27245, -28898, -30273, -31356, -32137, -32609,
    -32767, -32609, -32137, -31356, -30273, -28898, -27245, -25329, -23170, -20787, -18204, -15446, -12539, -9512, -6393, -3212};

/* The peak sample of a level db dB below full scale (32767 at 0 dB; 1036 at 30 dB): 10^(-k/20) in Q16 for k = db % 20, then a tenth for
 * every 20 dB. 0 from 120 dB on. */
static inline int32_t boston_tone_amplitude(unsigned db)
{
    static const uint32_t q16[20] = {65536, 58409, 52057, 46396, 41350, 36854, 32846, 29274, 26090, 23253,
                                     20724, 18471, 16462, 14672, 13076, 11654, 10387, 9257, 8250, 7353};
    if (db >= 120) return 0;
    uint32_t a = (32767u * q16[db % 20]) >> 16;
    for (unsigned i = 0; i < db / 20; ++i) a /= 10;
    return (int32_t)a;
}

/* Fills `frames` interleaved stereo 16-bit frames, both channels alike, with frames [first, first + frames) of a tone `length` frames
 * long (frames from length on are silence), faded in over the first `ramp` frames and out over the last. Every sample then passes the
 * limiter (|sample| <= limit). Returns the number of samples the limiter changed; *peak is raised to the largest magnitude written. */
static inline uint32_t boston_tone_fill(int16_t *out, uint32_t frames, uint64_t first, uint64_t length, uint32_t ramp, int32_t amplitude,
                                        int32_t limit, int32_t *peak)
{
    uint32_t clamped = 0;
    if (limit < 0) limit = 0;
    for (uint32_t i = 0; i < frames; ++i) {
        const uint64_t k = first + i;
        int64_t v = 0;
        if (k < length) {
            v = (int64_t)boston_tone_sine[k % BOSTON_TONE_CYCLE] * amplitude / 32767;
            const uint64_t edge = k < length - 1 - k ? k : length - 1 - k;   /* frames to the nearer end */
            if (ramp && edge < ramp) v = v * (int64_t)edge / (int64_t)ramp;
        }
        if (v > limit) {v = limit; ++clamped;}
        else if (v < -limit) {v = -limit; ++clamped;}
        out[2 * i] = out[2 * i + 1] = (int16_t)v;
        const int32_t m = (int32_t)(v < 0 ? -v : v);
        if (peak && m > *peak) *peak = m;
    }
    return clamped;
}
#endif
