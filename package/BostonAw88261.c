/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * BostonAw88261.c - the AW88261 sequences (BostonAw88261.h). The order of every step and each register fact is Motorola's aw882xx
 * driver as boston's vendor_dlkm has it (init: soft reset, the profile, frcset check, device stop; start: PWDN off, PLL, AMPPD off,
 * status 0x311, TXEN and the force-set fields, ULS_HMUTE off, unmute at -90 dB and fade down 6 dB a step, interrupts cleared; stop:
 * the reverse), cross-checked with HakiOS's drivers/board/speaker.c (oosexgang/hakios-xnu-kernel, APSL-2.0: facts only) and Linux's
 * aw88261.c (GPL: facts only). Not done (risk-reducing, see the M3 notes): the driver's CCO-mux retry of a PLL that does not lock (a
 * PLL that does not lock in 20 ms powers the chip down instead) and its once-a-second monitor.
 */
#include "BostonAw88261.h"
#include <stdarg.h>
#ifdef KERNEL
#include <libkern/libkern.h>
#else
#include <stdio.h>
#endif

static void say(const AwBus *b, const AwAmp *a, const char *format, ...) __attribute__((format(printf, 3, 4)));
static void say(const AwBus *b, const AwAmp *a, const char *format, ...)
{
    if (!b->say) return;
    char line[160];
    int n = snprintf(line, sizeof line, "amp %#x: ", a->address);
    if (n < 0 || n >= (int)sizeof line) n = 0;
    va_list ap;
    va_start(ap, format);
    vsnprintf(line + n, sizeof line - (unsigned)n, format, ap);
    va_end(ap);
    b->say(b->ctx, line);
}

static int rd(const AwBus *b, AwAmp *a, uint8_t reg, uint16_t *value)
{
    a->transfers++;
    if (!b->read(b->ctx, a->address, reg, value)) return 0;
    a->failures++;
    return AwErrNoAnswer;
}

static int wr(const AwBus *b, AwAmp *a, uint8_t reg, uint16_t value)
{
    a->transfers++;
    if (!b->write(b->ctx, a->address, reg, value)) return 0;
    a->failures++;
    return AwErrWrite;
}

int aw_power_down(const AwBus *b, AwAmp *a)
{
    uint16_t now = 0, after = 0;
    const int known = !rd(b, a, AW_REG_SYSCTRL, &now);
    /* 0x3343 is what the chips read after reset (boston's `audio amps`, 2026-12-14). */
    uint16_t value = known ? now : (uint16_t)((a->sysctrl ? a->sysctrl : 0x3343u) | AW_SYSCTRL_ULS_HMUTE);
    value |= AW_SYSCTRL_PWDN | AW_SYSCTRL_AMPPD | AW_SYSCTRL_HMUTE;
    if (wr(b, a, AW_REG_SYSCTRL, value) && wr(b, a, AW_REG_SYSCTRL, value)) {
        say(b, a, "POWER-DOWN: 0x04 <- %#06x NOT ACKNOWLEDGED", value);
        return AwErrNotDown;
    }
    if (rd(b, a, AW_REG_SYSCTRL, &after)) {
        say(b, a, "POWER-DOWN: 0x04 <- %#06x, NOT READ BACK", value);
        return AwErrNotDown;
    }
    a->sysctrl_now = after;
    if ((after & AW_SYSCTRL_DOWN) != AW_SYSCTRL_DOWN) {
        say(b, a, "POWER-DOWN: 0x04 <- %#06x reads %#06x: NOT POWERED DOWN", value, after);
        return AwErrNotDown;
    }
    a->started = 0;
    a->volume = AW_VOLUME_MUTE;   /* (the volume register may say otherwise: a powered-down chip plays nothing) */
    say(b, a, "powered down (0x04 = %#06x)", after);
    return 0;
}

/* A failure: the chip is powered down at once and refuses further steps until prepared again. */
static int fail(const AwBus *b, AwAmp *a, int code, const char *why)
{
    a->error = code;
    a->broken = 1;
    say(b, a, "%s: powering down", why);
    (void)aw_power_down(b, a);
    return code;
}

/* One register written and read back. */
static int put(const AwBus *b, AwAmp *a, uint8_t reg, uint16_t value)
{
    uint16_t after = 0;
    if (a->broken) return AwErrState;
    if (wr(b, a, reg, value)) {say(b, a, "%#04x <- %#06x not acknowledged", reg, value); return fail(b, a, AwErrWrite, "write");}
    if (rd(b, a, reg, &after)) {say(b, a, "%#04x <- %#06x not read back", reg, value); return fail(b, a, AwErrNoAnswer, "read-back");}
    if (after != value) {
        say(b, a, "%#04x <- %#06x reads %#06x", reg, value, after);
        return fail(b, a, AwErrReadBack, "a register did not read back as written");
    }
    return 0;
}

/* bits of 0x04 set or cleared, the rest as read. */
static int sysctrl(const AwBus *b, AwAmp *a, uint16_t bits, int set)
{
    uint16_t now = 0;
    if (a->broken) return AwErrState;
    if (rd(b, a, AW_REG_SYSCTRL, &now)) return fail(b, a, AwErrNoAnswer, "0x04 not read");
    return put(b, a, AW_REG_SYSCTRL, set ? (uint16_t)(now | bits) : (uint16_t)(now & ~bits));
}

/* A field of a register (mask, value already shifted), read-modify-write. */
static int field(const AwBus *b, AwAmp *a, uint8_t reg, uint16_t mask, uint16_t value)
{
    uint16_t now = 0;
    if (a->broken) return AwErrState;
    if (rd(b, a, reg, &now)) return fail(b, a, AwErrNoAnswer, "field not read");
    return put(b, a, reg, (uint16_t)((now & ~mask) | (value & mask)));
}

static int set_volume(const AwBus *b, AwAmp *a, unsigned v)
{
    if (v > AW_VOLUME_MUTE) v = AW_VOLUME_MUTE;
    if (v < a->init_vol) v = a->init_vol;   /* never louder than the profile (Android's own level) */
    const int rc = put(b, a, AW_REG_SYSCTRL2, (uint16_t)(a->vol_high | aw_volume_bits(v)));
    if (!rc) a->volume = (uint16_t)v;
    return rc;
}

int aw_profile_check(AwAmp *a)
{
    unsigned have = 0;
    if (!a->profile || !a->count || a->count > AW_PROFILE_MAX) return AwErrProfile;
    for (unsigned i = 0; i < a->count; ++i) {
        const uint16_t reg = a->profile[i][0], value = a->profile[i][1];
        if (reg == AW_REG_ID || reg >= 0x70) return AwErrProfile;
        if (reg == AW_REG_SYSCTRL) {a->sysctrl = value; have |= 1;}
        else if (reg == AW_REG_SYSCTRL2) {
            a->init_vol = (uint16_t)(((value & 0x3ffu) >> 6) * AW_VOLUME_STEP + (value & 0x3fu));
            a->vol_high = (uint16_t)(value & 0xfc00u);
            have |= 2;
        } else if (reg == AW_REG_I2SCTRL3) {a->i2sctrl3 = value; have |= 4;}
        else if (reg == AW_REG_DBGCTRL) a->dbgctrl = value;
    }
    if (have != 7 || a->init_vol >= AW_VOLUME_MUTE) return AwErrProfile;
    return 0;
}

int aw_identify(const AwBus *b, AwAmp *a)
{
    a->id = 0;
    if (rd(b, a, AW_REG_ID, &a->id)) return AwErrNoAnswer;
    return a->id == AW_ID_AW88261 ? 0 : AwErrNotAw88261;
}

static int signed10(uint16_t bits) {return (bits & 0x200u) ? (int)bits - 0x400 : (int)bits;}

int aw_prepare(const AwBus *b, AwAmp *a)
{
    a->prepared = a->started = a->broken = 0;
    a->error = 0;
    if (aw_profile_check(a)) {a->error = AwErrProfile; say(b, a, "the Music profile is not usable"); return AwErrProfile;}
    int rc = aw_identify(b, a);
    if (rc) {a->error = rc; say(b, a, rc == AwErrNoAnswer ? "no answer" : "chip id %#06x is not an AW88261", a->id); return rc;}
    static const uint8_t fuse_regs[4] = {AW_REG_EFRH4, AW_REG_EFRH3, AW_REG_EFRL4, AW_REG_EFRL3};
    for (unsigned i = 0; i < 4; ++i)
        if (rd(b, a, fuse_regs[i], &a->efuse[i])) {a->error = AwErrNoAnswer; say(b, a, "fuses not read"); return AwErrNoAnswer;}
    /* aw_dev_get_icalk / _vcalk / set_vcalb: 10-bit signed trims, both fuse copies and-ed (or-ed when DBGCTRL says so) */
    const int ef_or = (a->dbgctrl & AW_DBGCTRL_EF_OR) != 0;
    const uint16_t h4 = a->efuse[0], h3 = a->efuse[1], l4 = a->efuse[2], l3 = a->efuse[3];
    const uint16_t ibits = ef_or ? (uint16_t)((h4 | l4) & 0x3ffu) : (uint16_t)((h4 & l4) & 0x3ffu);
    const uint16_t vbits = ef_or ? (uint16_t)((h3 | l3) & 0x3ffu) : (uint16_t)((h3 & l3) & 0x3ffu);
    const int icalk = 1000 + signed10(ibits), vcalk = 1000 + signed10(vbits);
    if (icalk <= 0 || vcalk <= 0) {a->error = AwErrFuses; say(b, a, "fuses %#x %#x %#x %#x make no sense", h4, h3, l4, l3); return AwErrFuses;}
    a->vcalb = (uint16_t)(8192 * icalk / vcalk);
    /* frcset: the force-set fields are applied at each start when the fuses' bits 14:10 of 0x79/0x7d are all zero */
    const uint16_t frc = ef_or ? (uint16_t)((h3 | l3) & 0x7c00u) : (uint16_t)((h3 & l3) & 0x7c00u);
    a->frcset = frc == 0;
    say(b, a, "AW88261, fuses %#06x %#06x %#06x %#06x: 0x50 = %#06x, frcset %s", h4, h3, l4, l3, a->vcalb, a->frcset ? "on" : "off");

    /* soft reset, then the chip must answer with its id again */
    if (wr(b, a, AW_REG_ID, AW_SOFT_RESET)) {(void)aw_power_down(b, a); a->error = AwErrWrite; say(b, a, "soft reset not acknowledged"); return AwErrWrite;}
    b->sleep_ms(b->ctx, 2);
    if (aw_identify(b, a)) return fail(b, a, AwErrNoAnswer, "no id after the soft reset");
    /* (Not in the driver: the reset state is powered down and muted; this makes sure before any profile write.) */
    rc = sysctrl(b, a, AW_SYSCTRL_PWDN | AW_SYSCTRL_AMPPD | AW_SYSCTRL_HMUTE, 1);
    if (rc) return rc;
    for (unsigned i = 0; i < a->count; ++i) {
        const uint8_t reg = (uint8_t)a->profile[i][0];
        uint16_t value = a->profile[i][1], now = 0;
        switch (reg) {
        case AW_REG_SYSINTM:
            value = 0xffff;
            break;
        case AW_REG_SYSCTRL:
            if (rd(b, a, AW_REG_SYSCTRL, &now)) return fail(b, a, AwErrNoAnswer, "0x04 not read");
            value = (uint16_t)((value & ~(AW_SYSCTRL_PWDN | AW_SYSCTRL_AMPPD | AW_SYSCTRL_HMUTE)) |
                               (now & (AW_SYSCTRL_PWDN | AW_SYSCTRL_AMPPD | AW_SYSCTRL_HMUTE)) | AW_SYSCTRL_ULS_HMUTE);
            break;
        case AW_REG_I2SCTRL3:
            value &= (uint16_t)~AW_I2SCTRL3_TXEN;
            break;
        case AW_REG_VSNTM1:
            continue;   /* computed from the fuses below */
        default:
            break;
        }
        if ((rc = put(b, a, reg, value))) return rc;
    }
    if ((rc = put(b, a, AW_REG_VSNTM1, a->vcalb))) return rc;
    /* the driver's device_stop after init: volume at mute, muted, powered down */
    if ((rc = set_volume(b, a, AW_VOLUME_MUTE))) return rc;
    if ((rc = sysctrl(b, a, AW_SYSCTRL_HMUTE | AW_SYSCTRL_AMPPD | AW_SYSCTRL_PWDN | AW_SYSCTRL_ULS_HMUTE, 1))) return rc;
    uint16_t check = 0;
    if (rd(b, a, AW_REG_SYSCTRL, &check) || (check & AW_SYSCTRL_DOWN) != AW_SYSCTRL_DOWN) return fail(b, a, AwErrNotDown, "not powered down after prepare");
    a->sysctrl_now = check;
    a->prepared = 1;
    say(b, a, "prepared: %u profile registers written and read back, powered down, muted, volume at -90 dB", a->count);
    return 0;
}

int aw_start(const AwBus *b, AwAmp *a, unsigned attenuation)
{
    uint16_t st = 0;
    int rc;
    unsigned tries;
    if (!a->prepared || a->broken || a->started) return AwErrState;
    a->started = 1;
    /* 1. power-down off, 2 ms */
    if ((rc = sysctrl(b, a, AW_SYSCTRL_PWDN, 0))) return rc;
    b->sleep_ms(b->ctx, 2);
    /* 2. the PLL locked to the bit clock (status bits 0 and 4) */
    for (tries = 0; tries < AW_STATUS_TRIES; ++tries) {
        if (rd(b, a, AW_REG_SYSST, &st)) return fail(b, a, AwErrNoAnswer, "status not read");
        if ((st & AW_SYSST_PLL_OK) == AW_SYSST_PLL_OK) break;
        b->sleep_ms(b->ctx, 2);
    }
    a->status = st;
    if (tries == AW_STATUS_TRIES) {say(b, a, "status %#06x: the PLL does not lock (no bit clock or word select?)", st); return fail(b, a, AwErrPll, "PLL");}
    /* 3. amplifier power-down off, 1 ms; 4. status 0x311 (boost, switching, clock, PLL) without a fault */
    if ((rc = sysctrl(b, a, AW_SYSCTRL_AMPPD, 0))) return rc;
    b->sleep_ms(b->ctx, 1);
    for (tries = 0; tries < AW_STATUS_TRIES; ++tries) {
        if (rd(b, a, AW_REG_SYSST, &st)) return fail(b, a, AwErrNoAnswer, "status not read");
        if ((st & AW_SYSST_FAULTS) || (st & AW_SYSST_RUN_OK) == AW_SYSST_RUN_OK) break;
        b->sleep_ms(b->ctx, 2);
    }
    a->status = st;
    if (st & AW_SYSST_FAULTS) {say(b, a, "status %#06x reports a fault", st); return fail(b, a, AwErrFault, "fault");}
    if ((st & AW_SYSST_RUN_OK) != AW_SYSST_RUN_OK) {say(b, a, "status %#06x is not 0x311", st); return fail(b, a, AwErrStatus, "status");}
    /* 5. the feedback as the profile has it, the force-set fields, the power stage's mute off */
    if ((rc = put(b, a, AW_REG_I2SCTRL3, a->i2sctrl3))) return rc;
    if (a->frcset) {
        if ((rc = field(b, a, 0x62, 1u << 12, 1u << 12)) || (rc = field(b, a, 0x64, 0x7, 4)) || (rc = field(b, a, 0x65, 0x3, 2)) ||
            (rc = field(b, a, 0x66, 0xc000, 0x8000)) || (rc = field(b, a, 0x67, 1u << 3, 0)) || (rc = field(b, a, 0x68, 0x380, 2u << 7)))
            return rc;
    }
    if ((rc = sysctrl(b, a, AW_SYSCTRL_ULS_HMUTE, 0))) return rc;
    /* 6. unmute at -90 dB, then down 6 dB a step to the target; never louder than the profile's level */
    unsigned target = (unsigned)a->init_vol + attenuation;
    if (target > AW_VOLUME_MUTE) target = AW_VOLUME_MUTE;
    if ((rc = set_volume(b, a, AW_VOLUME_MUTE))) return rc;
    if ((rc = sysctrl(b, a, AW_SYSCTRL_HMUTE, 0))) return rc;
    while (a->volume > target) {
        const unsigned next = a->volume - target > AW_VOLUME_STEP ? a->volume - AW_VOLUME_STEP : target;
        if ((rc = set_volume(b, a, next))) return rc;
        b->sleep_ms(b->ctx, 1);
    }
    /* 7. the interrupts read away and masked */
    uint16_t ints = 0;
    if (rd(b, a, AW_REG_SYSINT, &ints) || rd(b, a, AW_REG_SYSINT, &ints)) return fail(b, a, AwErrNoAnswer, "interrupts not read");
    if ((rc = put(b, a, AW_REG_SYSINTM, 0xffff))) return rc;
    if (rd(b, a, AW_REG_SYSST, &st)) return fail(b, a, AwErrNoAnswer, "status not read");
    a->status = st;
    if ((st & AW_SYSST_FAULTS) || (st & AW_SYSST_PLL_OK) != AW_SYSST_PLL_OK) {say(b, a, "status %#06x after the start", st); return fail(b, a, AwErrFault, "fault");}
    say(b, a, "RUNS: status %#06x, volume -%u.%03u dB (the profile's -%u.%03u dB less %u.%03u dB)%s", st, a->volume / 8, a->volume % 8 * 125,
        a->init_vol / 8, a->init_vol % 8 * 125, (a->volume - a->init_vol) / 8, (a->volume - a->init_vol) % 8 * 125, a->frcset ? ", frcset" : "");
    return 0;
}

int aw_stop(const AwBus *b, AwAmp *a)
{
    int rc = 0;
    uint16_t now = 0;
    if (!a->started) {
        /* not started: only make sure */
        if (!rd(b, a, AW_REG_SYSCTRL, &now) && (now & AW_SYSCTRL_DOWN) == AW_SYSCTRL_DOWN) {a->sysctrl_now = now; return 0;}
        return aw_power_down(b, a);
    }
    if (a->broken) return aw_power_down(b, a);
    if ((rc = put(b, a, AW_REG_SYSINTM, 0xffff)) || (rc = sysctrl(b, a, AW_SYSCTRL_ULS_HMUTE, 1))) return aw_power_down(b, a);
    while (a->volume < AW_VOLUME_MUTE) {
        const unsigned next = a->volume + AW_VOLUME_STEP > AW_VOLUME_MUTE ? AW_VOLUME_MUTE : a->volume + AW_VOLUME_STEP;
        if ((rc = set_volume(b, a, next))) return aw_power_down(b, a);
        b->sleep_ms(b->ctx, 1);
    }
    if ((rc = sysctrl(b, a, AW_SYSCTRL_HMUTE, 1))) return aw_power_down(b, a);
    b->sleep_ms(b->ctx, 5);
    if ((rc = put(b, a, AW_REG_I2SCTRL3, (uint16_t)(a->i2sctrl3 & ~AW_I2SCTRL3_TXEN)))) return aw_power_down(b, a);
    b->sleep_ms(b->ctx, 1);
    if ((rc = sysctrl(b, a, AW_SYSCTRL_AMPPD, 1)) || (rc = sysctrl(b, a, AW_SYSCTRL_PWDN, 1))) return aw_power_down(b, a);
    if (rd(b, a, AW_REG_SYSCTRL, &now) || (now & AW_SYSCTRL_DOWN) != AW_SYSCTRL_DOWN) return aw_power_down(b, a);
    a->sysctrl_now = now;
    a->started = 0;
    say(b, a, "stopped: powered down (0x04 = %#06x)", now);
    return 0;
}

int aw_check(const AwBus *b, AwAmp *a)
{
    uint16_t st = 0, ctl = 0;
    if (rd(b, a, AW_REG_SYSST, &st) || rd(b, a, AW_REG_SYSCTRL, &ctl)) return AwErrNoAnswer;
    a->status = st;
    a->sysctrl_now = ctl;
    if (a->started) return ((st & AW_SYSST_FAULTS) || (st & AW_SYSST_PLL_OK) != AW_SYSST_PLL_OK) ? 1 : 0;
    return (ctl & AW_SYSCTRL_DOWN) == AW_SYSCTRL_DOWN ? 0 : 1;
}
