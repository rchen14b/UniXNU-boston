// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests of the AW88261 sequences (package/BostonAw88261.c) against a simulated chip: the register file, the soft reset, a status
// register that follows the power bits and the bit clock, and faults, NACKs and a register that does not keep its value on demand.
// The safety rules are checked on every write the code makes: the chip is never louder than the profile's level while it can play,
// it is never out of power-down during the prepare, its amplifier never comes out of power-down before the PLL locked, and every
// failure ends powered down. With scripts/prepare-boston-aw88261.py's header on the include path (-DWITH_PROFILE) the real Music
// profiles of both chips go through prepare, start and stop as well.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../BostonAw88261.h"
#ifdef WITH_PROFILE
#include "BostonAwProfile.h"
#endif

static unsigned checks;
#define CHECK(x) do {if (!(x)) {fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #x); exit(1);} ++checks;} while (0)

typedef struct {
    uint16_t reg[256];
    uint16_t efuse[4];             /* 0x78 0x79 0x7c 0x7d */
    int clock;                     /* the I2S bit clock and word select run */
    uint16_t fault;                /* status bits reported while powered up */
    int nack_at;                   /* the transfer (count from 1) that is not acknowledged; 0 none */
    int nack_forever;              /* from nack_at on, nothing is acknowledged */
    int drift_reg;                 /* a register that does not keep what is written (-1 none) */
    unsigned transfers, writes;
    unsigned init_vol;             /* the profile's level, for the loudness rule */
    int preparing;
    /* rule violations */
    int loud, up_in_prepare, amp_before_pll;
} Chip;

static uint16_t sysst(const Chip *c)
{
    const uint16_t ctl = c->reg[AW_REG_SYSCTRL];
    uint16_t st = 0;
    if (!(ctl & AW_SYSCTRL_PWDN)) {
        st |= c->clock ? AW_SYSST_PLL_OK : AW_SYSST_NOCLKS;
        if (c->clock && !(ctl & AW_SYSCTRL_AMPPD)) st |= AW_SYSST_BSTS | AW_SYSST_SWS;
        st |= c->fault;
    }
    return st;
}
static void reset(Chip *c)
{
    memset(c->reg, 0, sizeof c->reg);
    c->reg[AW_REG_SYSCTRL] = 0x3343;   /* as boston's chips read after boot */
    c->reg[AW_REG_SYSCTRL2] = 0x0000;
    c->reg[AW_REG_I2SCTRL1] = 0x04e8;
}
static unsigned volume_of(uint16_t v) {return ((v & 0x3ffu) >> 6) * AW_VOLUME_STEP + (v & 0x3fu);}
static int refused(Chip *c)
{
    c->transfers++;
    if (!c->nack_at) return 0;
    if (c->nack_forever) return (int)c->transfers >= c->nack_at;
    return (int)c->transfers == c->nack_at;
}
static int chip_read(void *ctx, uint8_t address, uint8_t reg, uint16_t *value)
{
    Chip *c = ctx;
    (void)address;
    if (refused(c)) return -2;
    switch (reg) {
    case AW_REG_ID: *value = AW_ID_AW88261; break;
    case AW_REG_SYSST: *value = sysst(c); break;
    case AW_REG_SYSINT: *value = c->reg[reg]; c->reg[reg] = 0; break;
    case AW_REG_EFRH4: *value = c->efuse[0]; break;
    case AW_REG_EFRH3: *value = c->efuse[1]; break;
    case AW_REG_EFRL4: *value = c->efuse[2]; break;
    case AW_REG_EFRL3: *value = c->efuse[3]; break;
    default: *value = c->reg[reg]; break;
    }
    return 0;
}
static int chip_write(void *ctx, uint8_t address, uint8_t reg, uint16_t value)
{
    Chip *c = ctx;
    (void)address;
    if (refused(c)) return -3;
    c->writes++;
    if (reg == AW_REG_ID) {if (value == AW_SOFT_RESET) reset(c); return 0;}
    if (reg == AW_REG_SYSST || reg >= 0x70) return 0;   /* read only */
    const uint16_t before = c->reg[AW_REG_SYSCTRL];
    c->reg[reg] = (int)reg == c->drift_reg ? (uint16_t)(value ^ 0x0100) : value;
    const uint16_t ctl = c->reg[AW_REG_SYSCTRL];
    if (c->preparing && !(ctl & AW_SYSCTRL_PWDN)) c->up_in_prepare = 1;
    if (!(ctl & AW_SYSCTRL_AMPPD) && (before & AW_SYSCTRL_AMPPD) && (sysst(c) & AW_SYSST_PLL_OK) != AW_SYSST_PLL_OK) c->amp_before_pll = 1;
    if (!(ctl & (AW_SYSCTRL_PWDN | AW_SYSCTRL_AMPPD | AW_SYSCTRL_HMUTE)) && volume_of(c->reg[AW_REG_SYSCTRL2]) < c->init_vol) c->loud = 1;
    return 0;
}
static void chip_sleep(void *ctx, unsigned ms) {(void)ctx; (void)ms;}
static int verbose;
static void chip_say(void *ctx, const char *line) {(void)ctx; if (verbose) printf("  %s\n", line);}

static int down(const Chip *c) {return (c->reg[AW_REG_SYSCTRL] & AW_SYSCTRL_DOWN) == AW_SYSCTRL_DOWN;}

/* A profile shaped like boston's aw882xx_acf.bin "Music" for aw_dev_1 (0x34), with made-up values elsewhere. */
static const uint16_t kMusic[][2] = {
    {0x03, 0xffff}, {0x04, 0x3240}, {0x05, 0x0011}, {0x06, 0x38e8}, {0x07, 0x0010}, {0x08, 0x0077}, {0x09, 0x626d}, {0x0a, 0x0964},
    {0x14, 0xc003}, {0x16, 0x000a}, {0x30, 0x460c}, {0x54, 0x1708}, {0x62, 0x4a40}, {0x63, 0x6077}, {0x64, 0x0053}, {0x65, 0x5ca1},
    {0x66, 0x40f9}, {0x67, 0x508e}, {0x68, 0x0048},
};

static void setup(Chip *c, AwAmp *a, AwBus *b, const uint16_t (*profile)[2], unsigned count)
{
    memset(c, 0, sizeof *c);
    reset(c);
    c->drift_reg = -1;
    c->clock = 1;
    c->efuse[0] = 0x0005; c->efuse[1] = 0x03fd; c->efuse[2] = 0x0007; c->efuse[3] = 0x03ff;   /* icalk +5, vcalk -3; frcset (14:10 zero) */
    memset(a, 0, sizeof *a);
    a->address = 0x34;
    a->profile = profile;
    a->count = count;
    *b = (AwBus){c, chip_read, chip_write, chip_sleep, chip_say};
}
static int prepare(Chip *c, AwAmp *a, AwBus *b)
{
    c->preparing = 1;
    const int rc = aw_prepare(b, a);
    c->preparing = 0;
    c->init_vol = a->init_vol;
    return rc;
}

static void run(const uint16_t (*profile)[2], unsigned count, const char *name)
{
    Chip c;
    AwAmp a;
    AwBus b;
    unsigned expected_init = 0;
    for (unsigned i = 0; i < count; ++i) if (profile[i][0] == AW_REG_SYSCTRL2) expected_init = volume_of(profile[i][1]);

    /* prepare: the profile as written, but 0x04 powered down, muted, ULS muted; 0x08 without TXEN; 0x50 from the fuses; -90 dB */
    setup(&c, &a, &b, profile, count);
    CHECK(prepare(&c, &a, &b) == 0 && a.prepared && !a.started && !a.broken);
    CHECK(a.init_vol == expected_init && down(&c) && !c.up_in_prepare);
    CHECK((c.reg[AW_REG_SYSCTRL] & (AW_SYSCTRL_HMUTE | AW_SYSCTRL_ULS_HMUTE)) == (AW_SYSCTRL_HMUTE | AW_SYSCTRL_ULS_HMUTE));
    CHECK(volume_of(c.reg[AW_REG_SYSCTRL2]) == AW_VOLUME_MUTE && !(c.reg[AW_REG_I2SCTRL3] & AW_I2SCTRL3_TXEN));
    for (unsigned i = 0; i < count; ++i) {
        const uint8_t r = (uint8_t)profile[i][0];
        if (r != AW_REG_SYSCTRL && r != AW_REG_SYSCTRL2 && r != AW_REG_I2SCTRL3 && r != AW_REG_SYSINTM && r != AW_REG_VSNTM1)
            CHECK(c.reg[r] == profile[i][1]);
    }
    /* 0x50: 8192 * (1000 + icalk) / (1000 + vcalk), the trims and-ed: icalk 5 & 7 = 5, vcalk 0x3fd & 0x3ff = 0x3fd = -3 */
    CHECK(c.reg[AW_REG_VSNTM1] == (uint16_t)(8192 * 1005 / 997) && a.frcset);

    /* start without the bit clock: the PLL does not lock, the amplifier stage is never powered, the chip ends powered down */
    c.clock = 0;
    CHECK(aw_start(&b, &a, 0) == AwErrPll && a.broken && down(&c) && !c.amp_before_pll && !c.loud);
    CHECK(aw_start(&b, &a, 0) == AwErrState);   /* broken until prepared again */

    /* start with the clock: unmuted at the profile's level, the feedback and the force-set fields as the driver sets them */
    c.clock = 1;
    CHECK(prepare(&c, &a, &b) == 0);
    CHECK(aw_start(&b, &a, 0) == 0 && a.started && !c.loud && !c.amp_before_pll);
    CHECK(!(c.reg[AW_REG_SYSCTRL] & (AW_SYSCTRL_PWDN | AW_SYSCTRL_AMPPD | AW_SYSCTRL_HMUTE | AW_SYSCTRL_ULS_HMUTE)));
    CHECK(volume_of(c.reg[AW_REG_SYSCTRL2]) == expected_init && a.volume == expected_init);
    CHECK(c.reg[AW_REG_I2SCTRL3] == a.i2sctrl3 && c.reg[AW_REG_SYSINTM] == 0xffff);
    CHECK((c.reg[0x62] & 0x1000) && (c.reg[0x64] & 7) == 4 && (c.reg[0x65] & 3) == 2 && (c.reg[0x66] >> 14) == 2 && !(c.reg[0x67] & 8) &&
          ((c.reg[0x68] >> 7) & 7) == 2);
    CHECK(aw_check(&b, &a) == 0);
    c.fault = AW_SYSST_OCDS;
    CHECK(aw_check(&b, &a) == 1);
    c.fault = 0;
    /* stop: muted, -90 dB, no feedback, powered down */
    CHECK(aw_stop(&b, &a) == 0 && !a.started && down(&c) && !c.loud);
    CHECK((c.reg[AW_REG_SYSCTRL] & AW_SYSCTRL_HMUTE) && volume_of(c.reg[AW_REG_SYSCTRL2]) == AW_VOLUME_MUTE && !(c.reg[AW_REG_I2SCTRL3] & AW_I2SCTRL3_TXEN));
    CHECK(aw_check(&b, &a) == 0);
    CHECK(aw_stop(&b, &a) == 0);   /* again: nothing to do */

    /* an attenuation below the profile's level; none above it (never louder) */
    CHECK(prepare(&c, &a, &b) == 0 && aw_start(&b, &a, 96) == 0 && volume_of(c.reg[AW_REG_SYSCTRL2]) == expected_init + 96 && !c.loud);
    CHECK(aw_stop(&b, &a) == 0 && down(&c));
    CHECK(prepare(&c, &a, &b) == 0 && aw_start(&b, &a, 2000) == 0 && volume_of(c.reg[AW_REG_SYSCTRL2]) == AW_VOLUME_MUTE);
    CHECK(aw_stop(&b, &a) == 0 && down(&c));

    /* a fault after the amplifier stage comes up: powered down */
    CHECK(prepare(&c, &a, &b) == 0);
    c.fault = AW_SYSST_UVLS;
    CHECK(aw_start(&b, &a, 0) == AwErrFault && a.broken && down(&c) && !c.loud);
    c.fault = 0;

    /* one write not acknowledged in the middle of the start (the transfer after the PLL check): powered down */
    CHECK(prepare(&c, &a, &b) == 0);
    c.nack_at = (int)c.transfers + 8;
    CHECK(aw_start(&b, &a, 0) < 0 && a.broken && down(&c) && !c.loud);
    c.nack_at = 0;

    /* the bus gone for good during the start: the failure is reported, the code does not loop */
    CHECK(prepare(&c, &a, &b) == 0);
    c.nack_at = (int)c.transfers + 6;
    c.nack_forever = 1;
    CHECK(aw_start(&b, &a, 0) < 0 && a.broken);
    CHECK(aw_power_down(&b, &a) == AwErrNotDown);
    c.nack_at = 0; c.nack_forever = 0;
    CHECK(aw_power_down(&b, &a) == 0 && down(&c));

    /* a profile register that does not read back: prepare fails, powered down */
    setup(&c, &a, &b, profile, count);
    c.drift_reg = 0x06;
    CHECK(prepare(&c, &a, &b) == AwErrReadBack && a.broken && !a.prepared && down(&c) && !c.up_in_prepare);

    /* the fuses: frcset off when bits 14:10 are set in both copies; an or-mode profile (DBGCTRL bit 3) or-s them */
    setup(&c, &a, &b, profile, count);
    c.efuse[1] = 0x7c00 | 0x3fd; c.efuse[3] = 0x7c00 | 0x3ff;
    CHECK(prepare(&c, &a, &b) == 0 && !a.frcset);
    CHECK(aw_start(&b, &a, 0) == 0 && c.reg[0x64] == 0x0053 && aw_stop(&b, &a) == 0);

    /* not an AW88261 / no answer */
    setup(&c, &a, &b, profile, count);
    c.nack_at = 1;
    CHECK(aw_prepare(&b, &a) == AwErrNoAnswer && !a.prepared);
    printf("  %s: ok (%u transfers in the last run)\n", name, c.transfers);
}

int main(int argc, char **argv)
{
    verbose = argc > 1 && !strcmp(argv[1], "-v");
    AwAmp a;
    memset(&a, 0, sizeof a);
    /* the profile checks */
    a.profile = kMusic; a.count = sizeof kMusic / sizeof kMusic[0];
    CHECK(aw_profile_check(&a) == 0 && a.sysctrl == 0x3240 && a.i2sctrl3 == 0x0077 && a.init_vol == 17 && a.vol_high == 0 && a.dbgctrl == 0xc003);
    static const uint16_t kReset[][2] = {{0x00, 0x55aa}, {0x04, 0x3240}, {0x05, 0x11}, {0x08, 0x77}};
    static const uint16_t kFuse[][2] = {{0x04, 0x3240}, {0x05, 0x11}, {0x08, 0x77}, {0x78, 0}};
    static const uint16_t kNoVolume[][2] = {{0x04, 0x3240}, {0x08, 0x77}};
    static const uint16_t kMute[][2] = {{0x04, 0x3240}, {0x05, 0x3c0}, {0x08, 0x77}};
    a.profile = kReset; a.count = 4; CHECK(aw_profile_check(&a) == AwErrProfile);
    a.profile = kFuse; a.count = 4; CHECK(aw_profile_check(&a) == AwErrProfile);
    a.profile = kNoVolume; a.count = 2; CHECK(aw_profile_check(&a) == AwErrProfile);
    a.profile = kMute; a.count = 3; CHECK(aw_profile_check(&a) == AwErrProfile);
    CHECK(aw_volume_bits(17) == 0x11 && aw_volume_bits(720) == 0x3c0 && aw_volume_bits(96 + 17) == (2u << 6 | 17) && aw_volume_bits(5000) == 0x3c0);

    run(kMusic, sizeof kMusic / sizeof kMusic[0], "shaped profile");
#ifdef WITH_PROFILE
    run(boston_aw_music[1], BOSTON_AW_MUSIC_COUNT, "aw882xx_acf.bin Music, aw_dev_1 (0x34)");
    run(boston_aw_music[0], BOSTON_AW_MUSIC_COUNT, "aw882xx_acf.bin Music, aw_dev_0 (0x35)");
#endif
    printf("PASS aw88261: %u checks\n", checks);
    return 0;
}
