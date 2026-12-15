/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * BostonAw88261.h - boston's two Awinic AW88261 speaker amplifiers (chip id 0x2113): 0x34 = aw_dev_1 / sound-channel 1, the bottom
 * speaker (right slot), and 0x35 = aw_dev_0 / sound-channel 0, the earpiece (left slot), on QUP0 SE2's pins (gpio24 SDA, gpio25 SCL);
 * no reset line, no supplies of their own (live DT aw882xx_smartpa@34/@35).
 *
 * Prepare, start, stop and the emergency power-down follow Motorola's aw882xx driver on this phone (vendor_dlkm, read 2026-12-14; GPL:
 * the order and the register facts only, no code) and HakiOS's drivers/board/speaker.c (oosexgang/hakios-xnu-kernel, APSL-2.0: facts
 * only, credited here), which drives the same pair of chips from the same aw882xx_acf.bin "Music" profile. Register layouts: Linux
 * sound/soc/codecs/aw88261.c (facts only). The code is this board's own.
 *
 * Pure sequencing over the owner's bus callbacks: no I/O of its own, waits only through sleep_ms. Every write is read back; a value
 * that does not read back, a transfer nobody acknowledges or a fault in the status register powers the amplifier down (PWDN, AMPPD
 * and HMUTE in 0x04) and marks it broken. Host-tested by package/tests/aw88261_host.c against a simulated chip.
 */
#ifndef BOSTON_AW88261_H
#define BOSTON_AW88261_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define AW_ID_AW88261       0x2113u
#define AW_REG_ID           0x00u   /* reads the chip id; 0x55aa written resets the chip */
#define AW_SOFT_RESET       0x55aau
#define AW_REG_SYSST        0x01u
#define AW_REG_SYSINT       0x02u   /* read clears */
#define AW_REG_SYSINTM      0x03u
#define AW_REG_SYSCTRL      0x04u
#define AW_REG_SYSCTRL2     0x05u   /* [9:0] volume: attenuation, [9:6] 6 dB steps, [5:0] eighths of a dB */
#define AW_REG_I2SCTRL1     0x06u
#define AW_REG_I2SCTRL3     0x08u
#define AW_REG_DBGCTRL      0x14u
#define AW_REG_VSNTM1       0x50u
#define AW_REG_EFRH4        0x78u
#define AW_REG_EFRH3        0x79u
#define AW_REG_EFRL4        0x7cu
#define AW_REG_EFRL3        0x7du

#define AW_SYSCTRL_PWDN     (1u << 0)
#define AW_SYSCTRL_AMPPD    (1u << 1)
#define AW_SYSCTRL_HMUTE    (1u << 8)
#define AW_SYSCTRL_ULS_HMUTE (1u << 14)
#define AW_SYSCTRL_DOWN     (AW_SYSCTRL_PWDN | AW_SYSCTRL_AMPPD)
#define AW_I2SCTRL3_TXEN    (1u << 6)
#define AW_DBGCTRL_EF_OR    (1u << 3)   /* the fuses' two copies are or-ed (else and-ed) */

#define AW_SYSST_PLLS       (1u << 0)
#define AW_SYSST_OTHS       (1u << 1)
#define AW_SYSST_OCDS       (1u << 3)
#define AW_SYSST_CLKS       (1u << 4)
#define AW_SYSST_NOCLKS     (1u << 5)
#define AW_SYSST_WDS        (1u << 6)
#define AW_SYSST_SWS        (1u << 8)
#define AW_SYSST_BSTS       (1u << 9)
#define AW_SYSST_BSTOCS     (1u << 11)
#define AW_SYSST_UVLS       (1u << 14)
#define AW_SYSST_OVP2S      (1u << 15)
#define AW_SYSST_PLL_OK     (AW_SYSST_CLKS | AW_SYSST_PLLS)                                   /* 0x011 */
#define AW_SYSST_RUN_OK     (AW_SYSST_BSTS | AW_SYSST_SWS | AW_SYSST_CLKS | AW_SYSST_PLLS)    /* 0x311 */
#define AW_SYSST_FAULTS     (AW_SYSST_OVP2S | AW_SYSST_UVLS | AW_SYSST_BSTOCS | AW_SYSST_WDS | AW_SYSST_NOCLKS | AW_SYSST_OCDS | AW_SYSST_OTHS)

#define AW_VOLUME_MUTE      720u    /* eighths of a dB: the driver's "mute volume", -90 dB */
#define AW_VOLUME_STEP      48u     /* 6 dB */
#define AW_STATUS_TRIES     10u     /* the driver's AW_DEV_SYSST_CHECK_MAX, 2 ms apart */
#define AW_PROFILE_MAX      64u

typedef struct {
    void *ctx;
    int (*read)(void *ctx, uint8_t address, uint8_t reg, uint16_t *value);   /* 0: done */
    int (*write)(void *ctx, uint8_t address, uint8_t reg, uint16_t value);   /* 0: done */
    void (*sleep_ms)(void *ctx, unsigned ms);
    void (*say)(void *ctx, const char *line);                               /* optional */
} AwBus;

/* Failure codes (AwAmp.error, and the negative returns). */
enum {
    AwOk = 0, AwErrProfile = -1, AwErrNoAnswer = -2, AwErrNotAw88261 = -3, AwErrFuses = -4, AwErrWrite = -5, AwErrReadBack = -6,
    AwErrPll = -7, AwErrStatus = -8, AwErrFault = -9, AwErrState = -10, AwErrNotDown = -11,
};

typedef struct {
    uint8_t address;
    const uint16_t (*profile)[2];   /* the Music profile's (register, value) pairs for this chip */
    unsigned count;
    /* taken from the profile by aw_profile_check */
    uint16_t sysctrl, i2sctrl3, dbgctrl, vol_high, init_vol;
    /* the chip */
    uint16_t id, efuse[4];          /* 0x78, 0x79, 0x7c, 0x7d */
    uint16_t vcalb, volume, status, sysctrl_now;
    uint8_t prepared, started, frcset, broken;
    int error;
    unsigned transfers, failures;
} AwAmp;

/* The profile's 0x04, 0x05 and 0x08 and its fuse mode; refuses a profile that writes 0x00 or any register from 0x70 on (reset and
 * fuses), lacks one of the three, or whose level is not below mute. */
int aw_profile_check(AwAmp *a);
/* Chip id (reads only). */
int aw_identify(const AwBus *b, AwAmp *a);
/* Id and fuses, soft reset, the profile (0x03 all masked, 0x04 keeps PWDN/AMPPD/HMUTE and sets ULS_HMUTE, 0x08 without TXEN), 0x50
 * from the fuses, then the stopped state: volume at mute, HMUTE, AMPPD and PWDN set. Leaves the chip powered down. */
int aw_prepare(const AwBus *b, AwAmp *a);
/* Only while the I2S bit clock and word select run. attenuation: eighths of a dB below the profile's level (the level is never
 * exceeded). On any failure the chip is powered down. */
int aw_start(const AwBus *b, AwAmp *a, unsigned attenuation);
/* The driver's stop; falls back to the power-down. Returns 0 when 0x04 reads back powered down. */
int aw_stop(const AwBus *b, AwAmp *a);
/* At once: PWDN, AMPPD and HMUTE set in 0x04 (read-modify-write, or the profile's value with them when 0x04 cannot be read). 0 when
 * 0x04 reads back with PWDN and AMPPD set. */
int aw_power_down(const AwBus *b, AwAmp *a);
/* SYSST and 0x04 (a.status, a.sysctrl_now). Returns 1 when the chip reports a fault (a started chip: a fault bit or the PLL unlocked;
 * a stopped one: 0x04 not powered down), 0 when all is well, negative when it does not answer. Reads only. */
int aw_check(const AwBus *b, AwAmp *a);
/* The volume register's [9:0] for an attenuation in eighths of a dB (the driver's aw_pid_2113 conversion). */
static inline uint16_t aw_volume_bits(unsigned v) {if (v > AW_VOLUME_MUTE) v = AW_VOLUME_MUTE; return (uint16_t)((v / AW_VOLUME_STEP) << 6 | v % AW_VOLUME_STEP);}

#ifdef __cplusplus
}
#endif
#endif
