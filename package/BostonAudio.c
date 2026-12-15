/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * BostonAudio.c - boston's speaker path, one USB-console stage at a time (`audio <stage>`). Nothing runs at boot.
 *
 * The speakers: two Awinic AW88261 smart amplifiers on QUP0 SE2's I2C bus (i2c@988000: SDA gpio24, SCL gpio25, external pull-ups,
 * shared with the camera PMICs), 7-bit addresses 0x34 (sound channel 1, the bottom speaker) and 0x35 (channel 0, the earpiece), no
 * reset line and no supplies of their own (live DT, Moto's aw882xx driver). The samples come from the audio DSP over LPASS's I2S
 * (MI2S-LPAIF_VA-RX-PRIMARY, SD0 on LPI gpio8): BostonAudioReach.c.
 *
 *   audio amps   reads registers 0x00 (chip id, 0x2113), 0x01 (status), 0x04 (system control), 0x05 (volume) and 0x06 (I2S) of both
 *                amplifiers, bit-banging the bus on gpio24/25 (open drain: a line is pulled low by enabling the pin's output at 0,
 *                released by disabling it). Reads only (0x02 is never read: reading it clears the interrupt flags); both pins are put
 *                back as they were found. The boot firmware leaves them as plain inputs (function 0, no pull) reading high.
 *   audio adsp   boots the audio DSP (BostonAdsp.cpp) and registers the GPR channel "adsp_apps" before its GLINK comes up (BostonGpr.c)
 *   audio gpr    the GPR channel, the graph manager ready, a PRM ping (no hardware)            } BostonAudioReach.c, on its own thread;
 *   audio tone [db] [both]   M3: the 750 Hz test tone on the bottom speaker (both: and the   } `audio path` shows the outcome, the
 *                earpiece), at -30 dBFS or lower                                              } log has the detail ("boston audio:")
 *   audio stop   stops a running stage, or releases whatever an earlier one left held, and powers both amplifiers down
 *   audio path   the outcome of the last of those three
 *
 * The bus is used one transaction at a time under bus_lock (the console's `audio amps` and the audio thread's amplifier sequences);
 * the pins are taken as GPIOs for each transaction and given back as found. A data line held low by an amplifier cut off mid-byte is
 * clocked free (nine clocks and a stop) before a transaction, never a clock line held low.
 *
 * The register facts come from Moto's aw882xx driver and Linux's aw88261 codec driver (GPL: facts only, no code), and HakiOS's
 * speaker.c (oosexgang/hakios-xnu-kernel drivers/board/speaker.c, which drives the same pair of amplifiers on another phone).
 */
#include <kern/clock.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>
#include <string.h>
#include <IOKit/IOLib.h>
#include "BostonGpr.h"

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
/* BostonAudioReach.c */
int boston_audio_busy(void);
int boston_audio_gpr_start(void);
int boston_audio_tone_start(unsigned db, int both);
int boston_audio_stop(void);
void boston_audio_path_status(char *out, size_t size);

#define TLMM_PHYS   0x0f100000UL    /* GPIO n's registers at 0xf100000 + 0x1000 n */
#define TLMM_SIZE   0x100000UL
#define PIN_SDA     24
#define PIN_SCL     25
#define CFG_OE      (1u << 9)
#define IO_IN       1u
#define IO_OUT      2u

static vm_offset_t tlmm;
static IOLock *bus_lock;
static uint32_t saved_cfg[2], saved_io[2];

static volatile uint32_t *cfg_reg(unsigned pin) { return (volatile uint32_t *)(tlmm + 0x1000UL * pin); }
static volatile uint32_t *io_reg(unsigned pin) { return (volatile uint32_t *)(tlmm + 0x1000UL * pin + 4); }

/* open drain: low = output enabled at 0, high = input (the pull-ups raise it) */
static void line_low(unsigned pin) { *cfg_reg(pin) = (*cfg_reg(pin) & ~0x3ffu) | CFG_OE; }
static void line_release(unsigned pin) { *cfg_reg(pin) = *cfg_reg(pin) & ~(0x3ffu); }
static unsigned line_in(unsigned pin) { return *io_reg(pin) & IO_IN; }

#define HALF_US 5   /* about 100 kHz */

static bool
scl_release(void)
{
	line_release(PIN_SCL);
	for (unsigned i = 0; i < 1000; i++) {   /* clock stretching: at most 1 ms */
		if (line_in(PIN_SCL)) return true;
		IODelay(1);
	}
	return false;
}

static bool
bus_start(void)
{
	line_release(PIN_SDA);
	if (!scl_release()) return false;
	IODelay(HALF_US);
	line_low(PIN_SDA);
	IODelay(HALF_US);
	line_low(PIN_SCL);
	IODelay(HALF_US);
	return true;
}

static void
bus_stop(void)
{
	line_low(PIN_SDA);
	IODelay(HALF_US);
	(void)scl_release();
	IODelay(HALF_US);
	line_release(PIN_SDA);
	IODelay(HALF_US);
}

/* Sends a byte; returns 0 on ACK, 1 on NACK, -1 when SCL is held low. */
static int
bus_write(uint8_t byte)
{
	for (int bit = 7; bit >= 0; bit--) {
		if (byte & (1u << bit)) line_release(PIN_SDA); else line_low(PIN_SDA);
		IODelay(HALF_US);
		if (!scl_release()) return -1;
		IODelay(HALF_US);
		line_low(PIN_SCL);
	}
	line_release(PIN_SDA);
	IODelay(HALF_US);
	if (!scl_release()) return -1;
	IODelay(HALF_US);
	const int nack = (int)line_in(PIN_SDA);
	line_low(PIN_SCL);
	IODelay(HALF_US);
	return nack;
}

static int
bus_read(bool ack)
{
	uint8_t byte = 0;
	line_release(PIN_SDA);
	for (int bit = 7; bit >= 0; bit--) {
		IODelay(HALF_US);
		if (!scl_release()) return -1;
		IODelay(HALF_US);
		if (line_in(PIN_SDA)) byte |= (uint8_t)(1u << bit);
		line_low(PIN_SCL);
	}
	if (ack) line_low(PIN_SDA); else line_release(PIN_SDA);
	IODelay(HALF_US);
	if (!scl_release()) return -1;
	IODelay(HALF_US);
	line_low(PIN_SCL);
	line_release(PIN_SDA);
	IODelay(HALF_US);
	return byte;
}

/* A 16-bit register (big endian) of the amplifier at addr; negative on failure: -1 bus stuck, -2 address NACK, -3 register NACK. */
static int
amp_read16(uint8_t addr, uint8_t reg)
{
	int rc;
	if (!bus_start()) return -1;
	if ((rc = bus_write((uint8_t)(addr << 1))) != 0) { bus_stop(); return rc < 0 ? -1 : -2; }
	if ((rc = bus_write(reg)) != 0) { bus_stop(); return rc < 0 ? -1 : -3; }
	line_release(PIN_SDA);                    /* repeated start */
	IODelay(HALF_US);
	if (!scl_release()) { bus_stop(); return -1; }
	IODelay(HALF_US);
	line_low(PIN_SDA);
	IODelay(HALF_US);
	line_low(PIN_SCL);
	IODelay(HALF_US);
	if ((rc = bus_write((uint8_t)(addr << 1 | 1))) != 0) { bus_stop(); return rc < 0 ? -1 : -2; }
	const int hi = bus_read(true), lo = bus_read(false);
	bus_stop();
	if (hi < 0 || lo < 0) return -1;
	return hi << 8 | lo;
}

/* Writes a 16-bit register (big endian); 0, or -1 bus stuck, -2 address NACK, -3 register or data NACK. */
static int
amp_write16(uint8_t addr, uint8_t reg, uint16_t value)
{
	int rc;
	if (!bus_start()) return -1;
	if ((rc = bus_write((uint8_t)(addr << 1))) != 0) { bus_stop(); return rc < 0 ? -1 : -2; }
	if ((rc = bus_write(reg)) != 0 || (rc = bus_write((uint8_t)(value >> 8))) != 0 || (rc = bus_write((uint8_t)value)) != 0) {
		bus_stop();
		return rc < 0 ? -1 : -3;
	}
	bus_stop();
	return 0;
}

/* The bus at rest (both lines high), or made so: a data line held low (an amplifier cut off in the middle of a byte) is clocked until
 * it lets go, at most nine clocks, then a stop. A clock line held low is left alone. */
static bool
bus_ready(void)
{
	if (line_in(PIN_SDA) && line_in(PIN_SCL)) return true;
	if (!line_in(PIN_SCL)) return false;
	for (unsigned i = 0; i < 9 && !line_in(PIN_SDA); i++) {
		line_low(PIN_SCL);
		IODelay(HALF_US);
		if (!scl_release()) return false;
		IODelay(HALF_US);
	}
	bus_stop();
	return line_in(PIN_SDA) && line_in(PIN_SCL);
}

static void pins_take(void);
static void pins_restore(void);

/* One transaction each, for BostonAudioReach.c's amplifier sequences: 0, or negative (-1 bus stuck, -2 address NACK, -3 register NACK,
 * -4 the bus is not set up: no `audio` command ran yet). */
int
boston_audio_i2c_read(uint8_t addr, uint8_t reg, uint16_t *value)
{
	if (!tlmm || !bus_lock) return -4;
	IOLockLock(bus_lock);
	pins_take();
	const int rc = bus_ready() ? amp_read16(addr, reg) : -1;
	pins_restore();
	IOLockUnlock(bus_lock);
	if (rc < 0) return rc;
	*value = (uint16_t)rc;
	return 0;
}

int
boston_audio_i2c_write(uint8_t addr, uint8_t reg, uint16_t value)
{
	if (!tlmm || !bus_lock) return -4;
	IOLockLock(bus_lock);
	pins_take();
	const int rc = bus_ready() ? amp_write16(addr, reg, value) : -1;
	pins_restore();
	IOLockUnlock(bus_lock);
	return rc;
}

static void
pins_take(void)
{
	saved_cfg[0] = *cfg_reg(PIN_SDA); saved_io[0] = *io_reg(PIN_SDA);
	saved_cfg[1] = *cfg_reg(PIN_SCL); saved_io[1] = *io_reg(PIN_SCL);
	*io_reg(PIN_SDA) = 0;                     /* the level driven while the output is enabled */
	*io_reg(PIN_SCL) = 0;
	line_release(PIN_SDA);                    /* function 0 (GPIO), no pull, input */
	line_release(PIN_SCL);
}

static void
pins_restore(void)
{
	*cfg_reg(PIN_SDA) = saved_cfg[0]; *io_reg(PIN_SDA) = saved_io[0] & IO_OUT;
	*cfg_reg(PIN_SCL) = saved_cfg[1]; *io_reg(PIN_SCL) = saved_io[1] & IO_OUT;
}

static void
amps_probe(char *out, size_t size)
{
	static const uint8_t addrs[2] = { 0x34, 0x35 };
	static const uint8_t regs[5] = { 0x00, 0x01, 0x04, 0x05, 0x06 };
	char line[160];

	IOLockLock(bus_lock);
	pins_take();
	const unsigned idle_sda = line_in(PIN_SDA), idle_scl = line_in(PIN_SCL);
	snprintf(out, size, "[usb] AUDIO amps: bus idle sda %u scl %u (cfg %#x/%#x)", idle_sda, idle_scl, saved_cfg[0], saved_cfg[1]);
	if (!idle_sda || !idle_scl) {
		pins_restore();
		IOLockUnlock(bus_lock);
		strlcat(out, ": bus not idle, nothing sent\r\n", size);
		printf("boston audio: %s", out);
		return;
	}
	for (unsigned a = 0; a < 2; a++) {
		snprintf(line, sizeof(line), " | %#x:", addrs[a]);
		strlcat(out, line, size);
		for (unsigned r = 0; r < 5; r++) {
			const int v = amp_read16(addrs[a], regs[r]);
			if (v < 0) snprintf(line, sizeof(line), " r%02x=%s", regs[r], v == -2 ? "nack" : v == -3 ? "regnack" : "stuck");
			else snprintf(line, sizeof(line), " r%02x=%04x", regs[r], v);
			strlcat(out, line, size);
			if (v == -2 || v == -1) break;      /* nobody at this address, or the bus is held */
		}
	}
	pins_restore();
	IOLockUnlock(bus_lock);
	strlcat(out, "\r\n", size);
	printf("boston audio: %s", out);
}

/* ---- the audio DSP (BostonAdsp.cpp) ---- */
#include "ShengAdsp.h"
extern volatile int32_t boston_adsp_diag[4];
extern char boston_adsp_opens[96];
/* The DSP's battery manager opens PMIC_RTR_ADSP_APPS and PMIC_LOGS_ADSP_APPS (live DT glink-edge); asteroids opens the first from its
 * battery driver. boston reads the battery itself (BostonBattery.c), so these listeners only accept the channels and count what comes. */
static volatile int32_t pmic_rx[2], pmic_up[2];
static void pmic_state(void *context, int up) { pmic_up[(uintptr_t)context] = up; }
static void pmic_receive(void *context, const uint8_t *data, uint32_t length) { (void)data; (void)length; pmic_rx[(uintptr_t)context]++; }
static const ShengAdspClient pmic_client = { pmic_state, pmic_receive };
extern int boston_adsp_start(unsigned mode);
extern void boston_adsp_firmware(const char *name);
extern int boston_adsp_dump(int force);
extern int boston_adsp_variant(void);
extern void boston_adsp_heartbeat(void);
extern volatile int32_t native_adsp_stats[16];
extern char native_adsp_text[96];
extern volatile int32_t native_qrtr_stats[16];   /* ShengQrtr.c: the IPC router on IPCRTR and its service locator */
extern char native_qrtr_text[96];

static void
adsp_status(char *out, size_t size)
{
	const volatile int32_t *s = native_adsp_stats;
	/* [0] stage (negative: the step that failed) 1 mapped 2 surveyed 3 firmware 4 smp2p 5 doorbells 6 load_state 7 rails 9 loaded
	 * 10 started 11 ready 12 glink 13 channel; [1] error, [3] DSP slave bits, [4] items, [7] adsp KiB, [8] ms to ready, [9]/[10] glink
	 * messages in/out, [11] channels up | version agreed << 14 */
	snprintf(out, size, "[usb] AUDIO adsp: stage %d error %d irq %d slave %#x items %#x qmp %#x KiB %d ready_ms %d glink in %d out %d chan %#x "
	    "unserved %d scm %#x/%#x votes %#x | %s\r\n", s[0], s[1], s[2], s[3], s[4], s[5], s[7], s[8], s[9], s[10], s[11], s[12], s[13], s[14],
	    s[15], native_adsp_text);
	/* [0] router stage (2 link up, 3 the DSP's hello), [1] packets in, [6] locator requests, [7] answers, [9] services announced */
	const volatile int32_t *q = native_qrtr_stats;
	char more[200];
	snprintf(more, sizeof(more), "[usb] AUDIO qrtr: stage %d in %d out %d bad %d locator %d/%d node %d services %d | %s\r\n", q[0], q[1], q[4], q[3],
	    q[6], q[7], q[8], q[9], native_qrtr_text);
	strlcat(out, more, size);
	snprintf(more, sizeof(more), "[usb] AUDIO diag: fatal_ms %d at glink %d/%d, unserved %d [%s], pmic up %d/%d rx %d/%d\r\n", boston_adsp_diag[0],
	    boston_adsp_diag[1], boston_adsp_diag[2], boston_adsp_diag[3], boston_adsp_opens, pmic_up[0], pmic_up[1], pmic_rx[0], pmic_rx[1]);
	strlcat(out, more, size);
}

/* USB `audio [stage]` */
int
boston_audio_command(const char *args, char *out, size_t size)
{
	while (*args == ' ') args++;
	if (!tlmm) tlmm = ml_io_map(TLMM_PHYS, TLMM_SIZE);
	if (!bus_lock) bus_lock = IOLockAlloc();
	if (!tlmm || !bus_lock) { snprintf(out, size, "[usb] AUDIO: TLMM not mapped\r\n"); return 0; }
	if (!strcmp(args, "amps")) {
		if (boston_audio_busy()) snprintf(out, size, "[usb] AUDIO amps: the audio thread is running (`audio path`, `audio stop`)\r\n");
		else amps_probe(out, size);
		return 0;
	}
	if (!strcmp(args, "adsp") || !strcmp(args, "adsp pmic")) {
		/* boot the audio DSP and bring its GLINK up (once per boot). The image is chosen as stock chooses it: the qfprom adsp_variant
		 * cell, 4 -> adsp2 (boston), else adsp. `audio adsp pmic` also accepts the DSP's PMIC channels (listeners only). */
		const int variant = boston_adsp_variant();
		boston_adsp_firmware(variant == 4 ? "adsp2" : "adsp");
		printf("boston audio: adsp variant fuse %d -> %s\n", variant, variant == 4 ? "adsp2" : "adsp");
		const int rc = boston_adsp_start(2);
		if (!rc) {
			/* "adsp_apps" (the DSP opens it once GLINK is up; BostonAdsp.cpp's GLINK answers only channels registered by then) */
			const int gpr = boston_gpr_register();
			printf("boston audio: GPR channel adsp_apps %s (%d)\n", gpr ? "NOT registered" : "registered", gpr);
			boston_adsp_heartbeat();
			if (!strcmp(args, "adsp pmic")) {
				sheng_adsp_channel("PMIC_RTR_ADSP_APPS", 1024, 4, 0, &pmic_client, (void *)(uintptr_t)0);
				sheng_adsp_channel("PMIC_LOGS_ADSP_APPS", 2048, 4, 0, &pmic_client, (void *)(uintptr_t)1);
			}
		}
		if (rc) snprintf(out, size, "[usb] AUDIO adsp: not started (%d)\r\n", rc);
		else snprintf(out, size, "[usb] AUDIO adsp: started; `audio` shows the stage\r\n");
		return 0;
	}
	if (!strcmp(args, "dump")) {   /* after a DSP fatal: PAS shutdown, then the strings it wrote into its zeroed memory (log) */
		const int rc = boston_adsp_dump(0);
		snprintf(out, size, rc ? "[usb] AUDIO dump: not started (%d)\r\n" : "[usb] AUDIO dump: started; \"boston adsp dump:\" lines in the log\r\n", rc);
		return 0;
	}
	if (!*args) { adsp_status(out, size); return 0; }
	if (!strcmp(args, "path")) { boston_audio_path_status(out, size); return 0; }
	if (!strcmp(args, "gpr")) {
		const int rc = boston_audio_gpr_start();
		snprintf(out, size, rc == -16 ? "[usb] AUDIO gpr: the audio thread is running (`audio path`)\r\n" :
		    rc ? "[usb] AUDIO gpr: not started (%d)\r\n" : "[usb] AUDIO gpr: started; `audio path` shows the outcome\r\n", rc);
		return 0;
	}
	if (!strncmp(args, "tone", 4) && (!args[4] || args[4] == ' ')) {
		/* audio tone [db] [both]: db below full scale (default 30, never louder than the ceiling); both: the earpiece too */
		unsigned db = 0;
		int both = 0, bad = 0;
		for (const char *p = args + 4; *p; ) {
			while (*p == ' ') p++;
			if (!*p) break;
			if (!strncmp(p, "both", 4) && (!p[4] || p[4] == ' ')) { both = 1; p += 4; continue; }
			if (*p >= '0' && *p <= '9') {
				unsigned v = 0;
				while (*p >= '0' && *p <= '9') { v = v * 10 + (unsigned)(*p - '0'); if (v > 1000) v = 1000; p++; }
				db = v;
				continue;
			}
			bad = 1;
			break;
		}
		if (bad) { snprintf(out, size, "[usb] AUDIO tone: usage `audio tone [db below full scale] [both]`\r\n"); return 0; }
		const int rc = boston_audio_tone_start(db, both);
		if (rc == -16) snprintf(out, size, "[usb] AUDIO tone: the audio thread is running (`audio path`, `audio stop`)\r\n");
		else if (rc == -114) snprintf(out, size, "[usb] AUDIO tone: an earlier run left DSP resources held: `audio stop` first\r\n");
		else if (rc) snprintf(out, size, "[usb] AUDIO tone: not started (%d)\r\n", rc);
		else snprintf(out, size, "[usb] AUDIO tone: started (%s); `audio path` shows the outcome, `audio stop` ends it\r\n",
		    both ? "0x34 and 0x35" : "bottom speaker 0x34");
		return 0;
	}
	if (!strcmp(args, "stop")) {
		const int rc = boston_audio_stop();
		snprintf(out, size, rc == 1 ? "[usb] AUDIO stop: asked the running stage to stop\r\n" :
		    rc ? "[usb] AUDIO stop: not started (%d)\r\n" : "[usb] AUDIO stop: teardown started; `audio path` shows the outcome\r\n", rc);
		return 0;
	}
	snprintf(out, size, "[usb] AUDIO: stages: amps, adsp, gpr, tone [db] [both], stop, path; `audio` = DSP status\r\n");
	return 0;
}

/* BostonInput.c links this file in (the console's reference to boston_audio_command is weak). Nothing runs at boot. */
void
boston_audio_init(void)
{
}
