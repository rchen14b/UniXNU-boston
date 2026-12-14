/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * BostonAudio.c - boston's speaker path, one USB-console stage at a time (`audio <stage>`). Nothing runs at boot.
 *
 * The speakers: two Awinic AW88261 smart amplifiers on QUP0 SE2's I2C bus (i2c@988000: SDA gpio24, SCL gpio25, external pull-ups,
 * shared with the camera PMICs), 7-bit addresses 0x34 (sound channel 1, the bottom speaker) and 0x35 (channel 0, the earpiece), no
 * reset line and no supplies of their own (live DT, Moto's aw882xx driver). The samples will come from the audio DSP over LPASS's
 * I2S (MI2S-LPAIF_VA-RX-PRIMARY, SD0 on LPI gpio8); see the plan in the commit that adds the next stages.
 *
 *   audio amps   reads registers 0x00 (chip id, 0x2113), 0x01 (status), 0x04 (system control), 0x05 (volume) and 0x06 (I2S) of both
 *                amplifiers, bit-banging the bus on gpio24/25 (open drain: a line is pulled low by enabling the pin's output at 0,
 *                released by disabling it). Reads only (0x02 is never read: reading it clears the interrupt flags); both pins are put
 *                back as they were found. The boot firmware leaves them as plain inputs (function 0, no pull) reading high.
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

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void IODelay(unsigned microseconds);

#define TLMM_PHYS   0x0f100000UL    /* GPIO n's registers at 0xf100000 + 0x1000 n */
#define TLMM_SIZE   0x100000UL
#define PIN_SDA     24
#define PIN_SCL     25
#define CFG_OE      (1u << 9)
#define IO_IN       1u
#define IO_OUT      2u

static vm_offset_t tlmm;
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

	pins_take();
	const unsigned idle_sda = line_in(PIN_SDA), idle_scl = line_in(PIN_SCL);
	snprintf(out, size, "[usb] AUDIO amps: bus idle sda %u scl %u (cfg %#x/%#x)", idle_sda, idle_scl, saved_cfg[0], saved_cfg[1]);
	if (!idle_sda || !idle_scl) {
		pins_restore();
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
	strlcat(out, "\r\n", size);
	printf("boston audio: %s", out);
}

/* USB `audio [stage]` */
int
boston_audio_command(const char *args, char *out, size_t size)
{
	while (*args == ' ') args++;
	if (!tlmm) tlmm = ml_io_map(TLMM_PHYS, TLMM_SIZE);
	if (!tlmm) { snprintf(out, size, "[usb] AUDIO: TLMM not mapped\r\n"); return 0; }
	if (!strcmp(args, "amps")) { amps_probe(out, size); return 0; }
	snprintf(out, size, "[usb] AUDIO: stages: amps (read the two AW88261 over bit-banged I2C)\r\n");
	return 0;
}

/* BostonInput.c links this file in (the console's reference to boston_audio_command is weak). Nothing runs at boot. */
void
boston_audio_init(void)
{
}
