/*
 * boston (Moto G Stylus 5G 2024, SM7435): the touch screen, a Goodix GT9916 (Berlin-D) on the SPI pins of QUP1 SE3.
 *
 * From HakiOS's garnet touch driver as dizi's port carries it (package/RuanTouch.c: its Goodix path, the TLMM helpers, the RPMh
 * vote and SPI by hand; garnet is SM7435 with the same chip on the same pins), with boston's pins and supplies from its device
 * tree (device_info/boston.dts, spi@a8c000 / goodix-berlin@0):
 *   SPI     GPIO10 MISO, GPIO11 MOSI, GPIO12 CLK, GPIO13 CS (qup1_se3), driven by hand: no QUP clocks, no GENI engine
 *   INT     GPIO65, low while a report waits        RESET  GPIO131, low = in reset
 *   IOVDD   GPIO126 (goodix,iovdd-gpio: a load switch, high = on)
 *   AVDD    pm6450_l28 = RPMh "ldob28" (2.7 to 3.544 V in the device tree), voted through the application processor's RSC
 *           (DRV2 at 0x17a20000, TCS 0 = an active one; qcom,tcs-offset 0xd00), as garnet votes its ldoe9
 * The Berlin protocol (Linux goodix_berlin_spi.c / goodix_berlin_core.c): a read is F1, the 32-bit address big-endian and three
 * dummy bytes, the data from byte 8 on; a write is F0, the address and the data. The chip is alive when eight bytes of AA written
 * to 0x10000 read back; its firmware version is at 0x10014 (28 bytes), its description at 0x10070 (a 16-bit length, then the
 * blob, which names the address of the touch report). A report: an 8-byte header (status 0x80 touch, 0x40 request; finger count
 * in byte 2 bits 3:0) and 8 bytes per finger (id in bits 7:4 of byte 0, x and y little-endian at 2 and 4), each part ending in
 * the 16-bit sum of its bytes; writing 0 to the report address acknowledges it. Polled: GPIO65 low means a report waits, and the
 * report is read every 80 ms anyway in case a pulse is missed.
 *
 * Boot-args: boston-touch=0 turns it off; boston-touch-avdd=MV is the AVDD vote in millivolts (default 3000; 0 = no vote, if the
 * supply turns out to be on already); boston-touch-steps=N stops after step N (1 pins read, 2 supplies on, 3 chip probed).
 * Touches go to package/BostonInput.c (hakios_touch_post), which publishes them to NativeHidInput.
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>
#include "RuanInputShim.h"

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_wcomb(vm_offset_t phys_addr, vm_size_t size);
extern kern_return_t thread_terminate(thread_t thread);

void boston_touch_init(void);

/* For the USB terminal and the log: how far bring-up got, reads, reports, bad reports. */
volatile uint32_t boston_touch_stage, boston_touch_polls, boston_touch_reports, boston_touch_bad, boston_touch_touches;

static vm_offset_t tlmm, rsc, cmd_db;

static inline uint32_t
rd(vm_offset_t address)
{
	return *(volatile uint32_t *)address;
}

static inline void
wr(vm_offset_t address, uint32_t value)
{
	*(volatile uint32_t *)address = value;
}

static void
sleep_us(uint32_t us)
{
	delay_for_interval(us, NSEC_PER_USEC);
}

static void
sleep_ms(uint32_t ms)
{
	delay_for_interval(ms, NSEC_PER_MSEC);
}

/* ---- pins (TLMM) ------------------------------------------------------------------------------- */

#define TLMM_PHYS               0x0f100000UL    /* qcom,parrot-pinctrl at 0xf000000: GPIO n's registers at 0x100000 + 0x1000 n */
#define TLMM_SIZE               0x100000UL
#define GPIO_CFG(n)             (tlmm + 0x1000UL * (n))         /* [1:0] pull, [5:2] function, [8:6] drive, [9] output enable */
#define GPIO_IO(n)              (tlmm + 0x1000UL * (n) + 4)     /* bit 0 in, bit 1 out */
#define EGPIO_PRESENT           (1u << 11)      /* the pin can belong to another island (LPASS) as well: read only */
#define EGPIO_ENABLE            (1u << 12)      /* set = the TLMM (this processor) owns it; boston's GPIO126 and 131 come up clear */
#define PULL_NONE               0
#define PULL_DOWN               1
#define PULL_UP                 3

#define PIN_MISO                10
#define PIN_MOSI                11
#define PIN_CLK                 12
#define PIN_CS                  13
#define PIN_INT                 65
#define PIN_IOVDD               126
#define PIN_RESET               131

/*
 * A pin's function, pull, drive and direction. An eGPIO (EGPIO_PRESENT) is claimed for the TLMM as Linux's msm_pinmux_set_mux
 * does for every function but the eGPIO one: without EGPIO_ENABLE the other island keeps the pin and these writes drive nothing
 * (the first boston touch boot: reset and IOVDD never moved, the chip read all ones).
 */
static void
gpio_configure(unsigned pin, unsigned function, unsigned pull, unsigned ma, bool output)
{
	uint32_t value = (pull & 3) | ((function & 0xf) << 2) | (((ma / 2 - 1) & 7) << 6) | (output ? (1u << 9) : 0);

	if (rd(GPIO_CFG(pin)) & EGPIO_PRESENT) {
		value |= EGPIO_ENABLE;
	}
	wr(GPIO_CFG(pin), value);
}

static void
gpio_set(unsigned pin, bool high)
{
	wr(GPIO_IO(pin), high ? 2 : 0);
}

static bool
gpio_get(unsigned pin)
{
	return (rd(GPIO_IO(pin)) & 1) != 0;
}

static void
gpio_output(unsigned pin, bool high, unsigned pull, unsigned ma)
{
	gpio_set(pin, high);            /* the level first, so that the pin never drives the wrong one */
	gpio_configure(pin, 0, pull, ma, true);
}

static void
gpio_show(unsigned pin, const char *name)
{
	const uint32_t cfg = rd(GPIO_CFG(pin)), io = rd(GPIO_IO(pin));

	printf("boston touch: GPIO%u (%s) cfg %#x (function %u, pull %u, %s%s) level %u\n", pin, name, cfg, (cfg >> 2) & 0xf, cfg & 3,
	    (cfg >> 9) & 1 ? "output" : "input", !(cfg & EGPIO_PRESENT) ? "" : (cfg & EGPIO_ENABLE) ? ", eGPIO ours" : ", eGPIO NOT ours",
	    io & 1);
}

/* ---- AVDD through RPMh ----------------------------------------------------------------------------- */

#define CMD_DB_PHYS             0x80860000UL    /* reserved-memory aop_cmd_db_region@80860000 */
#define CMD_DB_SIZE             0x20000UL
#define RSC_PHYS                0x17a20000UL    /* apps_rsc "drv-2" (qcom,drv-id 2) */
#define RSC_SIZE                0x10000UL
#define TCS(reg)                (rsc + 0xd00 + (reg))           /* TCS 0: the first of the three active ones (qcom,tcs-config) */
#define TCS_IRQ_ENABLE          0x00
#define TCS_IRQ_STATUS          0x04
#define TCS_IRQ_CLEAR           0x08
#define TCS_WAIT_FOR_COMPLETION 0x10
#define TCS_CONTROL             0x14
#define TCS_CONTROL_ENABLE      (1u << 16)
#define TCS_CONTROL_TRIGGER     (1u << 24)
#define TCS_STATUS              0x18            /* 0 while busy */
#define TCS_CMD_ENABLE          0x1c
#define TCS_CMD_MSGID(n)        (0x30 + 20 * (n))
#define TCS_CMD_ADDR(n)         (0x34 + 20 * (n))
#define TCS_CMD_DATA(n)         (0x38 + 20 * (n))
#define MSGID_WRITE_4_BYTES     0x10008
#define MSGID_RESPONSE          0x100

#define VRM_VOLTAGE             0               /* a regulator's registers, from its address: millivolts */
#define VRM_ENABLE              4
#define VRM_MODE                8
#define VRM_MODE_LDO_HPM        7

struct cmd_db_slave {
	uint16_t id, header_offset, data_offset, count, version, reserved[3];
};
struct cmd_db_header {
	uint32_t version;
	uint8_t magic[4];
	struct cmd_db_slave slave[8];
	uint32_t checksum, reserved;
	uint8_t data[];
};
struct cmd_db_entry {
	char id[8];
	uint32_t priority[2];
	uint32_t address;
	uint16_t length, offset;
};

/* The RPMh address of a resource by its name in the command database the boot loader left; 0 = none. */
static uint32_t
rpmh_address(const char *name)
{
	const struct cmd_db_header *db = (const struct cmd_db_header *)cmd_db;
	char id[8] = { 0 };

	if (!cmd_db) {
		return 0;
	}
	if (db->magic[0] != 0xdb || db->magic[1] != 0x30 || db->magic[2] != 0x03 || db->magic[3] != 0x0c) {
		printf("boston touch: no command database at %#lx (magic %02x%02x%02x%02x)\n", CMD_DB_PHYS, db->magic[0], db->magic[1],
		    db->magic[2], db->magic[3]);
		return 0;
	}
	strlcpy(id, name, sizeof(id));
	for (unsigned s = 0; s < 8; s++) {
		const struct cmd_db_slave *slave = &db->slave[s];
		const struct cmd_db_entry *entry = (const struct cmd_db_entry *)(db->data + slave->header_offset);

		if (slave->id == 0 || slave->count > 512) {   /* header_offset is 16-bit: always inside the 128 KiB database */
			continue;
		}
		for (unsigned i = 0; i < slave->count; i++) {
			if (memcmp(entry[i].id, id, sizeof(id)) == 0) {
				return entry[i].address;
			}
		}
	}
	return 0;
}

static bool
rpmh_wait(uint32_t reg, uint32_t mask, uint32_t value, const char *what)
{
	for (int i = 0; i < 2000; i++) {
		if ((rd(TCS(reg)) & mask) == value) {
			return true;
		}
		sleep_us(100);
	}
	printf("boston touch: RPMh: timeout waiting for %s (register %#x = %#x)\n", what, reg, rd(TCS(reg)));
	return false;
}

/* Up to three register writes to RPMh in TCS 0, waited for (garnet's rpmh_write). */
static bool
rpmh_write(const uint32_t *address, const uint32_t *data, unsigned count)
{
	const uint32_t irq_enable = rd(TCS(TCS_IRQ_ENABLE));
	bool done;

	for (int i = 0; rd(TCS(TCS_STATUS)) == 0; i++) {
		if (i > 2000) {
			printf("boston touch: RPMh: TCS 0 stays busy\n");
			return false;
		}
		sleep_us(100);
	}
	wr(TCS(TCS_CONTROL), rd(TCS(TCS_CONTROL)) & ~TCS_CONTROL_TRIGGER);
	wr(TCS(TCS_CONTROL), rd(TCS(TCS_CONTROL)) & ~TCS_CONTROL_ENABLE);
	wr(TCS(TCS_IRQ_CLEAR), 1);
	for (unsigned i = 0; i < count; i++) {
		wr(TCS(TCS_CMD_MSGID(i)), MSGID_WRITE_4_BYTES | MSGID_RESPONSE);
		wr(TCS(TCS_CMD_ADDR(i)), address[i]);
		wr(TCS(TCS_CMD_DATA(i)), data[i]);
	}
	wr(TCS(TCS_WAIT_FOR_COMPLETION), (1u << count) - 1);
	wr(TCS(TCS_CMD_ENABLE), (1u << count) - 1);
	wr(TCS(TCS_IRQ_ENABLE), irq_enable | 1);        /* the status bit follows the enable; the interrupt itself stays masked */
	wr(TCS(TCS_CONTROL), TCS_CONTROL_ENABLE);
	wr(TCS(TCS_CONTROL), TCS_CONTROL_ENABLE | TCS_CONTROL_TRIGGER);

	done = rpmh_wait(TCS_IRQ_STATUS, 1, 1, "the request");
	wr(TCS(TCS_CONTROL), rd(TCS(TCS_CONTROL)) & ~TCS_CONTROL_TRIGGER);
	wr(TCS(TCS_CONTROL), rd(TCS(TCS_CONTROL)) & ~TCS_CONTROL_ENABLE);
	wr(TCS(TCS_CMD_ENABLE), 0);
	wr(TCS(TCS_WAIT_FOR_COMPLETION), 0);
	wr(TCS(TCS_IRQ_CLEAR), 1);
	wr(TCS(TCS_IRQ_ENABLE), irq_enable);
	return done;
}

/* AVDD: pm6450_l28 ("ldob28"), at millivolts, in high-power mode. */
static bool
avdd_on(uint32_t millivolts)
{
	uint32_t base;

	if (millivolts == 0) {
		printf("boston touch: no AVDD vote (boston-touch-avdd=0)\n");
		return true;
	}
	if (millivolts < 2700 || millivolts > 3544) {
		printf("boston touch: AVDD %u mV is outside pm6450_l28's 2700..3544 mV: no vote\n", millivolts);
		return false;
	}
	if (!rsc || !cmd_db) {
		printf("boston touch: RSC or command database not mapped\n");
		return false;
	}
	base = rpmh_address("ldob28");
	if (base == 0 || ((base >> 16) & 0xf) != 4) {
		printf("boston touch: RPMh: no VRM resource \"ldob28\" (address %#x)\n", base);
		return false;
	}
	printf("boston touch: RPMh: ldob28 (pm6450_l28) is at %#x; voting %u mV, enabled, high-power mode\n", base, millivolts);

	const uint32_t address[3] = { base + VRM_VOLTAGE, base + VRM_ENABLE, base + VRM_MODE };
	const uint32_t data[3] = { millivolts, 1, VRM_MODE_LDO_HPM };
	if (!rpmh_write(address, data, 3)) {
		printf("boston touch: RPMh: the AVDD vote failed\n");
		return false;
	}
	return true;
}

/* ---- SPI by hand ------------------------------------------------------------------------------------ */

static void
spi_pins(void)
{
	gpio_output(PIN_CS, true, PULL_NONE, 6);
	gpio_output(PIN_CLK, false, PULL_NONE, 6);
	gpio_output(PIN_MOSI, false, PULL_NONE, 6);
	gpio_configure(PIN_MISO, 0, PULL_NONE, 6, false);
	sleep_ms(1);
}

/*
 * Mode 0: data changes while the clock is low and is sampled on the rising edge. No sleep per bit (a timer and a context
 * switch each): the register writes pace the clock at a few MHz, under the chip's 9.6 (garnet's bitbang_fast_transfer).
 */
static bool
spi_transfer(const uint8_t *tx, uint8_t *rx, uint32_t length)
{
	const vm_offset_t clk = GPIO_IO(PIN_CLK), out = GPIO_IO(PIN_MOSI), in = GPIO_IO(PIN_MISO);

	gpio_set(PIN_CS, false);
	(void)rd(clk);
	for (uint32_t i = 0; i < length; i++) {
		uint8_t o = tx ? tx[i] : 0, v = 0;

		for (int bit = 7; bit >= 0; bit--) {
			wr(out, ((o >> bit) & 1) ? 2 : 0);
			(void)rd(out);                          /* let the level settle before the edge */
			wr(clk, 2);
			(void)rd(clk);
			v = (uint8_t)((v << 1) | (rd(in) & 1));
			wr(clk, 0);
		}
		if (rx) {
			rx[i] = v;
		}
	}
	(void)rd(clk);
	gpio_set(PIN_CS, true);
	return true;
}

/* ---- the Goodix chip ------------------------------------------------------------------------------- */

#define GOODIX_BOOTOPTION       0x10000         /* dev-confirm: 8 x AA written here reads back */
#define GOODIX_FW_VERSION       0x10014         /* 28 bytes */
#define GOODIX_IC_INFO          0x10070         /* a 16-bit length, then that many bytes */
#define GOODIX_MAX_READ         1024
#define GOODIX_MAX_TOUCHES      10
#define GOODIX_STATUS_TOUCH     0x80
#define GOODIX_STATUS_REQUEST   0x40
#define GOODIX_REQUEST_RESET    3

static uint8_t spi_tx[8 + GOODIX_MAX_READ], spi_rx[8 + GOODIX_MAX_READ];
static uint32_t touch_address;
static uint32_t max_x = 17280, max_y = 38400;   /* the device tree's panel-max-x/y; the chip's description may say otherwise */

static bool
goodix_read(uint32_t address, uint8_t *data, uint32_t length)
{
	if (length > GOODIX_MAX_READ) {
		return false;
	}
	spi_tx[0] = 0xf1;
	spi_tx[1] = (uint8_t)(address >> 24);
	spi_tx[2] = (uint8_t)(address >> 16);
	spi_tx[3] = (uint8_t)(address >> 8);
	spi_tx[4] = (uint8_t)address;
	spi_tx[5] = spi_tx[6] = spi_tx[7] = 0xff;
	memset(spi_tx + 8, 0, length);
	if (!spi_transfer(spi_tx, spi_rx, 8 + length)) {
		return false;
	}
	memcpy(data, spi_rx + 8, length);
	return true;
}

static bool
goodix_write(uint32_t address, const uint8_t *data, uint32_t length)
{
	if (length > GOODIX_MAX_READ) {
		return false;
	}
	spi_tx[0] = 0xf0;
	spi_tx[1] = (uint8_t)(address >> 24);
	spi_tx[2] = (uint8_t)(address >> 16);
	spi_tx[3] = (uint8_t)(address >> 8);
	spi_tx[4] = (uint8_t)address;
	memcpy(spi_tx + 5, data, length);
	return spi_transfer(spi_tx, NULL, 5 + length);
}

/* The chip's blocks end in the 16-bit sum of their bytes; all zeros or all ones is no answer at all. */
static bool
goodix_checksum_ok(const uint8_t *data, uint32_t length)
{
	uint32_t sum = 0;
	bool blank = true;

	if (length < 2) {
		return false;
	}
	for (uint32_t i = 0; i < length - 2; i++) {
		sum += data[i];
		blank &= data[i] == 0 || data[i] == 0xff;
	}
	return !blank && (uint16_t)sum == (uint16_t)(data[length - 2] | data[length - 1] << 8);
}

static uint16_t
le16(const uint8_t *p)
{
	return (uint16_t)(p[0] | p[1] << 8);
}

static uint32_t
le32(const uint8_t *p)
{
	return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24;
}

static void
touch_reset(void)
{
	gpio_set(PIN_RESET, false);
	sleep_ms(2);
	gpio_set(PIN_RESET, true);
	sleep_ms(100);
}

/* Linux's goodix_berlin_dev_confirm: 8 x AA to the boot option address reads back, up to three tries 5 ms apart. */
static bool
goodix_confirm(void)
{
	uint8_t pattern[8], back[8];

	memset(pattern, 0xaa, sizeof(pattern));
	for (int attempt = 0; attempt < 3; attempt++) {
		memset(back, 0, sizeof(back));
		if (goodix_write(GOODIX_BOOTOPTION, pattern, sizeof(pattern)) && goodix_read(GOODIX_BOOTOPTION, back, sizeof(back)) &&
		    memcmp(back, pattern, sizeof(back)) == 0) {
			return true;
		}
		printf("boston touch: dev-confirm %d read %02x %02x %02x %02x %02x %02x %02x %02x\n", attempt, back[0], back[1], back[2],
		    back[3], back[4], back[5], back[6], back[7]);
		sleep_ms(5);
	}
	return false;
}

/* Is the chip there and running its firmware? Finds where it keeps the touch report. */
static bool
goodix_probe(void)
{
	static uint8_t info[GOODIX_MAX_READ];
	uint8_t version[28];
	uint32_t length, offset;

	if (!goodix_read(GOODIX_FW_VERSION, version, sizeof(version))) {
		return false;
	}
	if (!goodix_checksum_ok(version, sizeof(version))) {
		printf("boston touch: no valid firmware version: %02x %02x %02x %02x %02x %02x %02x %02x ... %02x %02x\n", version[0],
		    version[1], version[2], version[3], version[4], version[5], version[6], version[7], version[26], version[27]);
		return false;
	}
	printf("boston touch: chip \"%.6s\", firmware \"%.8s\" %02x.%02x.%02x.%02x, sensor %u\n", (const char *)version,
	    (const char *)version + 10, version[18], version[19], version[20], version[21], version[23]);

	if (!goodix_read(GOODIX_IC_INFO, info, 2)) {
		return false;
	}
	length = le16(info);
	if (length < 40 || length >= GOODIX_MAX_READ || !goodix_read(GOODIX_IC_INFO, info, length) ||
	    !goodix_checksum_ok(info, length)) {
		printf("boston touch: bad chip description (length %u)\n", length);
		return false;
	}
	/* the length, the version (16 bytes), the features (10), four counts, then five lists of 16-bit numbers */
	offset = 2 + 16 + 10 + 4;
	for (int i = 0; i < 5; i++) {
		if (offset >= length) {
			return false;
		}
		offset += 1 + 2u * info[offset];
	}
	if (offset + 48 + 2 > length) {
		printf("boston touch: chip description too short (%u, lists end at %u)\n", length, offset);
		return false;
	}
	touch_address = le32(info + offset + 44);
	if (offset + 122 + 20 + 2 <= length) {
		const uint16_t x = le16(info + offset + 122 + 16), y = le16(info + offset + 122 + 18);

		if (x && y) {
			max_x = x;
			max_y = y;
		}
	}
	printf("boston touch: touch report at %#x, coordinates up to %u x %u\n", touch_address, max_x, max_y);
	return touch_address != 0;
}

/* Which fingers were down in the last report, and where (0..65535 on both axes). */
static struct {
	bool down, seen;
	uint32_t x, y;
} contact[GOODIX_MAX_TOUCHES];

static void
goodix_report(const uint8_t *touches, uint32_t count)
{
	static unsigned shown;

	for (int i = 0; i < GOODIX_MAX_TOUCHES; i++) {
		contact[i].seen = false;
	}
	for (uint32_t i = 0; i < count; i++) {
		const uint8_t *t = touches + 8 * i;
		const uint32_t id = t[0] >> 4, kind = t[0] & 0xf;
		uint32_t x = le16(t + 2), y = le16(t + 4);

		if (id >= GOODIX_MAX_TOUCHES || kind == 1 || kind == 3) {       /* 1 and 3: a stylus */
			continue;
		}
		if (shown < 20) {
			shown++;
			printf("boston touch: finger %u at %u, %u (of %u x %u)\n", id, x, y, max_x, max_y);
		}
		boston_touch_touches++;
		x = x >= max_x ? 65535 : x * 65535 / max_x;
		y = y >= max_y ? 65535 : y * 65535 / max_y;
		contact[id].seen = true;
		if (!contact[id].down) {
			hakios_touch_post(HAKIOS_TOUCH_DOWN, id, x, y);
		} else if (contact[id].x != x || contact[id].y != y) {
			hakios_touch_post(HAKIOS_TOUCH_MOVE, id, x, y);
		}
		contact[id].down = true;
		contact[id].x = x;
		contact[id].y = y;
	}
	for (uint32_t id = 0; id < GOODIX_MAX_TOUCHES; id++) {
		if (contact[id].down && !contact[id].seen) {        /* no longer in the report: lifted */
			contact[id].down = false;
			hakios_touch_post(HAKIOS_TOUCH_UP, id, contact[id].x, contact[id].y);
		}
	}
}

/* Read the report if there is one, and tell the chip it has been read. */
static void
goodix_poll(void)
{
	static uint8_t report[8 + 8 * GOODIX_MAX_TOUCHES + 2];
	static unsigned bad;
	const uint8_t zero = 0;
	const uint32_t first = 8 + 8 * 2 + 2;           /* the header and two fingers: all there is, most of the time */
	uint32_t count;

	boston_touch_polls++;
	if (!goodix_read(touch_address, report, first) || report[0] == 0) {
		return;
	}
	boston_touch_reports++;
	count = report[2] & 0xf;
	if ((report[0] & GOODIX_STATUS_TOUCH) && count > 2 && count <= GOODIX_MAX_TOUCHES &&
	    !goodix_read(touch_address + first, report + first, 8 * (count - 2))) {
		return;
	}
	goodix_write(touch_address, &zero, 1);
	if (!goodix_checksum_ok(report, 8)) {
		boston_touch_bad++;
		if (bad++ < 8) {
			printf("boston touch: bad report header: %02x %02x %02x %02x %02x %02x %02x %02x\n", report[0], report[1], report[2],
			    report[3], report[4], report[5], report[6], report[7]);
		}
		return;
	}
	if (report[0] & GOODIX_STATUS_REQUEST) {
		if (report[2] == GOODIX_REQUEST_RESET) {
			printf("boston touch: the chip asks to be reset\n");
			touch_reset();
		}
		if (!(report[0] & GOODIX_STATUS_TOUCH)) {
			return;
		}
	}
	if (!(report[0] & GOODIX_STATUS_TOUCH)) {
		return;
	}
	if (count > GOODIX_MAX_TOUCHES || (count && !goodix_checksum_ok(report + 8, count * 8 + 2))) {
		boston_touch_bad++;
		if (bad++ < 8) {
			printf("boston touch: bad report (%u touches)\n", count);
		}
		return;
	}
	goodix_report(report + 8, count);
}

/* ---- all of it together ---------------------------------------------------------------------------- */

static void
touch_thread(void *parameter, __unused wait_result_t result)
{
	const uint32_t steps = (uint32_t)(uintptr_t)parameter;
	uint32_t avdd_mv = 3000, idle = 0, minute = 0;
	bool alive = false;

	PE_parse_boot_argn("boston-touch-avdd", &avdd_mv, sizeof(avdd_mv));
	tlmm = ml_io_map(TLMM_PHYS, TLMM_SIZE);
	rsc = ml_io_map(RSC_PHYS, RSC_SIZE);
	cmd_db = ml_io_map_wcomb(CMD_DB_PHYS, CMD_DB_SIZE);
	if (!tlmm) {
		printf("boston touch: cannot map the TLMM\n");
		goto out;
	}

	printf("boston touch: step 1: the pins as the boot loader left them\n");
	boston_touch_stage = 1;
	gpio_show(PIN_MISO, "SPI MISO");
	gpio_show(PIN_MOSI, "SPI MOSI");
	gpio_show(PIN_CLK, "SPI CLK");
	gpio_show(PIN_CS, "SPI CS");
	gpio_show(PIN_INT, "INT");
	gpio_show(PIN_IOVDD, "IOVDD switch");
	gpio_show(PIN_RESET, "RESET");
	if (steps < 2) {
		goto out;
	}

	/* The vendor order (Linux goodix_berlin_power_on): reset held, VDDIO, 3 ms, AVDD, 15 ms, reset released, then the chip. */
	printf("boston touch: step 2: hold reset, IOVDD on, AVDD on, release reset\n");
	boston_touch_stage = 2;
	gpio_output(PIN_RESET, false, PULL_NONE, 2);
	gpio_configure(PIN_INT, 0, PULL_UP, 2, false);
	gpio_output(PIN_IOVDD, true, PULL_NONE, 2);
	sleep_ms(3);
	if (!avdd_on(avdd_mv)) {
		printf("boston touch: AVDD not voted; trying the chip anyway\n");
	}
	sleep_ms(15);
	spi_pins();
	gpio_show(PIN_IOVDD, "IOVDD switch");
	gpio_show(PIN_RESET, "RESET");
	gpio_show(PIN_INT, "INT");
	if (steps < 3) {
		goto out;
	}

	/*
	 * Linux's order (goodix_berlin_power_on): reset released, 4 ms, the dev-confirm while the ROM still runs, then 100 ms for the
	 * firmware to start before anything else is read. (Confirming after the 100 ms read "BERLIN"/"NOCODE": the ROM, no firmware.)
	 */
	printf("boston touch: step 3: is the chip there (SPI by hand on GPIO10-13)\n");
	boston_touch_stage = 3;
	for (int attempt = 0; attempt < 3 && !alive; attempt++) {
		bool confirmed;

		gpio_set(PIN_RESET, false);
		sleep_ms(2);
		gpio_set(PIN_RESET, true);
		sleep_ms(4);
		confirmed = goodix_confirm();
		sleep_ms(100);
		printf("boston touch: attempt %d: dev-confirm %s, INT %u\n", attempt, confirmed ? "ok" : "failed", gpio_get(PIN_INT));
		alive = confirmed && goodix_probe();
	}
	if (!alive) {
		printf("boston touch: no answer from the GT9916\n");
		goto out;
	}
	printf("boston touch: step 4: reading touches (GPIO65 low = a report; every 80 ms anyway)\n");
	boston_touch_stage = 4;
	for (;;) {
		if (!gpio_get(PIN_INT) || ++idle >= 10) {
			idle = 0;
			goodix_poll();
		}
		if (++minute == 7500) {
			minute = 0;
			printf("boston touch: %u reads, %u reports, %u bad, %u finger samples\n", boston_touch_polls, boston_touch_reports,
			    boston_touch_bad, boston_touch_touches);
		}
		sleep_ms(8);
	}
out:
	thread_terminate(current_thread());
}

void
boston_touch_init(void)
{
	static int started;
	uint32_t enabled = 1, steps = 4;
	thread_t thread;

	if (__atomic_exchange_n(&started, 1, __ATOMIC_ACQ_REL)) {
		return;
	}
	PE_parse_boot_argn("boston-touch", &enabled, sizeof(enabled));
	if (!enabled) {
		return;
	}
	PE_parse_boot_argn("boston-touch-steps", &steps, sizeof(steps));
	if (steps == 0) {
		return;
	}
	if (kernel_thread_start(touch_thread, (void *)(uintptr_t)steps, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}
