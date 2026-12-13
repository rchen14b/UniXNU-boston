/*
 * boston (Moto G Stylus 5G 2024): the glue between package/BostonButtons.c (HakiOS's garnet button driver, read-only) and the
 * HID publisher (package/NativeHidInput.cpp, report 2), in place of dizi's RuanInput.c. What the driver needs from it
 * (package/RuanInputShim.h): hakios_touch_post for presses, an SPMI lock, ruan_key_presses, ruan_sleeping and the HakiOS
 * loader log (none here). boston_input_init() is called from native_usb_debug_probe() at bsd_init.
 *
 * Touches (package/BostonTouch.c, the GT9916) arrive as HAKIOS_TOUCH_DOWN/MOVE/UP with 0..65535 on both axes and are published
 * as dizi's RuanInput.c does: the finger set under the sequence lock NativeHidInput reads (native_touch_*, defined in
 * package/UsbDebugCdc.cpp), on its 30480 x 20320 scale, then its sink is called.
 *
 * Report 2 bits (NativeHidInput.cpp): 0 Menu (Home), 1 Power, 2 Volume Increment, 3 Volume Decrement. As on the G Power 2026
 * port, the power key sends Home while there is no touch (it opens the lock screen); boston-power-key=1 sends Power instead.
 */
#include <stdint.h>
#include <stdbool.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>
#include "RuanInputShim.h"

volatile uint32_t ruan_key_presses[3];
volatile uint32_t ruan_sleeping;
volatile uint32_t boston_key_state;      /* the report 2 bits now held */
volatile uint32_t boston_key_events;     /* presses and releases passed on */

/* package/UsbDebugCdc.cpp: set by NativeHidInput through native_buttons_set_sink() / native_touch_set_sink() */
extern void (*volatile boston_buttons_sink)(void *, uint32_t);
extern void *volatile boston_buttons_context;
extern void (*volatile boston_touch_sink)(void *);
extern void *volatile boston_touch_context;
extern volatile uint32_t native_touch_seq, native_touch_count;
extern volatile int native_touch_xs[12], native_touch_ys[12], native_touch_ids[12];
volatile uint32_t boston_touch_events;

void boston_input_init(void);
void boston_touch_init(void);

void
loader_log_putc(char c)
{
	(void)c;
}

static volatile uint32_t spmi_lock_word;

void
hakios_spmi_lock(void)
{
	while (__atomic_exchange_n(&spmi_lock_word, 1, __ATOMIC_ACQUIRE)) {
		while (__atomic_load_n(&spmi_lock_word, __ATOMIC_RELAXED)) {
			__asm__ volatile ("yield");
		}
	}
}

void
hakios_spmi_unlock(void)
{
	__atomic_store_n(&spmi_lock_word, 0, __ATOMIC_RELEASE);
}

static uint32_t power_bit = 1u << 0;    /* Home, unless boston-power-key=1 */

static uint32_t
report_bit(uint32_t button)
{
	switch (button) {
	case HAKIOS_BUTTON_LOCK:        return power_bit;
	case HAKIOS_BUTTON_VOLUME_UP:   return 1u << 2;
	case HAKIOS_BUTTON_VOLUME_DOWN: return 1u << 3;
	case HAKIOS_BUTTON_HOME:        return 1u << 0;
	default:                        return 0;
	}
}

#define FINGERS 10
static struct { int down, x, y; } contact[FINGERS];

/* One producer thread (BostonTouch.c): the sequence lock only guards the reader. */
static void
touch_post(uint32_t type, uint32_t finger, uint32_t x, uint32_t y)
{
	if (finger >= FINGERS) {
		return;
	}
	boston_touch_events++;
	contact[finger].down = type != HAKIOS_TOUCH_UP;
	contact[finger].x = (int)(((uint64_t)(x > 65535 ? 65535 : x) * 30479) / 65535);
	contact[finger].y = (int)(((uint64_t)(y > 65535 ? 65535 : y) * 20319) / 65535);
	native_touch_seq = native_touch_seq + 1u;
	__asm__ volatile ("dmb ish" ::: "memory");
	unsigned n = 0;
	for (unsigned i = 0; i < FINGERS; i++) {
		if (contact[i].down) {
			native_touch_ids[n] = (int)i;
			native_touch_xs[n] = contact[i].x;
			native_touch_ys[n] = contact[i].y;
			n++;
		}
	}
	native_touch_count = n;
	__asm__ volatile ("dmb ish" ::: "memory");
	native_touch_seq = native_touch_seq + 1u;
	void (*sink)(void *) = boston_touch_sink;
	if (sink) {
		sink(boston_touch_context);
	}
}

void
hakios_touch_post(uint32_t type, uint32_t finger, uint32_t x, uint32_t y)
{
	if (type == HAKIOS_TOUCH_DOWN || type == HAKIOS_TOUCH_MOVE || type == HAKIOS_TOUCH_UP) {
		touch_post(type, finger, x, y);
		return;
	}
	if (type != HAKIOS_BUTTON_DOWN && type != HAKIOS_BUTTON_UP) {
		return;
	}
	const uint32_t bit = report_bit(finger);
	if (bit == 0) {
		return;
	}
	const uint32_t state = (type == HAKIOS_BUTTON_DOWN) ? (boston_key_state | bit) : (boston_key_state & ~bit);
	boston_key_state = state;
	boston_key_events++;
	void (*sink)(void *, uint32_t) = boston_buttons_sink;
	printf("boston key: button %u %s, report 2 = %#x%s\n", finger, type == HAKIOS_BUTTON_DOWN ? "down" : "up", state,
	    sink ? "" : " (no HID sink yet)");
	if (sink) {
		sink(boston_buttons_context, state);
	}
}

void
boston_input_init(void)
{
	static int started;
	uint32_t power_key = 0;

	if (__atomic_exchange_n(&started, 1, __ATOMIC_ACQ_REL)) {
		return;
	}
	if (PE_parse_boot_argn("boston-power-key", &power_key, sizeof(power_key)) && power_key) {
		power_bit = 1u << 1;
	}
	hakios_buttons_init();
	boston_touch_init();
}

/*
 * boston: early init and the RAM log (patches/xnu-8796/8796-boston-early-ramlog.patch calls boston_early_init() in
 * kernel_bootstrap_thread just before PE_init_iokit, so before IOKit starts the secondary CPUs, and boston_ramlog_putc() for every
 * character of the kernel log).
 *   - Any reset from then on comes back in fastboot: the bootloader reboot reason (SDAM, BostonButtons.c) is set at every boot. A
 *     crash, a watchdog reset or an iOS reboot no longer ends in the dead Android recovery. boston-reset-fastboot=0 turns it off.
 *   - The kernel log also goes to a RAM ring outside everything XNU uses: Motorola's ramoops region (0xAE000000, 384 KiB, no-map in
 *     the device tree and a hole in the UEFI memory map, kept across warm resets for Android's pstore), in the ruan port's ramoops
 *     layout ("DBGC", next offset, bytes held, data). (The low-bank 0x80D80000 the ruan port used did not survive a reset.) Each boot appends after a
 *     "boot_progress_init" marker and never clears it, so after a crash the next boot's USB terminal `replay` shows the crashed
 *     boot's last lines.
 */
#define RAMLOG_PHYS     0xAE000000UL    /* Motorola's ramoops (DT ramoops_mem, no-map): kept across warm resets; 0x80D80000 was not */
#define RAMLOG_SIZE     0x5F000UL       /* the last page (0xAE05F000) is the SMP trace (8796-boston-smp-trace.patch) */
#define RAMLOG_SIG      0x43474244u     /* "DBGC" */
#define RAMLOG_HEAD     12u
#define RAMLOG_DATA     (RAMLOG_SIZE - RAMLOG_HEAD)

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern bool boston_arbiter_map(void);
extern bool boston_set_bootloader_reason(void);

static volatile uint32_t *ramlog;
static volatile uint8_t *ramlog_ring;

void boston_ramlog_putc(char c);
void boston_early_init(void);

/* Called under the kernel log's lock (log_putc_locked), so one writer at a time. */
void
boston_ramlog_putc(char c)
{
	volatile uint32_t *h = ramlog;
	uint32_t at;

	if (h == NULL) {
		return;
	}
	at = h[1];
	if (at >= RAMLOG_DATA) {
		at = 0;
	}
	ramlog_ring[at] = (uint8_t)c;
	h[1] = (at + 1 == RAMLOG_DATA) ? 0 : at + 1;
	if (h[2] < RAMLOG_DATA) {
		h[2] = h[2] + 1;
	}
}

void
boston_early_init(void)
{
	static int done;
	uint32_t fastboot = 1;
	vm_offset_t map;
	bool armed = false;

	if (__atomic_exchange_n(&done, 1, __ATOMIC_ACQ_REL)) {
		return;
	}
	map = ml_io_map(RAMLOG_PHYS, RAMLOG_SIZE);
	if (map) {
		volatile uint32_t *h = (volatile uint32_t *)map;

		if (h[0] != RAMLOG_SIG || h[1] >= RAMLOG_DATA || h[2] > RAMLOG_DATA) {
			h[1] = 0;
			h[2] = 0;
			h[0] = RAMLOG_SIG;
		}
		ramlog_ring = (volatile uint8_t *)(map + RAMLOG_HEAD);
		__asm__ volatile ("dmb sy" ::: "memory");
		ramlog = h;
	}
	{
		/*
		 * The SMP trace page (8796-boston-smp-trace.patch) survives resets: cleared before IOKit starts any core, but only by a
		 * boot that starts them (smp=1), so a single-core boot after a crash still shows the crashed boot's markers.
		 */
		uint32_t smp = 0;
		vm_offset_t trace = 0;

		PE_parse_boot_argn("smp", &smp, sizeof(smp));
		if (smp) {
			trace = ml_io_map(RAMLOG_PHYS + RAMLOG_SIZE, 0x1000);
		}
		if (trace) {
			for (unsigned i = 0; i < 0x1000 / 4; i++) {
				((volatile uint32_t *)trace)[i] = 0;
			}
			__asm__ volatile ("dsb sy" ::: "memory");
		}
	}
	PE_parse_boot_argn("boston-reset-fastboot", &fastboot, sizeof(fastboot));
	if (fastboot) {
		armed = boston_arbiter_map() && boston_set_bootloader_reason();
	}
	printf("boot_progress_init boston: early init before IOKit; RAM log %s at %#lx; a reset now returns to fastboot: %s\n",
	    map ? "on" : "NOT mapped", RAMLOG_PHYS, armed ? "yes" : "no");
}
