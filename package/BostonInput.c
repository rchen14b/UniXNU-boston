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
