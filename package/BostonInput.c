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
void boston_battery_init(void);
void boston_backlight_init(void);
void boston_survey_init(void);
void boston_audio_init(void);
void boston_wifi_init(void);
void boston_bt_init(void);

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
	boston_battery_init();          /* package/BostonBattery.c: IOPMPowerSource from the PM7250B gauge (boston-battery=0: off) */
	boston_backlight_init();        /* package/BostonBacklight.cpp: OLED brightness over DSI DCS, CoreBrightness's service (boston-bl=0: off) */
	boston_survey_init();           /* package/BostonSurvey.c: read-only SMEM/cmd-db/pin survey (USB `survey`; boston-survey=1: at boot) */
	boston_audio_init();            /* package/BostonAudio.c: the speaker path, USB `audio <stage>` (nothing at boot) */
	boston_wifi_init();             /* package/BostonWifiWpss.cpp: the Wi-Fi processor (WPSS), USB `wifi`; boston-wifi=N (default 0: nothing) */
	boston_bt_init();               /* package/BostonBluetooth.cpp: WCN399x stages, USB `bt <stage>` (boston-bt=N: stage N at boot; default none) */
	// The Adreno 710 at boot (package/RuanGpuPower.c): ruan-gpu=18 (built-in default) brings up the GPU, leaves secure mode through the
	// zap shader and publishes the driver, on a thread once init exists, so Metal clients find it ready.
	extern void ruan_gpu_survey(void) __attribute__((weak_import));
	if (&ruan_gpu_survey) ruan_gpu_survey();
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

/*
 * boston SMP trace, live (patches/xnu-8796/8796-boston-smp-trace.patch): how far each non-boot core got, 128 bytes per core by
 * MPIDR Aff1, on cache lines of their own. start.s writes stages 1-10 (with the MMU off, in the V=P map and at the kernel's
 * address), arm_init_cpu stages 11-20 through boston_smp_mark(), the low exception vectors a fault:
 *   +0 last stage (0xB057nnnn)   +8 cpu_ttep as read with caches off   +16 TCR as read   +24 V=P table root
 *   +32 exception vector id, +36 ESR, +40 ELR, +48 FAR   +56 trampoline KVA   +64 one byte per stage reached (0-31)
 *   +96 TTBR1, +104 TCR, +120 SCTLR at the trampoline   +112 the cpu data's KVA
 * A core writes its record with its caches off first, so the boot CPU must hold no dirty line of it: boston_early_init pushes the
 * zeroed array out of the caches before IOKit starts any core, and the boot CPU never writes it again (it only cleans and
 * invalidates before reading, boston_smp_live_row).
 */
#define SMP_LIVE_STRIDE 128u
__attribute__((aligned(SMP_LIVE_STRIDE))) volatile uint8_t boston_smp_live[8 * SMP_LIVE_STRIDE];
/* the ramoops trace page (smp=1 boots only): boston_smp_mark also puts the stage at +4 of the core's 32 bytes, kept across a reset */
static volatile uint32_t *smp_trace_page;

void boston_smp_mark(unsigned int stage);
unsigned boston_smp_live_row(unsigned core, char *row, unsigned size);

static void
smp_live_flush(void)
{
	for (uintptr_t a = (uintptr_t)boston_smp_live; a < (uintptr_t)boston_smp_live + sizeof(boston_smp_live); a += 64) {
		__asm__ volatile ("dc civac, %0" :: "r" (a) : "memory");
	}
	__asm__ volatile ("dsb sy" ::: "memory");
}

void
boston_smp_mark(unsigned int stage)
{
	uint64_t mpidr;
	volatile uint8_t *r;

	__asm__ volatile ("mrs %0, mpidr_el1" : "=r" (mpidr));
	r = &boston_smp_live[((mpidr >> 8) & 7) * SMP_LIVE_STRIDE];
	*(volatile uint32_t *)r = 0xB0570000u | stage;
	r[64 + (stage & 31)] = 1;
	if (smp_trace_page != NULL) {
		smp_trace_page[((mpidr >> 8) & 7) * 8 + 1] = 0xB0570000u | stage;
	}
	__asm__ volatile ("dsb sy" ::: "memory");
}

/* For hot paths (idle, interrupts): only the first time this core reaches the stage. */
void boston_smp_mark_once(unsigned int stage);
void
boston_smp_mark_once(unsigned int stage)
{
	uint64_t mpidr;

	__asm__ volatile ("mrs %0, mpidr_el1" : "=r" (mpidr));
	if (boston_smp_live[((mpidr >> 8) & 7) * SMP_LIVE_STRIDE + 64 + (stage & 31)] == 0) {
		boston_smp_mark(stage);
	}
}

/*
 * cpu_start (osfmk/arm64/cpu.c) around PE_cpu_start (ArmCpu::startCPU, PSCI CPU_ON): ramoops trace page +0x800 + 8 * cpu,
 * +0 0xB0571Ccn before (C = the calling core's MPIDR Aff1, n = the core being started), +4 0xB05712cn after it returned.
 */
void boston_smp_cpu_start(int cpu, int after);
void
boston_smp_cpu_start(int cpu, int after)
{
	uint64_t mpidr;
	uint32_t caller;

	if (smp_trace_page == NULL || cpu < 0 || cpu >= 8) {
		return;
	}
	__asm__ volatile ("mrs %0, mpidr_el1" : "=r" (mpidr));
	caller = (uint32_t)((mpidr >> 8) & 7);
	smp_trace_page[0x800 / 4 + 2 * cpu + (after ? 1 : 0)] = (after ? 0xB0571200u : 0xB0571C00u) | (caller << 4) | (uint32_t)cpu;
	__asm__ volatile ("dsb sy" ::: "memory");
}

/*
 * What each core did last, kept across a reset: ramoops trace page +0x400 + 0x60 * core (u32 words): [0] IRQs, [1] FIQs,
 * [2] synchronous exceptions + SErrors, [3] last ESR, [4..5] its ELR, [6..7] its FAR, [8] idle entries, [10] 0xB057DEAD once the
 * core entered panic, [11] kind of the last exception (3 sync, 6 SError), [12..23] the panic format string's first 48 bytes.
 * Called from sleh_serror (8796-boston-smp-trace.patch) and panic_trap_to_debugger (8796-boston-panic-ramlog.patch). The IRQ, FIQ,
 * synchronous-exception and idle kinds were hooked from sleh_irq/sleh_fiq/sleh_synchronous/cpu_idle for the 2026-12-13 bring-up
 * (one device write per syscall, so not in the default build); add those calls back to see what a core did last before a hang.
 */
int boston_smp_note(unsigned kind, uint64_t a, uint64_t b, uint64_t c);
static uint32_t note_count[8][4];
int
boston_smp_note(unsigned kind, uint64_t a, uint64_t b, uint64_t c)
{
	volatile uint32_t *n;
	uint64_t mpidr;
	unsigned core;

	if (smp_trace_page == NULL) {
		return 0;
	}
	__asm__ volatile ("mrs %0, mpidr_el1" : "=r" (mpidr));
	core = (unsigned)((mpidr >> 8) & 7);
	n = smp_trace_page + (0x400 + 0x60 * core) / 4;
	switch (kind) {
	case 1:
		n[0] = ++note_count[core][0];
		break;
	case 2:
		n[1] = ++note_count[core][1];
		break;
	case 3:
	case 6:
		n[2] = ++note_count[core][2];
		n[3] = (uint32_t)a;
		n[4] = (uint32_t)b;
		n[5] = (uint32_t)(b >> 32);
		n[6] = (uint32_t)c;
		n[7] = (uint32_t)(c >> 32);
		n[11] = kind;
		break;
	case 4:
		n[8] = ++note_count[core][3];
		break;
	case 5: {
		const char *str = (const char *)a;
		n[10] = 0xB057DEADu;
		for (unsigned w = 0; w < 12; w++) {
			uint32_t word = 0;
			for (unsigned k = 0; k < 4; k++) {
				char ch = str ? str[w * 4 + k] : 0;
				if (ch == 0) {
					str = NULL;
					ch = 0;
				}
				word |= (uint32_t)(uint8_t)ch << (8 * k);
			}
			n[12 + w] = word;
		}
		break;
	}
	default:
		break;
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	return 0;
}

unsigned
boston_smp_live_row(unsigned core, char *row, unsigned size)
{
	const volatile uint8_t *r;
	char stages[33];
	uint32_t mask = 0;

	if (core >= 8 || row == NULL || size == 0) {
		return 0;
	}
	smp_live_flush();
	r = &boston_smp_live[core * SMP_LIVE_STRIDE];
	for (unsigned s = 0; s < 32; s++) {
		stages[s] = r[64 + s] ? (char)('a' + (s % 26)) : '.';
		if (r[64 + s]) {
			mask |= 1u << s;
		}
	}
	stages[32] = 0;
	return (unsigned)snprintf(row, size,
	           "core %u last %08x stages %08x ttep %llx tcr %llx vp %llx | exc %08x esr %08x elr %llx far %llx | tramp %llx "
	           "ttbr1 %llx tcr %llx sctlr %llx cpudata %llx",
	           core, *(const volatile uint32_t *)r, mask,
	           *(const volatile unsigned long long *)(r + 8), *(const volatile unsigned long long *)(r + 16),
	           *(const volatile unsigned long long *)(r + 24),
	           *(const volatile uint32_t *)(r + 32), *(const volatile uint32_t *)(r + 36),
	           *(const volatile unsigned long long *)(r + 40), *(const volatile unsigned long long *)(r + 48),
	           *(const volatile unsigned long long *)(r + 56),
	           *(const volatile unsigned long long *)(r + 96), *(const volatile unsigned long long *)(r + 104),
	           *(const volatile unsigned long long *)(r + 120), *(const volatile unsigned long long *)(r + 112));
}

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
	smp_live_flush();       /* the zeroed live SMP record goes to memory before any core writes it with its caches off */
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
			smp_trace_page = (volatile uint32_t *)trace;
		}
	}
	PE_parse_boot_argn("boston-reset-fastboot", &fastboot, sizeof(fastboot));
	if (fastboot) {
		armed = boston_arbiter_map() && boston_set_bootloader_reason();
	}
	printf("boot_progress_init boston: early init before IOKit; RAM log %s at %#lx; a reset now returns to fastboot: %s\n",
	    map ? "on" : "NOT mapped", RAMLOG_PHYS, armed ? "yes" : "no");
}
