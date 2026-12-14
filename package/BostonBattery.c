// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * BostonBattery.c - battery state for iOS on the Moto G Stylus 5G 2024 (boston, SM7435), published as an IOPMPowerSource by
 * HakiosBattery.cpp. Based on the dizi port's RuanBattery.c (same PM7250B charger and fuel gauge).
 *
 * On boston the ADSP owns charging and the gauge (pmic_glink battery_charger, DT qcom,pm7250b-smb5 and qcom,pm7250b-qg disabled
 * for the AP), so this driver only READS PM7250B (SPMI slave 8) peripherals through the arbiter's observer channels, never writes:
 *   - QG@4800, the gauge hardware: LAST_ADC_V (0xC0, 194.637 uV/LSB) and LAST_ADC_I (0xC2, signed) - battery voltage and current;
 *   - USB@1300 interrupt RT status (0x10, bit 4 USBIN_PLUGIN) - a cable is in;
 *   - CHGR@1000 BATTERY_CHARGER_STATUS_1 (0x06, bits 2:0) - charging / done.
 * The charge level is estimated from the voltage, corrected by the measured current (120 mOhm), on an open-circuit curve for this
 * 4.5 V-class cell (Android: ~4.52 V while charging at 89-91 %, full capacity 5057 mAh). It is an estimate, not the ADSP gauge's
 * state of charge.
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>
#include "RuanBattery.h"

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern kern_return_t kernel_thread_start(thread_continue_t continuation, void *parameter, thread_t *new_thread);
extern void hakios_spmi_lock(void);
extern void hakios_spmi_unlock(void);

void boston_battery_init(void);
void boston_battery_poll(void);

struct hakios_battery_state g_boston_battery;

/* SPMI PMIC arbiter v7 (same addresses as BostonButtons.c) */
#define ARB_CORE_PHYS           0x0c400000UL
#define ARB_CORE_SIZE           0x3000UL
#define ARB_OBSERVER_PHYS       0x0c440000UL
#define ARB_OBSERVER_SIZE       0x10000UL
#define ARB_EE                  0
#define ARB_VERSION             0x000
#define ARB_VERSION_7           0x70000000u
#define ARB_FEATURES            0x004
#define ARB_CHANNEL_V7(n)       (0x2000 + 4 * (n))
#define ARB_MAX_CHANNELS        1024
#define OBSERVER_COMMAND        0x00
#define OBSERVER_STATUS         0x08
#define OBSERVER_DATA0          0x18
#define OBSERVER_DATA1          0x1c
#define STATUS_DONE             0x1
#define STATUS_FAILURE          0x2
#define COMMAND_READ            (1u << 27)

#define DESIGN_UAH              5000000         /* 5000 mAh cell */
#define FULL_UAH                5057000         /* Android healthd fc= on this unit */
#define IR_MOHM                 120             /* voltage correction for the battery current */

struct spmi_periph {
	const char *name;
	uint16_t id;      /* slave << 8 | peripheral */
	uint16_t channel;
	bool found;
};

static struct spmi_periph pm_usb = { .name = "PM7250B USB@1300", .id = 0x813 };
static struct spmi_periph pm_chg = { .name = "PM7250B CHGR@1000", .id = 0x810 };
static struct spmi_periph pm_qg  = { .name = "PM7250B QG@4800", .id = 0x848 };

static vm_offset_t arb_core, arb_observer;

static inline uint32_t rd(vm_offset_t addr) { return *(volatile uint32_t *)addr; }
static inline void wr(vm_offset_t addr, uint32_t val) { *(volatile uint32_t *)addr = val; }

/* A read through this EE's observer channel for the peripheral: never a write to the PMIC. */
static const char *
spmi_read(const struct spmi_periph *p, uint8_t reg, uint8_t *bytes, uint32_t count)
{
	vm_offset_t channel;
	uint64_t start, now, interval;
	uint32_t status, data[2];

	if (!p->found || !arb_observer || count == 0 || count > 8) {
		return "peripheral not mapped";
	}
	channel = arb_observer + 0x8000UL * ARB_EE + 0x20UL * p->channel;
	nanoseconds_to_absolutetime(2000 * (uint64_t)NSEC_PER_USEC, &interval);
	hakios_spmi_lock();
	start = mach_absolute_time();
	wr(channel + OBSERVER_COMMAND, COMMAND_READ | (uint32_t)reg << 4 | (count - 1));
	do {
		status = rd(channel + OBSERVER_STATUS);
		now = mach_absolute_time();
	} while (!(status & STATUS_DONE) && now - start < interval);
	data[0] = rd(channel + OBSERVER_DATA0);
	data[1] = count > 4 ? rd(channel + OBSERVER_DATA1) : 0;
	hakios_spmi_unlock();
	if (!(status & STATUS_DONE)) {
		return "timeout";
	}
	if (status & STATUS_FAILURE) {
		return "failure";
	}
	for (uint32_t i = 0; i < count; i++) {
		bytes[i] = (uint8_t)(data[i / 4] >> (8 * (i % 4)));
	}
	return NULL;
}

static void
find_channel(struct spmi_periph *p, uint32_t total)
{
	for (uint32_t n = 0; n < total; n++) {
		uint32_t map = rd(arb_core + ARB_CHANNEL_V7(n));
		if (map != 0 && ((map >> 8) & 0xfff) == p->id) {
			p->found = true;
			p->channel = (uint16_t)n;
			printf("boston battery: channel %u is %s\n", n, p->name);
			return;
		}
	}
	printf("boston battery: no arbiter channel for %s\n", p->name);
}

/* Open-circuit voltage -> charge, for a 4.5 V-class Li-ion cell (piecewise linear between these points). */
static const struct { uint16_t mv, pct; } ocv_curve[] = {
	{ 3400, 0 }, { 3600, 2 }, { 3680, 5 }, { 3720, 10 }, { 3780, 20 }, { 3820, 30 }, { 3860, 40 }, { 3930, 50 },
	{ 4020, 60 }, { 4110, 70 }, { 4210, 80 }, { 4320, 90 }, { 4430, 100 },
};

static uint32_t
ocv_to_percent(int32_t mv)
{
	const unsigned n = sizeof(ocv_curve) / sizeof(ocv_curve[0]);

	if (mv <= ocv_curve[0].mv) {
		return 0;
	}
	for (unsigned i = 1; i < n; i++) {
		if (mv <= ocv_curve[i].mv) {
			return ocv_curve[i - 1].pct + (uint32_t)((mv - ocv_curve[i - 1].mv) * (ocv_curve[i].pct - ocv_curve[i - 1].pct) /
			       (ocv_curve[i].mv - ocv_curve[i - 1].mv));
		}
	}
	return 100;
}

void
boston_battery_poll(void)
{
	int32_t vbat_mv = 0, ibat_ua = 0;      /* Apple sign: current > 0 charging */
	bool external = false, charging = false, full = false;
	uint8_t b1 = 0, v[2], i[2];
	static int said_source = -1;

	if (spmi_read(&pm_usb, 0x10, &b1, 1) == NULL) {
		external = (b1 & (1u << 4)) != 0;           /* USBIN_PLUGIN */
	}
	if (external && spmi_read(&pm_chg, 0x06, &b1, 1) == NULL) {
		b1 &= 7;                                     /* 1 trickle, 2 pre, 3 full-on, 4 taper, 5 done */
		charging = b1 >= 1 && b1 <= 4;
		full = b1 == 5;
	}
	/* QG peripheral type 0x0D at 0x04, then the last ADC voltage and current */
	if (spmi_read(&pm_qg, 0x04, &b1, 1) == NULL && b1 == 0x0d && spmi_read(&pm_qg, 0xc0, v, 2) == NULL) {
		uint32_t mv = (uint32_t)(((uint64_t)((uint32_t)v[0] | (uint32_t)v[1] << 8) * 194637ULL) / 1000000ULL);
		uint8_t sub = 0;

		if (mv >= 3000 && mv <= 4700) {
			vbat_mv = (int32_t)mv;
		}
		if (spmi_read(&pm_qg, 0x05, &sub, 1) == NULL && spmi_read(&pm_qg, 0xc2, i, 2) == NULL) {
			int16_t raw = (int16_t)(uint16_t)((uint32_t)i[0] | (uint32_t)i[1] << 8);
			if (raw != INT16_MIN) {         /* 0x8000: FIFO reset value, no measurement */
				int64_t ua = ((int64_t)raw * (sub == 3 ? 152588 : 305176)) / 1000;     /* Qualcomm: + = discharge */
				if (ua > -12000000 && ua < 12000000) {
					ibat_ua = (int32_t)-ua;
				}
			}
		}
	}
	if (said_source != (vbat_mv != 0)) {
		said_source = vbat_mv != 0;
		printf("boston battery: %s, %d mV, %d mA, cable %s, charger %s\n", vbat_mv ? "gauge reading" : "NO gauge reading (shown as 50%)",
		    (int)vbat_mv, (int)(ibat_ua / 1000), external ? "in" : "out", full ? "done" : charging ? "charging" : "not charging");
	}

	uint32_t percent = 50;
	if (vbat_mv != 0) {
		/* open-circuit estimate: subtract the IR rise while charging, add the IR drop while discharging */
		int32_t ocv = vbat_mv - (int32_t)(((int64_t)ibat_ua / 1000) * IR_MOHM / 1000);
		percent = ocv_to_percent(ocv);
		if (full) {
			percent = 100;
		} else if (charging && percent >= 100) {
			percent = 99;
		}
	}

	g_boston_battery.size = sizeof(struct hakios_battery_state);
	g_boston_battery.present = 1;
	g_boston_battery.external = external ? 1 : 0;
	g_boston_battery.status = external ? (full ? 4 : (charging ? 1 : 2)) : 2;
	g_boston_battery.percent_hundredths = (int32_t)(percent * 100);
	g_boston_battery.voltage_uv = vbat_mv * 1000;
	g_boston_battery.current_ua = ibat_ua;
	g_boston_battery.temperature_hundredths = 0;          /* the thermistor is read by the ADSP: not reported */
	g_boston_battery.design_uah = DESIGN_UAH;
	g_boston_battery.full_uah = FULL_UAH;
	g_boston_battery.charge_uah = (int32_t)(((int64_t)FULL_UAH * percent) / 100);
	g_boston_battery.cycles = 0;
	g_boston_battery.usb_type = 5;                        /* USB Type-C */
	g_boston_battery.usb_voltage_uv = 0;
	g_boston_battery.usb_current_ua = 0;
	HakiosBatteryReport(&g_boston_battery, sizeof(g_boston_battery));
}

static void
boston_battery_thread(void *parameter, __unused wait_result_t result)
{
	(void)parameter;
	arb_core = ml_io_map(ARB_CORE_PHYS, ARB_CORE_SIZE);
	arb_observer = ml_io_map(ARB_OBSERVER_PHYS, ARB_OBSERVER_SIZE);
	if (arb_core != 0 && rd(arb_core + ARB_VERSION) >= ARB_VERSION_7) {
		uint32_t channels = rd(arb_core + ARB_FEATURES) & 0x7ff;
		if (channels == 0 || channels > ARB_MAX_CHANNELS) {
			channels = ARB_MAX_CHANNELS;
		}
		find_channel(&pm_usb, channels);
		find_channel(&pm_chg, channels);
		find_channel(&pm_qg, channels);
	} else {
		printf("boston battery: SPMI arbiter v7 not found\n");
	}
	for (;;) {
		boston_battery_poll();
		delay_for_interval(20, NSEC_PER_SEC);
	}
}

void
boston_battery_init(void)
{
	static int started;
	thread_t th;
	uint32_t on = 1;

	PE_parse_boot_argn("boston-battery", &on, sizeof(on));
	if (!on || __atomic_exchange_n(&started, 1, __ATOMIC_ACQ_REL)) {
		return;
	}
	if (kernel_thread_start((thread_continue_t)boston_battery_thread, NULL, &th) == KERN_SUCCESS) {
		thread_deallocate(th);
	}
}
