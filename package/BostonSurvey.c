/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * BostonSurvey.c - a read-only look at what sound, Wi-Fi and Bluetooth will build on (USB `survey`; boston-survey=1 also runs it
 * once at boot). Nothing is written: memory the boot loaders and the remote processors left, and pin registers.
 *
 *   SMEM (smem_region@80900000, 2 MiB): for the audio DSP (host 2), the compute DSP (5) and the Wi-Fi processor WPSS (13), the private
 *     partition shared with the application processors, the remote's SMP2P item (its entries: "ready", "wlan", ... and their bits)
 *     and ours, and the GLINK transport items 478 (descriptor: tx tail/head, rx tail/head), 479 (our FIFO) and 480 (the remote's).
 *     Whether the ADSP's GLINK items are there, and their heads and tails, decides between joining the DSP that the boot firmware
 *     left running (for charging) and restarting it; a WPSS that is down shows no inbound SMP2P item.
 *     Items from the live DT: smp2p-adsp <443 429> pid 2, smp2p-cdsp <94 432> pid 5, smp2p-wpss <617 616> pid 13 (inbound, outbound).
 *   cmd-db (aop_cmd_db_region@80860000): the RPMh addresses of the Wi-Fi/Bluetooth rails (ldob11 cx-mx, ldob14 1.3-rfa/bt core,
 *     ldob22 bt io, ldoe1 1.8-xo/xtal, ldoe10 3.3-ch0/bt pa, ldoe11 3.3-ch1) and the cx/mx/lcx/lmx levels a WPSS/ADSP boot votes.
 *   TLMM (0xf100000 + 0x1000 n): the Bluetooth UART (QUP1 SE5: gpio14 CTS, 15 RTS, 16 TX, 17 RX), the amplifiers' I2C (QUP0 SE2:
 *     gpio24 SDA, 25 SCL), Bluetooth's sw_ctrl (gpio61), bt_en_sleep (35), the amplifiers' interrupt lines (105, 106). The DT's
 *     qcom,gpios-reserved pins (0-3, 18-21, 38: TrustZone's) are never read.
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>
#include <string.h>
#include "QcomSmem.h"

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern kern_return_t kernel_thread_start(thread_continue_t continuation, void *parameter, thread_t *new_thread);
extern void IOSleep(unsigned milliseconds);

#define SMEM_PHYS   0x80900000UL
#define SMEM_SIZE   0x200000UL
#define CMD_DB_PHYS 0x80860000UL
#define CMD_DB_SIZE 0x20000UL
#define TLMM_PHYS   0x0f100000UL
#define TLMM_SIZE   0x100000UL

static vm_offset_t smem_va, cmd_db_va, tlmm_va;
static int survey_runs;

static bool
map_all(void)
{
	if (!smem_va) smem_va = ml_io_map(SMEM_PHYS, SMEM_SIZE);
	if (!cmd_db_va) cmd_db_va = ml_io_map(CMD_DB_PHYS, CMD_DB_SIZE);
	if (!tlmm_va) tlmm_va = ml_io_map(TLMM_PHYS, TLMM_SIZE);
	return smem_va && cmd_db_va && tlmm_va;
}

/* ---- SMEM: SMP2P and GLINK items -------------------------------------------------------------------------------------- */

struct remote {
	const char *name;
	uint16_t host;          /* SMEM host = SMP2P pid */
	uint16_t smp2p_in, smp2p_out;
};
static const struct remote remotes[] = {
	{ "adsp", 2, 443, 429 },
	{ "cdsp", 5, 94, 432 },
	{ "wpss", 13, 617, 616 },
};

static void
print_smp2p(const QcomSmem *smem, const QcomSmemPartition *part, const char *who, const char *dir, uint16_t item)
{
	uint32_t off = 0, size = 0;
	int rc = qcom_smem_find(smem, part, item, &off, &size);
	if (rc) {
		printf("survey: %s smp2p %s item %u: none (%d)\n", who, dir, item, rc);
		return;
	}
	const uint32_t magic = qcom_smem_read32(smem, off), ver = qcom_smem_read32(smem, off + 4);
	const uint32_t pids = qcom_smem_read32(smem, off + 8), counts = qcom_smem_read32(smem, off + 12);
	const uint32_t flags = qcom_smem_read32(smem, off + 16);
	const unsigned total = counts & 0xffff, valid = counts >> 16;
	printf("survey: %s smp2p %s item %u: %u bytes, magic %#x version %u features %#x pids %u->%u entries %u/%u flags %#x\n", who, dir, item,
	    size, magic, ver & 0xff, ver >> 8, pids & 0xffff, pids >> 16, valid, total, flags);
	if (magic != 0x504d5324u) return;
	for (unsigned i = 0; i < valid && i < 16 && 20 + 20 * (i + 1) <= size; i++) {
		char name[17] = { 0 };
		for (unsigned w = 0; w < 4; w++) {
			const uint32_t v = qcom_smem_read32(smem, off + 20 + 20 * i + 4 * w);
			for (unsigned b = 0; b < 4; b++) {
				const char c = (char)(v >> (8 * b));
				name[4 * w + b] = (c >= 0x20 && c < 0x7f) ? c : (c ? '?' : 0);
			}
		}
		printf("survey:   [%u] \"%s\" = %#x\n", i, name, qcom_smem_read32(smem, off + 20 + 20 * i + 16));
	}
}

static void
survey_remote(const QcomSmem *smem, const struct remote *r)
{
	QcomSmemPartition part;
	int rc = qcom_smem_partition(smem, QCOM_SMEM_HOST_APPS, r->host, &part);
	if (rc) {
		printf("survey: %s (host %u): no partition with apps (%d)\n", r->name, r->host, rc);
		return;
	}
	printf("survey: %s (host %u): partition at %#x, %#x bytes, cacheline %u, hosts %u/%u\n", r->name, r->host, part.offset, part.size,
	    part.cacheline, part.host0, part.host1);
	print_smp2p(smem, &part, r->name, "in ", r->smp2p_in);
	print_smp2p(smem, &part, r->name, "out", r->smp2p_out);
	uint32_t off = 0, size = 0;
	rc = qcom_smem_find(smem, &part, 478, &off, &size);
	if (rc) {
		printf("survey: %s glink descriptor 478: none (%d)\n", r->name, rc);
	} else {
		uint32_t d[8] = { 0 };
		for (unsigned i = 0; i < 8 && 4 * (i + 1) <= size; i++) d[i] = qcom_smem_read32(smem, off + 4 * i);
		printf("survey: %s glink descriptor 478: %u bytes: tx tail %#x head %#x, rx tail %#x head %#x | %#x %#x %#x %#x\n", r->name, size,
		    d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7]);
	}
	for (uint16_t item = 479; item <= 480; item++) {
		rc = qcom_smem_find(smem, &part, item, &off, &size);
		if (rc) printf("survey: %s glink fifo %u: none (%d)\n", r->name, item, rc);
		else printf("survey: %s glink fifo %u (%s): %u bytes at SMEM+%#x\n", r->name, item, item == 479 ? "ours" : "theirs", size, off);
	}
}

/* ---- cmd-db ---------------------------------------------------------------------------------------------------------------- */

struct cmd_db_slave { uint16_t id, header_offset, data_offset, count, version, reserved[3]; };
struct cmd_db_header { uint32_t version; uint8_t magic[4]; struct cmd_db_slave slave[8]; uint32_t checksum, reserved; uint8_t data[]; };
struct cmd_db_entry { char id[8]; uint32_t priority[2]; uint32_t address; uint16_t length, offset; };

static uint32_t
cmd_db_address(const char *name)
{
	const struct cmd_db_header *db = (const struct cmd_db_header *)cmd_db_va;
	char id[8] = { 0 };
	if (db->magic[0] != 0xdb || db->magic[1] != 0x30 || db->magic[2] != 0x03 || db->magic[3] != 0x0c) return 0;
	strlcpy(id, name, sizeof(id));
	for (unsigned s = 0; s < 8; s++) {
		const struct cmd_db_slave *slave = &db->slave[s];
		if (slave->id == 0 || slave->count > 512) continue;
		const struct cmd_db_entry *entry = (const struct cmd_db_entry *)(db->data + slave->header_offset);
		for (unsigned i = 0; i < slave->count; i++)
			if (memcmp(entry[i].id, id, sizeof(id)) == 0) return entry[i].address;
	}
	return 0;
}

/* ---- TLMM ------------------------------------------------------------------------------------------------------------------ */

static bool
pin_reserved(unsigned n)
{
	return n <= 3 || (n >= 18 && n <= 21) || n == 38;
}

static void
print_pin(unsigned n, const char *what)
{
	if (pin_reserved(n)) {
		printf("survey: gpio%u (%s): reserved, not read\n", n, what);
		return;
	}
	const uint32_t cfg = *(volatile uint32_t *)(tlmm_va + 0x1000UL * n), io = *(volatile uint32_t *)(tlmm_va + 0x1000UL * n + 4);
	static const char *const pulls[] = { "none", "down", "keeper", "up" };
	printf("survey: gpio%u (%s): cfg %#x = func %u pull %s drive %umA oe %u egpio %s/%s, in %u out %u\n", n, what, cfg, (cfg >> 2) & 0xf,
	    pulls[cfg & 3], 2 * (((cfg >> 6) & 7) + 1), (cfg >> 9) & 1, (cfg & (1u << 11)) ? "present" : "-", (cfg & (1u << 12)) ? "ours" : "-",
	    io & 1, (io >> 1) & 1);
}

/* ---- the survey ------------------------------------------------------------------------------------------------------------ */

static void
survey_run(void)
{
	if (!map_all()) {
		printf("survey: mapping failed (smem %#lx cmd-db %#lx tlmm %#lx)\n", (unsigned long)smem_va, (unsigned long)cmd_db_va,
		    (unsigned long)tlmm_va);
		return;
	}
	survey_runs++;
	printf("survey: run %d -----------------------------------------------------------------\n", survey_runs);
	const QcomSmem smem = { (volatile uint8_t *)smem_va, (uint32_t)SMEM_SIZE };
	for (unsigned i = 0; i < sizeof(remotes) / sizeof(remotes[0]); i++) survey_remote(&smem, &remotes[i]);

	static const char *const rails[] = { "ldob11", "ldob14", "ldob22", "ldoe1", "ldoe10", "ldoe11", "cx.lvl", "mx.lvl", "lcx.lvl", "lmx.lvl" };
	char line[256] = "survey: cmd-db:";
	for (unsigned i = 0; i < sizeof(rails) / sizeof(rails[0]); i++) {
		char one[32];
		snprintf(one, sizeof(one), " %s=%#x", rails[i], cmd_db_address(rails[i]));
		strlcat(line, one, sizeof(line));
	}
	printf("%s\n", line);

	static const struct { unsigned n; const char *what; } pins[] = {
		{ 14, "bt uart cts" }, { 15, "bt uart rts" }, { 16, "bt uart tx" }, { 17, "bt uart rx" }, { 61, "bt sw_ctrl" }, { 35, "bt_en_sleep" },
		{ 24, "amp i2c sda" }, { 25, "amp i2c scl" }, { 105, "amp irq" }, { 106, "amp irq" },
	};
	for (unsigned i = 0; i < sizeof(pins) / sizeof(pins[0]); i++) print_pin(pins[i].n, pins[i].what);
	printf("survey: done\n");
}

static void
survey_thread(void *arg, wait_result_t wr)
{
	(void)arg; (void)wr;
	IOSleep(20000);
	survey_run();
}

/* BostonInput.c: boston-survey=1 runs the survey once, 20 s after boot. */
void
boston_survey_init(void)
{
	uint32_t at_boot = 0;
	PE_parse_boot_argn("boston-survey", &at_boot, sizeof(at_boot));
	if (!at_boot) return;
	thread_t th;
	if (kernel_thread_start((thread_continue_t)survey_thread, NULL, &th) == KERN_SUCCESS) thread_deallocate(th);
}

/* USB `survey`: the lines go to the log (the console shows them); the reply says how to read them. */
int
boston_survey_command(const char *args, char *out, size_t size)
{
	(void)args;
	survey_run();
	snprintf(out, size, "[usb] SURVEY: run %d done (lines \"survey:\" in the log)\r\n", survey_runs);
	return 0;
}
