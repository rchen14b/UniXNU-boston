/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * BostonRpmhVote.c - boston: reference-counted RPMh VRM votes through the apps RSC's TCS 2 (see BostonRpmhVote.h).
 *
 * Provenance: the cmd-db walk is BostonSurvey.c's (this repository, BSD-2-Clause-Patent); the TCS register layouts (2.x and 3.x)
 * follow UniXNU-sheng package/QcomRpmh.c (BSD-2-Clause-Patent) and the register facts of Linux rpmh-rsc.c; the request sequence
 * (clear control, program commands, wait-for-completion mask, enable mask, AMC enable, then trigger) is the one BostonTouch.c sends
 * through TCS 0 on boston today.
 *
 * Completion is polled, not taken from the RSC interrupt: TCS 2's bit in the shared IRQ_ENABLE register stays clear, so the RSC
 * line (SPI 5, which BostonAdsp.cpp may have attached for TCS 1) is never raised by these requests. A request counts as done when
 * every command's CMD_STATUS shows "completed" (bit 16) and the TCS reads idle again, or when the TCS's IRQ_STATUS bit is set anyway.
 * If after 100 ms all commands are "issued" (bit 8) but none reports completion, the request is reported as sent but unconfirmed
 * (returned as 0, flagged through boston_rpmh_last_request) so a missing completion status alone does not abort a bring-up.
 */
#include <kern/clock.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <sys/errno.h>
#include <sys/systm.h>
#include <string.h>
#include <IOKit/IOLocks.h>
#include "BostonRpmhVote.h"

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void IODelay(unsigned microseconds);

#define CMD_DB_PHYS     0x80860000UL    /* reserved-memory aop_cmd_db_region@80860000 */
#define CMD_DB_SIZE     0x20000UL
#define RSC_PHYS        0x17a20000UL    /* apps_rsc drv-2 (qcom,drv-id 2) */
#define RSC_SIZE        0x10000UL
#define RSC_TCS_BLOCK   0xd00u          /* qcom,tcs-offset */
#define RSC_TCS_STRIDE  672u
#define RSC_TCS         2u              /* TCS 0 = BostonTouch.c, TCS 1 = BostonAdsp.cpp */
#define IRQ_STATUS      0x04u           /* one bit per TCS, relative to the TCS block */
#define IRQ_CLEAR       0x08u
#define CONTROL_AMC_ENABLE  (1u << 16)
#define CONTROL_AMC_TRIGGER (1u << 24)
#define MSGID_WRITE_4_RESP  (8u | (1u << 8) | (1u << 16))   /* 4-byte payload, response requested, write */
#define CMD_STATUS_ISSUED   (1u << 8)
#define CMD_STATUS_COMPL    (1u << 16)

#define VRM_VOLTAGE     0u      /* a VRM resource's registers relative to its cmd-db address: millivolts */
#define VRM_ENABLE      4u
#define VRM_MODE        8u
#define VRM_MODE_PMIC5_LDO_HPM 7u

struct rsc_layout {
	uint32_t cmd_stride, wait_for_cmpl, control, status, cmd_enable, cmd_msgid, cmd_addr, cmd_data, cmd_status;
};
static const struct rsc_layout layout_v2 = { 20, 0x10, 0x14, 0x18, 0x1c, 0x30, 0x34, 0x38, 0x3c };
static const struct rsc_layout layout_v3 = { 24, 0x20, 0x24, 0x28, 0x2c, 0x34, 0x38, 0x3c, 0x40 };

static vm_offset_t rsc_va, cmd_db_va;
static IOLock *vote_lock;
static uint32_t last_status[3];
static bool last_confirmed;

struct rail {
	char name[8];
	uint32_t address;
	uint32_t mv[BOSTON_RPMH_CLIENTS];
	bool hpm[BOSTON_RPMH_CLIENTS];
	unsigned owners;                /* bit per client */
	uint32_t sent_mv;               /* what RPMh holds from us (0 = enable 0 or never sent) */
	bool sent_hpm, sent_on;
};
#define MAX_RAILS 8
static struct rail rails[MAX_RAILS];

static inline uint32_t
rd(vm_offset_t a)
{
	return *(volatile uint32_t *)a;
}

static inline void
wr(vm_offset_t a, uint32_t v)
{
	*(volatile uint32_t *)a = v;
	__asm__ volatile ("dsb sy" ::: "memory");
}

static uint64_t
now_us(void)
{
	uint64_t ns;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000u;
}

static IOLock *
lock_get(void)
{
	IOLock *lock = __atomic_load_n(&vote_lock, __ATOMIC_ACQUIRE);
	if (!lock) {
		IOLock *candidate = IOLockAlloc();
		if (!candidate) return NULL;
		if (__atomic_compare_exchange_n(&vote_lock, &lock, candidate, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) lock = candidate;
		else IOLockFree(candidate);
	}
	return lock;
}

static bool
map_all(void)
{
	if (!rsc_va) rsc_va = ml_io_map(RSC_PHYS, RSC_SIZE);
	if (!cmd_db_va) cmd_db_va = ml_io_map(CMD_DB_PHYS, CMD_DB_SIZE);
	return rsc_va && cmd_db_va;
}

static const struct rsc_layout *
layout(void)
{
	/* RSC_DRV_ID at the DRV base: major version in bits 23:16; 3.x moved the per-TCS registers. */
	return ((rd(rsc_va) >> 16) & 0xffu) >= 3 ? &layout_v3 : &layout_v2;
}

static vm_offset_t
tcs_reg(uint32_t reg)
{
	return rsc_va + RSC_TCS_BLOCK + RSC_TCS_STRIDE * RSC_TCS + reg;
}

/* ---- cmd-db (BostonSurvey.c's walk) ---------------------------------------------------------------------------------------- */

struct cmd_db_slave { uint16_t id, header_offset, data_offset, count, version, reserved[3]; };
struct cmd_db_header { uint32_t version; uint8_t magic[4]; struct cmd_db_slave slave[8]; uint32_t checksum, reserved; uint8_t data[]; };
struct cmd_db_entry { char id[8]; uint32_t priority[2]; uint32_t address; uint16_t length, offset; };

static uint32_t
cmd_db_lookup(const char *name)
{
	const struct cmd_db_header *db = (const struct cmd_db_header *)cmd_db_va;
	char id[8] = { 0 };

	if (!cmd_db_va || db->magic[0] != 0xdb || db->magic[1] != 0x30 || db->magic[2] != 0x03 || db->magic[3] != 0x0c) return 0;
	strlcpy(id, name, sizeof(id));
	for (unsigned s = 0; s < 8; s++) {
		const struct cmd_db_slave *slave = &db->slave[s];
		if (slave->id == 0 || slave->count > 512) continue;
		const struct cmd_db_entry *entry = (const struct cmd_db_entry *)(db->data + slave->header_offset);
		for (unsigned i = 0; i < slave->count; i++) {
			if (memcmp(entry[i].id, id, sizeof(id)) == 0) return entry[i].address;
		}
	}
	return 0;
}

uint32_t
boston_rpmh_address(const char *name)
{
	if (!name || !map_all()) return 0;
	return cmd_db_lookup(name);
}

/* ---- one active request in TCS 2 ------------------------------------------------------------------------------------------- */

static int
tcs_send(const uint32_t *address, const uint32_t *data, unsigned count)
{
	const struct rsc_layout *l = layout();
	const uint32_t bit = 1u << RSC_TCS, mask = (1u << count) - 1u;
	uint64_t deadline = now_us() + 20000u;
	uint32_t control;
	bool done = false, issued = false;
	int rc = 0;

	if (count == 0 || count > 3) return -EINVAL;
	while (rd(tcs_reg(l->status)) == 0) {           /* 0 = busy */
		if (now_us() > deadline) {
			printf("boston rpmh: TCS %u stays busy (status 0, control %#x)\n", RSC_TCS, rd(tcs_reg(l->control)));
			return -EBUSY;
		}
		IODelay(50);
	}
	control = rd(tcs_reg(l->control));
	wr(tcs_reg(l->control), control & ~CONTROL_AMC_TRIGGER);
	wr(tcs_reg(l->control), control & ~(CONTROL_AMC_TRIGGER | CONTROL_AMC_ENABLE));
	wr(tcs_reg(l->cmd_enable), 0);
	wr(rsc_va + RSC_TCS_BLOCK + IRQ_CLEAR, bit);
	for (unsigned i = 0; i < count; i++) {
		const uint32_t cmd = l->cmd_stride * i;
		wr(tcs_reg(cmd + l->cmd_msgid), MSGID_WRITE_4_RESP);
		wr(tcs_reg(cmd + l->cmd_addr), address[i]);
		wr(tcs_reg(cmd + l->cmd_data), data[i]);
	}
	wr(tcs_reg(l->wait_for_cmpl), mask);
	wr(tcs_reg(l->cmd_enable), mask);
	wr(tcs_reg(l->control), CONTROL_AMC_ENABLE);
	wr(tcs_reg(l->control), CONTROL_AMC_ENABLE | CONTROL_AMC_TRIGGER);

	IODelay(20);
	deadline = now_us() + 100000u;
	for (;;) {
		bool all_compl = true, all_issued = true;
		for (unsigned i = 0; i < count; i++) {
			const uint32_t s = rd(tcs_reg(l->cmd_stride * i + l->cmd_status));
			last_status[i] = s;
			all_compl = all_compl && (s & CMD_STATUS_COMPL);
			all_issued = all_issued && (s & CMD_STATUS_ISSUED);
		}
		issued = all_issued;
		if ((all_compl && rd(tcs_reg(l->status)) != 0) || (rd(rsc_va + RSC_TCS_BLOCK + IRQ_STATUS) & bit)) {
			done = true;
			break;
		}
		if (now_us() > deadline) break;
		IODelay(50);
	}
	for (unsigned i = count; i < 3; i++) last_status[i] = 0;
	last_confirmed = done;
	if (!done) {
		printf("boston rpmh: TCS %u request not confirmed after 100 ms: status %#x, cmd status %#x %#x %#x%s\n", RSC_TCS,
		    rd(tcs_reg(l->status)), last_status[0], last_status[1], last_status[2],
		    issued ? " (all issued: treated as sent)" : "");
		rc = issued ? 0 : -ETIMEDOUT;
	}
	control = rd(tcs_reg(l->control));
	wr(tcs_reg(l->control), control & ~CONTROL_AMC_TRIGGER);
	wr(tcs_reg(l->control), 0);
	wr(tcs_reg(l->cmd_enable), 0);
	wr(tcs_reg(l->wait_for_cmpl), 0);
	wr(rsc_va + RSC_TCS_BLOCK + IRQ_CLEAR, bit);
	return rc;
}

/* ---- the vote table ---------------------------------------------------------------------------------------------------------- */

static struct rail *
rail_find(const char *name, bool create)
{
	char id[8] = { 0 };
	strlcpy(id, name, sizeof(id));
	for (unsigned i = 0; i < MAX_RAILS; i++) {
		if (rails[i].name[0] && memcmp(rails[i].name, id, sizeof(id)) == 0) return &rails[i];
	}
	if (!create) return NULL;
	for (unsigned i = 0; i < MAX_RAILS; i++) {
		if (!rails[i].name[0]) {
			memset(&rails[i], 0, sizeof(rails[i]));
			memcpy(rails[i].name, id, sizeof(id));
			return &rails[i];
		}
	}
	return NULL;
}

/* Sends what the owners now want, if it differs from what RPMh holds. */
static int
rail_apply(struct rail *r, unsigned owners)
{
	uint32_t mv = 0, address[3], data[3];
	bool hpm = false;
	unsigned n = 0;
	int rc;

	for (unsigned c = 0; c < BOSTON_RPMH_CLIENTS; c++) {
		if (!(owners & (1u << c))) continue;
		if (r->mv[c] > mv) mv = r->mv[c];
		hpm = hpm || r->hpm[c];
	}
	if (!owners) {
		if (!r->sent_on) return 0;
		address[n] = r->address + VRM_ENABLE;
		data[n++] = 0;
	} else {
		if (!r->sent_on || mv != r->sent_mv) {
			address[n] = r->address + VRM_VOLTAGE;
			data[n++] = mv;
		}
		if (hpm && (!r->sent_on || !r->sent_hpm)) {
			address[n] = r->address + VRM_MODE;
			data[n++] = VRM_MODE_PMIC5_LDO_HPM;
		}
		if (!r->sent_on) {
			address[n] = r->address + VRM_ENABLE;
			data[n++] = 1;
		}
		if (!n) return 0;
	}
	rc = tcs_send(address, data, n);
	printf("boston rpmh: %s (%#x) -> %s %u mV%s, owners %#x: %d%s\n", r->name, r->address, owners ? "on" : "off", owners ? mv : r->sent_mv,
	    owners && hpm ? " HPM" : "", owners, rc, rc == 0 && !last_confirmed ? " (unconfirmed)" : "");
	if (rc == 0) {
		if (owners) {
			r->sent_on = true;
			r->sent_mv = mv;
			r->sent_hpm = r->sent_hpm || hpm;
		} else {
			r->sent_on = false;
		}
	}
	return rc;
}

int
boston_rpmh_vrm_vote(unsigned client, const char *name, uint32_t millivolts, bool hpm)
{
	IOLock *lock = lock_get();
	struct rail *r;
	int rc;

	if (client >= BOSTON_RPMH_CLIENTS || !name || millivolts == 0 || millivolts > 4000) return -EINVAL;
	if (!lock) return -ENOMEM;
	if (!map_all()) return -ENOMEM;
	IOLockLock(lock);
	r = rail_find(name, true);
	if (!r) {
		IOLockUnlock(lock);
		return -ENOSPC;
	}
	if (!r->address) {
		const uint32_t address = cmd_db_lookup(name);
		if (address == 0 || ((address >> 16) & 0xfu) != 4u) {   /* VRM resources live in slave 4 */
			printf("boston rpmh: no VRM resource \"%s\" in cmd-db (address %#x)\n", name, address);
			memset(r, 0, sizeof(*r));
			IOLockUnlock(lock);
			return -ENOENT;
		}
		r->address = address;
	}
	const uint32_t old_mv = r->mv[client];
	const bool old_hpm = r->hpm[client];
	r->mv[client] = millivolts;
	r->hpm[client] = hpm;
	rc = rail_apply(r, r->owners | (1u << client));
	if (rc == 0) {
		r->owners |= 1u << client;
	} else {
		r->mv[client] = old_mv;
		r->hpm[client] = old_hpm;
	}
	IOLockUnlock(lock);
	return rc;
}

int
boston_rpmh_vrm_unvote(unsigned client, const char *name)
{
	IOLock *lock = lock_get();
	struct rail *r;
	int rc;

	if (client >= BOSTON_RPMH_CLIENTS || !name) return -EINVAL;
	if (!lock) return -ENOMEM;
	IOLockLock(lock);
	r = rail_find(name, false);
	if (!r || !(r->owners & (1u << client))) {
		IOLockUnlock(lock);
		return 0;
	}
	rc = rail_apply(r, r->owners & ~(1u << client));
	if (rc == 0) {
		r->owners &= ~(1u << client);
		r->mv[client] = 0;
		r->hpm[client] = false;
	}
	IOLockUnlock(lock);
	return rc;
}

unsigned
boston_rpmh_vrm_owners(const char *name)
{
	IOLock *lock = lock_get();
	unsigned owners = 0;

	if (!lock || !name) return 0;
	IOLockLock(lock);
	const struct rail *r = rail_find(name, false);
	if (r) owners = r->owners;
	IOLockUnlock(lock);
	return owners;
}

void
boston_rpmh_tcs_state(uint32_t *drv_id, uint32_t *control, uint32_t *status, uint32_t *cmd_enable)
{
	if (!map_all()) {
		*drv_id = *control = *status = *cmd_enable = 0;
		return;
	}
	const struct rsc_layout *l = layout();
	*drv_id = rd(rsc_va);
	*control = rd(tcs_reg(l->control));
	*status = rd(tcs_reg(l->status));
	*cmd_enable = rd(tcs_reg(l->cmd_enable));
}

void
boston_rpmh_last_request(uint32_t status[3], bool *confirmed)
{
	for (unsigned i = 0; i < 3; i++) status[i] = last_status[i];
	*confirmed = last_confirmed;
}
