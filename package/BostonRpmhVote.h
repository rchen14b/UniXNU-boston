/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * BostonRpmhVote.h - boston (SM7435): reference-counted RPMh VRM votes (LDO voltage, mode, enable) from the application
 * processor's RSC (apps_rsc DRV 2 at 0x17a20000, TCS block at +0xd00), sent through active TCS 2.
 *
 * TCS use on boston: TCS 0 is BostonTouch.c's (AVDD), TCS 1 is BostonAdsp.cpp's (cx/mx proxy votes), TCS 2 is this file's
 * (tcs-config <ACTIVE 3> <SLEEP 2> <WAKE 2> <CONTROL 0> <FAST_PATH 1>: TCS 0-2 are the active ones). The table is shared by
 * every radio that needs these rails: the WCN399x's Bluetooth now, its Wi-Fi later (ldob14, ldoe10 and ldoe1 are supplies of both
 * bt_wcn3990 and qcom,icnss in the live DT). RPMh aggregates across DRVs, not inside one, so two clients of the same DRV must
 * share one vote: a rail goes off only when its last client lets go, at the highest voltage any client asked for.
 *
 * Written for boston from the RSC register layout (Linux drivers/soc/qcom/rpmh-rsc.c: facts only) and UniXNU-sheng
 * package/QcomRpmh.c (BSD-2-Clause-Patent, both register layouts), with the cmd-db lookup and request sequence that
 * BostonTouch.c / BostonSurvey.c already run on boston.
 */
#ifndef BOSTON_RPMH_VOTE_H
#define BOSTON_RPMH_VOTE_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

enum {
	BOSTON_RPMH_CLIENT_BT = 0,
	BOSTON_RPMH_CLIENT_WLAN = 1,
	BOSTON_RPMH_CLIENTS = 2,
};

/* Votes name (a cmd-db VRM resource, e.g. "ldob22") on for client at millivolts, in high-power mode when hpm. Idempotent per client:
 * a second call updates that client's request. The request is sent only when the aggregate (on, highest voltage, HPM if any client
 * wants it) changes. Returns 0, or a negative errno (-ENOENT: not in cmd-db or not a VRM, -ETIMEDOUT: the TCS never completed,
 * -EBUSY: TCS 2 stayed busy). On an error the client's vote is not recorded. */
int boston_rpmh_vrm_vote(unsigned client, const char *name, uint32_t millivolts, bool hpm);
/* Drops client's vote; the rail is voted off (enable = 0) when no client is left. 0 if the client had no vote. */
int boston_rpmh_vrm_unvote(unsigned client, const char *name);
/* The RPMh address of a cmd-db resource (0 = none). Read only. */
uint32_t boston_rpmh_address(const char *name);
/* The clients (bit per client) that hold name on, 0 if none or unknown. */
unsigned boston_rpmh_vrm_owners(const char *name);
/* Read only: the RSC's id register and TCS 2's control/status/enable registers, for logs. */
void boston_rpmh_tcs_state(uint32_t *drv_id, uint32_t *control, uint32_t *status, uint32_t *cmd_enable);
/* The last request's per-command status words (CMD_STATUS: bit 8 issued, bit 16 completed) and whether completion was seen. */
void boston_rpmh_last_request(uint32_t status[3], bool *confirmed);

#ifdef __cplusplus
}
#endif
#endif
