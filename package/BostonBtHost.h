/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * BostonBtHost.h - boston Bluetooth milestone 5: hands the WCN3988-class controller (package/BostonBluetooth.cpp brings it up) to
 * iOS 16's own bluetoothd. See package/BostonBtHost.cpp for the design. Used only by BostonBluetooth.cpp (`bt host`,
 * boston-bt=5).
 */
#ifndef BOSTON_BT_HOST_H
#define BOSTON_BT_HOST_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

/* What the host loop needs from the bring-up code. All callbacks run on the calling (stage) thread. */
struct boston_bt_host_link {
	void *context;
	/* Powers the controller up to the point bluetoothd takes over: firmware + NVM downloaded, HCI_Reset done, BD address set and
	 * read back; the UART stays open in FIFO mode with RTS/CTS at *baud. 0, or a negative errno with everything powered down
	 * again. firmware receives a short label for kern.qbt_firmware / BlueTool's reply. */
	int (*power_on)(void *context, char *firmware, size_t size, uint32_t *baud);
	/* Off pulse, engine closed, pins restored, rail votes dropped, clocks off (idempotent). */
	void (*power_off)(void *context);
	bool (*aborted)(void *context);         /* `bt off`: leave the loop, power down */
	void (*note)(void *context, const char *line);  /* one bt.log line */
	void (*phase)(void *context, const char *text); /* the `bt` status phase (short) */
	uint8_t address[6];                     /* the controller's BD address, most significant octet first */
	uint32_t speed;                         /* the line speed asked for: 115200, or 3000000 with boston-bt-3m=1 */
};

/* Runs until link->aborted(): registers the UART.SK transport once (drivers/QcaBluetooth src/qbt_transport.c: kernel control
 * com.apple.uart.sk.bluetooth + Skywalk kernel pipe, kern.qbt_power_on / qbt_boot / qbt_firmware), publishes the address
 * properties, brings the controller up at once (and again on every power request from BlueTool or a UART.SK connect), and moves
 * H4 packets between the UART and bluetoothd's session. Returns 0 or a negative errno; writes a one-line result. */
int boston_bt_host_run(const struct boston_bt_host_link *link, char *result, size_t size);

/* A short state phrase for the `bt` status line (any thread; counters may be a moment old). */
void boston_bt_host_status(char *out, size_t size);

#ifdef __cplusplus
}
#endif
#endif
