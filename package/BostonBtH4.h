/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * BostonBtH4.h - H4 (UART HCI transport, Bluetooth Core spec Vol 4 Part A) packet boundaries for boston's Bluetooth host path
 * (milestone 5, package/BostonBtHost.cpp). Pure C over byte buffers: no kernel calls, no allocation, no logging of packet
 * contents (they carry other devices' addresses), so it is built and tested on the host too.
 *
 * Why the kernel looks at boundaries at all: the bytes are passed through unchanged (iOS 16's bluetoothd speaks H4 itself over
 * the UART.SK kernel pipe), but a bluetoothd session can end and a new one start at any time. Toward the controller only whole
 * packets are written, so a session that ends in the middle of a packet never leaves the controller waiting for the rest of it
 * (it would swallow the next session's HCI_Reset as payload). Toward bluetoothd a packet is either delivered whole to the session
 * that was open when it began, or dropped whole, so a new session never starts in the middle of a packet.
 *
 * Packet indicators: 0x01 command (host -> controller), 0x02 ACL, 0x03 SCO, 0x04 event (controller -> host), 0x05 ISO.
 * Header lengths: command 3 (opcode, length u8), ACL 4 (handle, length u16), SCO 3 (handle, length u8), event 2 (code, length
 * u8), ISO 4 (handle, length u16 & 0x3fff).
 */
#ifndef BOSTON_BT_H4_H
#define BOSTON_BT_H4_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define BOSTON_BT_H4_MAX_PACKET 4096u           /* longer announced packets are treated as a framing error */
#define BOSTON_BT_H4_RX_BYTES   (2u * BOSTON_BT_H4_MAX_PACKET)
#define BOSTON_BT_H4_TX_BYTES   (2u * BOSTON_BT_H4_MAX_PACKET)
#define BOSTON_BT_H4_READ_ROOM  1024u           /* free bytes the caller wants before it drains the UART FIFO into the buffer */

enum boston_bt_h4_dir {
	BOSTON_BT_H4_TO_HOST = 0,               /* controller -> host: ACL, SCO, event, ISO */
	BOSTON_BT_H4_FROM_HOST = 1,             /* host -> controller: command, ACL, SCO, ISO */
};

/* The length of the packet at the front of bytes[0..n): > 0 when it is complete, 0 when more bytes are needed, -1 when bytes[0] is
 * not an indicator of that direction or the header announces more than BOSTON_BT_H4_MAX_PACKET bytes. */
int boston_bt_h4_packet(const uint8_t *bytes, size_t n, enum boston_bt_h4_dir dir);

/* Counters (counts only, never contents). by_type index = the indicator (1..5); 0 counts nothing. */
struct boston_bt_h4_counts {
	uint32_t packets[6];
	uint32_t dropped_packets;               /* to host: whole packets dropped because no session was open when they began */
	uint32_t resync_bytes;                  /* bytes skipped because they were not at a packet start */
	uint32_t partial_dropped;               /* from host: an unfinished packet thrown away when its session ended */
	uint32_t blocked;                       /* to host: times the session's FIFO had no room (the UART then holds RFR) */
};

/* Controller -> host. The caller reads the UART into tail space, commits, then drains. */
struct boston_bt_h4_rx {
	uint8_t buf[BOSTON_BT_H4_RX_BYTES];
	uint32_t len;                           /* bytes held, from buf[0] */
	uint32_t left;                          /* bytes of the packet at buf[0] still to hand over (0 = at a packet start) */
	bool drop;                              /* the packet at buf[0] is being dropped, not delivered */
	struct boston_bt_h4_counts counts;
};
void boston_bt_h4_rx_reset(struct boston_bt_h4_rx *rx);
/* Where the next UART bytes go and how many fit. */
uint8_t *boston_bt_h4_rx_tail(struct boston_bt_h4_rx *rx, size_t *room);
void boston_bt_h4_rx_commit(struct boston_bt_h4_rx *rx, size_t n);
/* Hands complete packets to deliver(), which returns how many of the offered bytes it took (0 = no room now). session says
 * whether a bluetoothd session is open; it is looked at only at packet starts. Returns true when deliver() refused bytes (the
 * caller stops reading the UART until the session makes room), false when everything complete was handed over or dropped. */
typedef uint32_t (*boston_bt_h4_deliver)(void *context, const uint8_t *bytes, uint32_t n);
bool boston_bt_h4_rx_drain(struct boston_bt_h4_rx *rx, bool session, boston_bt_h4_deliver deliver, void *context);
/* The session ended (or was replaced): the rest of a packet already partly handed over is dropped, not given to the next one. */
void boston_bt_h4_rx_session_end(struct boston_bt_h4_rx *rx);

/* Host -> controller. The caller appends what the session queued, asks for the whole-packet prefix, writes it, consumes it. */
struct boston_bt_h4_tx {
	uint8_t buf[BOSTON_BT_H4_TX_BYTES];
	uint32_t len;
	struct boston_bt_h4_counts counts;
};
void boston_bt_h4_tx_reset(struct boston_bt_h4_tx *tx);
uint8_t *boston_bt_h4_tx_tail(struct boston_bt_h4_tx *tx, size_t *room);
void boston_bt_h4_tx_commit(struct boston_bt_h4_tx *tx, size_t n);
/* The length of the longest prefix made of whole packets, at most max bytes but always at least the first whole packet. Bytes
 * that are not at a packet start are removed first (counted as resync). 0 when not even one packet is complete. */
size_t boston_bt_h4_tx_ready(struct boston_bt_h4_tx *tx, size_t max);
void boston_bt_h4_tx_consume(struct boston_bt_h4_tx *tx, size_t n);
/* The session ended: an unfinished packet is dropped (counted); whole ones stay (they were the session's last commands). */
void boston_bt_h4_tx_session_end(struct boston_bt_h4_tx *tx);

#ifdef __cplusplus
}
#endif
#endif
