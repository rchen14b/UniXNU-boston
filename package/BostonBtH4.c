/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * BostonBtH4.c - see BostonBtH4.h. Written from the H4 packet formats of the Bluetooth Core specification (Vol 4 Part A, and the
 * HCI packet headers of Vol 4 Part E 5.4); no code copied.
 */
#include "BostonBtH4.h"
#include <string.h>

static uint16_t
le16(const uint8_t *p)
{
	return (uint16_t)(p[0] | (p[1] << 8));
}

int
boston_bt_h4_packet(const uint8_t *b, size_t n, enum boston_bt_h4_dir dir)
{
	size_t header, length;

	if (!n) return 0;
	switch (b[0]) {
	case 0x01:      /* command: opcode, parameter length u8 */
		if (dir != BOSTON_BT_H4_FROM_HOST) return -1;
		header = 3;
		if (n < 1 + header) return 0;
		length = b[3];
		break;
	case 0x02:      /* ACL: handle + flags, data length u16 */
		header = 4;
		if (n < 1 + header) return 0;
		length = le16(b + 3);
		break;
	case 0x03:      /* SCO: handle + flags, data length u8 */
		header = 3;
		if (n < 1 + header) return 0;
		length = b[3];
		break;
	case 0x04:      /* event: code, parameter length u8 */
		if (dir != BOSTON_BT_H4_TO_HOST) return -1;
		header = 2;
		if (n < 1 + header) return 0;
		length = b[2];
		break;
	case 0x05:      /* ISO: handle + flags, data length u14 */
		header = 4;
		if (n < 1 + header) return 0;
		length = le16(b + 3) & 0x3fffu;
		break;
	default:
		return -1;
	}
	if (1 + header + length > BOSTON_BT_H4_MAX_PACKET) return -1;
	return n >= 1 + header + length ? (int)(1 + header + length) : 0;
}

static void
count_packet(struct boston_bt_h4_counts *c, uint8_t indicator)
{
	if (indicator < sizeof(c->packets) / sizeof(c->packets[0])) c->packets[indicator]++;
}

/* ---- controller -> host ---------------------------------------------------------------------------------------------------- */

void
boston_bt_h4_rx_reset(struct boston_bt_h4_rx *rx)
{
	rx->len = rx->left = 0;
	rx->drop = false;
}

uint8_t *
boston_bt_h4_rx_tail(struct boston_bt_h4_rx *rx, size_t *room)
{
	*room = sizeof(rx->buf) - rx->len;
	return rx->buf + rx->len;
}

void
boston_bt_h4_rx_commit(struct boston_bt_h4_rx *rx, size_t n)
{
	const size_t room = sizeof(rx->buf) - rx->len;
	rx->len += (uint32_t)(n < room ? n : room);
}

static void
rx_take(struct boston_bt_h4_rx *rx, uint32_t n)
{
	memmove(rx->buf, rx->buf + n, rx->len - n);
	rx->len -= n;
}

bool
boston_bt_h4_rx_drain(struct boston_bt_h4_rx *rx, bool session, boston_bt_h4_deliver deliver, void *context)
{
	while (rx->len) {
		if (!rx->left) {
			/* At a packet start: is the packet complete, and does it go to a session or nowhere? */
			const int n = boston_bt_h4_packet(rx->buf, rx->len, BOSTON_BT_H4_TO_HOST);
			if (n < 0) {
				rx->counts.resync_bytes++;
				rx_take(rx, 1);
				continue;
			}
			if (!n) {
				/* A packet that cannot complete in the buffer is a framing error (its header was checked against the maximum). */
				if (rx->len >= sizeof(rx->buf)) {
					rx->counts.resync_bytes++;
					rx_take(rx, 1);
					continue;
				}
				return false;
			}
			count_packet(&rx->counts, rx->buf[0]);
			rx->left = (uint32_t)n;
			rx->drop = !session;
			if (rx->drop) rx->counts.dropped_packets++;
		}
		const uint32_t offer = rx->left < rx->len ? rx->left : rx->len;
		const uint32_t taken = rx->drop ? offer : deliver(context, rx->buf, offer);
		if (!taken) {
			rx->counts.blocked++;
			return true;
		}
		rx_take(rx, taken > offer ? offer : taken);
		rx->left -= taken > offer ? offer : taken;
	}
	return false;
}

void
boston_bt_h4_rx_session_end(struct boston_bt_h4_rx *rx)
{
	if (rx->left && !rx->drop) {
		rx->drop = true;
		rx->counts.dropped_packets++;
	}
}

/* ---- host -> controller ---------------------------------------------------------------------------------------------------- */

void
boston_bt_h4_tx_reset(struct boston_bt_h4_tx *tx)
{
	tx->len = 0;
}

uint8_t *
boston_bt_h4_tx_tail(struct boston_bt_h4_tx *tx, size_t *room)
{
	*room = sizeof(tx->buf) - tx->len;
	return tx->buf + tx->len;
}

void
boston_bt_h4_tx_commit(struct boston_bt_h4_tx *tx, size_t n)
{
	const size_t room = sizeof(tx->buf) - tx->len;
	tx->len += (uint32_t)(n < room ? n : room);
}

void
boston_bt_h4_tx_consume(struct boston_bt_h4_tx *tx, size_t n)
{
	if (n > tx->len) n = tx->len;
	memmove(tx->buf, tx->buf + n, tx->len - n);
	tx->len -= (uint32_t)n;
}

size_t
boston_bt_h4_tx_ready(struct boston_bt_h4_tx *tx, size_t max)
{
	size_t at = 0;

	/* Skip bytes that cannot start a packet (bluetoothd writes whole packets, so this only happens after a fault). */
	while (tx->len && boston_bt_h4_packet(tx->buf, tx->len, BOSTON_BT_H4_FROM_HOST) < 0) {
		tx->counts.resync_bytes++;
		boston_bt_h4_tx_consume(tx, 1);
	}
	while (at < tx->len) {
		const int n = boston_bt_h4_packet(tx->buf + at, tx->len - at, BOSTON_BT_H4_FROM_HOST);
		if (n <= 0) break;      /* incomplete, or a bad byte after whole packets: it is skipped on the next call */
		if (at && at + (size_t)n > max) break;
		count_packet(&tx->counts, tx->buf[at]);
		at += (size_t)n;
	}
	/* A buffer full of one unfinished packet cannot complete: drop it rather than stall the session forever. */
	if (!at && tx->len >= sizeof(tx->buf)) {
		tx->counts.partial_dropped++;
		tx->len = 0;
	}
	return at;
}

void
boston_bt_h4_tx_session_end(struct boston_bt_h4_tx *tx)
{
	size_t whole = 0;
	while (whole < tx->len) {
		const int n = boston_bt_h4_packet(tx->buf + whole, tx->len - whole, BOSTON_BT_H4_FROM_HOST);
		if (n <= 0) break;
		whole += (size_t)n;
	}
	if (whole < tx->len) {
		tx->counts.partial_dropped++;
		tx->len = (uint32_t)whole;
	}
}
