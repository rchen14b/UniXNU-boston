/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * BostonGeniUart.h - boston's Bluetooth UART: QUPv3 wrapper 1 SE5 (live DT qcom,qup_uart@a94000, alias hsuart0, pins
 * qupv3_se11_4uart: gpio14 CTS, 15 RTS, 16 TX, 17 RX), wired to the WCN399x. Polled GENI FIFO mode only: no SE DMA, so no SMMU
 * stream (SID 0x403) and no interrupt (SPI 0x166) are needed.
 *
 * From package/RuanGeniUart.h (ruan port; itself filipnavara/UniXNU-asteroids 9f07af3 package/AsteroidsGeniUart.h,
 * BSD-2-Clause-Patent): the GCC addresses (vote 0x62008, SE5 RCG 0x28618, branch 0x28610, post divider 0x28744, GPLL0 vote
 * 0x62018, from gcc-parrot.c) and the RCG M/N sequence. The GENI register map and the FIFO-mode UART sequence are written from the
 * facts of Linux qcom-geni-se.c / qcom_geni_serial.c (no code copied).
 */
#ifndef BOSTON_GENI_UART_H
#define BOSTON_GENI_UART_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define BOSTON_BT_UART_PHYS     0x00a94000UL    /* qcom,qup_uart@a94000 reg <0xa94000 0x4000> */
#define BOSTON_QUP1_PHYS        0x00ac0000UL    /* qcom,qupv3_1_geni_se@ac0000: QUP_HW_VER at +4 */
#define BOSTON_GCC_PHYS         0x00100000UL

enum boston_bt_flow {
	BOSTON_BT_FLOW_AUTO = 0,        /* CTS honoured, RTS driven by the RX FIFO (Linux CRTSCTS) */
	BOSTON_BT_FLOW_OFF_RTS_OFF = 1, /* CTS ignored, RTS held "not ready" (hci_qca while it sends the power pulses) */
	BOSTON_BT_FLOW_OFF_RTS_ON = 2,  /* CTS ignored, RTS held "ready" (diagnostic) */
};

struct boston_bt_clock_state {
	uint32_t vote;                  /* GCC 0x62008: wrap1 core_2x 18, core 19, m_ahb 20, s_ahb 21, s0..s5 22..27 */
	uint32_t gpll0_mode, gpll0_vote;
	uint32_t se_cbcr, m_ahb_cbcr, s_ahb_cbcr;       /* bit 31 = clock off */
	uint32_t rcg_cmd, rcg_cfg, rcg_m, rcg_n, rcg_d, rcg_dfsr, post_div;
	uint32_t dfs_cfg[8], dfs_m[8], dfs_n[8], dfs_hz[8];    /* filled when DFS is on (rcg_dfsr bit 0) */
	bool clocked;                   /* SE5's branch and both AHB branches run: the SE's registers can be read */
};

struct boston_bt_se_state {
	uint32_t fw_rev, s_fw_rev, if_disable, status, hw_param0, hw_param1, qup_version;
	uint32_t clk_sel, m_clk_cfg, s_clk_cfg, dma_mode, ios, se_irq_en, tx_trans_cfg, manual_rfr, loopback;
};

struct boston_bt_uart_stats {
	uint32_t tx_bytes, rx_bytes, line_errors, rx_overruns, tx_timeouts, cancels, aborts;
	uint32_t last_m_irq, last_s_irq;
};

bool boston_bt_geni_map(void);
/* Read only. The SE's own registers are read only when state->clocked. */
void boston_bt_geni_clock_state(struct boston_bt_clock_state *state);
bool boston_bt_geni_se_state(struct boston_bt_se_state *state);
/* Votes GPLL0, wrapper 1's core/AHB clocks and SE5, and picks a 7.3728 MHz-family source for the SE (a DFS level when the RCG is
 * in DFS mode, else the RCG's own M/N). *se_hz = the engine's input clock. Undone by boston_bt_geni_clocks_off. */
int boston_bt_geni_clocks_on(uint32_t *se_hz);
void boston_bt_geni_clocks_off(void);
bool boston_bt_geni_clocks_are_on(void);
/* -1 = manual RCG, else the DFS level in use; the oversampling (16 or 32) chosen from the QUP version. */
int boston_bt_geni_dfs_level(void);
unsigned boston_bt_geni_oversampling(void);

/* (Re)initialises the engine in FIFO mode, 8N1 at baud, with flow, loopback (TX->RX, RTS->CTS inside the SE) if asked, and starts
 * the receiver. Fails (-ENXIO) unless the SE's firmware protocol is UART and its FIFO interface is enabled. */
int boston_bt_geni_open(uint32_t baud, enum boston_bt_flow flow, bool loopback);
/* Baud/flow change: waits for the transmitter, stops and restarts the receiver around the change. */
int boston_bt_geni_reconfigure(uint32_t baud, enum boston_bt_flow flow);
/* Baud/flow change that may need another SE clock (3000000 x 16 = 48 MHz, 3200000 x 16 = 51.2 MHz, from GPLL0 even with the manual
 * RCG; a DFS level instead when the RCG is in DFS mode and one divides exactly). The receiver is stopped and restarted around it;
 * clocks_off undoes the RCG change as it undoes the first one. -EINVAL when no clock fits. */
int boston_bt_geni_set_rate(uint32_t baud, enum boston_bt_flow flow);
/* The engine's input clock now (0 when the clocks are off). */
uint32_t boston_bt_geni_se_hz(void);
/* Sends n bytes and waits (at most timeout_ms) until the engine reports the command done. -ETIMEDOUT cancels it. */
int boston_bt_geni_write(const uint8_t *bytes, size_t n, unsigned timeout_ms);
/* Drains what the RX FIFO holds now (never waits); returns the byte count stored (the rest is dropped and counted). */
size_t boston_bt_geni_read(uint8_t *bytes, size_t capacity);
/* Stops both sequencers, masks the SE's interrupts, ends loopback; the clocks stay as they are. */
void boston_bt_geni_close(void);
bool boston_bt_geni_is_open(void);
/* SE_GENI_IOS: bit 0 = RX line level, bit 1 = CTS line level (1 = deasserted: the controller is not ready). */
uint32_t boston_bt_geni_ios(void);
void boston_bt_geni_stats(struct boston_bt_uart_stats *stats);
/* Milestone 5 (package/BostonBtHost.cpp, optional SPI 0x166 assist): clears every M and S interrupt status bit, so the SE's level
 * interrupt line drops before the caller unmasks it again. Only between transfers (no TX in flight): boston_bt_geni_write waits
 * for M_CMD_DONE in the same registers. Line errors and RX FIFO overruns seen here are counted as boston_bt_geni_read counts them.
 * Returns the M status (high half: bits 31:16 of S) seen, for a storm check; 0 when the engine is closed. Received data stays in
 * the RX FIFO (its watermark bits set again while it is above the watermark). */
uint32_t boston_bt_geni_irq_ack(void);
/* Words in the RX FIFO now (0 when the engine is closed). */
uint32_t boston_bt_geni_rx_words(void);
/* The reason of the last failure, for the log. */
const char *boston_bt_geni_error(void);

#ifdef __cplusplus
}
#endif
#endif
