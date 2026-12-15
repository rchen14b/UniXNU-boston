/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * BostonGeniUart.c - boston's Bluetooth UART on QUPv3 wrapper 1 SE5, polled GENI FIFO mode (see BostonGeniUart.h).
 *
 * Provenance: the GCC part (vote bits, RCG M/N sequence for the 7.3728 MHz source, claim-and-restore of the shared vote register)
 * is package/RuanGeniUart.c of the ruan port (from filipnavara/UniXNU-asteroids 9f07af3 package/AsteroidsGeniUart.c, itself
 * UniXNU-sm8550-common Sm8550GeniUart.c; BSD-2-Clause-Patent), changed for boston: DFS-aware (Linux keeps the QUP RCGs in DFS mode
 * and picks a perf level through SE_GENI_CLK_SEL; this does the same when the boot loader left DFS on, and only falls back to the
 * manual M/N when no level fits), and every change it makes is undone by boston_bt_geni_clocks_off. The FIFO-mode engine (packing,
 * sequencer commands, stale counter, RFR watermark, cancel/abort) is written from the register facts of Linux qcom-geni-se.c and
 * qcom_geni_serial.c; no Linux code is copied.
 */
#include <kern/clock.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <sys/errno.h>
#include <sys/systm.h>
#include <string.h>
#include <IOKit/IOLocks.h>
#include "BostonGeniUart.h"

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void IODelay(unsigned microseconds);
extern void IOSleep(unsigned milliseconds);

/* ---- GCC (gcc-parrot.c, through RuanGeniUart.h) ---- */
#define GCC_SIZE                0x80000UL
#define GCC_GPLL0_MODE          0x00000u        /* bit 31 = locked */
#define GCC_QUP_VOTE            0x62008u
#define GCC_GPLL0_VOTE          0x62018u        /* bit 0 = the application processor's vote */
#define GCC_QUP1_M_AHB_CBCR     0x28004u
#define GCC_QUP1_S_AHB_CBCR     0x28008u
#define GCC_QUP1_S5_CBCR        0x28610u
#define GCC_QUP1_S5_RCG         0x28618u        /* cmd; cfg +4, M +8, N +0xc, D +0x10, DFSR +0x14 */
#define GCC_QUP1_S5_DIV         0x28744u        /* read-only post divider, bits 3:0 = divider - 1 */
#define RCG_DFSR                0x14u
#define RCG_PERF_CFG(l)         (0x1cu + 4u * (l))
#define RCG_PERF_M(l)           (0x5cu + 4u * (l))
#define RCG_PERF_N(l)           (0x9cu + 4u * (l))
#define CLK_OFF                 (1u << 31)
#define VOTE_BUS                (0xfu << 18)    /* wrap1 core_2x, core, m_ahb, s_ahb */
#define VOTE_SE5                (1u << 27)
#define VOTE_OTHER_SES          (0x1fu << 22)   /* SE0..SE4 of wrapper 1 */
#define SRC_HZ_XO               19200000u
#define SRC_HZ_GPLL0            600000000u
#define SRC_HZ_GPLL0_EVEN       300000000u
#define TARGET_HZ               7372800u        /* 115200 x 16 x 4, 2400 x 16 x 192 */

/* The SE clocks the manual RCG makes from GPLL0 even (300 MHz) x M / N (RuanGeniUart.c's table: gcc-parrot's 7.3728 and 48 MHz
 * entries, and 51.2 MHz as asteroids runs its WCN6750; all under the 75 MHz low-corner limit, so no CX vote is needed). */
static const struct {
	uint32_t hz;
	uint16_t m, n;
} manual_rates[] = {
	{TARGET_HZ, 384, 15625},        /* 2400 .. 921600 baud x 16 */
	{48000000u, 4, 25},             /* 3000000 x 16 (also 1000000, 1500000) */
	{51200000u, 64, 375},           /* 3200000 x 16 */
};

/* ---- GENI serial engine ---- */
#define SE_SIZE                 0x4000UL
#define GENI_FORCE_DEFAULT      0x020u
#define GENI_OUTPUT_CTRL        0x024u
#define GENI_CGC_CTRL           0x028u
#define GENI_STATUS             0x040u
#define GENI_SER_M_CLK_CFG      0x048u
#define GENI_SER_S_CLK_CFG      0x04cu
#define GENI_IF_DISABLE_RO      0x064u
#define GENI_FW_REVISION_RO     0x068u
#define GENI_FW_S_REVISION_RO   0x06cu
#define GENI_CLK_SEL            0x07cu
#define UART_LOOPBACK_CFG       0x22cu
#define GENI_BYTE_GRAN          0x254u
#define GENI_DMA_MODE_EN        0x258u
#define UART_TX_TRANS_CFG       0x25cu
#define GENI_TX_PACKING_CFG0    0x260u
#define GENI_TX_PACKING_CFG1    0x264u
#define UART_TX_WORD_LEN        0x268u
#define UART_TX_STOP_BIT_LEN    0x26cu
#define UART_TX_TRANS_LEN       0x270u
#define UART_RX_TRANS_CFG       0x280u
#define GENI_RX_PACKING_CFG0    0x284u
#define GENI_RX_PACKING_CFG1    0x288u
#define UART_RX_WORD_LEN        0x28cu
#define UART_RX_STALE_CNT       0x294u
#define UART_TX_PARITY_CFG      0x2a4u
#define UART_RX_PARITY_CFG      0x2a8u
#define UART_MANUAL_RFR         0x2acu
#define GENI_M_CMD0             0x600u
#define GENI_M_CMD_CTRL         0x604u
#define GENI_M_IRQ_STATUS       0x610u
#define GENI_M_IRQ_EN           0x614u
#define GENI_M_IRQ_CLEAR        0x618u
#define GENI_S_CMD0             0x630u
#define GENI_S_CMD_CTRL         0x634u
#define GENI_S_IRQ_STATUS       0x640u
#define GENI_S_IRQ_EN           0x644u
#define GENI_S_IRQ_CLEAR        0x648u
#define GENI_TX_FIFO            0x700u
#define GENI_RX_FIFO            0x780u
#define GENI_TX_FIFO_STATUS     0x800u
#define GENI_RX_FIFO_STATUS     0x804u
#define GENI_TX_WATERMARK       0x80cu
#define GENI_RX_WATERMARK       0x810u
#define GENI_RX_RFR_WATERMARK   0x814u
#define GENI_IOS                0x908u
#define SE_DMA_TX_IRQ_CLR       0xc44u
#define SE_DMA_RX_IRQ_CLR       0xd44u
#define SE_GSI_EVENT_EN         0xe18u
#define SE_IRQ_EN               0xe1cu
#define SE_HW_PARAM_0           0xe24u
#define SE_HW_PARAM_1           0xe28u
#define SE_DMA_GENERAL_CFG      0xe30u
#define QUP_HW_VER              0x4u            /* in the wrapper */

#define STATUS_M_ACTIVE         (1u << 0)
#define STATUS_S_ACTIVE         (1u << 12)
#define CTRL_ABORT              (1u << 1)
#define CTRL_CANCEL             (1u << 2)
#define M_CMD_DONE              (1u << 0)
#define M_CMD_OVERRUN           (1u << 1)
#define M_ILLEGAL_CMD           (1u << 2)
#define M_CMD_FAILURE           (1u << 3)
#define M_CMD_CANCEL            (1u << 4)
#define M_CMD_ABORT             (1u << 5)
#define M_RX_FIFO_WATERMARK     (1u << 26)
#define M_RX_FIFO_LAST          (1u << 27)
#define M_COMMON_EN             (0x7eu | (3u << 22) | (3u << 24) | (3u << 28))
#define S_CMD_CANCEL            (1u << 4)
#define S_CMD_ABORT             (1u << 5)
#define S_LINE_ERRORS           (0xfu << 9)     /* GP IRQ 0-3: parity / framing / break */
#define S_RX_FIFO_WR_ERR        (1u << 25)
#define S_RX_FIFO_WATERMARK     (1u << 26)
#define S_RX_FIFO_LAST          (1u << 27)
#define S_COMMON_EN             (0x3eu | (0x1fu << 9) | (3u << 24))
#define SE_IRQ_EN_ALL           0xfu            /* DMA RX, DMA TX, GENI M, GENI S (as Linux's geni_se_init) */
#define OPCODE_SHIFT            27
#define UART_START_TX           1u
#define UART_START_READ         1u
#define UART_TX_PAR_EN          (1u << 0)
#define UART_CTS_MASK           (1u << 1)       /* set = CTS ignored */
#define UART_RX_PAR_EN          (1u << 3)
#define RFR_MANUAL              (1u << 31)
#define RFR_NOT_READY           (1u << 1)
#define RFR_READY               (1u << 0)
#define PACKING_CFG0            0x4380eu        /* 8-bit words, four per FIFO word, LSB first, both directions */
#define PACKING_CFG1            0xc3e0eu
#define RX_FIFO_WC              0x1ffffffu
#define RX_LAST                 (1u << 31)
#define TX_FIFO_WC              0x0fffffffu
#define CLK_EN                  1u
#define UART_PROTOCOL           2u
#define QUP_VERSION_2_5         0x20050000u

static vm_offset_t gcc, se, wrapper;
static IOLock *gcc_lock;
static const char *last_error = "none";

static struct {
	bool on, gpll0_voted, ahb_forced, dfs_changed, clk_sel_saved;
	uint32_t bus_added, se_added;
	uint32_t dfsr_orig, clk_sel_orig;
	int dfs_level;                  /* -1 = manual */
	uint32_t se_hz, qup_version;
	unsigned oversampling;
} clk = { .dfs_level = -1, .oversampling = 16 };

static struct {
	bool open, loopback;
	uint32_t baud, tx_depth, rx_depth;
	enum boston_bt_flow flow;
	struct boston_bt_uart_stats stats;
} uart;

static inline uint32_t
grd(uint32_t reg)
{
	return *(volatile uint32_t *)(gcc + reg);
}

static inline void
gwr(uint32_t reg, uint32_t value)
{
	*(volatile uint32_t *)(gcc + reg) = value;
	__asm__ volatile ("dsb sy" ::: "memory");
}

static inline uint32_t
srd(uint32_t reg)
{
	return *(volatile uint32_t *)(se + reg);
}

static inline void
swr(uint32_t reg, uint32_t value)
{
	*(volatile uint32_t *)(se + reg) = value;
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
	IOLock *lock = __atomic_load_n(&gcc_lock, __ATOMIC_ACQUIRE);
	if (!lock) {
		IOLock *candidate = IOLockAlloc();
		if (!candidate) return NULL;
		if (__atomic_compare_exchange_n(&gcc_lock, &lock, candidate, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) lock = candidate;
		else IOLockFree(candidate);
	}
	return lock;
}

/* Waits (busy, at most us microseconds) until (register & mask) == value; reader picks the block. */
static bool
wait_bits(uint32_t (*reader)(uint32_t), uint32_t reg, uint32_t mask, uint32_t value, unsigned us)
{
	const uint64_t deadline = now_us() + us;
	for (;;) {
		if ((reader(reg) & mask) == value) return true;
		if (now_us() > deadline) return (reader(reg) & mask) == value;
		IODelay(2);
	}
}

bool
boston_bt_geni_map(void)
{
	if (!gcc) gcc = ml_io_map(BOSTON_GCC_PHYS, GCC_SIZE);
	if (!se) se = ml_io_map(BOSTON_BT_UART_PHYS, SE_SIZE);
	if (!wrapper) wrapper = ml_io_map(BOSTON_QUP1_PHYS, 0x2000);
	return gcc && se && wrapper;
}

const char *
boston_bt_geni_error(void)
{
	return last_error;
}

/* ---- clocks ------------------------------------------------------------------------------------------------------------------ */

static uint32_t
parent_hz(uint32_t source)
{
	switch (source) {   /* gcc_parent_map_0 of the QUP RCGs: XO, GPLL0, GPLL0 even */
	case 0: return SRC_HZ_XO;
	case 1: return SRC_HZ_GPLL0;
	case 6: return SRC_HZ_GPLL0_EVEN;
	default: return 0;
	}
}

/* The rate of an RCG configuration (CFG: hid bits 4:0, source 10:8, mode 13:12; M/N registers as Linux's calc_rate reads them). */
static uint32_t
rcg_hz(uint32_t cfg, uint32_t m_reg, uint32_t n_reg)
{
	uint64_t rate = parent_hz((cfg >> 8) & 7u);
	const uint32_t hid = cfg & 0x1fu, mode = (cfg >> 12) & 3u;

	if (hid) rate = rate * 2u / (hid + 1u);
	if (mode) {
		const uint32_t m = m_reg & 0xffffu, n = ((~n_reg) & 0xffffu) + m;
		if (!n) return 0;
		rate = rate * m / n;
	}
	return (uint32_t)rate;
}

void
boston_bt_geni_clock_state(struct boston_bt_clock_state *s)
{
	memset(s, 0, sizeof(*s));
	if (!boston_bt_geni_map()) return;
	s->vote = grd(GCC_QUP_VOTE);
	s->gpll0_mode = grd(GCC_GPLL0_MODE);
	s->gpll0_vote = grd(GCC_GPLL0_VOTE);
	s->se_cbcr = grd(GCC_QUP1_S5_CBCR);
	s->m_ahb_cbcr = grd(GCC_QUP1_M_AHB_CBCR);
	s->s_ahb_cbcr = grd(GCC_QUP1_S_AHB_CBCR);
	s->rcg_cmd = grd(GCC_QUP1_S5_RCG);
	s->rcg_cfg = grd(GCC_QUP1_S5_RCG + 4);
	s->rcg_m = grd(GCC_QUP1_S5_RCG + 8);
	s->rcg_n = grd(GCC_QUP1_S5_RCG + 12);
	s->rcg_d = grd(GCC_QUP1_S5_RCG + 16);
	s->rcg_dfsr = grd(GCC_QUP1_S5_RCG + RCG_DFSR);
	s->post_div = grd(GCC_QUP1_S5_DIV);
	if (s->rcg_dfsr & 1u) {
		for (unsigned l = 0; l < 8; l++) {
			s->dfs_cfg[l] = grd(GCC_QUP1_S5_RCG + RCG_PERF_CFG(l));
			s->dfs_m[l] = grd(GCC_QUP1_S5_RCG + RCG_PERF_M(l));
			s->dfs_n[l] = grd(GCC_QUP1_S5_RCG + RCG_PERF_N(l));
			s->dfs_hz[l] = rcg_hz(s->dfs_cfg[l], s->dfs_m[l], s->dfs_n[l]);
		}
	}
	s->clocked = !(s->se_cbcr & CLK_OFF) && !(s->m_ahb_cbcr & CLK_OFF) && !(s->s_ahb_cbcr & CLK_OFF);
}

bool
boston_bt_geni_se_state(struct boston_bt_se_state *s)
{
	struct boston_bt_clock_state c;

	memset(s, 0, sizeof(*s));
	boston_bt_geni_clock_state(&c);
	if (!c.clocked) return false;      /* an unclocked QUP read can stall the bus */
	s->fw_rev = srd(GENI_FW_REVISION_RO);
	s->s_fw_rev = srd(GENI_FW_S_REVISION_RO);
	s->if_disable = srd(GENI_IF_DISABLE_RO);
	s->status = srd(GENI_STATUS);
	s->hw_param0 = srd(SE_HW_PARAM_0);
	s->hw_param1 = srd(SE_HW_PARAM_1);
	s->qup_version = *(volatile uint32_t *)(wrapper + QUP_HW_VER);
	s->clk_sel = srd(GENI_CLK_SEL);
	s->m_clk_cfg = srd(GENI_SER_M_CLK_CFG);
	s->s_clk_cfg = srd(GENI_SER_S_CLK_CFG);
	s->dma_mode = srd(GENI_DMA_MODE_EN);
	s->ios = srd(GENI_IOS);
	s->se_irq_en = srd(SE_IRQ_EN);
	s->tx_trans_cfg = srd(UART_TX_TRANS_CFG);
	s->manual_rfr = srd(UART_MANUAL_RFR);
	s->loopback = srd(UART_LOOPBACK_CFG);
	return true;
}

/* The lowest DFS level whose rate (after the post divider) divides into 115200 x 32 and still reaches 2400 baud. */
static int
pick_dfs_level(uint32_t *hz)
{
	const uint32_t post = (grd(GCC_QUP1_S5_DIV) & 0xfu) + 1u;
	int best = -1;
	uint32_t best_hz = 0;

	for (unsigned l = 0; l < 8; l++) {
		const uint32_t rate = rcg_hz(grd(GCC_QUP1_S5_RCG + RCG_PERF_CFG(l)), grd(GCC_QUP1_S5_RCG + RCG_PERF_M(l)),
		    grd(GCC_QUP1_S5_RCG + RCG_PERF_N(l))) / post;
		if (!rate || rate % (115200u * 32u) || rate / (2400u * 16u) > 4095u) continue;
		if (best < 0 || rate < best_hz) {
			best = (int)l;
			best_hz = rate;
		}
	}
	*hz = best_hz;
	return best;
}

/* RuanGeniUart.c's manual M/N from GPLL0 even (300 MHz x m / n), dual-edge mode, divider 1: manual_rates[rate]. */
static int
program_manual_rcg(unsigned rate, uint32_t *hz)
{
	const uint32_t root = GCC_QUP1_S5_RCG, m = manual_rates[rate].m, n = manual_rates[rate].n;

	gwr(root + RCG_DFSR, grd(root + RCG_DFSR) & ~1u);
	if (grd(root + RCG_DFSR) & 1u) {
		last_error = "the SE5 RCG stays in DFS mode";
		return -EIO;
	}
	gwr(root + 8, (grd(root + 8) & ~0xffffu) | m);
	gwr(root + 12, (grd(root + 12) & ~0xffffu) | (~(n - m) & 0xffffu));
	gwr(root + 16, (grd(root + 16) & ~0xffffu) | (~n & 0xffffu));
	gwr(root + 4, (grd(root + 4) & ~(0x1fu | 0x700u | 0x3000u | 0x100000u)) | 1u | (6u << 8) | (2u << 12));
	gwr(root, grd(root) | 1u);
	if (!wait_bits(grd, root, 1u, 0, 1000)) {
		last_error = "the SE5 RCG update never finished";
		return -ETIMEDOUT;
	}
	*hz = manual_rates[rate].hz / ((grd(GCC_QUP1_S5_DIV) & 0xfu) + 1u);
	return 0;
}

bool
boston_bt_geni_clocks_are_on(void)
{
	return clk.on;
}

int
boston_bt_geni_dfs_level(void)
{
	return clk.dfs_level;
}

unsigned
boston_bt_geni_oversampling(void)
{
	return clk.oversampling;
}

int
boston_bt_geni_clocks_on(uint32_t *se_hz)
{
	IOLock *lock = lock_get();
	uint32_t hz = 0, v;
	int rc;

	if (clk.on) {
		*se_hz = clk.se_hz;
		return 0;
	}
	if (!boston_bt_geni_map() || !lock) {
		last_error = "mapping GCC/SE5/QUP1 failed";
		return -ENOMEM;
	}
	IOLockLock(lock);
	if (!(grd(GCC_GPLL0_VOTE) & 1u)) {
		gwr(GCC_GPLL0_VOTE, grd(GCC_GPLL0_VOTE) | 1u);
		clk.gpll0_voted = true;
	}
	IOLockUnlock(lock);
	if (!wait_bits(grd, GCC_GPLL0_MODE, 1u << 31, 1u << 31, 1000)) {
		last_error = "GPLL0 not locked";
		boston_bt_geni_clocks_off();
		return -EIO;
	}

	/* The source: a DFS level if the boot loader left the RCG in DFS mode and one fits, else the manual M/N. */
	clk.dfsr_orig = grd(GCC_QUP1_S5_RCG + RCG_DFSR);
	clk.dfs_level = -1;
	if (clk.dfsr_orig & 1u) clk.dfs_level = pick_dfs_level(&hz);
	if (clk.dfs_level < 0) {
		clk.dfs_changed = (clk.dfsr_orig & 1u) != 0;
		rc = program_manual_rcg(0, &hz);
		if (rc) {
			boston_bt_geni_clocks_off();
			return rc;
		}
	}

	IOLockLock(lock);
	v = grd(GCC_QUP_VOTE);
	clk.bus_added = VOTE_BUS & ~v;
	clk.se_added = VOTE_SE5 & ~v;
	gwr(GCC_QUP_VOTE, v | VOTE_BUS | VOTE_SE5);
	IOLockUnlock(lock);
	clk.on = true;  /* from here clocks_off undoes it */

	bool ahb = wait_bits(grd, GCC_QUP1_M_AHB_CBCR, CLK_OFF, 0, 1000) && wait_bits(grd, GCC_QUP1_S_AHB_CBCR, CLK_OFF, 0, 1000);
	if (!ahb) {
		/* HakiOS's garnet touch (same SoC) enables these two through their own CBCR enable bit; try that once. */
		printf("boston bt uart: m/s AHB still off after the vote (%#x/%#x): enabling their branches directly\n",
		    grd(GCC_QUP1_M_AHB_CBCR), grd(GCC_QUP1_S_AHB_CBCR));
		gwr(GCC_QUP1_M_AHB_CBCR, grd(GCC_QUP1_M_AHB_CBCR) | 1u);
		gwr(GCC_QUP1_S_AHB_CBCR, grd(GCC_QUP1_S_AHB_CBCR) | 1u);
		clk.ahb_forced = true;
		ahb = wait_bits(grd, GCC_QUP1_M_AHB_CBCR, CLK_OFF, 0, 1000) && wait_bits(grd, GCC_QUP1_S_AHB_CBCR, CLK_OFF, 0, 1000);
	}
	if (!ahb || !wait_bits(grd, GCC_QUP1_S5_CBCR, CLK_OFF, 0, 1000)) {
		last_error = !ahb ? "QUP1 m/s AHB branches stay off" : "the SE5 branch stays off";
		printf("boston bt uart: %s (vote %#x m_ahb %#x s_ahb %#x se5 %#x)\n", last_error, grd(GCC_QUP_VOTE), grd(GCC_QUP1_M_AHB_CBCR),
		    grd(GCC_QUP1_S_AHB_CBCR), grd(GCC_QUP1_S5_CBCR));
		boston_bt_geni_clocks_off();
		return -EIO;
	}
	clk.qup_version = *(volatile uint32_t *)(wrapper + QUP_HW_VER);
	clk.oversampling = clk.qup_version >= QUP_VERSION_2_5 ? 16u : 32u;   /* halved from QUP 2.5 on */
	if (clk.dfs_level >= 0) {
		clk.clk_sel_orig = srd(GENI_CLK_SEL);
		clk.clk_sel_saved = true;
		swr(GENI_CLK_SEL, (uint32_t)clk.dfs_level & 0xfu);
	}
	clk.se_hz = hz;
	*se_hz = hz;
	printf("boston bt uart: clocks on: SE5 %u Hz (%s %d), QUP %#x, oversampling %u, added votes %#x, gpll0 vote %s\n", hz,
	    clk.dfs_level >= 0 ? "DFS level" : "manual RCG", clk.dfs_level, clk.qup_version, clk.oversampling, clk.bus_added | clk.se_added,
	    clk.gpll0_voted ? "added" : "already on");
	return 0;
}

void
boston_bt_geni_clocks_off(void)
{
	IOLock *lock = lock_get();

	if (uart.open) boston_bt_geni_close();
	if (clk.on && clk.clk_sel_saved) {      /* SE register: before its clocks go */
		swr(GENI_CLK_SEL, clk.clk_sel_orig);
		clk.clk_sel_saved = false;
	}
	if (!lock) return;
	IOLockLock(lock);
	if (clk.on) {
		uint32_t v = grd(GCC_QUP_VOTE);
		v &= ~clk.se_added;
		if (!(v & VOTE_OTHER_SES)) v &= ~clk.bus_added;   /* another engine voted here keeps the bus */
		gwr(GCC_QUP_VOTE, v);
		clk.bus_added = clk.se_added = 0;
		clk.on = false;
	}
	if (clk.ahb_forced) {
		gwr(GCC_QUP1_M_AHB_CBCR, grd(GCC_QUP1_M_AHB_CBCR) & ~1u);
		gwr(GCC_QUP1_S_AHB_CBCR, grd(GCC_QUP1_S_AHB_CBCR) & ~1u);
		clk.ahb_forced = false;
	}
	if (clk.dfs_changed) {
		gwr(GCC_QUP1_S5_RCG + RCG_DFSR, clk.dfsr_orig);
		clk.dfs_changed = false;
	}
	if (clk.gpll0_voted) {
		gwr(GCC_GPLL0_VOTE, grd(GCC_GPLL0_VOTE) & ~1u);
		clk.gpll0_voted = false;
	}
	IOLockUnlock(lock);
}

/* ---- the engine -------------------------------------------------------------------------------------------------------------- */

static void
drain_rx_discard(void)
{
	for (unsigned guard = 0; guard < 64; guard++) {
		const uint32_t wc = srd(GENI_RX_FIFO_STATUS) & RX_FIFO_WC;
		if (!wc) return;
		for (uint32_t i = 0; i < wc && i < 256; i++) (void)srd(GENI_RX_FIFO);
	}
}

static int
stop_tx(void)
{
	if (!(srd(GENI_STATUS) & STATUS_M_ACTIVE)) return 0;
	uart.stats.cancels++;
	swr(GENI_M_CMD_CTRL, CTRL_CANCEL);
	if (!wait_bits(srd, GENI_M_IRQ_STATUS, M_CMD_CANCEL, M_CMD_CANCEL, 20000)) {
		uart.stats.aborts++;
		swr(GENI_M_CMD_CTRL, CTRL_ABORT);
		(void)wait_bits(srd, GENI_M_IRQ_STATUS, M_CMD_ABORT, M_CMD_ABORT, 20000);
	}
	swr(GENI_M_IRQ_CLEAR, 0xffffffffu);
	return (srd(GENI_STATUS) & STATUS_M_ACTIVE) ? -ETIMEDOUT : 0;
}

static int
stop_rx(void)
{
	uint64_t deadline;

	if (!(srd(GENI_STATUS) & STATUS_S_ACTIVE)) {
		drain_rx_discard();
		return 0;
	}
	uart.stats.cancels++;
	swr(GENI_S_CMD_CTRL, CTRL_CANCEL);
	deadline = now_us() + 20000u;
	while (!(srd(GENI_S_IRQ_STATUS) & S_CMD_CANCEL) && (srd(GENI_STATUS) & STATUS_S_ACTIVE) && now_us() < deadline) {
		drain_rx_discard();     /* data in the FIFO can hold the cancel back */
		IODelay(10);
	}
	if (srd(GENI_STATUS) & STATUS_S_ACTIVE) {
		uart.stats.aborts++;
		swr(GENI_S_CMD_CTRL, CTRL_ABORT);
		(void)wait_bits(srd, GENI_S_CMD_CTRL, CTRL_ABORT, 0, 20000);
		swr(GENI_FORCE_DEFAULT, 1u);
	}
	swr(GENI_S_IRQ_CLEAR, 0xffffffffu);
	drain_rx_discard();
	return (srd(GENI_STATUS) & STATUS_S_ACTIVE) ? -ETIMEDOUT : 0;
}

static void
start_rx(void)
{
	swr(GENI_S_IRQ_CLEAR, 0xffffffffu);
	swr(GENI_S_CMD0, UART_START_READ << OPCODE_SHIFT);
}

static int
configure_line(uint32_t baud, enum boston_bt_flow flow)
{
	const uint32_t sample = baud * clk.oversampling;
	uint32_t div, tx_cfg, rx_cfg;

	if (!baud || !sample || clk.se_hz < sample) {
		last_error = "baud rate above the SE clock";
		return -EINVAL;
	}
	div = clk.se_hz / sample;
	if (div == 0 || div > 4095u) {
		last_error = "baud rate out of the divider's range";
		return -EINVAL;
	}
	if (clk.se_hz % sample) printf("boston bt uart: %u baud is %u Hz / %u / %u: not exact\n", baud, clk.se_hz, clk.oversampling, div);
	tx_cfg = srd(UART_TX_TRANS_CFG) & ~(UART_TX_PAR_EN | UART_CTS_MASK);
	if (flow != BOSTON_BT_FLOW_AUTO) tx_cfg |= UART_CTS_MASK;
	rx_cfg = srd(UART_RX_TRANS_CFG) & ~UART_RX_PAR_EN;
	swr(UART_TX_TRANS_CFG, tx_cfg);
	swr(UART_TX_PARITY_CFG, 0);
	swr(UART_RX_TRANS_CFG, rx_cfg);
	swr(UART_RX_PARITY_CFG, 0);
	swr(UART_TX_WORD_LEN, 8);
	swr(UART_RX_WORD_LEN, 8);
	swr(UART_TX_STOP_BIT_LEN, 0);   /* one stop bit */
	swr(GENI_CLK_SEL, clk.dfs_level >= 0 ? ((uint32_t)clk.dfs_level & 0xfu) : 0u);
	swr(GENI_SER_M_CLK_CFG, (div << 4) | CLK_EN);
	swr(GENI_SER_S_CLK_CFG, (div << 4) | CLK_EN);
	swr(UART_MANUAL_RFR, flow == BOSTON_BT_FLOW_AUTO ? 0u : flow == BOSTON_BT_FLOW_OFF_RTS_ON ? (RFR_MANUAL | RFR_READY) :
	    (RFR_MANUAL | RFR_NOT_READY));
	uart.baud = baud;
	uart.flow = flow;
	return 0;
}

bool
boston_bt_geni_is_open(void)
{
	return uart.open;
}

int
boston_bt_geni_open(uint32_t baud, enum boston_bt_flow flow, bool loopback)
{
	uint32_t fw, p0, p1;
	int rc;

	if (!clk.on) {
		last_error = "SE5 clocks are off";
		return -ENXIO;
	}
	fw = srd(GENI_FW_REVISION_RO);
	if (((fw >> 8) & 0xffu) != UART_PROTOCOL) {
		last_error = "SE5's firmware is not the UART protocol";
		printf("boston bt uart: GENI_FW_REVISION %#x: protocol %u, not UART (2)\n", fw, (fw >> 8) & 0xffu);
		return -ENXIO;
	}
	if (srd(GENI_IF_DISABLE_RO) & 1u) {
		last_error = "SE5's FIFO interface is disabled (DMA/GSI only)";
		return -ENXIO;
	}
	p0 = srd(SE_HW_PARAM_0);
	p1 = srd(SE_HW_PARAM_1);
	if (((p0 >> 24) & 0x3fu) != 32u) {
		last_error = "SE5's TX FIFO is not 32 bits wide";
		printf("boston bt uart: SE_HW_PARAM_0 %#x: FIFO width %u\n", p0, (p0 >> 24) & 0x3fu);
		return -ENXIO;
	}
	uart.tx_depth = (p0 >> 16) & 0x3fu;
	uart.rx_depth = (p1 >> 16) & 0x3fu;
	if (uart.tx_depth < 4) uart.tx_depth = 16;
	if (uart.rx_depth < 4) uart.rx_depth = 16;

	(void)stop_tx();
	rc = stop_rx();
	if (rc) {
		last_error = "the receiver does not stop";
		return rc;
	}
	/* geni_se_init's order: interrupts cleared, clock gating and IO defaults, FIFO (not DMA) mode, watermarks, interrupt enables */
	swr(GENI_M_IRQ_CLEAR, 0xffffffffu);
	swr(GENI_S_IRQ_CLEAR, 0xffffffffu);
	swr(SE_DMA_TX_IRQ_CLR, 0xffffffffu);
	swr(SE_DMA_RX_IRQ_CLR, 0xffffffffu);
	swr(GENI_CGC_CTRL, srd(GENI_CGC_CTRL) | 0x7fu);
	swr(SE_DMA_GENERAL_CFG, srd(SE_DMA_GENERAL_CFG) | 0xfu);
	swr(GENI_OUTPUT_CTRL, 0x7fu);
	swr(GENI_FORCE_DEFAULT, 1u);
	swr(SE_IRQ_EN, srd(SE_IRQ_EN) | SE_IRQ_EN_ALL);
	swr(GENI_DMA_MODE_EN, srd(GENI_DMA_MODE_EN) & ~1u);
	swr(SE_GSI_EVENT_EN, 0);
	swr(GENI_RX_WATERMARK, 2);
	swr(GENI_RX_RFR_WATERMARK, uart.rx_depth - 2u);
	swr(GENI_TX_WATERMARK, 0);
	swr(GENI_M_IRQ_EN, M_COMMON_EN | M_CMD_DONE | M_RX_FIFO_WATERMARK | M_RX_FIFO_LAST);
	swr(GENI_S_IRQ_EN, S_COMMON_EN | S_RX_FIFO_WATERMARK | S_RX_FIFO_LAST);
	swr(GENI_TX_PACKING_CFG0, PACKING_CFG0);
	swr(GENI_TX_PACKING_CFG1, PACKING_CFG1);
	swr(GENI_RX_PACKING_CFG0, PACKING_CFG0);
	swr(GENI_RX_PACKING_CFG1, PACKING_CFG1);
	swr(GENI_BYTE_GRAN, 0);
	swr(UART_RX_STALE_CNT, 10u * 16u);      /* 16 character times of silence flush a partial word */
	rc = configure_line(baud, flow);
	if (rc) return rc;
	swr(UART_LOOPBACK_CFG, loopback ? 3u : 0u);
	uart.loopback = loopback;
	start_rx();
	uart.open = true;
	return 0;
}

int
boston_bt_geni_reconfigure(uint32_t baud, enum boston_bt_flow flow)
{
	int rc;

	if (!uart.open) return -ENXIO;
	if (!wait_bits(srd, GENI_STATUS, STATUS_M_ACTIVE, 0, 50000)) (void)stop_tx();
	rc = stop_rx();
	if (rc) {
		last_error = "the receiver does not stop";
		return rc;
	}
	rc = configure_line(baud, flow);
	start_rx();
	return rc;
}

/* The SE clock for baud: a DFS level that divides exactly when the RCG is in DFS mode, else the lowest manual rate that does. */
static int
pick_rate(uint32_t baud, int *dfs_level, int *manual)
{
	const uint32_t sample = baud * clk.oversampling;
	*dfs_level = -1;
	*manual = -1;
	if (!baud || sample / clk.oversampling != baud) return -EINVAL;
	if (grd(GCC_QUP1_S5_RCG + RCG_DFSR) & 1u) {
		const uint32_t post = (grd(GCC_QUP1_S5_DIV) & 0xfu) + 1u;
		uint32_t best_hz = 0;
		for (unsigned l = 0; l < 8; l++) {
			const uint32_t rate = rcg_hz(grd(GCC_QUP1_S5_RCG + RCG_PERF_CFG(l)), grd(GCC_QUP1_S5_RCG + RCG_PERF_M(l)),
			    grd(GCC_QUP1_S5_RCG + RCG_PERF_N(l))) / post;
			if (!rate || rate % sample || rate / sample > 4095u) continue;
			if (*dfs_level < 0 || rate < best_hz) {
				*dfs_level = (int)l;
				best_hz = rate;
			}
		}
		if (*dfs_level >= 0) return 0;
	}
	for (unsigned i = 0; i < sizeof(manual_rates) / sizeof(manual_rates[0]); i++) {
		if (manual_rates[i].hz % sample == 0 && manual_rates[i].hz / sample <= 4095u) {
			*manual = (int)i;
			return 0;
		}
	}
	return -EINVAL;
}

int
boston_bt_geni_set_rate(uint32_t baud, enum boston_bt_flow flow)
{
	int dfs_level, manual, rc;
	uint32_t hz = 0;

	if (!uart.open || !clk.on) return -ENXIO;
	rc = pick_rate(baud, &dfs_level, &manual);
	if (rc) {
		last_error = "no SE clock for that baud rate";
		return rc;
	}
	/* Already there: only the line settings change. */
	if ((dfs_level >= 0 && dfs_level == clk.dfs_level) ||
	    (manual >= 0 && clk.dfs_level < 0 && clk.se_hz == manual_rates[manual].hz / ((grd(GCC_QUP1_S5_DIV) & 0xfu) + 1u)))
		return boston_bt_geni_reconfigure(baud, flow);
	if (!wait_bits(srd, GENI_STATUS, STATUS_M_ACTIVE, 0, 50000)) (void)stop_tx();
	rc = stop_rx();
	if (rc) {
		last_error = "the receiver does not stop";
		return rc;
	}
	if (dfs_level >= 0) {
		const uint32_t post = (grd(GCC_QUP1_S5_DIV) & 0xfu) + 1u;
		if (!clk.clk_sel_saved) {
			clk.clk_sel_orig = srd(GENI_CLK_SEL);
			clk.clk_sel_saved = true;
		}
		hz = rcg_hz(grd(GCC_QUP1_S5_RCG + RCG_PERF_CFG((unsigned)dfs_level)), grd(GCC_QUP1_S5_RCG + RCG_PERF_M((unsigned)dfs_level)),
		    grd(GCC_QUP1_S5_RCG + RCG_PERF_N((unsigned)dfs_level))) / post;
	} else {
		/* Leaving DFS mode (if it was on) is undone by clocks_off, as for the first source choice. */
		if (clk.dfsr_orig & 1u) clk.dfs_changed = true;
		rc = program_manual_rcg((unsigned)manual, &hz);
		if (rc) {
			start_rx();
			return rc;
		}
	}
	clk.dfs_level = dfs_level;
	clk.se_hz = hz;
	rc = configure_line(baud, flow);
	start_rx();
	printf("boston bt uart: SE5 now %u Hz (%s %d) for %u baud: %d\n", hz, dfs_level >= 0 ? "DFS level" : "manual RCG",
	    dfs_level >= 0 ? dfs_level : manual, baud, rc);
	return rc;
}

uint32_t
boston_bt_geni_se_hz(void)
{
	return clk.on ? clk.se_hz : 0;
}

int
boston_bt_geni_write(const uint8_t *bytes, size_t n, unsigned timeout_ms)
{
	uint64_t deadline;
	size_t at = 0;
	uint32_t m;

	if (!uart.open) return -ENXIO;
	if (!n) return 0;
	if (n > 0xffffu) return -EINVAL;
	if (srd(GENI_STATUS) & STATUS_M_ACTIVE) {
		if (stop_tx()) {
			last_error = "the transmitter is stuck";
			return -EBUSY;
		}
	}
	swr(GENI_M_IRQ_CLEAR, 0xffffffffu);
	swr(UART_TX_TRANS_LEN, (uint32_t)n);
	swr(GENI_M_CMD0, UART_START_TX << OPCODE_SHIFT);
	deadline = now_us() + 1000ull * timeout_ms;
	/* Below 1 Mbaud a full FIFO (16 words) takes over 0.6 ms to drain (5.5 ms at 115200): sleep instead of spinning. */
	const bool slow = uart.baud < 1000000u;
	while (at < n) {
		if ((srd(GENI_TX_FIFO_STATUS) & TX_FIFO_WC) >= uart.tx_depth) {
			if (now_us() > deadline) goto timeout;
			if (slow && n > 64) IOSleep(1);
			else IODelay(5);
			continue;
		}
		uint32_t word = 0;
		for (unsigned b = 0; b < 4 && at < n; b++, at++) word |= (uint32_t)bytes[at] << (8 * b);
		swr(GENI_TX_FIFO, word);
	}
	for (;;) {
		m = srd(GENI_M_IRQ_STATUS);
		if (m & (M_CMD_OVERRUN | M_ILLEGAL_CMD | M_CMD_FAILURE)) {
			uart.stats.last_m_irq = m;
			swr(GENI_M_IRQ_CLEAR, m);
			last_error = "the TX command failed";
			(void)stop_tx();
			return -EIO;
		}
		if (m & M_CMD_DONE) break;
		if (now_us() > deadline) goto timeout;
		if (slow && n > 64) IOSleep(1);
		else IODelay(5);
	}
	swr(GENI_M_IRQ_CLEAR, m);
	uart.stats.last_m_irq = m;
	uart.stats.tx_bytes += (uint32_t)n;
	return 0;
timeout:
	uart.stats.tx_timeouts++;
	uart.stats.last_m_irq = srd(GENI_M_IRQ_STATUS);
	last_error = (srd(GENI_IOS) & 2u) && uart.flow == BOSTON_BT_FLOW_AUTO ? "TX stalled: CTS deasserted (the controller is not ready)"
	    : "TX did not finish";
	printf("boston bt uart: TX of %u bytes timed out after %u ms (%u queued): m_irq %#x ios %#x tx fifo %#x status %#x\n", (unsigned)n,
	    timeout_ms, (unsigned)at, uart.stats.last_m_irq, srd(GENI_IOS), srd(GENI_TX_FIFO_STATUS), srd(GENI_STATUS));
	(void)stop_tx();
	return -ETIMEDOUT;
}

size_t
boston_bt_geni_read(uint8_t *bytes, size_t capacity)
{
	size_t got = 0;

	if (!uart.open) return 0;
	for (unsigned guard = 0; guard < 32; guard++) {
		const uint32_t st = srd(GENI_RX_FIFO_STATUS), wc = st & RX_FIFO_WC;
		const uint32_t s = srd(GENI_S_IRQ_STATUS);
		if (s & (S_LINE_ERRORS | S_RX_FIFO_WR_ERR)) {
			if (s & S_LINE_ERRORS) uart.stats.line_errors++;
			if (s & S_RX_FIFO_WR_ERR) uart.stats.rx_overruns++;
			uart.stats.last_s_irq = s;
		}
		if (s) swr(GENI_S_IRQ_CLEAR, s);
		const uint32_t m = srd(GENI_M_IRQ_STATUS) & (M_RX_FIFO_WATERMARK | M_RX_FIFO_LAST);
		if (m) swr(GENI_M_IRQ_CLEAR, m);
		if (!wc) break;
		for (uint32_t i = 0; i < wc && i < 256; i++) {
			const uint32_t word = srd(GENI_RX_FIFO);
			unsigned valid = 4;
			if (i == wc - 1 && (st & RX_LAST)) {
				const unsigned last = (st >> 28) & 7u;
				if (last) valid = last;
			}
			for (unsigned b = 0; b < valid; b++) {
				if (got < capacity) bytes[got++] = (uint8_t)(word >> (8 * b));
				else uart.stats.rx_overruns++;
			}
		}
	}
	uart.stats.rx_bytes += (uint32_t)got;
	return got;
}

void
boston_bt_geni_close(void)
{
	if (!uart.open || !clk.on) {
		uart.open = false;
		return;
	}
	(void)stop_tx();
	(void)stop_rx();
	swr(UART_LOOPBACK_CFG, 0);
	swr(GENI_M_IRQ_EN, 0);
	swr(GENI_S_IRQ_EN, 0);
	swr(SE_IRQ_EN, 0);
	swr(GENI_M_IRQ_CLEAR, 0xffffffffu);
	swr(GENI_S_IRQ_CLEAR, 0xffffffffu);
	uart.loopback = false;
	uart.open = false;
}

uint32_t
boston_bt_geni_ios(void)
{
	return clk.on ? srd(GENI_IOS) : 0xffffffffu;
}

void
boston_bt_geni_stats(struct boston_bt_uart_stats *stats)
{
	*stats = uart.stats;
}

uint32_t
boston_bt_geni_irq_ack(void)
{
	if (!uart.open || !clk.on) return 0;
	const uint32_t m = srd(GENI_M_IRQ_STATUS), s = srd(GENI_S_IRQ_STATUS);
	if (s & (S_LINE_ERRORS | S_RX_FIFO_WR_ERR)) {
		if (s & S_LINE_ERRORS) uart.stats.line_errors++;
		if (s & S_RX_FIFO_WR_ERR) uart.stats.rx_overruns++;
		uart.stats.last_s_irq = s;
	}
	if (m) swr(GENI_M_IRQ_CLEAR, m);
	if (s) swr(GENI_S_IRQ_CLEAR, s);
	return (m & 0xffffu) | (s & 0xffff0000u);
}

uint32_t
boston_bt_geni_rx_words(void)
{
	return uart.open && clk.on ? (srd(GENI_RX_FIFO_STATUS) & RX_FIFO_WC) : 0;
}
