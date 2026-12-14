// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * BostonBluetooth.cpp - boston (Moto G Stylus 5G 2024, SM7435): the first Bluetooth stages for the WCN399x, run one at a time from
 * the USB console (`bt <stage>`) or once at boot (boston-bt=N). Nothing runs by default.
 *
 * Hardware (live DT): the controller sits on QUPv3 wrapper 1 SE5 (qcom,qup_uart@a94000; pins gpio14 CTS, 15 RTS, 16 TX, 17 RX,
 * function 1 = qup1_se5_l0..l3) with no BT_EN line: bt_wcn3990's four rails (vdd-io ldob22, vdd-core ldob14, vdd-pa ldoe10,
 * vdd-xtal ldoe1; RPMh VRMs) are switched on, then the chip is woken with UART "power pulses" (0xC0 at 2400 baud, then 0xFC at
 * 115200, flow control off), as Linux hci_qca.c and the stock HAL do. gpio61 (bt-sw-ctrl) is read as a diagnostic only.
 *
 *   bt survey   read only: GCC state of SE5 (vote, branches, RCG, DFS levels), the SE's firmware/protocol only when it is clocked,
 *               TLMM 14-17/61/35, cmd-db addresses and PMIC status of the four rails, RSC TCS 2.
 *   bt clocks   SE5's clocks on at a 7.3728 MHz-family rate, read back, then the GENI internal loopback (TX->RX, RTS->CTS) at
 *               115200 with flow control, at 2400 (0xC0) and at 115200 (0xFC) without; clocks back off. Rails stay off and the pins
 *               stay GPIOs, so nothing reaches the chip.
 *   bt version  rails on (io, core, pa, xtal: stock btpower order), engine configured, pins muxed to the UART, power pulses, the
 *               port reopened at 115200 8N1 with flow control, EDL version request (0xFC00 [0x19]) -> soc id / ROM / patch and the
 *               rampatch+NVM pair they select, then HCI_Reset (0x0C03) and Read Local Version (0x1001); then the off pulse, pins
 *               back, rails off, clocks off. `bt version keep` leaves it all powered (until `bt off`).
 *   bt off      off pulse if the UART is up, engine stopped, pins restored, Bluetooth's rail votes dropped, clocks off.
 *   bt          one status line.
 * Detail: printf "boston bt: ..." and the last 64 lines through boston_bt_log (USB `bt.log`).
 *
 * Provenance: the stage layout and the GENI/GCC facts follow package/RuanBluetooth.cpp and RuanGeniUart.c (ruan port, from
 * filipnavara/UniXNU-asteroids 9f07af3, BSD-2-Clause-Patent); the RPMh vote follows package/BostonTouch.c. The WCN399x protocol
 * (power pulses, EDL version request and its two reply envelopes, ROM -> file name rule) is written from the facts in Linux
 * hci_qca.c / btqca.c (GPL-2.0: no code copied) as summarised in the boston Bluetooth plan.
 */
#include <IOKit/IOLib.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <stdarg.h>
#include <string.h>
#include "BostonGeniUart.h"
#include "BostonRpmhVote.h"

extern "C" vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern "C" const char *boston_spmi_peek(uint16_t id, uint8_t reg, uint8_t *bytes, uint32_t count);   // BostonButtons.c, read only
extern "C" void boston_bt_init(void);
extern "C" int boston_bt_command(const char *args, char *out, size_t size);
extern "C" unsigned boston_bt_log(unsigned i, char *out, unsigned len);
extern "C" const char *boston_bt_status_str(void);

namespace {

// ---- facts --------------------------------------------------------------------------------------------------------------------

constexpr vm_offset_t kTlmmPhys = 0x0f100000;   // GPIO n's registers at 0xf100000 + 0x1000 n
constexpr vm_size_t kTlmmSize = 0x100000;
constexpr unsigned kPinCts = 14, kPinRts = 15, kPinTx = 16, kPinRx = 17, kPinSwCtrl = 61, kPinBtEnSleep = 35;
constexpr uint32_t kCfgLow = 0x3ffu;             // pull 1:0, function 5:2, drive 8:6, output enable 9
constexpr uint32_t kEgpioPresent = 1u << 11, kEgpioEnable = 1u << 12;
// The DT's "active" state (qupv3_se11_cts/rts/tx/rx): function 1, 2 mA; CTS no pull, RTS pull-down, TX pull-up, RX no pull.
constexpr uint32_t kActiveCfg[4] = {(1u << 2) | 0u, (1u << 2) | 1u, (1u << 2) | 3u, (1u << 2) | 0u};

struct Rail {
    const char *name;   // cmd-db VRM resource
    uint32_t mv;
    uint16_t spmi;      // PMIC peripheral (SID << 8 | LDO base >> 8) for a read-only look: PMIC5 LDO n at 0x4000 + 0x100 (n - 1)
    const char *what;
};
// bt_wcn3990's supplies in stock btpower.ko's order (io, core, pa, xtal).
constexpr Rail kRails[4] = {
    {"ldob22", 1800, 0x155, "pm6450 L22 vdd-io"},
    {"ldob14", 1304, 0x14d, "pm6450 L14 vdd-core"},
    {"ldoe10", 3312, 0x449, "pm6150l L10 vdd-pa"},
    {"ldoe1", 1800, 0x440, "pm6150l L1 vdd-xtal"},
};

constexpr uint8_t kPulseOff = 0xc0, kPulseOn = 0xfc;   // hci_qca QCA_WCN3990_POWEROFF/POWERON_PULSE
constexpr uint16_t kOpEdl = 0xfc00, kOpReset = 0x0c03, kOpLocalVersion = 0x1001;
constexpr uint8_t kEdlVersionRequest = 0x19, kEdlAppVersionEvent = 0x02;
constexpr uint32_t kWcn3991SocId = 0x40014320;

enum Stage : unsigned { kNone = 0, kSurvey = 1, kClocks = 2, kVersion = 3, kOff = 4 };
const char *stageName(unsigned s) {
    static const char *const names[] = {"none", "survey", "clocks", "version", "off"};
    return s < 5 ? names[s] : "?";
}

// ---- log ring (one writer: the stage thread) ------------------------------------------------------------------------------------

constexpr unsigned kRingLines = 64, kRingWidth = 192;
char gRing[kRingLines][kRingWidth];
unsigned gRingNext;

void note(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void note(const char *fmt, ...) {
    const unsigned at = __atomic_load_n(&gRingNext, __ATOMIC_RELAXED);
    char *slot = gRing[at % kRingLines];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(slot, kRingWidth, fmt, ap);
    va_end(ap);
    printf("boston bt: %s\n", slot);
    __atomic_store_n(&gRingNext, at + 1, __ATOMIC_RELEASE);
}

void hex(char *out, size_t size, const uint8_t *bytes, size_t n) {
    size_t at = 0, i = 0;
    out[0] = 0;
    for (; i < n && at + 4 < size; i++) at += (size_t)snprintf(out + at, size - at, "%s%02x", i ? " " : "", bytes[i]);
    if (i < n && size >= 4) snprintf(out + size - 4, 4, "..");   // not all bytes fitted
}

// Long byte runs, 32 per line.
void noteBytes(const char *what, const uint8_t *bytes, size_t n) {
    char line[100];
    if (!n) {note("%s: (none)", what); return;}
    for (size_t i = 0; i < n; i += 32) {
        hex(line, sizeof line, bytes + i, n - i > 32 ? 32 : n - i);
        note("%s [%u]: %s", what, (unsigned)i, line);
    }
}

// ---- state --------------------------------------------------------------------------------------------------------------------

struct Version {
    bool valid;
    uint8_t envelope;   // 1 = vendor event (WCN3990/3998/3988 style), 2 = command complete (WCN3991 style)
    uint32_t product, soc;
    uint16_t patch, rom;
};
struct LocalVersion {
    bool valid;
    uint8_t status, hciVersion, lmpVersion;
    uint16_t hciRevision, manufacturer, lmpSubversion;
};

volatile uint32_t gBusy;            // the running stage, 0 = idle
volatile uint32_t gAbort;
unsigned gRuns, gLastStage;
int gLastRc;
char gResult[240] = "nothing run yet";
bool gKept;                         // `bt version keep` left it powered
unsigned gRailsOn;                  // bit per kRails entry voted by this file
bool gPinsSaved, gPinsMuxed;
uint32_t gSavedCfg[4], gSavedIo[4];
vm_offset_t gTlmm;
Version gVersion;
LocalVersion gLocal;
int gResetStatus = -1;

bool aborted() {return __atomic_load_n(&gAbort, __ATOMIC_ACQUIRE) != 0;}

uint64_t nowMs() {
    uint64_t ns;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000u;
}

uint16_t le16(const uint8_t *p) {return (uint16_t)(p[0] | (p[1] << 8));}
uint32_t le32(const uint8_t *p) {return (uint32_t)le16(p) | ((uint32_t)le16(p + 2) << 16);}

// ---- pins ---------------------------------------------------------------------------------------------------------------------

bool mapTlmm() {
    if (!gTlmm) gTlmm = ml_io_map(kTlmmPhys, kTlmmSize);
    return gTlmm != 0;
}
volatile uint32_t *cfgReg(unsigned gpio) {return reinterpret_cast<volatile uint32_t *>(gTlmm + 0x1000ul * gpio);}
volatile uint32_t *ioReg(unsigned gpio) {return reinterpret_cast<volatile uint32_t *>(gTlmm + 0x1000ul * gpio + 4);}
void barrier() {__asm__ volatile("dsb sy" ::: "memory");}

void notePin(unsigned gpio, const char *what) {
    static const char *const pulls[] = {"none", "down", "keeper", "up"};
    const uint32_t cfg = *cfgReg(gpio), io = *ioReg(gpio);
    note("pin gpio%u (%s): cfg %#x = func %u pull %s %umA oe %u%s, in %u out %u", gpio, what, cfg, (cfg >> 2) & 0xf, pulls[cfg & 3],
        2 * (((cfg >> 6) & 7) + 1), (cfg >> 9) & 1, (cfg & kEgpioPresent) ? ((cfg & kEgpioEnable) ? " egpio ours" : " egpio NOT ours") : "",
        io & 1, (io >> 1) & 1);
}

unsigned swCtrl() {return gTlmm ? (*ioReg(kPinSwCtrl) & 1u) : 9u;}

void muxPins() {
    if (!gPinsSaved) {
        for (unsigned i = 0; i < 4; i++) {
            gSavedCfg[i] = *cfgReg(kPinCts + i);
            gSavedIo[i] = *ioReg(kPinCts + i);
        }
        gPinsSaved = true;
    }
    for (unsigned i = 0; i < 4; i++) {
        uint32_t cfg = (gSavedCfg[i] & ~kCfgLow) | kActiveCfg[i];
        if (cfg & kEgpioPresent) cfg |= kEgpioEnable;
        *cfgReg(kPinCts + i) = cfg;
    }
    barrier();
    gPinsMuxed = true;
}

void restorePins() {
    if (!gPinsSaved) return;
    for (unsigned i = 0; i < 4; i++) {
        *ioReg(kPinCts + i) = gSavedIo[i] & 2u;   // the level first, for a pin that was an output
        *cfgReg(kPinCts + i) = gSavedCfg[i];
    }
    barrier();
    gPinsSaved = gPinsMuxed = false;
    note("pins 14-17 restored to cfg %#x %#x %#x %#x", gSavedCfg[0], gSavedCfg[1], gSavedCfg[2], gSavedCfg[3]);
}

// ---- rails: the PMIC's own view, read only ------------------------------------------------------------------------------------

void noteRailPmic(const Rail &r) {
    uint8_t id[2] = {0, 0}, st[2] = {0, 0}, vset[2] = {0, 0}, ctl[2] = {0, 0};
    const char *e = boston_spmi_peek(r.spmi, 0x04, id, 2);
    if (!e) e = boston_spmi_peek(r.spmi, 0x08, st, 2);
    if (!e) e = boston_spmi_peek(r.spmi, 0x40, vset, 2);
    if (!e) e = boston_spmi_peek(r.spmi, 0x45, ctl, 2);
    if (e) {note("rail %s (%s): PMIC read %#x failed: %s", r.name, r.what, r.spmi, e); return;}
    note("rail %s (%s): PMIC type %02x/%02x status %02x (%s) mode %02x enable %02x set %u mV, owners %#x", r.name, r.what, id[0], id[1],
        st[0], (st[0] & 0x80) ? "ready" : "not ready", ctl[0], ctl[1], vset[0] | (vset[1] << 8), boston_rpmh_vrm_owners(r.name));
}

// ---- HCI over H4 --------------------------------------------------------------------------------------------------------------

struct Event {
    uint8_t code, len;
    uint8_t p[255];
};
uint8_t gAcc[1024];
size_t gAccLen;
uint8_t gJunk[64];
size_t gJunkLen;
uint32_t gRxTotal;

void pull() {
    if (gAccLen == sizeof gAcc) {   // a frame longer than the buffer cannot exist: drop the oldest half
        memmove(gAcc, gAcc + sizeof gAcc / 2, sizeof gAcc / 2);
        gAccLen = sizeof gAcc / 2;
    }
    const size_t n = boston_bt_geni_read(gAcc + gAccLen, sizeof gAcc - gAccLen);
    gAccLen += n;
    gRxTotal += (uint32_t)n;
}

void flushJunk() {
    if (gJunkLen) noteBytes("rx bytes outside an event", gJunk, gJunkLen);
    gJunkLen = 0;
}

// One complete event off the front of the buffer; bytes before an 0x04 indicator are junk (logged).
bool takeEvent(Event *e) {
    while (gAccLen && gAcc[0] != 0x04) {
        if (gJunkLen < sizeof gJunk) gJunk[gJunkLen++] = gAcc[0];
        memmove(gAcc, gAcc + 1, --gAccLen);
    }
    if (gAccLen < 3 || gAccLen < 3u + gAcc[2]) return false;
    flushJunk();
    e->code = gAcc[1];
    e->len = gAcc[2];
    memcpy(e->p, gAcc + 3, e->len);
    gAccLen -= 3u + e->len;
    memmove(gAcc, gAcc + 3 + e->len, gAccLen);
    return true;
}

void noteEvent(const Event &e) {
    char what[40];
    snprintf(what, sizeof what, "rx event %02x len %u", e.code, e.len);
    noteBytes(what, e.p, e.len);
}

void drainUnsolicited(const char *when) {
    IOSleep(5);
    pull();
    Event e;
    while (takeEvent(&e)) noteEvent(e);
    if (gAccLen) {
        noteBytes(when, gAcc, gAccLen);
        gAccLen = 0;
    }
    flushJunk();
}

int sendCommand(uint16_t opcode, const uint8_t *params, uint8_t plen) {
    uint8_t packet[4 + 255];
    packet[0] = 0x01;
    packet[1] = (uint8_t)opcode;
    packet[2] = (uint8_t)(opcode >> 8);
    packet[3] = plen;
    if (plen) memcpy(packet + 4, params, plen);
    char line[64];
    hex(line, sizeof line, packet, 4u + plen);
    note("tx command %04x: %s", opcode, line);
    const int rc = boston_bt_geni_write(packet, 4u + plen, 200);
    if (rc) note("tx command %04x failed: %d (%s), ios %#x", opcode, rc, boston_bt_geni_error(), boston_bt_geni_ios());
    return rc;
}

// Waits for the reply to opcode: Command Complete, or (version) the EDL vendor event. A failing Command Status ends it early.
int waitReply(uint16_t opcode, bool version, unsigned timeoutMs, Event *out) {
    const uint64_t deadline = nowMs() + timeoutMs;
    for (;;) {
        pull();
        Event e;
        while (takeEvent(&e)) {
            noteEvent(e);
            if (e.code == 0x0e && e.len >= 3 && le16(e.p + 1) == opcode) {
                if (version && e.len < 18) {   // a bare completion: the vendor event carries the version (WCN3990 style)
                    if (e.len >= 4 && e.p[3]) {*out = e; return -EIO;}
                    continue;
                }
                *out = e;
                return 0;
            }
            if (e.code == 0x0f && e.len >= 4 && le16(e.p + 2) == opcode) {
                if (e.p[0]) {*out = e; return -EIO;}
                continue;
            }
            if (version && e.code == 0xff && e.len >= 2 && e.p[0] == 0x00 && e.p[1] == kEdlAppVersionEvent) {*out = e; return 0;}
        }
        if (nowMs() >= deadline) {
            if (gAccLen) noteBytes("rx partial frame at timeout", gAcc, gAccLen);
            flushJunk();
            return -ETIMEDOUT;
        }
        if (aborted()) return -ECANCELED;
        IOSleep(1);
    }
}

bool decodeVersion(const Event &e) {
    const uint8_t *v = nullptr;
    uint8_t envelope = 0;
    if (e.code == 0xff && e.len >= 14 && e.p[0] == 0x00 && e.p[1] == kEdlAppVersionEvent) {v = e.p + 2; envelope = 1;}
    else if (e.code == 0x0e && e.len >= 18 && e.p[3] == 0x00 && e.p[4] == kEdlVersionRequest) {v = e.p + 6; envelope = 2;}
    if (!v) {note("version reply not understood (event %02x len %u)", e.code, e.len); return false;}
    gVersion.product = le32(v);
    gVersion.patch = le16(v + 4);
    gVersion.rom = le16(v + 6);
    gVersion.soc = le32(v + 8);
    gVersion.envelope = envelope;
    gVersion.valid = gVersion.soc && gVersion.rom;
    // btqca's file rule: ROM nibbles (rom & 0xf00) >> 4 | (rom & 0xf) for Cherokee (WCN3990/3991), >> 5 for Apache (WCN3988).
    const unsigned cr = ((gVersion.rom & 0xf00u) >> 4) | (gVersion.rom & 0xfu), ap = ((gVersion.rom & 0xf00u) >> 5) | (gVersion.rom & 0xfu);
    note("version: product %#x soc %#010x rom %#06x patch(build) %#06x, %s envelope", gVersion.product, gVersion.soc, gVersion.rom,
        gVersion.patch, envelope == 1 ? "vendor-event (WCN3990-style)" : "command-complete (WCN3991-style)");
    note("version: files crbtfw%02x.tlv + crnv%02x%s.bin (WCN399x Cherokee); if Apache/WCN3988: apbtfw%02x.tlv + apnv%02x.bin", cr, cr,
        gVersion.soc == kWcn3991SocId ? "u" : "", ap, ap);
    return gVersion.valid;
}

// ---- power pulses -------------------------------------------------------------------------------------------------------------

// One byte at baud with flow control off (CTS ignored, RTS "not ready"), then one more character time so the last bit is out
// before the next baud change.
int pulse(uint8_t byte, uint32_t baud) {
    int rc = boston_bt_geni_reconfigure(baud, BOSTON_BT_FLOW_OFF_RTS_OFF);
    if (!rc) rc = boston_bt_geni_write(&byte, 1, 200);
    if (rc) {note("pulse %02x at %u baud failed: %d (%s)", byte, baud, rc, boston_bt_geni_error()); return rc;}
    IODelay(10u * 1000000u / baud + 200u);
    return 0;
}

// ---- power down (idempotent) ---------------------------------------------------------------------------------------------------

void powerDown(bool offPulse) {
    if (offPulse && boston_bt_geni_is_open() && gPinsMuxed && gRailsOn) {
        if (!pulse(kPulseOff, 2400)) IOSleep(10);
    }
    if (boston_bt_geni_is_open()) boston_bt_geni_close();
    restorePins();
    for (int i = 3; i >= 0; i--) {   // xtal, pa, core, io
        if (!(boston_rpmh_vrm_owners(kRails[i].name) & (1u << BOSTON_RPMH_CLIENT_BT))) continue;
        const int rc = boston_rpmh_vrm_unvote(BOSTON_RPMH_CLIENT_BT, kRails[i].name);
        note("rail %s (%s) vote dropped: %d (owners now %#x)", kRails[i].name, kRails[i].what, rc, boston_rpmh_vrm_owners(kRails[i].name));
    }
    gRailsOn = 0;
    if (boston_bt_geni_clocks_are_on()) {
        boston_bt_geni_clocks_off();
        note("SE5 clocks off (votes this file added removed)");
    }
    gKept = false;
}

int clocksOn(uint32_t *hz) {
    const int rc = boston_bt_geni_clocks_on(hz);
    if (rc) note("clocks: failed %d: %s", rc, boston_bt_geni_error());
    else note("clocks: SE5 at %u Hz (%s %d), oversampling %u", *hz, boston_bt_geni_dfs_level() >= 0 ? "DFS level" : "manual RCG",
        boston_bt_geni_dfs_level(), boston_bt_geni_oversampling());
    return rc;
}

void noteClockState() {
    struct boston_bt_clock_state c;
    boston_bt_geni_clock_state(&c);
    note("gcc: qup vote %08x (wrap1 core2x %u core %u m_ahb %u s_ahb %u, se0-5 %02x) gpll0 mode %08x (%s) vote %08x", c.vote,
        (c.vote >> 18) & 1, (c.vote >> 19) & 1, (c.vote >> 20) & 1, (c.vote >> 21) & 1, (c.vote >> 22) & 0x3f, c.gpll0_mode,
        (c.gpll0_mode >> 31) ? "locked" : "not locked", c.gpll0_vote);
    note("gcc: se5 cbcr %08x (%s) m_ahb %08x (%s) s_ahb %08x (%s)", c.se_cbcr, (c.se_cbcr >> 31) ? "off" : "on", c.m_ahb_cbcr,
        (c.m_ahb_cbcr >> 31) ? "off" : "on", c.s_ahb_cbcr, (c.s_ahb_cbcr >> 31) ? "off" : "on");
    note("gcc: se5 rcg cmd %08x cfg %08x (src %u hid %u mode %u) m %04x n %04x d %04x dfsr %08x (DFS %s) post-div reg %08x", c.rcg_cmd,
        c.rcg_cfg, (c.rcg_cfg >> 8) & 7, c.rcg_cfg & 0x1f, (c.rcg_cfg >> 12) & 3, c.rcg_m & 0xffff, c.rcg_n & 0xffff, c.rcg_d & 0xffff,
        c.rcg_dfsr, (c.rcg_dfsr & 1) ? "on" : "off", c.post_div);
    if (c.rcg_dfsr & 1) {
        for (unsigned l = 0; l < 8; l += 4)
            note("gcc: dfs %u-%u: %u Hz (cfg %x) | %u Hz (cfg %x) | %u Hz (cfg %x) | %u Hz (cfg %x)", l, l + 3, c.dfs_hz[l], c.dfs_cfg[l],
                c.dfs_hz[l + 1], c.dfs_cfg[l + 1], c.dfs_hz[l + 2], c.dfs_cfg[l + 2], c.dfs_hz[l + 3], c.dfs_cfg[l + 3]);
    }
}

bool noteSeState() {
    struct boston_bt_se_state s;
    if (!boston_bt_geni_se_state(&s)) {note("se5: not clocked (branch or AHB off): its registers are not read"); return false;}
    note("se5: fw %08x (protocol %u, 2 = UART) s_fw %08x if_disable %x status %08x qup %08x", s.fw_rev, (s.fw_rev >> 8) & 0xff,
        s.s_fw_rev, s.if_disable, s.status, s.qup_version);
    note("se5: hw0 %08x (tx fifo %u x %u bit) hw1 %08x (rx fifo %u) clk_sel %x m_clk %08x s_clk %08x dma_mode %x", s.hw_param0,
        (s.hw_param0 >> 16) & 0x3f, (s.hw_param0 >> 24) & 0x3f, s.hw_param1, (s.hw_param1 >> 16) & 0x3f, s.clk_sel, s.m_clk_cfg,
        s.s_clk_cfg, s.dma_mode);
    note("se5: ios %x (rx %u cts %s) se_irq_en %x tx_trans_cfg %x manual_rfr %08x loopback %x", s.ios, s.ios & 1,
        (s.ios & 2) ? "deasserted" : "asserted", s.se_irq_en, s.tx_trans_cfg, s.manual_rfr, s.loopback);
    return true;
}

// ---- stages -------------------------------------------------------------------------------------------------------------------

int stageSurvey() {
    if (!boston_bt_geni_map() || !mapTlmm()) {snprintf(gResult, sizeof gResult, "survey: mapping failed"); return -ENOMEM;}
    noteClockState();
    const bool clocked = noteSeState();
    static const struct {unsigned gpio; const char *what;} pins[] = {
        {kPinCts, "uart cts"}, {kPinRts, "uart rts"}, {kPinTx, "uart tx"}, {kPinRx, "uart rx"}, {kPinSwCtrl, "bt sw_ctrl"},
        {kPinBtEnSleep, "bt_en_sleep"},
    };
    unsigned funcs = 0;
    for (unsigned i = 0; i < sizeof pins / sizeof pins[0]; i++) {
        notePin(pins[i].gpio, pins[i].what);
        if (i < 4) funcs |= ((*cfgReg(pins[i].gpio) >> 2) & 0xfu) << (4 * i);
    }
    unsigned found = 0;
    for (const Rail &r : kRails) {
        const uint32_t address = boston_rpmh_address(r.name);
        found += address != 0;
        note("rail %s (%s, %u mV): cmd-db %#x", r.name, r.what, r.mv, address);
        noteRailPmic(r);
    }
    static const char *const bcms[] = {"QUP0", "QUP1", "QUP2", "QP0", "QP1"};
    char line[120] = "cmd-db bcm:";
    for (const char *b : bcms) {
        char one[24];
        snprintf(one, sizeof one, " %s=%#x", b, boston_rpmh_address(b));
        strlcat(line, one, sizeof line);
    }
    note("%s", line);
    uint32_t id, control, status, enable;
    boston_rpmh_tcs_state(&id, &control, &status, &enable);
    note("rsc drv2: id %08x (version %u.%u), tcs2 control %08x status %08x (%s) cmd_enable %08x", id, (id >> 16) & 0xff, (id >> 8) & 0xff,
        control, status, status ? "idle" : "busy", enable);
    snprintf(gResult, sizeof gResult, "survey: se5 %s, pins 14-17 func %x/%x/%x/%x, sw_ctrl %u, rails in cmd-db %u/4 (detail: bt.log)",
        clocked ? "clocked" : "not clocked", funcs & 0xf, (funcs >> 4) & 0xf, (funcs >> 8) & 0xf, (funcs >> 12) & 0xf, swCtrl(), found);
    return 0;
}

// Loopback: sends bytes and reads them back within timeoutMs.
int loop(const char *what, const uint8_t *bytes, size_t n, unsigned timeoutMs, char *summary, size_t size) {
    uint8_t got[32];
    size_t have = 0;
    (void)boston_bt_geni_read(got, sizeof got);   // stale bytes out
    int rc = boston_bt_geni_write(bytes, n, 200);
    if (rc) {
        snprintf(summary, size, "%s tx %d", what, rc);
        note("loopback %s: tx failed %d (%s)", what, rc, boston_bt_geni_error());
        return rc;
    }
    const uint64_t deadline = nowMs() + timeoutMs;
    while (have < n && nowMs() < deadline) {
        have += boston_bt_geni_read(got + have, sizeof got - have);
        if (have < n) IOSleep(1);
    }
    char line[100];
    hex(line, sizeof line, got, have);
    const bool ok = have == n && !memcmp(got, bytes, n);
    note("loopback %s: %u/%u bytes back%s: %s", what, (unsigned)have, (unsigned)n, ok ? ", match" : ", MISMATCH", line);
    snprintf(summary, size, "%s %s", what, ok ? "ok" : have ? "mismatch" : "nothing");
    return ok ? 0 : -EIO;
}

int stageClocks() {
    uint32_t hz = 0;
    if (!boston_bt_geni_map() || !mapTlmm()) {snprintf(gResult, sizeof gResult, "clocks: mapping failed"); return -ENOMEM;}
    if (gKept || gPinsMuxed || gRailsOn) {   // the loopback re-initialises the engine: never under a powered, muxed controller
        snprintf(gResult, sizeof gResult, "clocks: refused, the controller is powered (bt version keep): run `bt off` first");
        return -EBUSY;
    }
    noteClockState();
    int rc = clocksOn(&hz);
    if (rc) {
        noteClockState();
        snprintf(gResult, sizeof gResult, "clocks: failed %d: %s", rc, boston_bt_geni_error());
        return rc;
    }
    noteClockState();
    (void)noteSeState();
    static const uint8_t pattern[16] = {0x01, 0x55, 0xaa, 0x00, 0xff, 0x04, 0x0e, 0x7e, 0x81, 0x42, 0x24, 0x18, 0xc0, 0xfc, 0x19, 0x80};
    char a[40] = "115200/rtscts -", b[40] = "2400 c0 -", c[40] = "115200 fc -";
    int rcA = -1, rcB = -1, rcC = -1;
    rc = boston_bt_geni_open(115200, BOSTON_BT_FLOW_AUTO, true);
    if (rc) {
        note("engine open failed %d: %s", rc, boston_bt_geni_error());
    } else {
        rcA = loop("115200/rtscts", pattern, sizeof pattern, 100, a, sizeof a);
        if (!aborted() && !boston_bt_geni_reconfigure(2400, BOSTON_BT_FLOW_OFF_RTS_OFF)) rcB = loop("2400 c0", &kPulseOff, 1, 400, b, sizeof b);
        if (!aborted() && !boston_bt_geni_reconfigure(115200, BOSTON_BT_FLOW_OFF_RTS_OFF)) rcC = loop("115200 fc", &kPulseOn, 1, 100, c, sizeof c);
        struct boston_bt_uart_stats st;
        boston_bt_geni_stats(&st);
        note("uart stats: tx %u rx %u line errors %u overruns %u tx timeouts %u cancels %u aborts %u", st.tx_bytes, st.rx_bytes,
            st.line_errors, st.rx_overruns, st.tx_timeouts, st.cancels, st.aborts);
        boston_bt_geni_close();
    }
    const int dfs = boston_bt_geni_dfs_level();
    const unsigned os = boston_bt_geni_oversampling();
    powerDown(false);
    noteClockState();
    if (!rc) rc = rcA ? rcA : rcB ? rcB : rcC;
    snprintf(gResult, sizeof gResult, "clocks: se5 %u Hz (%s %d, x%u), loopback %s, %s, %s; clocks off again%s", hz, dfs >= 0 ? "dfs" : "manual",
        dfs, os, a, b, c, rc && rcA < 0 && rcB < 0 && rcC < 0 ? " (engine did not open)" : "");
    return rc;
}

int stageVersion(bool keep) {
    uint32_t hz = 0;
    int rc;
    bool txWorked = false, gotVersion = false, ctsStall = false;
    Event e;

    memset(&gVersion, 0, sizeof gVersion);
    memset(&gLocal, 0, sizeof gLocal);
    gResetStatus = -1;
    gRxTotal = 0;
    gAccLen = gJunkLen = 0;
    const char *failure = nullptr;

    if (!boston_bt_geni_map() || !mapTlmm()) {snprintf(gResult, sizeof gResult, "version: mapping failed"); return -ENOMEM;}
    if (gPinsMuxed || gRailsOn || boston_bt_geni_clocks_are_on()) {note("version: powering down what an earlier stage left on"); powerDown(true);}

    // 1. Clocks and the engine, configured before the pins are muxed so TX idles high and RTS reads "not ready".
    rc = clocksOn(&hz);
    if (rc) {failure = "clocks"; goto out;}
    rc = boston_bt_geni_open(2400, BOSTON_BT_FLOW_OFF_RTS_OFF, false);
    if (rc) {note("engine open failed %d: %s", rc, boston_bt_geni_error()); failure = "engine"; goto out;}
    (void)noteSeState();

    // 2. Rails in the stock order.
    for (unsigned i = 0; i < 4; i++) {
        rc = boston_rpmh_vrm_vote(BOSTON_RPMH_CLIENT_BT, kRails[i].name, kRails[i].mv, true);
        uint32_t status[3];
        bool confirmed = false;
        boston_rpmh_last_request(status, &confirmed);
        note("rail %s (%s) %u mV HPM on: %d (%s; cmd status %#x %#x %#x)", kRails[i].name, kRails[i].what, kRails[i].mv, rc,
            confirmed ? "confirmed" : "not confirmed", status[0], status[1], status[2]);
        if (rc) {failure = "rail vote"; goto out;}
        gRailsOn |= 1u << i;
        IOSleep(2);
    }
    IOSleep(10);
    for (const Rail &r : kRails) noteRailPmic(r);
    note("sw_ctrl (gpio61) after rails: %u", swCtrl());
    if (aborted()) {rc = -ECANCELED; failure = "aborted"; goto out;}

    // 3. Pins to the UART.
    for (unsigned g = kPinCts; g <= kPinRx; g++) notePin(g, "before mux");
    muxPins();
    IOSleep(2);
    for (unsigned g = kPinCts; g <= kPinRx; g++) notePin(g, "uart");
    drainUnsolicited("rx before the pulses");

    // 4. Pulses, port reopen at 115200 8N1, EDL version request. A second try if the first gets nothing; with CTS ignored (RTS
    // forced ready) if the first stalled on CTS.
    for (unsigned attempt = 0; attempt < 2 && !gotVersion && !aborted(); attempt++) {
        const enum boston_bt_flow flow = attempt && ctsStall ? BOSTON_BT_FLOW_OFF_RTS_ON : BOSTON_BT_FLOW_AUTO;
        note("attempt %u: off pulse at 2400, on pulse at 115200, then 115200 %s", attempt + 1,
            flow == BOSTON_BT_FLOW_AUTO ? "with RTS/CTS" : "with CTS ignored and RTS forced ready");
        rc = pulse(kPulseOff, 2400);
        if (rc) {failure = "off pulse"; goto out;}
        IOSleep(5);
        rc = pulse(kPulseOn, 115200);
        if (rc) {failure = "on pulse"; goto out;}
        (void)boston_bt_geni_reconfigure(115200, BOSTON_BT_FLOW_AUTO);   // hci_qca: flow control back on, then 100 ms to boot
        IOSleep(100);
        drainUnsolicited("rx during the 100 ms boot wait");
        rc = boston_bt_geni_open(115200, flow, false);   // hci_qca reopens the port after the pulses
        if (rc) {note("engine reopen failed %d: %s", rc, boston_bt_geni_error()); failure = "engine reopen"; goto out;}
        const uint32_t ios = boston_bt_geni_ios();
        note("after reopen: ios %#x (rx line %u, cts %s), sw_ctrl %u", ios, ios & 1, (ios & 2) ? "deasserted" : "asserted", swCtrl());
        const uint8_t request = kEdlVersionRequest;
        rc = sendCommand(kOpEdl, &request, 1);
        if (rc) {
            ctsStall = (boston_bt_geni_ios() & 2u) != 0;
            continue;
        }
        txWorked = true;
        rc = waitReply(kOpEdl, true, 1500, &e);
        if (rc) {note("version request: no usable reply (%d), %u bytes received in all", rc, gRxTotal); continue;}
        noteBytes("version reply bytes", e.p, e.len);
        gotVersion = decodeVersion(e);
    }

    // 5. HCI_Reset and Read Local Version, whenever the transmitter works.
    if (txWorked && !aborted()) {
        if (!sendCommand(kOpReset, nullptr, 0)) {
            const int r = waitReply(kOpReset, false, 2000, &e);
            gResetStatus = r ? r : (e.len >= 4 ? e.p[3] : -EILSEQ);
            note("HCI_Reset: %s %d", r ? "no reply" : "status", gResetStatus);
        }
        if (!sendCommand(kOpLocalVersion, nullptr, 0)) {
            const int r = waitReply(kOpLocalVersion, false, 1000, &e);
            if (!r && e.len >= 12) {
                gLocal.status = e.p[3];
                gLocal.hciVersion = e.p[4];
                gLocal.hciRevision = le16(e.p + 5);
                gLocal.lmpVersion = e.p[7];
                gLocal.manufacturer = le16(e.p + 8);
                gLocal.lmpSubversion = le16(e.p + 10);
                gLocal.valid = gLocal.status == 0;
                note("Read Local Version: status %u hci %u rev %#06x lmp %u subversion %#06x manufacturer %#06x%s", gLocal.status,
                    gLocal.hciVersion, gLocal.hciRevision, gLocal.lmpVersion, gLocal.lmpSubversion, gLocal.manufacturer,
                    gLocal.manufacturer == 0x1d ? " (Qualcomm)" : "");
            } else {
                note("Read Local Version: no reply (%d)", r);
            }
        }
    }
    {
        struct boston_bt_uart_stats st;
        boston_bt_geni_stats(&st);
        note("uart stats: tx %u rx %u line errors %u overruns %u tx timeouts %u cancels %u aborts %u", st.tx_bytes, st.rx_bytes,
            st.line_errors, st.rx_overruns, st.tx_timeouts, st.cancels, st.aborts);
    }
    if (!gotVersion && aborted()) {
        rc = -ECANCELED;
        failure = "aborted";
    } else if (!gotVersion) {
        rc = rc ? rc : -EIO;
        failure = !txWorked ? (ctsStall ? "TX stalled on CTS" : "TX failed") : gRxTotal ? "reply not understood" : "no reply";
    } else {
        rc = 0;
    }

out:
    if (aborted() && !failure) failure = "aborted";
    const bool stayOn = keep && !aborted();
    if (!stayOn) powerDown(true);
    else {gKept = true; note("keep: rails, pins, engine and clocks stay on until `bt off`");}
    if (gotVersion) {
        const unsigned cr = ((gVersion.rom & 0xf00u) >> 4) | (gVersion.rom & 0xfu);
        snprintf(gResult, sizeof gResult, "version: soc %#010x rom %#06x patch %#06x product %#x (%s) -> crbtfw%02x.tlv+crnv%02x%s.bin; reset %d; "
            "lmp %u/%#06x mfr %#06x; %s", gVersion.soc, gVersion.rom, gVersion.patch, gVersion.product, gVersion.envelope == 1 ? "vse" : "cc",
            cr, cr, gVersion.soc == kWcn3991SocId ? "u" : "", gResetStatus, gLocal.lmpVersion, gLocal.lmpSubversion, gLocal.manufacturer,
            stayOn ? "left ON (bt off)" : "powered off");
    } else {
        const bool uartCause = failure && (!strncmp(failure, "clocks", 6) || !strncmp(failure, "engine", 6) || !strncmp(failure, "TX", 2) ||
            !strcmp(failure, "off pulse") || !strcmp(failure, "on pulse"));
        snprintf(gResult, sizeof gResult, "version: FAILED at %s (%d%s%s), rx %u bytes, reset %d; %s", failure ? failure : "?", rc,
            uartCause ? ": " : "", uartCause ? boston_bt_geni_error() : "", gRxTotal, gResetStatus, stayOn ? "left ON (bt off)" : "powered off");
    }
    return rc;
}

int stageOff() {
    if (!boston_bt_geni_map() || !mapTlmm()) {snprintf(gResult, sizeof gResult, "off: mapping failed"); return -ENOMEM;}
    powerDown(true);
    snprintf(gResult, sizeof gResult, "off: pins %s, rail owners %#x/%#x/%#x/%#x, clocks %s", gPinsSaved ? "still saved?" : "restored",
        boston_rpmh_vrm_owners(kRails[0].name), boston_rpmh_vrm_owners(kRails[1].name), boston_rpmh_vrm_owners(kRails[2].name),
        boston_rpmh_vrm_owners(kRails[3].name), boston_bt_geni_clocks_are_on() ? "ON" : "off");
    return 0;
}

// ---- the stage thread ---------------------------------------------------------------------------------------------------------

void worker(void *parameter, wait_result_t) {
    const uintptr_t p = reinterpret_cast<uintptr_t>(parameter);
    const unsigned stage = (unsigned)(p & 0xff), delay = (unsigned)(p >> 16);
    const bool keep = (p & 0x100) != 0;
    for (unsigned s = 0; s < delay && !aborted(); s++) IOSleep(1000);
    if (aborted() && stage != kOff) {
        snprintf(gResult, sizeof gResult, "%s: cancelled before it started", stageName(stage));
        gLastStage = stage;
        gLastRc = -ECANCELED;
        __atomic_store_n(&gAbort, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gBusy, 0u, __ATOMIC_RELEASE);
        return;
    }
    gRuns++;
    note("stage %s%s starts (run %u)", stageName(stage), keep ? " keep" : "", gRuns);
    const uint64_t start = nowMs();
    int rc = -EINVAL;
    switch (stage) {
    case kSurvey: rc = stageSurvey(); break;
    case kClocks: rc = stageClocks(); break;
    case kVersion: rc = stageVersion(keep); break;
    case kOff: rc = stageOff(); break;
    default: break;
    }
    gLastStage = stage;
    gLastRc = rc;
    note("stage %s done: %d in %u ms: %s", stageName(stage), rc, (unsigned)(nowMs() - start), gResult);
    __atomic_store_n(&gAbort, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gBusy, 0u, __ATOMIC_RELEASE);
}

bool start(unsigned stage, bool keep, unsigned delay) {
    uint32_t expected = 0;
    if (!__atomic_compare_exchange_n(&gBusy, &expected, stage, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) return false;
    __atomic_store_n(&gAbort, 0u, __ATOMIC_RELEASE);
    const uintptr_t p = stage | (keep ? 0x100u : 0u) | ((uintptr_t)delay << 16);
    thread_t thread = nullptr;
    if (kernel_thread_start(worker, reinterpret_cast<void *>(p), &thread) != KERN_SUCCESS) {
        __atomic_store_n(&gBusy, 0u, __ATOMIC_RELEASE);
        return false;
    }
    thread_deallocate(thread);
    return true;
}

bool wordIs(const char *s, size_t n, const char *word) {return strlen(word) == n && !strncmp(s, word, n);}

}  // namespace

// ---- entry points -------------------------------------------------------------------------------------------------------------

extern "C" const char *boston_bt_status_str(void) {
    static char line[400];
    const unsigned busy = __atomic_load_n(&gBusy, __ATOMIC_ACQUIRE);
    snprintf(line, sizeof line, "%s%s | power: clocks %s, pins %s, rails %x%s | last %s rc %d: %s", busy ? "running " : "idle",
        busy ? stageName(busy) : "", boston_bt_geni_clocks_are_on() ? "on" : "off", gPinsMuxed ? "uart" : "gpio", gRailsOn,
        gKept ? " (kept)" : "", stageName(gLastStage), gLastRc, gResult);
    return line;
}

extern "C" unsigned boston_bt_log(unsigned i, char *out, unsigned len) {
    const unsigned next = __atomic_load_n(&gRingNext, __ATOMIC_ACQUIRE), first = next > kRingLines ? next - kRingLines : 0;
    if (!out || !len || first + i >= next) return 0;
    return (unsigned)snprintf(out, len, "[usb] BT: %s\r\n", gRing[(first + i) % kRingLines]);
}

extern "C" int boston_bt_command(const char *args, char *out, size_t size) {
    if (!out || !size) return -EINVAL;
    const char *p = args ? args : "";
    while (*p == ' ' || *p == '\t') p++;
    const char *word = p;
    while (*p && *p != ' ' && *p != '\t') p++;
    const size_t n = (size_t)(p - word);
    while (*p == ' ' || *p == '\t') p++;
    const bool keep = !strncmp(p, "keep", 4);

    unsigned stage = kNone;
    if (n == 0 || wordIs(word, n, "status")) {
        snprintf(out, size, "[usb] BT: %s\r\n", boston_bt_status_str());
        return 0;
    }
    if (wordIs(word, n, "survey")) stage = kSurvey;
    else if (wordIs(word, n, "clocks")) stage = kClocks;
    else if (wordIs(word, n, "version")) stage = kVersion;
    else if (wordIs(word, n, "off")) stage = kOff;
    if (stage == kNone) {
        snprintf(out, size, "[usb] BT: usage: bt [status|survey|clocks|version [keep]|off]; detail in bt.log / dmesg \"boston bt:\"\r\n");
        return -EINVAL;
    }
    const unsigned busy = __atomic_load_n(&gBusy, __ATOMIC_ACQUIRE);
    if (busy) {
        if (stage == kOff) {
            __atomic_store_n(&gAbort, 1u, __ATOMIC_RELEASE);
            snprintf(out, size, "[usb] BT: %s is running: abort requested, it powers everything down when it stops (bt for status)\r\n",
                stageName(busy));
        } else {
            snprintf(out, size, "[usb] BT: busy with %s; try again when `bt` says idle\r\n", stageName(busy));
        }
        return -EBUSY;
    }
    if (!start(stage, keep && stage == kVersion, 0)) {
        snprintf(out, size, "[usb] BT: could not start %s (busy or no thread)\r\n", stageName(stage));
        return -EBUSY;
    }
    snprintf(out, size, "[usb] BT: %s%s started; `bt` for the result, bt.log for detail\r\n", stageName(stage),
        keep && stage == kVersion ? " keep" : "");
    return 0;
}

// BostonInput.c: boston-bt=N runs stage N (1 survey, 2 clocks, 3 version) once, boston-bt-delay seconds (default 20) after init.
extern "C" void boston_bt_init(void) {
    unsigned mode = 0, delay = 20;
    PE_parse_boot_argn("boston-bt", &mode, sizeof(mode));
    PE_parse_boot_argn("boston-bt-delay", &delay, sizeof(delay));
    if (mode < kSurvey || mode > kVersion) return;
    if (delay > 600) delay = 600;
    printf("boston bt: boston-bt=%u: stage %s in %u s\n", mode, stageName(mode), delay);
    if (!start(mode, false, delay)) printf("boston bt: could not start the boot stage\n");
}
