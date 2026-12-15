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
 *   bt firmware milestone 4: as `bt version` up to the version reply, then the rampatch + NVM pair the reply selects (stock HAL
 *               table: boston answers APACHE_VER_1_2_1 -> apbtfw11.tlv + apnv11.bin) read in place from the ext4 partition
 *               bluetooth_a (else bluetooth_b), the rampatch sent in 243-byte EDL segments as its download mode says, the NVM with
 *               in-band sleep and deep sleep off and the UART baud code of the line, HCI_Reset, Read Local Version, a locally
 *               administered BD address (0xFC14) read back (0x1009), a 10 s passive LE scan that counts advertising reports and
 *               distinct addresses (counts only), scan off, everything off. `bt firmware 3m` first moves the line to 3000000 baud
 *               (0xFC48, SE clock 48 MHz); `keep` leaves the controller up (until `bt off`).
 *   bt host     milestone 5 (package/BostonBtHost.cpp): iOS's own bluetoothd takes the controller. `bt firmware`'s bring-up without
 *               the scan (plus the BD address in NVM tag 2, so bluetoothd's HCI_Reset keeps it), the controller left up, then the
 *               UART.SK transport (com.apple.uart.sk.bluetooth, kern.qbt_power_on for BlueTool) moves H4 packets until `bt off`.
 *               `bt host 3m` runs the line at 3000000. boston-bt=5 starts it at boot.
 *   bt off      off pulse if the UART is up, engine stopped, pins restored, Bluetooth's rail votes dropped, clocks off.
 *   bt          one status line.
 * Detail: printf "boston bt: ..." and the last 128 lines through boston_bt_log (USB `bt.log`).
 *
 * Provenance: the stage layout and the GENI/GCC facts follow package/RuanBluetooth.cpp and RuanGeniUart.c (ruan port, from
 * filipnavara/UniXNU-asteroids 9f07af3, BSD-2-Clause-Patent); the RPMh vote follows package/BostonTouch.c. The WCN399x protocol
 * (power pulses, EDL version request and its two reply envelopes, ROM -> file name rule) is written from the facts in Linux
 * hci_qca.c / btqca.c (GPL-2.0: no code copied) as summarised in the boston Bluetooth plan. Milestone 4's download, baud change and
 * NVM handling follow what the stock vendor HAL (android.hardware.bluetooth@1.0-impl-qti.so: PatchDLManager's LoadPatchMaptable,
 * ReadTlvInfo, TlvDnldReq, SetBaudRateReq) does, read from its disassembly, and the same btqca facts; the TLV/NVM logic lives in
 * BostonBtFirmware.c and the partition reader in BostonPartFile.c. The HCI commands of the address read-back and the LE scan are the
 * Bluetooth Core specification's.
 */
#include <IOKit/IOLib.h>
#include <IOKit/IORegistryEntry.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <libkern/c++/OSData.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <stdarg.h>
#include <string.h>
#include "BostonBtFirmware.h"
#include "BostonBtHost.h"
#include "BostonGeniUart.h"
#include "BostonPartFile.h"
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
// Milestone 4. Vendor: EDL_PATCH_TLV_REQ (0xfc00 [0x1e, n, data]) answered by the vendor event [0x00 (command response),
// 0x04 (TLV download response), status]; the baud change 0xfc48 [code]; EDL_WRITE_BD_ADDR 0xfc14 [6 address bytes, LSB first].
constexpr uint16_t kOpSetBaud = 0xfc48, kOpWriteBdAddr = 0xfc14, kOpNop = 0x0000;
constexpr uint8_t kEdlTlvRequest = 0x1e, kEdlCmdResponse = 0x00, kEdlTlvResponse = 0x04;
// Core specification: Set Event Mask, Read BD_ADDR, LE Set Event Mask / Scan Parameters / Scan Enable, LE Meta event 0x3e with the
// LE Advertising Report sub-event 0x02, Hardware Error event 0x10.
constexpr uint16_t kOpSetEventMask = 0x0c01, kOpReadBdAddr = 0x1009, kOpLeSetEventMask = 0x2001, kOpLeScanParams = 0x200b,
    kOpLeScanEnable = 0x200c;
constexpr uint8_t kEvLeMeta = 0x3e, kEvHardwareError = 0x10, kLeAdvReport = 0x02;
constexpr unsigned kScanMs = 10000;

enum Stage : unsigned { kNone = 0, kSurvey = 1, kClocks = 2, kVersion = 3, kFirmware = 4, kOff = 5, kHost = 6 };
const char *stageName(unsigned s) {
    static const char *const names[] = {"none", "survey", "clocks", "version", "firmware", "off", "host"};
    return s < 7 ? names[s] : "?";
}
// Stage options (bits above the stage number in the thread parameter).
constexpr uintptr_t kOptKeep = 0x100, kOpt3m = 0x200;

// ---- log ring (one writer: the stage thread) ------------------------------------------------------------------------------------

constexpr unsigned kRingLines = 128, kRingWidth = 256;   // a bt.log line fits UsbDebugCdc's 512-byte buffer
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
char gResult[300] = "nothing run yet";
char gPhase[64];                    // what a long stage is doing now (status line; written by the stage thread only)
bool gKept;                         // `bt version keep` left it powered
unsigned gRailsOn;                  // bit per kRails entry voted by this file
bool gPinsSaved, gPinsMuxed;
uint32_t gSavedCfg[4], gSavedIo[4];
vm_offset_t gTlmm;
Version gVersion;
LocalVersion gLocal;
int gResetStatus = -1;
boston_bt_fw_choice gChoice;        // the rampatch/NVM pair for gVersion
int gChoiceRc = -1;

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
// While a scan runs, raw bytes (junk, partial frames) may hold other devices' addresses: they are counted, never logged. Outside a
// scan the first 16 junk runs of a stage are logged (the ring has 128 lines).
bool gRawPrivate;
unsigned gJunkLogged;
uint32_t gJunkBytes;

void noteRaw(const char *what, const uint8_t *bytes, size_t n) {
    if (gRawPrivate) {gJunkBytes += (uint32_t)n; return;}
    noteBytes(what, bytes, n);
}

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
    if (!gJunkLen) return;
    if (gRawPrivate || gJunkLogged >= 16) gJunkBytes += (uint32_t)gJunkLen;
    else {gJunkLogged++; noteBytes("rx bytes outside an event", gJunk, gJunkLen);}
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
    if (e.code == kEvLeMeta) {   // LE events carry other devices' addresses: never logged, only counted
        note("rx event 3e (LE sub-event %02x) len %u: not logged", e.len ? e.p[0] : 0, e.len);
        return;
    }
    snprintf(what, sizeof what, "rx event %02x len %u", e.code, e.len);
    noteBytes(what, e.p, e.len);
}

void drainUnsolicited(const char *when) {
    IOSleep(5);
    pull();
    Event e;
    while (takeEvent(&e)) noteEvent(e);
    if (gAccLen) {
        noteRaw(when, gAcc, gAccLen);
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
            if (gAccLen) noteRaw("rx partial frame at timeout", gAcc, gAccLen);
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
    note("version: product %#x soc %#010x rom %#06x patch(build) %#06x, %s envelope", gVersion.product, gVersion.soc, gVersion.rom,
        gVersion.patch, envelope == 1 ? "vendor-event (WCN3990-style)" : "command-complete (WCN3991-style)");
    // The pair: the stock HAL's table by (soc, product, rom), else btqca's family rule (BostonBtFirmware.c).
    gChoiceRc = boston_bt_fw_select(gVersion.soc, (uint16_t)gVersion.product, gVersion.rom, &gChoice);
    if (gChoiceRc) note("version: no firmware rule for soc %#010x (neither Cherokee 0x4001xxxx nor Apache 0x4002xxxx)", gVersion.soc);
    else note("version: %s (%s, %s) -> %s + %s, NVM tag 17 baud byte %u", gChoice.name,
        gChoice.family == BOSTON_BT_FAMILY_APACHE ? "Apache/WCN3988 class" : "Cherokee/WCN399x class",
        gChoice.exact ? "stock HAL table" : "family rule, not in the stock table", gChoice.patch, gChoice.nvm, gChoice.baud_index);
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

// Milestones 3 and 4 share the way up: clocks, the engine at 2400 with RTS "not ready", the rails in btpower order, the pins, the
// power pulses and the EDL version request (two tries). A hard failure sets b.failure (the caller powers down); otherwise b says
// whether the transmitter worked and a version was decoded. Returns the last rc.
struct BringUp {
    bool txWorked, gotVersion, ctsStall;
    const char *failure;
};

int bringUp(BringUp &b) {
    uint32_t hz = 0;
    int rc;
    Event e;

    b = BringUp{};
    memset(&gVersion, 0, sizeof gVersion);
    memset(&gLocal, 0, sizeof gLocal);
    gChoiceRc = -1;
    gResetStatus = -1;
    gRxTotal = 0;
    gAccLen = gJunkLen = 0;
    gRawPrivate = false;
    gJunkLogged = 0;
    gJunkBytes = 0;

    // 1. Clocks and the engine, configured before the pins are muxed so TX idles high and RTS reads "not ready".
    rc = clocksOn(&hz);
    if (rc) {b.failure = "clocks"; return rc;}
    rc = boston_bt_geni_open(2400, BOSTON_BT_FLOW_OFF_RTS_OFF, false);
    if (rc) {note("engine open failed %d: %s", rc, boston_bt_geni_error()); b.failure = "engine"; return rc;}
    (void)noteSeState();

    // 2. Rails in the stock order.
    for (unsigned i = 0; i < 4; i++) {
        rc = boston_rpmh_vrm_vote(BOSTON_RPMH_CLIENT_BT, kRails[i].name, kRails[i].mv, true);
        uint32_t status[3];
        bool confirmed = false;
        boston_rpmh_last_request(status, &confirmed);
        note("rail %s (%s) %u mV HPM on: %d (%s; cmd status %#x %#x %#x)", kRails[i].name, kRails[i].what, kRails[i].mv, rc,
            confirmed ? "confirmed" : "not confirmed", status[0], status[1], status[2]);
        if (rc) {b.failure = "rail vote"; return rc;}
        gRailsOn |= 1u << i;
        IOSleep(2);
    }
    IOSleep(10);
    for (const Rail &r : kRails) noteRailPmic(r);
    note("sw_ctrl (gpio61) after rails: %u", swCtrl());
    if (aborted()) {b.failure = "aborted"; return -ECANCELED;}

    // 3. Pins to the UART.
    for (unsigned g = kPinCts; g <= kPinRx; g++) notePin(g, "before mux");
    muxPins();
    IOSleep(2);
    for (unsigned g = kPinCts; g <= kPinRx; g++) notePin(g, "uart");
    drainUnsolicited("rx before the pulses");

    // 4. Pulses, port reopen at 115200 8N1, EDL version request. A second try if the first gets nothing; with CTS ignored (RTS
    // forced ready) if the first stalled on CTS.
    for (unsigned attempt = 0; attempt < 2 && !b.gotVersion && !aborted(); attempt++) {
        const enum boston_bt_flow flow = attempt && b.ctsStall ? BOSTON_BT_FLOW_OFF_RTS_ON : BOSTON_BT_FLOW_AUTO;
        note("attempt %u: off pulse at 2400, on pulse at 115200, then 115200 %s", attempt + 1,
            flow == BOSTON_BT_FLOW_AUTO ? "with RTS/CTS" : "with CTS ignored and RTS forced ready");
        rc = pulse(kPulseOff, 2400);
        if (rc) {b.failure = "off pulse"; return rc;}
        IOSleep(5);
        rc = pulse(kPulseOn, 115200);
        if (rc) {b.failure = "on pulse"; return rc;}
        (void)boston_bt_geni_reconfigure(115200, BOSTON_BT_FLOW_AUTO);   // hci_qca: flow control back on, then 100 ms to boot
        IOSleep(100);
        drainUnsolicited("rx during the 100 ms boot wait");
        rc = boston_bt_geni_open(115200, flow, false);   // hci_qca reopens the port after the pulses
        if (rc) {note("engine reopen failed %d: %s", rc, boston_bt_geni_error()); b.failure = "engine reopen"; return rc;}
        const uint32_t ios = boston_bt_geni_ios();
        note("after reopen: ios %#x (rx line %u, cts %s), sw_ctrl %u", ios, ios & 1, (ios & 2) ? "deasserted" : "asserted", swCtrl());
        const uint8_t request = kEdlVersionRequest;
        rc = sendCommand(kOpEdl, &request, 1);
        if (rc) {
            b.ctsStall = (boston_bt_geni_ios() & 2u) != 0;
            continue;
        }
        b.txWorked = true;
        rc = waitReply(kOpEdl, true, 1500, &e);
        if (rc) {note("version request: no usable reply (%d), %u bytes received in all", rc, gRxTotal); continue;}
        noteBytes("version reply bytes", e.p, e.len);
        b.gotVersion = decodeVersion(e);
    }
    return rc;
}

// The failure word for a bring-up that ended without a version.
const char *noVersionFailure(const BringUp &b) {
    return !b.txWorked ? (b.ctsStall ? "TX stalled on CTS" : "TX failed") : gRxTotal ? "reply not understood" : "no reply";
}

bool uartFailure(const char *failure) {
    return failure && (!strncmp(failure, "clocks", 6) || !strncmp(failure, "engine", 6) || !strncmp(failure, "TX", 2) ||
        !strcmp(failure, "off pulse") || !strcmp(failure, "on pulse"));
}

void noteUartStats() {
    struct boston_bt_uart_stats st;
    boston_bt_geni_stats(&st);
    note("uart stats: tx %u rx %u line errors %u overruns %u tx timeouts %u cancels %u aborts %u", st.tx_bytes, st.rx_bytes,
        st.line_errors, st.rx_overruns, st.tx_timeouts, st.cancels, st.aborts);
}

int stageVersion(bool keep) {
    int rc;
    BringUp b;
    Event e;
    const char *failure = nullptr;

    if (!boston_bt_geni_map() || !mapTlmm()) {snprintf(gResult, sizeof gResult, "version: mapping failed"); return -ENOMEM;}
    if (gPinsMuxed || gRailsOn || boston_bt_geni_clocks_are_on()) {note("version: powering down what an earlier stage left on"); powerDown(true);}

    rc = bringUp(b);
    if (b.failure) {failure = b.failure; goto out;}

    // 5. HCI_Reset and Read Local Version, whenever the transmitter works.
    if (b.txWorked && !aborted()) {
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
    noteUartStats();
    if (!b.gotVersion && aborted()) {
        rc = -ECANCELED;
        failure = "aborted";
    } else if (!b.gotVersion) {
        rc = rc ? rc : -EIO;
        failure = noVersionFailure(b);
    } else {
        rc = 0;
    }

out:
    if (aborted() && !failure) failure = "aborted";
    const bool stayOn = keep && !aborted();
    if (!stayOn) powerDown(true);
    else {gKept = true; note("keep: rails, pins, engine and clocks stay on until `bt off`");}
    if (b.gotVersion) {
        snprintf(gResult, sizeof gResult, "version: soc %#010x rom %#06x patch %#06x product %#x (%s) -> %s %s+%s; reset %d; "
            "lmp %u/%#06x mfr %#06x; %s", gVersion.soc, gVersion.rom, gVersion.patch, gVersion.product, gVersion.envelope == 1 ? "vse" : "cc",
            gChoiceRc ? "no rule" : gChoice.name, gChoiceRc ? "?" : gChoice.patch, gChoiceRc ? "?" : gChoice.nvm, gResetStatus,
            gLocal.lmpVersion, gLocal.lmpSubversion, gLocal.manufacturer, stayOn ? "left ON (bt off)" : "powered off");
    } else {
        const bool uartCause = uartFailure(failure);
        snprintf(gResult, sizeof gResult, "version: FAILED at %s (%d%s%s), rx %u bytes, reset %d; %s", failure ? failure : "?", rc,
            uartCause ? ": " : "", uartCause ? boston_bt_geni_error() : "", gRxTotal, gResetStatus, stayOn ? "left ON (bt off)" : "powered off");
    }
    return rc;
}

// ---- milestone 4: firmware download, BD address, LE scan --------------------------------------------------------------------------

struct FwRun {
    char partition[16];
    size_t patchSize, nvmSize;
    boston_bt_patch_info patch;
    boston_bt_nvm_report nvm;
    unsigned patchSegments, nvmSegments, patchMs, nvmMs, missingCc, unwanted, unwantedLogged;
    uint32_t baud;
    bool baudFellBack, addressFromChipId, addressSet, addressMatch;
    uint8_t address[6];             // most significant octet first (as displayed)
    LocalVersion patched;
};
FwRun gFw;

struct ScanStats {
    uint32_t events, reports, malformed, other, late, byType[6];
    int rssiMin, rssiMax;
    unsigned distinct;
    bool distinctFull;
    uint8_t seen[256][7];           // address type + address of each distinct advertiser (never logged)
};
ScanStats gScan;

// An event no waiter wanted: counted; the first few are logged (LE events never with their bytes, see noteEvent).
void unwanted(const Event &e, const char *what) {
    gFw.unwanted++;
    if (gFw.unwantedLogged >= 8) return;
    gFw.unwantedLogged++;
    note("%s: event %02x len %u not the one awaited:", what, e.code, e.len);
    noteEvent(e);
}

// What a waiter makes of one event.
enum Verdict { kSkip, kDone, kFail };
typedef Verdict (*Matcher)(const Event &e, const void *context);

// Events until the matcher takes one (0, or -EIO when it is an error answer) or timeoutMs pass (-ETIMEDOUT); a Hardware Error
// event ends every wait (-EIO). Bounded; checks the abort flag (-ECANCELED).
int waitMatch(Matcher match, const void *context, unsigned timeoutMs, Event *out, const char *what) {
    const uint64_t deadline = nowMs() + timeoutMs;
    for (;;) {
        pull();
        Event e;
        while (takeEvent(&e)) {
            if (e.code == kEvHardwareError) {
                note("%s: Hardware Error event, code %#x", what, e.len ? e.p[0] : 0);
                *out = e;
                return -EIO;
            }
            const Verdict v = match(e, context);
            if (v == kDone) {*out = e; return 0;}
            if (v == kFail) {note("%s: error answer:", what); noteEvent(e); *out = e; return -EIO;}
            unwanted(e, what);
        }
        if (nowMs() >= deadline) {
            if (gAccLen) noteRaw("rx partial frame at timeout", gAcc, gAccLen);
            flushJunk();
            return -ETIMEDOUT;
        }
        if (aborted()) return -ECANCELED;
        IOSleep(1);
    }
}

bool isComplete(const Event &e, uint16_t opcode) {return e.code == 0x0e && e.len >= 4 && le16(e.p + 1) == opcode;}

// The Command Complete of an opcode (its status is e.p[3]); a failing Command Status for it is an error answer.
Verdict matchComplete(const Event &e, const void *context) {
    const uint16_t opcode = *static_cast<const uint16_t *>(context);
    if (isComplete(e, opcode)) return kDone;
    if (e.code == 0x0f && e.len >= 4 && le16(e.p + 2) == opcode && e.p[0]) return kFail;
    return kSkip;
}

// A segment's acknowledgement: the vendor event [00 04 status] (VSE style) or the 0xfc00 Command Complete (CC style).
Verdict matchTlvAck(const Event &e, const void *context) {
    const bool cc = *static_cast<const bool *>(context);
    if (cc) return isComplete(e, kOpEdl) ? (e.p[3] ? kFail : kDone) : kSkip;
    if (e.code == 0xff && e.len >= 2 && e.p[0] == kEdlCmdResponse && e.p[1] == kEdlTlvResponse) return e.len >= 3 && e.p[2] ? kFail : kDone;
    if (isComplete(e, kOpEdl) && e.p[3]) return kFail;
    return kSkip;
}

// The Command Complete that follows a vendor event (for the opcode, or the no-op 0x0000 one M3 saw after the version event).
Verdict matchTrailingComplete(const Event &e, const void *context) {
    const uint16_t opcode = *static_cast<const uint16_t *>(context);
    if (isComplete(e, opcode)) return e.p[3] ? kFail : kDone;
    if (isComplete(e, kOpNop)) return kDone;
    return kSkip;
}

// Any vendor event, or the opcode's Command Complete (0xfc48, 0xfc14: Linux waits for the vendor event, the HAL reads both).
Verdict matchVendorOrComplete(const Event &e, const void *context) {
    const uint16_t opcode = *static_cast<const uint16_t *>(context);
    if (e.code == 0xff) return kDone;
    if (isComplete(e, opcode)) return e.p[3] ? kFail : kDone;
    return kSkip;
}

// Sends a command without logging it (the download's segments).
int sendQuiet(uint16_t opcode, const uint8_t *params, uint8_t plen, unsigned timeoutMs) {
    uint8_t packet[4 + 255];
    packet[0] = 0x01;
    packet[1] = (uint8_t)opcode;
    packet[2] = (uint8_t)(opcode >> 8);
    packet[3] = plen;
    if (plen) memcpy(packet + 4, params, plen);
    return boston_bt_geni_write(packet, 4u + plen, timeoutMs);
}

// A command and its Command Complete: a negative errno, or the HCI status (0 = success).
int hciCommand(uint16_t opcode, const uint8_t *params, uint8_t plen, unsigned timeoutMs, Event *e, const char *what) {
    int rc = sendCommand(opcode, params, plen);
    if (rc) return rc;
    rc = waitMatch(matchComplete, &opcode, timeoutMs, e, what);
    if (rc) {note("%s: no command complete for %04x (%d)", what, opcode, rc); return rc;}
    if (e->p[3]) {note("%s: %04x failed with HCI status %#x", what, opcode, e->p[3]); noteEvent(*e);}
    return e->p[3];
}

// Events that arrive while no acknowledgement is due (mode 3 segments): an error answer stops the download, the rest is counted.
int pollErrors(const char *what) {
    pull();
    Event e;
    const bool cc = gVersion.envelope == 2;
    while (takeEvent(&e)) {
        if (e.code == kEvHardwareError) {note("%s: Hardware Error event, code %#x", what, e.len ? e.p[0] : 0); return -EIO;}
        const Verdict v = matchTlvAck(e, &cc);
        if (v == kFail) {note("%s: error answer during the download:", what); noteEvent(e); return -EIO;}
        if (v == kDone) note("%s: an acknowledgement nobody asked for (segments are not acknowledged in this mode)", what);
        else unwanted(e, what);
    }
    return 0;
}

// A locally administered unicast address, the same at every boot, from a non-secret source: FNV-1a 64 of "unixnu-bluetooth" and
// /chosen/unique-chip-id (RuanBluetooth.cpp's rule, so the iOS side can publish the same one), its low six bytes, the first
// (most significant) octet with bit 1 set and bit 0 clear. Without a chip id: the constant 02:00:b0:57:0b:7e. The device's own
// address (androidboot.btmacaddr) is never read.
bool deriveAddress(uint8_t a[6]) {
    static const uint8_t fallback[6] = {0x02, 0x00, 0xb0, 0x57, 0x0b, 0x7e};
    IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
    OSData *id = chosen ? OSDynamicCast(OSData, chosen->getProperty("unique-chip-id")) : nullptr;
    bool fromId = false;
    if (id && id->getLength()) {
        static const char domain[] = "unixnu-bluetooth";
        uint64_t h = 0xcbf29ce484222325ull;
        for (unsigned i = 0; i + 1 < sizeof domain; i++) h = (h ^ (uint8_t)domain[i]) * 0x100000001b3ull;
        const uint8_t *seed = static_cast<const uint8_t *>(id->getBytesNoCopy());
        bool nonzero = false;
        for (unsigned i = 0; i < id->getLength(); i++) {nonzero |= seed[i] != 0; h = (h ^ seed[i]) * 0x100000001b3ull;}
        if (nonzero) {
            for (unsigned i = 0; i < 6; i++) a[i] = (uint8_t)(h >> (8 * i));
            fromId = true;
        }
    }
    OSSafeReleaseNULL(chosen);
    if (!fromId) memcpy(a, fallback, 6);
    a[0] = (uint8_t)((a[0] & 0xfcu) | 0x02u);
    return fromId;
}

// Both files from the same partition: bluetooth_a, else bluetooth_b.
int readFirmware(uint8_t **patch, uint8_t **nvm, char *why, size_t whySize) {
    static const char *const parts[] = {"bluetooth_a", "bluetooth_b"};
    int rc = ENXIO, first = 0;
    why[0] = 0;
    for (const char *part : parts) {
        char path[48];
        snprintf(path, sizeof path, "image/%s", gChoice.patch);
        rc = boston_part_file_read(part, path, BOSTON_BT_FW_MAX_FILE, patch, &gFw.patchSize);
        if (!rc) {
            snprintf(path, sizeof path, "image/%s", gChoice.nvm);
            rc = boston_part_file_read(part, path, BOSTON_BT_FW_MAX_FILE, nvm, &gFw.nvmSize);
            if (rc) {
                boston_part_file_free(*patch, gFw.patchSize);
                *patch = nullptr;
                gFw.patchSize = 0;
            }
        }
        note("firmware: %s /image/%s + %s: %s%d", part, gChoice.patch, gChoice.nvm, rc ? "errno " : "", rc);
        if (!rc) {
            strlcpy(gFw.partition, part, sizeof gFw.partition);
            note("firmware: %u + %u bytes read from %s (in place, read only)", (unsigned)gFw.patchSize, (unsigned)gFw.nvmSize, part);
            return 0;
        }
        if (!first) first = rc;
        const size_t used = strlen(why);
        snprintf(why + used, whySize - used, "%s%s errno %d", used ? ", " : "", part, rc);
        if (rc == ENOENT) {
            char list[176];
            if (!boston_part_file_list(part, "image", list, sizeof list)) note("firmware: %s /image holds: %s", part, list);
        }
    }
    const size_t used = strlen(why);
    snprintf(why + used, whySize - used, " for %s/%s (2 ENOENT, 6 ENXIO: no partition or UFS not up, 27 EFBIG, 79 EFTYPE)",
        gChoice.patch, gChoice.nvm);
    return first && first != ENXIO ? first : rc;
}

// One TLV file in EDL_PATCH_TLV_REQ commands of 243 bytes, each acknowledged as boston_bt_fw_segment_ack says.
int download(const char *what, const uint8_t *data, size_t size, bool patch, uint8_t mode, unsigned *segments, unsigned *ms,
    char *why, size_t whySize) {
    const unsigned count = boston_bt_fw_segments(size);
    const bool cc = gVersion.envelope == 2;
    const uint64_t start = nowMs();
    uint8_t params[2 + BOSTON_BT_FW_SEGMENT];
    unsigned acked = 0;
    Event e;

    note("%s: %u bytes in %u segments of %u, %s, %s acknowledgements", what, (unsigned)size, count, BOSTON_BT_FW_SEGMENT,
        patch ? (mode == 3 ? "download mode 3 (only the last segment is acknowledged)" : "download mode as the header says") :
        "every segment acknowledged", cc ? "command-complete" : "vendor-event");
    for (unsigned i = 0; i < count; i++) {
        if (aborted()) {snprintf(why, whySize, "%s: aborted at segment %u/%u", what, i + 1, count); return -ECANCELED;}
        const size_t at = (size_t)i * BOSTON_BT_FW_SEGMENT, n = size - at < BOSTON_BT_FW_SEGMENT ? size - at : BOSTON_BT_FW_SEGMENT;
        params[0] = kEdlTlvRequest;
        params[1] = (uint8_t)n;
        memcpy(params + 2, data + at, n);
        int rc = sendQuiet(kOpEdl, params, (uint8_t)(n + 2), 1000);
        if (rc) {
            snprintf(why, whySize, "%s segment %u/%u: tx %d (%s)", what, i + 1, count, rc, boston_bt_geni_error());
            return rc;
        }
        if (!(i & 15) || i + 1 == count) snprintf(gPhase, sizeof gPhase, "%s %u/%u", what, i + 1, count);
        const int ack = boston_bt_fw_segment_ack(patch, mode, i, count);
        if (ack == BOSTON_BT_FW_ACK_NONE) {
            rc = pollErrors(what);
            if (rc) {snprintf(why, whySize, "%s segment %u/%u: error answer", what, i + 1, count); return rc;}
            continue;
        }
        rc = waitMatch(matchTlvAck, &cc, patch && i + 1 == count ? 5000 : 2000, &e, what);
        if (rc) {
            snprintf(why, whySize, "%s segment %u/%u: %s (%d)", what, i + 1, count, rc == -ETIMEDOUT ? "no acknowledgement" :
                rc == -EIO ? "error answer" : "stopped", rc);
            return rc;
        }
        acked++;
        if (ack == BOSTON_BT_FW_ACK_EVENT_CC && !cc) {   // the Command Complete after the vendor event
            static const uint16_t edl = kOpEdl;
            rc = waitMatch(matchTrailingComplete, &edl, 200, &e, what);
            if (rc == -ETIMEDOUT) gFw.missingCc++;
            else if (rc) {snprintf(why, whySize, "%s segment %u/%u: error complete (%d)", what, i + 1, count, rc); return rc;}
        }
    }
    *segments = count;
    *ms = (unsigned)(nowMs() - start);
    note("%s: %u segments sent, %u acknowledged, in %u ms", what, count, acked, *ms);
    return 0;
}

// hci_qca / the stock HAL's baud change: flow off (CTS ignored, RTS "not ready"), 0xfc48 [code] at the old rate, the host to the
// new rate (SE clock change), flow on; the controller answers at the new rate with a vendor event (and a Command Complete).
// 0 = done; 1 = the controller ignored it and still talks at the old rate (the line stays there); else a negative errno.
int switchBaud(uint32_t baud, uint8_t code, char *why, size_t whySize) {
    const uint32_t from = gFw.baud;
    static const uint16_t setBaud = kOpSetBaud;
    Event e;
    note("baud: %u -> %u (code %#x): flow off, 0xfc48, host clock change, flow on, answer at the new rate", from, baud, code);
    int rc = boston_bt_geni_reconfigure(from, BOSTON_BT_FLOW_OFF_RTS_OFF);
    if (!rc) rc = sendCommand(kOpSetBaud, &code, 1);
    if (rc) {snprintf(why, whySize, "0xfc48 not sent (%d: %s)", rc, boston_bt_geni_error()); return rc;}
    IOSleep(20);                                                    // the HAL's 20 ms after the write
    rc = boston_bt_geni_set_rate(baud, BOSTON_BT_FLOW_AUTO);
    if (rc) {snprintf(why, whySize, "host to %u baud: %d (%s)", baud, rc, boston_bt_geni_error()); return rc;}
    note("baud: host at %u (SE %u Hz), ios %#x", baud, boston_bt_geni_se_hz(), boston_bt_geni_ios());
    rc = waitMatch(matchVendorOrComplete, &setBaud, 500, &e, "baud");
    if (!rc) {
        note("baud: answered at %u:", baud);
        noteEvent(e);
        if (e.code == 0xff) (void)waitMatch(matchTrailingComplete, &setBaud, 100, &e, "baud");
        gFw.baud = baud;
        return 0;
    }
    // No answer: perhaps it changed silently (ask for the version at the new rate), else perhaps it never changed.
    const uint8_t request = kEdlVersionRequest;
    note("baud: no answer at %u (%d): version request at %u", baud, rc, baud);
    if (!sendCommand(kOpEdl, &request, 1) && !waitReply(kOpEdl, true, 500, &e)) {
        note("baud: the controller answers at %u", baud);
        gFw.baud = baud;
        return 0;
    }
    note("baud: nothing at %u either: back to %u", baud, from);
    int rc2 = boston_bt_geni_set_rate(from, BOSTON_BT_FLOW_AUTO);
    if (!rc2) rc2 = sendCommand(kOpEdl, &request, 1);
    if (!rc2) rc2 = waitReply(kOpEdl, true, 1000, &e);
    if (!rc2) {
        note("baud: the controller still answers at %u: milestone 4 goes on at %u", from, from);
        gFw.baudFellBack = true;
        return 1;
    }
    snprintf(why, whySize, "no answer at %u (%d) nor at %u (%d)", baud, rc, from, rc2);
    return rc ? rc : -EIO;
}

// Read Local Version into lv (0, a negative errno, or a positive HCI status).
int readLocalVersion(LocalVersion &lv, const char *what) {
    Event e;
    const int rc = hciCommand(kOpLocalVersion, nullptr, 0, 1000, &e, what);
    if (rc) return rc;
    if (e.len < 12) return -EILSEQ;
    lv.status = e.p[3];
    lv.hciVersion = e.p[4];
    lv.hciRevision = le16(e.p + 5);
    lv.lmpVersion = e.p[7];
    lv.manufacturer = le16(e.p + 8);
    lv.lmpSubversion = le16(e.p + 10);
    lv.valid = true;
    note("%s: hci %u rev %#06x lmp %u subversion %#06x manufacturer %#06x", what, lv.hciVersion, lv.hciRevision, lv.lmpVersion,
        lv.lmpSubversion, lv.manufacturer);
    return 0;
}

// 0xfc14 with our address, then Read BD_ADDR must give it back. The vendor command takes the address most significant byte first
// (Linux btqca's qca_set_bdaddr baswap()s it; boston on 2026-12-14 stored an LSB-first one byte-reversed), while Read BD_ADDR returns
// it least significant byte first, as HCI does.
int setAddress(char *why, size_t whySize) {
    static const uint16_t writeAddr = kOpWriteBdAddr;
    uint8_t wire[6], hci[6];
    Event e;
    for (unsigned i = 0; i < 6; i++) {wire[i] = gFw.address[i]; hci[i] = gFw.address[5 - i];}
    note("bdaddr: %02x:%02x:%02x:%02x:%02x:%02x (locally administered, %s)", gFw.address[0], gFw.address[1], gFw.address[2],
        gFw.address[3], gFw.address[4], gFw.address[5], gFw.addressFromChipId ? "from a hash of /chosen/unique-chip-id" : "constant");
    int rc = sendCommand(kOpWriteBdAddr, wire, 6);
    if (!rc) rc = waitMatch(matchVendorOrComplete, &writeAddr, 2000, &e, "bdaddr");
    if (rc) {snprintf(why, whySize, "0xfc14: %s (%d)", rc == -ETIMEDOUT ? "no answer" : "failed", rc); return rc;}
    noteEvent(e);
    if (e.code == 0xff) (void)waitMatch(matchTrailingComplete, &writeAddr, 100, &e, "bdaddr");
    gFw.addressSet = true;
    rc = hciCommand(kOpReadBdAddr, nullptr, 0, 1000, &e, "read bdaddr");
    if (rc) {snprintf(why, whySize, "Read BD_ADDR: %d", rc); return rc < 0 ? rc : -EIO;}
    if (e.len < 10) {snprintf(why, whySize, "Read BD_ADDR: short reply (%u)", e.len); return -EILSEQ;}
    gFw.addressMatch = !memcmp(e.p + 4, hci, 6);
    note("bdaddr: read back %02x:%02x:%02x:%02x:%02x:%02x: %s", e.p[9], e.p[8], e.p[7], e.p[6], e.p[5], e.p[4],
        gFw.addressMatch ? "matches" : "DIFFERENT");
    if (!gFw.addressMatch) {snprintf(why, whySize, "Read BD_ADDR gives another address"); return -EIO;}
    return 0;
}

// One LE Advertising Report event: reports, types, RSSI range and distinct (address type, address) pairs; nothing is logged.
void countReports(const Event &e) {
    const uint8_t *p = e.p + 1, *end = e.p + e.len;
    if (p >= end) {gScan.malformed++; return;}
    const unsigned n = *p++;
    for (unsigned k = 0; k < n; k++) {
        if (end - p < 10 || end - p < 10 + p[8]) {gScan.malformed++; return;}
        const uint8_t type = p[0], length = p[8];
        const int8_t rssi = (int8_t)p[9 + length];
        gScan.reports++;
        gScan.byType[type < 5 ? type : 5]++;
        if (rssi != 127) {   // 127: not available
            if (rssi < gScan.rssiMin) gScan.rssiMin = rssi;
            if (rssi > gScan.rssiMax) gScan.rssiMax = rssi;
        }
        unsigned i = 0;
        for (; i < gScan.distinct && memcmp(gScan.seen[i], p + 1, 7); i++) {}
        if (i == gScan.distinct) {
            if (gScan.distinct < 256) memcpy(gScan.seen[gScan.distinct++], p + 1, 7);
            else gScan.distinctFull = true;
        }
        p += 10 + length;
    }
}

Verdict matchScanOff(const Event &e, const void *context) {
    if (e.code == kEvLeMeta) {gScan.late++; return kSkip;}   // reports still in flight: counted apart, never logged
    return matchComplete(e, context);
}

// Event mask with LE Meta, a passive scan (interval = window = 50 ms, public own address, no filter, no duplicate filtering) for
// kScanMs, scan off.
int leScan(char *why, size_t whySize) {
    static const uint8_t eventMask[8] = {0xff, 0xff, 0xff, 0xff, 0xff, 0x1f, 0x00, 0x20};   // the reset default + bit 61 (LE Meta)
    static const uint8_t leEventMask[8] = {0x1f, 0, 0, 0, 0, 0, 0, 0};                   // the default, advertising reports included
    static const uint8_t scanParams[7] = {0x00, 0x50, 0x00, 0x50, 0x00, 0x00, 0x00};
    static const uint8_t scanOn[2] = {0x01, 0x00}, scanOff[2] = {0x00, 0x00};
    static const uint16_t scanEnable = kOpLeScanEnable;
    Event e;
    int rc = hciCommand(kOpSetEventMask, eventMask, 8, 1000, &e, "scan");
    if (!rc) rc = hciCommand(kOpLeSetEventMask, leEventMask, 8, 1000, &e, "scan");
    if (!rc) rc = hciCommand(kOpLeScanParams, scanParams, 7, 1000, &e, "scan");
    if (rc) {snprintf(why, whySize, "scan setup: %d (negative errno or HCI status)", rc); return rc < 0 ? rc : -EIO;}
    memset(&gScan, 0, sizeof gScan);
    gScan.rssiMin = 127;
    gScan.rssiMax = -128;
    const uint32_t junkBefore = gJunkBytes;
    gRawPrivate = true;   // until the scan-off completion: raw bytes may hold advertisers' addresses
    rc = hciCommand(kOpLeScanEnable, scanOn, 2, 1000, &e, "scan");
    if (rc) {gRawPrivate = false; snprintf(why, whySize, "LE Set Scan Enable: %d", rc); return rc < 0 ? rc : -EIO;}
    note("scan: passive LE scan for %u ms (interval = window = 50 ms, no duplicate filter)", kScanMs);
    const uint64_t start = nowMs(), deadline = start + kScanMs;
    uint64_t nextPhase = start;
    while (nowMs() < deadline && !aborted()) {
        pull();
        while (takeEvent(&e)) {
            gScan.events++;
            if (e.code == kEvLeMeta && e.len >= 1 && e.p[0] == kLeAdvReport) countReports(e);
            else {gScan.other++; if (e.code == kEvHardwareError || gScan.other <= 4) noteEvent(e);}
            if (e.code == kEvHardwareError) {gRawPrivate = false; snprintf(why, whySize, "Hardware Error event during the scan"); return -EIO;}
        }
        if (nowMs() >= nextPhase) {
            snprintf(gPhase, sizeof gPhase, "scan %us: %u reports, %u addresses", (unsigned)((nowMs() - start) / 1000), gScan.reports,
                gScan.distinct);
            nextPhase += 1000;
        }
        IOSleep(1);
    }
    const unsigned ms = (unsigned)(nowMs() - start);
    rc = sendCommand(kOpLeScanEnable, scanOff, 2);
    if (!rc) rc = waitMatch(matchScanOff, &scanEnable, 1000, &e, "scan off");
    gRawPrivate = false;
    const int offStatus = rc ? rc : e.p[3];
    note("scan: %u ms: %u advertising reports in %u events, %u%s distinct addresses, rssi %d..%d dBm; scan off %d", ms, gScan.reports,
        gScan.events - gScan.other, gScan.distinct, gScan.distinctFull ? "+" : "", gScan.reports ? gScan.rssiMin : 0,
        gScan.reports ? gScan.rssiMax : 0, offStatus);
    note("scan: types ADV_IND %u, ADV_DIRECT_IND %u, ADV_SCAN_IND %u, ADV_NONCONN_IND %u, SCAN_RSP %u, other %u; %u malformed, "
        "%u other events, %u reports after the scan, %u bytes outside events (not logged)", gScan.byType[0], gScan.byType[1],
        gScan.byType[2], gScan.byType[3], gScan.byType[4], gScan.byType[5], gScan.malformed, gScan.other, gScan.late,
        gJunkBytes - junkBefore);
    if (aborted()) {snprintf(why, whySize, "aborted during the scan"); return -ECANCELED;}
    if (offStatus) {snprintf(why, whySize, "scan off: %d", offStatus); return offStatus < 0 ? offStatus : -EIO;}
    return 0;
}

// Milestone 5: the label kern.qbt_firmware and BlueTool's reply carry (stock HAL name, rampatch, patched LMP subversion).
char gHostLabel[64];
bool gHostFast;

// host: milestone 5's bring-up for bluetoothd (BostonBtHost.cpp): the same steps without the LE scan, the BD address also written
// into NVM tag 2 (bluetoothd's own HCI_Reset must not bring back the NVM's default address), and the controller left up.
int stageFirmware(bool keep, bool fast, bool host = false) {
    int rc;
    BringUp b;
    Event e;
    const char *failure = nullptr;
    char why[160] = "";
    uint8_t *patch = nullptr, *nvm = nullptr;
    const uint32_t wantBaud = fast ? 3000000u : 115200u;

    gHostLabel[0] = 0;
    memset(&gFw, 0, sizeof gFw);
    gFw.baud = 115200;
    if (!boston_bt_geni_map() || !mapTlmm()) {snprintf(gResult, sizeof gResult, "firmware: mapping failed"); return -ENOMEM;}
    if (gPinsMuxed || gRailsOn || boston_bt_geni_clocks_are_on()) {note("firmware: powering down what an earlier stage left on"); powerDown(true);}
    gFw.addressFromChipId = deriveAddress(gFw.address);

    // 1. Up to the version reply, exactly as milestone 3.
    snprintf(gPhase, sizeof gPhase, "power up, version");
    rc = bringUp(b);
    if (b.failure) {failure = b.failure; goto out;}
    if (!b.gotVersion) {failure = aborted() ? "aborted" : noVersionFailure(b); rc = aborted() ? -ECANCELED : rc ? rc : -EIO; goto out;}
    if (gChoiceRc) {failure = "no firmware rule"; rc = -ENOENT; snprintf(why, sizeof why, "soc %#010x", gVersion.soc); goto out;}

    // 2. The pair, read in place from the bluetooth partition; the rampatch must be for this ROM.
    snprintf(gPhase, sizeof gPhase, "reading %s + %s", gChoice.patch, gChoice.nvm);
    rc = readFirmware(&patch, &nvm, why, sizeof why);
    if (rc) {failure = "firmware read"; rc = -rc; goto out;}
    rc = boston_bt_fw_patch_info(patch, gFw.patchSize, &gFw.patch);
    if (rc) {failure = "rampatch header"; snprintf(why, sizeof why, "%s", boston_bt_fw_error(rc)); rc = -EFTYPE; goto out;}
    note("rampatch: tlv %u bytes, total %u data %u, format %u signature %u, download mode %u, product %#x rom %#06x patch %#06x entry %#x",
        gFw.patch.tlv_length, gFw.patch.total_size, gFw.patch.data_length, gFw.patch.format, gFw.patch.signature,
        gFw.patch.download_mode, gFw.patch.product, gFw.patch.rom, gFw.patch.patch_version, gFw.patch.entry);
    if (gFw.patch.product != gVersion.product || gFw.patch.rom != gVersion.rom) {
        failure = "rampatch is for another controller";
        snprintf(why, sizeof why, "file product %#x rom %#06x, controller product %#x rom %#06x", gFw.patch.product, gFw.patch.rom,
            gVersion.product, gVersion.rom);
        rc = -EFTYPE;
        goto out;
    }
    if (boston_bt_fw_segment_ack(1, gFw.patch.download_mode, 0, 2) < 0) {
        failure = "rampatch download mode";
        snprintf(why, sizeof why, "mode %u is not 0-3", gFw.patch.download_mode);
        rc = -EFTYPE;
        goto out;
    }
    drainUnsolicited("rx after the version reply");

    // 3. Optionally 3 Mbaud, before the download as hci_qca and the HAL do, so the NVM's baud code matches the line from here on.
    if (fast && !aborted()) {
        snprintf(gPhase, sizeof gPhase, "baud %u", wantBaud);
        rc = switchBaud(wantBaud, BOSTON_BT_BAUD_3000000, why, sizeof why);
        if (rc < 0) {failure = "baud change"; goto out;}
    }

    // 4. NVM edits for the line as it is now: in-band sleep off, deep sleep off, the baud code.
    {
        const uint8_t code = gFw.baud == 3000000u ? BOSTON_BT_BAUD_3000000 : BOSTON_BT_BAUD_115200;
        rc = boston_bt_fw_nvm_edit(nvm, gFw.nvmSize, gChoice.baud_index, code, &gFw.nvm);
        const boston_bt_nvm_report &r = gFw.nvm;
        char t17[40];
        hex(t17, sizeof t17, r.tag17, r.tag17_len < sizeof r.tag17 ? r.tag17_len : sizeof r.tag17);
        note("nvm: %u tag set(s), %u tags; tag 17 at +%d len %u was [%s]; tag 27 at +%d len %u was %02x", r.sets, r.tags, r.tag17_offset,
            r.tag17_len, t17, r.tag27_offset, r.tag27_len, r.tag27_len ? r.tag27[0] : 0);
        if (rc) {failure = "nvm tags"; snprintf(why, sizeof why, "%s (baud byte %u)", boston_bt_fw_error(rc), gChoice.baud_index); rc = -EFTYPE; goto out;}
        for (unsigned i = 0; i < r.changes; i++)
            note("nvm: +%u tag %u byte %u: %02x -> %02x (%s)", r.change[i].offset, r.change[i].tag, r.change[i].index, r.change[i].before,
                r.change[i].after, r.change[i].tag == 27 ? "deep sleep off" : r.change[i].index ? "UART baud code" : "in-band sleep off");
        if (r.tag27_offset < 0) note("nvm: no deep sleep tag (27): the controller's default applies");
        if (host) {
            unsigned written = 0;
            int at = -1;
            const int t2 = boston_bt_fw_nvm_set_bdaddr(nvm, gFw.nvmSize, gFw.address, &written, &at);
            if (t2) note("nvm: BD address not put into tag 2 (%s): 0xfc14 alone sets it", boston_bt_fw_error(t2));
            else note("nvm: +%d tag 2 (BD address) = the derived address, least significant octet first (%u set(s))", at, written);
        }
    }

    // 5. Rampatch, 10 ms, NVM (btqca's order).
    rc = download("rampatch", patch, gFw.patchSize, true, gFw.patch.download_mode, &gFw.patchSegments, &gFw.patchMs, why, sizeof why);
    if (rc) {failure = "rampatch download"; goto out;}
    IOSleep(10);
    rc = download("nvm", nvm, gFw.nvmSize, false, 0, &gFw.nvmSegments, &gFw.nvmMs, why, sizeof why);
    if (rc) {failure = "nvm download"; goto out;}
    if (gFw.missingCc) note("nvm: %u segment(s) had no command complete after the vendor event (not an error)", gFw.missingCc);
    boston_part_file_free(patch, gFw.patchSize);
    boston_part_file_free(nvm, gFw.nvmSize);
    patch = nvm = nullptr;

    // 6. HCI_Reset, then the patched firmware's version.
    snprintf(gPhase, sizeof gPhase, "reset");
    rc = hciCommand(kOpReset, nullptr, 0, 3000, &e, "HCI_Reset");
    gResetStatus = rc;
    if (rc) {failure = "HCI_Reset"; snprintf(why, sizeof why, "%s %d", rc < 0 ? "errno" : "HCI status", rc); rc = rc < 0 ? rc : -EIO; goto out;}
    rc = readLocalVersion(gFw.patched, "patched local version");
    if (rc) {failure = "Read Local Version"; snprintf(why, sizeof why, "%d", rc); rc = rc < 0 ? rc : -EIO; goto out;}

    // 7. The BD address.
    snprintf(gPhase, sizeof gPhase, "bd address");
    rc = setAddress(why, sizeof why);
    if (rc) {failure = "bd address"; goto out;}

    // 8. 10 s of passive LE scanning (not for bluetoothd: it starts from here).
    if (!host) {
        snprintf(gPhase, sizeof gPhase, "scan");
        rc = leScan(why, sizeof why);
        if (rc) {failure = "le scan"; goto out;}
    } else {
        drainUnsolicited("rx after the address");
        snprintf(gHostLabel, sizeof gHostLabel, "%s %s lmp %u/%#06x", gChoice.name, gChoice.patch, gFw.patched.lmpVersion,
            gFw.patched.lmpSubversion);
    }
    noteUartStats();
    rc = 0;

out:
    if (patch) boston_part_file_free(patch, gFw.patchSize);
    if (nvm) boston_part_file_free(nvm, gFw.nvmSize);
    if (aborted() && !failure) failure = "aborted";
    if (failure) {
        noteUartStats();
        note("firmware: FAILED at %s (%d)%s%s", failure, rc, why[0] ? ": " : "", why);
    }
    const bool stayOn = keep && !failure && !aborted();
    if (!stayOn) powerDown(true);
    else {gKept = true; note("keep: the controller stays up at %u baud until `bt off`", gFw.baud);}
    gPhase[0] = 0;
    const char *end = stayOn ? "left ON (bt off)" : "powered off";
    if (!failure && host) {
        snprintf(gResult, sizeof gResult, "host bring-up: %s %s+%s (%s) at %u%s, ibs off, address in NVM tag 2 and 0xfc14, read back ok; "
            "lmp %u/%#06x; %s for bluetoothd", gChoice.name, gChoice.patch, gChoice.nvm, gFw.partition, gFw.baud,
            gFw.baudFellBack ? " (3m refused)" : "", gFw.patched.lmpVersion, gFw.patched.lmpSubversion, end);
    } else if (!failure) {
        snprintf(gResult, sizeof gResult, "firmware: %s %s+%s (%s) at %u%s, ibs off: patch %u seg %u ms, nvm %u seg; reset 0; lmp %u/%#06x; "
            "bdaddr ok; scan %us: %u reports, %u%s addresses; %s", gChoice.name, gChoice.patch, gChoice.nvm, gFw.partition, gFw.baud,
            gFw.baudFellBack ? " (3m refused)" : "", gFw.patchSegments, gFw.patchMs, gFw.nvmSegments, gFw.patched.lmpVersion,
            gFw.patched.lmpSubversion, kScanMs / 1000, gScan.reports, gScan.distinct, gScan.distinctFull ? "+" : "", end);
    } else if (!b.gotVersion) {
        const bool uartCause = uartFailure(failure);
        snprintf(gResult, sizeof gResult, "firmware: FAILED at %s (%d%s%s) before the version reply, rx %u bytes; %s", failure, rc,
            uartCause ? ": " : "", uartCause ? boston_bt_geni_error() : "", gRxTotal, end);
    } else {
        snprintf(gResult, sizeof gResult, "firmware: FAILED at %s (%d)%s%.150s; %s %s+%s at %u; %s", failure, rc, why[0] ? ": " : "", why,
            gChoiceRc ? "no rule" : gChoice.name, gChoiceRc ? "?" : gChoice.patch, gChoiceRc ? "?" : gChoice.nvm, gFw.baud, end);
    }
    return rc;
}

// ---- milestone 5: the host stage (BostonBtHost.cpp runs the loop; these are its hooks into the bring-up above) ------------------

int hostPowerOn(void *, char *firmware, size_t size, uint32_t *baud) {
    int rc = stageFirmware(true, gHostFast, true);
    if (!rc && !gKept) rc = -EIO;   // e.g. `bt off` right at the end: it is down again
    snprintf(firmware, size, "%s", rc ? "none" : gHostLabel);
    *baud = gFw.baud;
    return rc;
}
void hostPowerOff(void *) {powerDown(true);}
bool hostAborted(void *) {return aborted();}
void hostNote(void *, const char *line) {note("%s", line);}
void hostPhase(void *, const char *text) {strlcpy(gPhase, text, sizeof gPhase);}

// The rampatch and NVM come from the bluetooth partition: at boot (boston-bt=5) wait, at most 120 s, until the UFS driver answers
// for bluetooth_a or bluetooth_b (ENXIO = not ready yet).
void waitForFirmwarePartition() {
    char list[16];
    for (unsigned s = 0; s < 120 && !aborted(); s++) {
        if (boston_part_file_list("bluetooth_a", "image", list, sizeof list) != ENXIO ||
            boston_part_file_list("bluetooth_b", "image", list, sizeof list) != ENXIO) {
            if (s) note("host: the bluetooth partition answers after %u s", s);
            return;
        }
        if (!s) note("host: waiting for the UFS driver (bluetooth_a/_b not readable yet)");
        IOSleep(1000);
    }
}

int stageHost(bool fast) {
    if (!boston_bt_geni_map() || !mapTlmm()) {snprintf(gResult, sizeof gResult, "host: mapping failed"); return -ENOMEM;}
    if (gPinsMuxed || gRailsOn || boston_bt_geni_clocks_are_on()) {note("host: powering down what an earlier stage left on"); powerDown(true);}
    gHostFast = fast;
    boston_bt_host_link link = {};
    link.power_on = hostPowerOn;
    link.power_off = hostPowerOff;
    link.aborted = hostAborted;
    link.note = hostNote;
    link.phase = hostPhase;
    const bool fromId = deriveAddress(link.address);
    note("host: BD address from %s", fromId ? "a hash of /chosen/unique-chip-id" : "the constant (no chip id)");
    link.speed = fast ? 3000000u : 115200u;
    waitForFirmwarePartition();
    char result[sizeof gResult];
    const int rc = boston_bt_host_run(&link, result, sizeof result);
    snprintf(gResult, sizeof gResult, "%s", result);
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
    const bool keep = (p & kOptKeep) != 0, fast = (p & kOpt3m) != 0;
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
    note("stage %s%s%s starts (run %u)", stageName(stage), fast ? " 3m" : "", keep ? " keep" : "", gRuns);
    const uint64_t start = nowMs();
    int rc = -EINVAL;
    switch (stage) {
    case kSurvey: rc = stageSurvey(); break;
    case kClocks: rc = stageClocks(); break;
    case kVersion: rc = stageVersion(keep); break;
    case kFirmware: rc = stageFirmware(keep, fast); break;
    case kOff: rc = stageOff(); break;
    case kHost: rc = stageHost(fast); break;
    default: break;
    }
    gLastStage = stage;
    gLastRc = rc;
    note("stage %s done: %d in %u ms: %s", stageName(stage), rc, (unsigned)(nowMs() - start), gResult);
    __atomic_store_n(&gAbort, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gBusy, 0u, __ATOMIC_RELEASE);
}

bool start(unsigned stage, uintptr_t options, unsigned delay) {
    uint32_t expected = 0;
    if (!__atomic_compare_exchange_n(&gBusy, &expected, stage, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) return false;
    __atomic_store_n(&gAbort, 0u, __ATOMIC_RELEASE);
    gPhase[0] = 0;
    const uintptr_t p = stage | (options & (kOptKeep | kOpt3m)) | ((uintptr_t)delay << 16);
    thread_t thread = nullptr;
    if (kernel_thread_start(worker, reinterpret_cast<void *>(p), &thread) != KERN_SUCCESS) {
        __atomic_store_n(&gBusy, 0u, __ATOMIC_RELEASE);
        return false;
    }
    thread_deallocate(thread);
    return true;
}

bool wordIs(const char *s, size_t n, const char *word) {return strlen(word) == n && !strncmp(s, word, n);}

// The option words after the stage ("keep", "3m"), in any order; false on an unknown word.
bool parseOptions(const char *p, uintptr_t *options) {
    *options = 0;
    for (;;) {
        while (*p == ' ' || *p == '\t') p++;
        if (!*p) return true;
        const char *word = p;
        while (*p && *p != ' ' && *p != '\t') p++;
        const size_t n = (size_t)(p - word);
        if (wordIs(word, n, "keep")) *options |= kOptKeep;
        else if (wordIs(word, n, "3m")) *options |= kOpt3m;
        else return false;
    }
}

}  // namespace

// ---- entry points -------------------------------------------------------------------------------------------------------------

extern "C" const char *boston_bt_status_str(void) {
    static char line[460];   // UsbDebugCdc's reply buffer is 512 with "[usb] BT: " and "\r\n" around this
    const unsigned busy = __atomic_load_n(&gBusy, __ATOMIC_ACQUIRE);
    char phase[sizeof gPhase];
    memcpy(phase, gPhase, sizeof phase);   // the stage thread may be rewriting it: copy, then terminate
    phase[sizeof phase - 1] = 0;
    if (busy == kHost) {   // milestone 5: the transport's counters instead of the last stage's result
        char host[200];
        boston_bt_host_status(host, sizeof host);
        snprintf(line, sizeof line, "running host (%s) | power: clocks %s, pins %s, rails %x | %s", phase,
            boston_bt_geni_clocks_are_on() ? "on" : "off", gPinsMuxed ? "uart" : "gpio", gRailsOn, host);
        return line;
    }
    snprintf(line, sizeof line, "%s%s%s%s%s | power: clocks %s, pins %s, rails %x%s | last %s rc %d: %s", busy ? "running " : "idle",
        busy ? stageName(busy) : "", busy && phase[0] ? " (" : "", busy ? phase : "", busy && phase[0] ? ")" : "",
        boston_bt_geni_clocks_are_on() ? "on" : "off", gPinsMuxed ? "uart" : "gpio", gRailsOn, gKept ? " (kept)" : "",
        stageName(gLastStage), gLastRc, gResult);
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
    uintptr_t options = 0;
    const bool optionsOk = parseOptions(p, &options);

    unsigned stage = kNone;
    if (n == 0 || wordIs(word, n, "status")) {
        snprintf(out, size, "[usb] BT: %s\r\n", boston_bt_status_str());
        return 0;
    }
    if (wordIs(word, n, "survey")) stage = kSurvey;
    else if (wordIs(word, n, "clocks")) stage = kClocks;
    else if (wordIs(word, n, "version")) stage = kVersion;
    else if (wordIs(word, n, "firmware")) stage = kFirmware;
    else if (wordIs(word, n, "off")) stage = kOff;
    else if (wordIs(word, n, "host")) stage = kHost;
    // keep: version and firmware; 3m: firmware and host
    if (stage == kNone || !optionsOk || ((options & kOptKeep) && stage != kVersion && stage != kFirmware) ||
        ((options & kOpt3m) && stage != kFirmware && stage != kHost)) {
        snprintf(out, size, "[usb] BT: usage: bt [status|survey|clocks|version [keep]|firmware [3m] [keep]|host [3m]|off]; detail in "
            "bt.log / dmesg \"boston bt:\"\r\n");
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
    if (!start(stage, options, 0)) {
        snprintf(out, size, "[usb] BT: could not start %s (busy or no thread)\r\n", stageName(stage));
        return -EBUSY;
    }
    snprintf(out, size, "[usb] BT: %s%s%s started; `bt` for the result%s, bt.log for detail\r\n", stageName(stage),
        (options & kOpt3m) ? " 3m" : "", (options & kOptKeep) ? " keep" : "",
        stage == kFirmware ? " (about 35 s at 115200, 15 s with 3m)" :
        stage == kHost ? " (bring-up about 25 s at 115200, 5 s with 3m; then it serves bluetoothd until `bt off`)" : "");
    return 0;
}

// BostonInput.c: boston-bt=N runs milestone N once, boston-bt-delay seconds after init: 1 survey, 2 clocks, 3 version, 4 firmware
// (default delay 20 s), 5 host = iOS's bluetoothd takes the controller (default delay 5 s; it waits for the UFS by itself);
// boston-bt-3m=1 makes 4 and 5 use 3000000 baud.
extern "C" void boston_bt_init(void) {
    unsigned mode = 0, delay = 20, fast = 0;
    PE_parse_boot_argn("boston-bt", &mode, sizeof(mode));
    if (mode == 5) delay = 5;
    PE_parse_boot_argn("boston-bt-delay", &delay, sizeof(delay));
    PE_parse_boot_argn("boston-bt-3m", &fast, sizeof(fast));
    if (mode < kSurvey || mode > 5) return;
    const unsigned stage = mode == 5 ? (unsigned)kHost : mode;
    if (delay > 600) delay = 600;
    const uintptr_t options = (stage == kFirmware || stage == kHost) && fast ? kOpt3m : 0;
    printf("boston bt: boston-bt=%u: stage %s%s in %u s\n", mode, stageName(stage), options ? " 3m" : "", delay);
    if (!start(stage, options, delay)) printf("boston bt: could not start the boot stage\n");
}
