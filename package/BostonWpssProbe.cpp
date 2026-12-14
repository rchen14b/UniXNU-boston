// SPDX-License-Identifier: BSD-2-Clause-Patent
// BostonWpssProbe.cpp - boston (Moto G Stylus 5G 2024, SM7435 "parrot"): the Wi-Fi processor (WPSS, a q6v5 behind PAS that runs the
// WCN39xx "Adrastea" WLAN.HL firmware) started, served over SMP2P and GLINK, and its IPC router listened to, up to the WLAN firmware's
// QMI service WLFW (0x45): milestone M1 of the Wi-Fi plan. Stopped again with Linux's SMP2P stop handshake.
// From UniXNU-asteroids/ruan package/WpssProbe.cpp (filipnavara/UniXNU-asteroids 9f07af3, which proved WCN6750 + ath11k on SM7635
// under Gunyah with this sequence), host interface renamed (BostonWpssHost.h; the host is BostonWifiWpss.cpp), with boston's changes:
//   - No WL_EN pin. boston's WCN39xx has no WLAN enable GPIO; WpssProbe.cpp's TLMM gpio36 write is WCN6750/ruan only and is gone.
//     Nothing in this file touches a pin, and nothing writes the MSA region (0x82a00000): the only memory written is SMEM items of the
//     apps/WPSS partition (through the host) and, by the host, the WPSS carveout.
//   - Outbound SMP2P entries "master-kernel" and "wlan" only (live DT smp2p-wpss, 6415-6450: master-kernel, qcom,smp2p-wlan-1-out);
//     WCN6750's "wlan_soc_wake"/"wlan_ep_power_save" are not made.
//   - The image is opened and parsed before anything is written; the WPSS is never shut down automatically once it may have run: a
//     WPSS shut down without the SMP2P stop/stop-ack handshake reset the phone at the next start (HakiOS, redwood, 2 of 2; wifi-plan.md
//     section 2). Failures after auth_and_reset leave it as it is, and only `wifi stop` (stop()) shuts it down, handshake first.
//   - One start per boot. A second start needs an acknowledged stop and boston-wifi-again=1 (boston-wifi-again=2 forces it, also when
//     the WPSS's SMP2P item 617 is already there at the first start, i.e. something else ran the WPSS since the phone was reset).
//   - M1: the board's own QRTR router runs on the link. M2 (`wifi up`, BostonWifiModule.cpp): the link is handed to the WiFi module
//     (drivers/Ath12kWifi, ath10k build) as raw QRTR packets both ways (moduleAttach/moduleSend, as asteroids' asteroids_wpss_qrtr_*);
//     the services the WPSS announced to the board's router are replayed to the module as NEW_SERVER control packets, since the
//     module joins a link whose HELLO exchange is over.
//
// boston facts, live DT device_info/boston.dts (line):
//   remoteproc-wpss@8a00000 "qcom,parrot-wpss-pas" (7803): memory-region wpss_region@85300000 + 0x1900000 (171), firmware-name
//   "adrastea/wpss.mdt", cx-supply/mx-supply = rpmh-arc cx.lvl/mx.lvl at 0x180 (cx-uV-uA <0x180 ...>), qcom,qmp = the AOSS, interrupts
//   from slave-kernel: fatal 0, ready 1, handover 2, stop-ack 3, shutdown-ack 7; smem-state "stop" = master-kernel bit 0; glink-edge
//   "wpss" (IPCC 0x18 signal 0) channel IPCRTR, intents 0x800 x5 0x2000 x3 0x4400 x2 (7822-7837).
//   qcom,smp2p-wpss (6415): qcom,smem <617 616> (in, out), local pid 0, remote pid 13, IPCC 0x18 signal 2; in: slave-kernel, wlan.
//   PAS id 6 and crash-reason SMEM item 626: boston's own qcom_q6v5_pas.ko parrot_wpss_resource (pas_id 6, crash_reason_smem 626).
// A survey under iOS (BostonSurvey.c) found the apps/WPSS SMEM partition at SMEM+0xc5000 (0x40000 bytes), GLINK items 478 (zero) and
// 479 (16 KiB) there, and no 480/617/616: the WPSS is not running when iOS starts.
#include <IOKit/IOLib.h>
#include <kern/clock.h>
#include <sys/errno.h>
#include <pexpert/pexpert.h>
extern "C" {
#include "QcomGlink.h"
#include "QcomQrtr.h"
#include "QcomScm.h"
#include "QcomSmem.h"
#include "QcomSmp2p.h"
}
#include "BostonWpssHost.h"

namespace boston_wpss {
volatile int32_t stats[16];
char text[96], services[160], crash[224];
}

namespace {
namespace H = boston_wpss_host;
using boston_wpss::stats;

enum Stage {StPartition = 1, StSurveyed = 2, StSmp2p = 3, StLoadState = 4, StRails = 5, StStarted = 6, StReady = 7, StGlink = 8,
            StChannel = 9, StHello = 10, StWlfw = 11, StStopped = 12};
constexpr uint64_t kWpssBase = 0x85300000, kWpssSize = 0x1900000;   // wpss_region@85300000 (DT 171)
constexpr uint32_t kPasWpss = 6, kRemotePid = 13, kItemIn = 617, kItemOut = 616, kItemCrash = 626;
constexpr uint32_t kItemGlinkDesc = 478, kItemGlinkTx = 479, kItemGlinkRx = 480, kGlinkFifo = 0x4000;
constexpr uint32_t kSignalGlink = 0, kSignalSmp2p = 2;
constexpr uint32_t kFatal = 1u << 0, kReady = 1u << 1, kHandover = 1u << 2, kStopAck = 1u << 3, kShutdownAck = 1u << 7;
constexpr uint32_t kStopBit = 1u << 0;     // master-kernel bit 0 (qcom,smem-states <&master-kernel 0>, "stop")
constexpr uint32_t kLevelProxy = 0x180;    // cx-uV-uA / mx-uV-uA <0x180 ...>: RPMH_REGULATOR_LEVEL_TURBO
constexpr uint32_t kWlfwService = 0x45;
constexpr uint32_t kIntentSize = 0x4400, kIntents = 6;
constexpr unsigned kQueue = 16, kPacket = 512;   // QRTR control packets only (QcomQrtr builds at most 512 bytes)
constexpr uint32_t kReadyMs = 5000, kStopAckMs = 5000, kWlfwMs = 20000;   // Linux: 5 s for ready and for the stop ack
// stats[15]
constexpr uint32_t kFlagSmp2p = 1u << 0, kFlagLoadState = 1u << 1, kFlagVotes = 1u << 2, kFlagStarted = 1u << 3,
                   kFlagHandover = 1u << 4, kFlagFatal = 1u << 5, kFlagReadyLate = 1u << 6, kFlagStopAsked = 1u << 7,
                   kFlagStopAcked = 1u << 8, kFlagShutdown = 1u << 9, kFlagUnclean = 1u << 10, kFlagSourceShift = 12;

void setFlags(uint32_t set, uint32_t clear = 0) {stats[15] = (int32_t)(((uint32_t)stats[15] & ~clear) | set);}
bool flag(uint32_t f) {return ((uint32_t)stats[15] & f) != 0;}
void fail(int step, int error) {
    stats[1] = error;
    stats[0] = -step;
    printf("boston wifi: step %d failed: %d\n", step, error);
}
void stage(int value) {stats[0] = value;}
void note(const char *prefix, const char *what) {
    snprintf(boston_wpss::text, sizeof boston_wpss::text, "%s%s", prefix, what);
}

QcomSmemPartition gPart;
bool gHavePart;
QcomSmp2p gP2p;
bool gP2pMade;
int gStop = -1, gWlanOut = -1;
uint32_t gSlave, gSlaveLogged = ~0u;
// Rising edges of slave-kernel bits 0..7 seen by the polling (as Linux takes them: edge interrupts), and their counts when this
// start began, so bits a WPSS left set before (a restart) are not taken for new ones.
uint32_t gRise[8], gRiseAtStart[8];
bool rose(uint32_t bit) {const unsigned b = (unsigned)__builtin_ctz(bit); return gRise[b] != gRiseAtStart[b];}
bool gRunning, gTried;
QcomGlink gGlink;
bool gGlinkStarted;
QcomGlinkChannel *gChannel;
uint8_t *gIntents;
QcomQrtr gQrtr;
uint32_t gServicesLogged;

// ---- the router link for the WiFi module (M2) ----
// Packets for the WPSS from the module (any size up to our largest GLINK intent; QMI's board data chunks are 6 KiB), queued under a lock
// by the module's thread and sent by this one; packets from the WPSS go to the module's rx callback (it copies them) on this thread.
constexpr unsigned kModuleQueue = 32;
constexpr uint32_t kModulePacketMax = kIntentSize;
struct ModulePacket {uint8_t *data; uint32_t length;};
ModulePacket gModuleQueue[kModuleQueue];
unsigned gModuleHead, gModuleCount;
IOLock *gModuleLock;
void (*gModuleRx)(void *, const uint8_t *, uint32_t);
void (*gModuleState)(void *, int);
void *gModuleContext;
bool gModuleReplay;                 // the services the board's router learnt are still to be given to the module
uint32_t gModuleIn, gModuleOut, gModuleDropped;

// Packets for the WPSS (the router's control answers). Only the host thread puts them in and takes them out.
struct Packet {uint32_t length; uint8_t data[kPacket];};
Packet *gQueue;
unsigned gHead, gCount;

bool findPartition() {
    gHavePart = !qcom_smem_partition(&H::smem(), QCOM_SMEM_HOST_APPS, kRemotePid, &gPart);
    return gHavePart;
}
volatile uint8_t *item(uint16_t id, uint32_t *size) {return gHavePart ? H::item(gPart, id, size) : nullptr;}
void kickSmp2p() {H::ring(H::kIpccWpss, kSignalSmp2p);}
void kickGlink(void *) {H::ring(H::kIpccWpss, kSignalGlink);}

void readCrashReason() {
    const QcomSmem &smem = H::smem();
    QcomSmemPartition global;
    uint32_t at = 0, size = 0;
    const bool shared = gHavePart && !qcom_smem_find(&smem, &gPart, kItemCrash, &at, &size) && size;
    if (!shared && (qcom_smem_partition(&smem, QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, &global) ||
                    qcom_smem_find(&smem, &global, kItemCrash, &at, &size) || !size))
        return;
    size_t m = 0;
    for (; m < sizeof boston_wpss::crash - 1 && m < size; ++m) {
        const char c = (char)smem.base[at + m];
        if (!c) break;
        boston_wpss::crash[m] = c >= 32 && c < 127 ? c : '.';
    }
    boston_wpss::crash[m] = 0;
    if (m) {
        note("crash: ", boston_wpss::crash);
        printf("boston wifi: the WPSS's crash reason (SMEM %u, %s): %s\n", kItemCrash, shared ? "wpss partition" : "global",
               boston_wpss::crash);
    }
}

// ---- the survey: reads only ----
void printSmp2p(const char *label, uint16_t id) {
    uint32_t size = 0;
    volatile uint8_t *at = item(id, &size);
    if (!at) {printf("boston wifi: survey: smp2p %s item %u: none\n", label, id); return;}
    const volatile uint32_t *w = reinterpret_cast<const volatile uint32_t *>(at);
    if (size < 20) {printf("boston wifi: survey: smp2p %s item %u: %u bytes, too small\n", label, id, size); return;}
    const uint32_t magic = w[0], version = w[1], pids = w[2], counts = w[3], flags = w[4];
    printf("boston wifi: survey: smp2p %s item %u: %u bytes, magic %#x version %u features %#x pids %u->%u entries %u/%u flags %#x\n",
           label, id, size, magic, version & 0xff, version >> 8, pids & 0xffff, pids >> 16, counts >> 16, counts & 0xffff, flags);
    if (magic != QCOM_SMP2P_MAGIC) return;
    for (uint32_t i = 0; i < (counts >> 16) && i < QCOM_SMP2P_MAX_ENTRIES && 20 + 20 * (i + 1) <= size; ++i) {
        char name[17] = {0};
        for (unsigned k = 0; k < 16; ++k) {
            const char c = (char)(w[5 + 5 * i + k / 4] >> (8 * (k % 4)));
            if (!c) break;
            name[k] = c >= 32 && c < 127 ? c : '?';
        }
        printf("boston wifi: survey:   [%u] \"%s\" = %#x\n", i, name, w[5 + 5 * i + 4]);
    }
}
int32_t slaveBits() {
    volatile uint8_t *in = item(kItemIn, nullptr);
    if (!in) return -1;
    QcomSmp2p view = {};
    view.in = reinterpret_cast<volatile uint32_t *>(in);
    view.local_pid = 0;
    view.remote_pid = kRemotePid;
    if (qcom_smp2p_check_in(view.in, 0, kRemotePid)) return -1;
    const int index = qcom_smp2p_find_in(&view, "slave-kernel");
    return index >= 0 ? (int32_t)qcom_smp2p_in_value(&view, index) : -1;
}
}  // namespace

void boston_wpss::survey() {
    int32_t bits = 0;
    if (!findPartition()) {
        printf("boston wifi: survey: no apps/wpss (host 0/%u) SMEM partition\n", kRemotePid);
    } else {
        bits |= 1 << 8;
        printf("boston wifi: survey: apps/wpss partition at SMEM+%#x, %#x bytes, cacheline %u, hosts %u/%u\n", gPart.offset, gPart.size,
               gPart.cacheline, gPart.host0, gPart.host1);
        const uint16_t ids[5] = {kItemIn, kItemOut, kItemGlinkDesc, kItemGlinkTx, kItemGlinkRx};
        for (unsigned i = 0; i < 5; ++i) {
            uint32_t size = 0;
            volatile uint8_t *at = item(ids[i], &size);
            if (at) bits |= 1 << i;
            if (at) printf("boston wifi: survey: item %u: %u bytes at SMEM+%#lx\n", ids[i], size, (unsigned long)(at - H::smem().base));
            else printf("boston wifi: survey: item %u: none\n", ids[i]);
        }
        printSmp2p("in (wpss)", kItemIn);
        printSmp2p("out (apps)", kItemOut);
        uint32_t size = 0;
        if (volatile uint8_t *d = item(kItemGlinkDesc, &size)) {
            const volatile uint32_t *w = reinterpret_cast<const volatile uint32_t *>(d);
            if (size >= 16)
                printf("boston wifi: survey: glink descriptor: tx tail %#x head %#x, rx tail %#x head %#x\n", w[0], w[1], w[2], w[3]);
        }
    }
    stats[4] = bits;
    stats[3] = slaveBits();
    readCrashReason();
    printf("boston wifi: survey: slave-kernel %d (-1: no item), stage %d, flags %#x\n", stats[3], stats[0], (uint32_t)stats[15]);
    if (!stats[0]) stage(StSurveyed);
}

namespace {
// ---- the QRTR side: the board's router ----
int routerSend(void *, const uint8_t *packet, uint32_t length) {
    if (!gQueue || !length || length > kPacket || gCount == kQueue) return -1;
    Packet &p = gQueue[(gHead + gCount) % kQueue];
    memcpy(p.data, packet, length);
    p.length = length;
    gCount++;
    return 0;
}
void routerCounters() {
    stats[11] = (int32_t)gQrtr.rx_packets;
    stats[12] = gQrtr.hello_received ? (int32_t)gQrtr.remote_node : -1;
    stats[13] = (int32_t)gQrtr.remote_count;
    boston_wpss::services[0] = 0;
    for (uint32_t i = 0; i < gQrtr.remote_count; ++i) {
        char entry[24];
        snprintf(entry, sizeof entry, "%s%x:%x", i ? " " : "", gQrtr.remote[i].service, gQrtr.remote[i].instance);
        strlcat(boston_wpss::services, entry, sizeof boston_wpss::services);
        if (gQrtr.remote[i].service == kWlfwService) stats[14] = (int32_t)gQrtr.remote[i].instance;
    }
    if (gQrtr.remote_count != gServicesLogged) {
        gServicesLogged = gQrtr.remote_count;
        printf("boston wifi: qrtr: node %d announces %u services: %s\n", stats[12], gQrtr.remote_count, boston_wpss::services);
    }
    if (gQrtr.hello_received && stats[0] >= StChannel && stats[0] < StHello) {
        stage(StHello);
        printf("boston wifi: qrtr: hello from node %u\n", gQrtr.remote_node);
    }
    if (stats[14] >= 0 && stats[0] >= StChannel && stats[0] < StWlfw) {
        stage(StWlfw);
        printf("boston wifi: M1 PASS: WLFW (0x45) instance %#x on node %d\n", stats[14], stats[12]);
    }
}
void channelState(void *, QcomGlinkChannel *, int up) {
    printf("boston wifi: glink: IPCRTR %s\n", up ? "up" : "down");
    void (*const state)(void *, int) = __atomic_load_n(&gModuleState, __ATOMIC_ACQUIRE);
    if (state) state(gModuleContext, up ? 1 : 0);   // the module says hello again itself
    if (!up) return;
    if (stats[0] >= StGlink && stats[0] < StChannel) stage(StChannel);
    if (state) return;
    gQrtr.hello_sent = gQrtr.hello_received = 0;
    gQrtr.remote_count = 0;
    gQrtr.remote_node = QCOM_QRTR_NODE_BROADCAST;
    gServicesLogged = 0;
    qcom_qrtr_start(&gQrtr);
}
// QRTR v1 header words: version, type, src node, src port, confirm, size, dst node, dst port; a control packet's payload: cmd, service,
// instance, node, port.
bool listed(const char *list, const char *entry) {   // entry as one space-separated word of list
    const size_t n = strlen(entry);
    for (const char *w = list; *w;) {
        if (!strncmp(w, entry, n) && (w[n] == ' ' || !w[n])) return true;
        while (*w && *w != ' ') ++w;
        while (*w == ' ') ++w;
    }
    return false;
}
void noteService(uint32_t service, uint32_t instance) {
    char entry[24];
    snprintf(entry, sizeof entry, "%x:%x", service, instance);
    if (!listed(boston_wpss::services, entry)) {
        if (boston_wpss::services[0]) strlcat(boston_wpss::services, " ", sizeof boston_wpss::services);
        strlcat(boston_wpss::services, entry, sizeof boston_wpss::services);
    }
    if (service == kWlfwService) stats[14] = (int32_t)instance;
}
void channelReceive(void *, QcomGlinkChannel *, const uint8_t *data, uint32_t length) {
    // One load: moduleDetach (another thread) may clear it at any time; the module's rx stays callable after that.
    void (*const rx)(void *, const uint8_t *, uint32_t) = __atomic_load_n(&gModuleRx, __ATOMIC_ACQUIRE);
    if (rx) {
        // The module has the link: everything goes to it. Control packets still feed the log's list of services.
        rx(gModuleContext, data, length);
        gModuleIn++;
        stats[11] = stats[11] + 1;
        uint32_t version = 0, type = 0, command = 0, service = 0, instance = 0;
        if (length >= QCOM_QRTR_HEADER + 20) {
            memcpy(&version, data, 4); memcpy(&type, data + 4, 4); memcpy(&command, data + QCOM_QRTR_HEADER, 4);
            memcpy(&service, data + QCOM_QRTR_HEADER + 4, 4); memcpy(&instance, data + QCOM_QRTR_HEADER + 8, 4);
            if (version == 1 && type == QCOM_QRTR_NEW_SERVER && command == QCOM_QRTR_NEW_SERVER) noteService(service, instance);
        }
        return;
    }
    qcom_qrtr_receive(&gQrtr, data, length);
    routerCounters();
}
// The services the board's router learnt, as the NEW_SERVER control packets the WPSS's name service sent it: the module's router
// joins after the HELLO exchange and may not be told again.
void replayServices() {
    void (*const rx)(void *, const uint8_t *, uint32_t) = __atomic_load_n(&gModuleRx, __ATOMIC_ACQUIRE);
    if (!rx) return;
    for (uint32_t i = 0; i < gQrtr.remote_count; ++i) {
        uint32_t packet[8 + 5] = {1, QCOM_QRTR_NEW_SERVER, gQrtr.remote[i].node, QCOM_QRTR_PORT_CTRL, 0, 20, gQrtr.local_node,
                                  QCOM_QRTR_PORT_CTRL, QCOM_QRTR_NEW_SERVER, gQrtr.remote[i].service, gQrtr.remote[i].instance,
                                  gQrtr.remote[i].node, gQrtr.remote[i].port};
        rx(gModuleContext, reinterpret_cast<const uint8_t *>(packet), sizeof packet);
    }
    printf("boston wifi: module: %u services replayed to the module (%s)\n", gQrtr.remote_count, boston_wpss::services);
}
void pumpSends() {
    while (gChannel && gChannel->up && gCount) {
        const Packet &p = gQueue[gHead];
        if (qcom_glink_send(&gGlink, gChannel, p.data, p.length) != QcomGlinkOk) break;
        gHead = (gHead + 1) % kQueue;
        gCount--;
    }
    if (gModuleReplay && gChannel && gChannel->up) {gModuleReplay = false; replayServices();}
    // Only this thread takes packets off the module's queue, so the head entry stays valid while the lock is dropped for the send.
    while (gModuleLock && gChannel && gChannel->up) {
        IOLockLock(gModuleLock);
        const ModulePacket p = gModuleCount ? gModuleQueue[gModuleHead] : ModulePacket{nullptr, 0};
        IOLockUnlock(gModuleLock);
        if (!p.data) break;
        const int rc = qcom_glink_send(&gGlink, gChannel, p.data, p.length);
        if (rc == QcomGlinkAgain) break;
        if (rc != QcomGlinkOk) {gModuleDropped++; printf("boston wifi: module: a %u-byte packet for the WPSS was dropped: %d\n", p.length, rc);}
        else gModuleOut++;
        IOLockLock(gModuleLock);
        gModuleHead = (gModuleHead + 1) % kModuleQueue;
        gModuleCount--;
        IOLockUnlock(gModuleLock);
        IOFreeData(p.data, p.length);
    }
}

// ---- polling ----
void dropVotes(const char *why) {
    if (!flag(kFlagVotes)) return;
    const int rc = H::voteRails("cx.lvl", "mx.lvl", 0, 0);
    setFlags(0, kFlagVotes);
    printf("boston wifi: cx/mx proxy votes dropped (%s): %d\n", why, rc);
}
void serviceSmp2p() {
    if (!gP2pMade) return;
    if (!gP2p.in) {
        volatile uint8_t *in = item(kItemIn, nullptr);
        if (!in) return;
        gP2p.in = reinterpret_cast<volatile uint32_t *>(in);
        stats[4] = stats[4] | 1;
        printf("boston wifi: smp2p: the WPSS made its item %u\n", kItemIn);
    }
    uint32_t value = 0, changed = 0;
    if (qcom_smp2p_service(&gP2p, "slave-kernel", &value, &changed)) kickSmp2p();
    gSlave = value;
    stats[3] = (int32_t)value;
    for (unsigned b = 0; b < 8; ++b) if (changed & value & 1u << b) gRise[b]++;
    if (value != gSlaveLogged) {
        printf("boston wifi: smp2p: slave-kernel %#x (fatal %u ready %u handover %u stop-ack %u shutdown-ack %u)\n", value,
               value & kFatal ? 1 : 0, value & kReady ? 1 : 0, value & kHandover ? 1 : 0, value & kStopAck ? 1 : 0,
               value & kShutdownAck ? 1 : 0);
        gSlaveLogged = value;
    }
    const int wlan = qcom_smp2p_find_in(&gP2p, "wlan");
    const uint32_t wlanBits = wlan >= 0 ? qcom_smp2p_in_value(&gP2p, wlan) & 0xff : 0;
    stats[15] = (int32_t)(((uint32_t)stats[15] & 0x00ffffffu) | wlanBits << 24);
    if (changed & value & kFatal) {
        setFlags(kFlagFatal);
        readCrashReason();
        printf("boston wifi: THE WPSS REPORTS A FATAL ERROR (left as it is; `wifi stop` shuts it down)\n");
    }
    if (rose(kReady) && stats[0] == -StReady) {
        setFlags(kFlagReadyLate);
        stage(StReady);
        printf("boston wifi: the WPSS is ready (late)\n");
    }
    if (rose(kHandover) && !flag(kFlagHandover)) {
        setFlags(kFlagHandover);
        dropVotes("handover: the WPSS holds its own");   // Linux drops the proxy votes at handover
    }
}
void serviceGlink() {
    if (!gGlinkStarted) return;
    if (!gGlink.rx.data) {
        uint32_t size = 0;
        if (volatile uint8_t *rx = item(kItemGlinkRx, &size)) {
            qcom_glink_set_rx(&gGlink, rx, size);
            stats[4] = stats[4] | 1 << 4;
            printf("boston wifi: glink: the WPSS made its FIFO %u (%u bytes)\n", kItemGlinkRx, size);
        }
    }
    const int handled = qcom_glink_poll(&gGlink);
    if (handled == QcomGlinkCorrupt && !(stats[9] & 1 << 15)) printf("boston wifi: glink: the receive FIFO is corrupt: link stopped\n");
    pumpSends();
    stats[7] = (int32_t)gGlink.rx_messages;
    stats[8] = (int32_t)gGlink.tx_messages;
    stats[9] = (int32_t)((gChannel && gChannel->up ? 1u : 0u) | (uint32_t)gGlink.version_agreed << 14 | (uint32_t)gGlink.broken << 15);
    if (gGlink.unknown_opens && strncmp(boston_wpss::text, "crash: ", 7)) note("open: ", gGlink.unknown_names);
    if (gGlink.version_agreed && stats[0] >= StReady && stats[0] < StGlink) {
        stage(StGlink);
        printf("boston wifi: glink: version agreed\n");
    }
}

// ---- the bring-up ----
int openImage() {
    char chosen[96] = "";
    const char *sources[3] = {"modem:adrastea/wpss", "/private/var/firmware/adrastea/wpss.mbn", nullptr};
    if (PE_parse_boot_argn("boston-wifi-fw", chosen, sizeof chosen) && chosen[0]) {sources[0] = chosen; sources[1] = nullptr;}
    static const uint32_t pauses[] = {1, 2, 4, 8, 16, 30};
    int rc = ENOENT;
    for (unsigned attempt = 0;; ++attempt) {
        bool notReady = false;
        for (unsigned s = 0; sources[s]; ++s) {
            int32_t kib = 0;
            rc = H::pasOpen(sources[s], &kib);
            printf("boston wifi: image %s: %d (%d KiB)\n", sources[s], rc, kib);
            if (!rc) {
                stats[5] = kib;
                setFlags(s << kFlagSourceShift);
                note("fw: ", sources[s]);
                return 0;
            }
            notReady |= rc == ENXIO;   // the UFS driver is not up yet (a boot-time start): worth waiting for
        }
        if (!notReady || attempt == sizeof pauses / sizeof pauses[0]) break;
        IOSleep(pauses[attempt] * 1000);
    }
    note("fw: ", "no wpss image");
    return rc;
}
bool waitReady(void *) {return rose(kReady) || rose(kFatal);}
bool waitStopAck(void *) {return rose(kStopAck) || rose(kFatal);}
bool waitWlfw(void *) {return stats[14] >= 0 || rose(kFatal) || (stats[9] & 1 << 15);}

bool startGlink() {
    int rc = H::allocItem(gPart, kItemGlinkDesc, 32);
    if (!rc) rc = H::allocItem(gPart, kItemGlinkTx, kGlinkFifo);
    uint32_t size = 0;
    volatile uint8_t *desc = item(kItemGlinkDesc, nullptr), *txf = item(kItemGlinkTx, &size);
    if (rc || !desc || !txf) {fail(StGlink, rc ? rc : -2); return false;}
    stats[4] = stats[4] | 1 << 2 | 1 << 3;
    // Descriptor words: our FIFO's tail and head, then the WPSS's FIFO's tail and head (Linux qcom_glink_smem).
    volatile uint32_t *d = reinterpret_cast<volatile uint32_t *>(desc);
    const QcomGlinkFifo tx = {&d[1], &d[0], txf, size}, rx = {&d[3], &d[2], nullptr, 0};
    qcom_glink_init(&gGlink, tx, rx, kickGlink, nullptr);
    static const QcomGlinkClient client = {channelState, channelReceive};
    gChannel = qcom_glink_channel(&gGlink, "IPCRTR", kIntentSize, kIntents, gIntents, &client, nullptr, 0);
    if (!gChannel) {fail(StGlink, -12); return false;}
    gGlinkStarted = true;
    printf("boston wifi: glink: our FIFO %u (%u bytes) ready, waiting for the WPSS to open IPCRTR\n", kItemGlinkTx, size);
    serviceGlink();
    return true;
}
}  // namespace

bool boston_wpss::running() {return gRunning;}
bool boston_wpss::pending() {return gRunning && (gCount != 0 || __atomic_load_n(&gModuleCount, __ATOMIC_ACQUIRE) != 0 || gModuleReplay);}
bool boston_wpss::restartAllowed() {
    unsigned again = 0;
    if (gRunning) return false;
    if (!gTried) return true;
    PE_parse_boot_argn("boston-wifi-again", &again, sizeof again);
    return again >= 2 || (again == 1 && flag(kFlagStopAcked) && flag(kFlagShutdown) && !flag(kFlagUnclean));
}
void boston_wpss::service() {
    if (!gRunning) return;
    stats[2] = stats[2] + 1;
    serviceSmp2p();
    serviceGlink();
}

int boston_wpss::boot() {
    unsigned again = 0;
    PE_parse_boot_argn("boston-wifi-again", &again, sizeof again);
    if (gRunning) {printf("boston wifi: boot: running already\n"); return -16;}
    if (!restartAllowed()) {
        printf("boston wifi: boot: refused: started once this boot already (a second start needs an acknowledged stop and "
               "boston-wifi-again=1)\n");
        return -16;
    }
    if (!findPartition()) {fail(StPartition, -2); return -2;}
    if (!gTried && item(kItemIn, nullptr) && again < 2) {
        // The WPSS has run since the phone was reset (the boot chain or another kernel): its state is unknown, and a start over a WPSS
        // that was not stopped by its own word has reset the phone (HakiOS). Survey only.
        printf("boston wifi: boot: refused: the WPSS's SMP2P item %u is there already (slave-kernel %d): something ran it since the "
               "phone was reset. Cold-boot the phone (or boston-wifi-again=2 to start anyway)\n", kItemIn, slaveBits());
        fail(StSmp2p, -114);
        return -114;
    }
    // Fresh counters for this attempt (the flags keep what a stop before found).
    for (unsigned i = 0; i < 15; ++i) stats[i] = 0;
    stats[3] = stats[12] = stats[14] = -1;
    stats[4] = 1 << 8;
    setFlags(0, 0xfu << kFlagSourceShift | kFlagFatal | kFlagReadyLate | kFlagHandover | kFlagStopAsked);
    boston_wpss::services[0] = boston_wpss::crash[0] = 0;
    gSlave = 0;
    gSlaveLogged = ~0u;
    memcpy(gRiseAtStart, gRise, sizeof gRise);
    stage(StSurveyed);

    // 1. The image: opened and parsed (reads only), so a missing file changes nothing.
    int rc = openImage();
    if (rc) {fail(StStarted, rc); H::pasClose(); return rc;}

    // 2. Our SMP2P item (616) with its entries, then the heap the link needs.
    if (!gP2pMade) {
        rc = H::allocItem(gPart, kItemOut, QCOM_SMP2P_ITEM_BYTES);
        volatile uint8_t *out = rc ? nullptr : item(kItemOut, nullptr);
        if (!out) {fail(StSmp2p, rc ? rc : -2); H::pasClose(); return -2;}
        qcom_smp2p_init_out(&gP2p, reinterpret_cast<volatile uint32_t *>(out), 0, kRemotePid);
        gStop = qcom_smp2p_add_entry(&gP2p, "master-kernel");
        gWlanOut = qcom_smp2p_add_entry(&gP2p, "wlan");
        gP2pMade = true;
        setFlags(kFlagSmp2p);
        stats[4] = stats[4] | 1 << 1;
        printf("boston wifi: smp2p: our item %u made: master-kernel [%d], wlan [%d]\n", kItemOut, gStop, gWlanOut);
    }
    if (!gQueue) gQueue = static_cast<Packet *>(IOMallocData(sizeof(Packet) * kQueue));
    if (!gIntents) gIntents = static_cast<uint8_t *>(IOMallocData(kIntentSize * kIntents));
    if (!gQueue || !gIntents) {fail(StSmp2p, -12); H::pasClose(); return -12;}
    stats[4] = stats[4] | 1 << 1;
    gHead = gCount = 0;
    qcom_qrtr_init(&gQrtr, 1, routerSend, nullptr);
    kickSmp2p();
    stage(StSmp2p);

    // 3. AOSS: the image's load state.
    if ((rc = H::qmp("{class: image, res: load_state, name: wpss, val: on}"))) {fail(StLoadState, rc); H::pasClose(); return rc;}
    setFlags(kFlagLoadState);
    stage(StLoadState);
    printf("boston wifi: aoss: load_state wpss on\n");

    // 4. The proxy votes on cx and mx.
    if ((rc = H::voteRails("cx.lvl", "mx.lvl", kLevelProxy, kLevelProxy))) {
        fail(StRails, rc);
        H::qmp("{class: image, res: load_state, name: wpss, val: off}");
        setFlags(0, kFlagLoadState);
        H::pasClose();
        return rc;
    }
    setFlags(kFlagVotes);
    stage(StRails);
    printf("boston wifi: rpmh: cx.lvl and mx.lvl voted to level %#x (TCS 1)\n", kLevelProxy);

    // 5. PAS: metadata, memory setup, segments, authenticate and release.
    int32_t x0 = 0;
    const uint64_t began = mach_absolute_time();
    rc = H::pasBoot(kPasWpss, kWpssBase, kWpssSize, &x0);
    H::pasClose();
    stats[10] = x0;
    if (rc == 0 || rc == -6) gTried = true;   // auth_and_reset was asked: the WPSS may have run
    if (rc) {
        fail(StStarted, rc);
        dropVotes("the image did not start");
        H::qmp("{class: image, res: load_state, name: wpss, val: off}");
        setFlags(0, kFlagLoadState);
        return rc;
    }
    gRunning = true;
    setFlags(kFlagStarted);
    stage(StStarted);
    printf("boston wifi: pas: auth_and_reset done; waiting up to %u ms for \"ready\"\n", kReadyMs);

    // 6. Ready (slave-kernel bit 1). A WPSS that is late or reports a fatal error is left as it is: `wifi stop` shuts it down.
    const bool ready = H::waitUntil(kReadyMs, waitReady, nullptr) && !rose(kFatal);
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time() - began, &ns);
    stats[6] = (int32_t)(ns / 1000000);
    if (rose(kFatal)) {
        readCrashReason();
        fail(StReady, -5);
        return -5;
    }
    if (!ready) {
        fail(StReady, -60);   // keeps being polled: a late "ready" moves the stage on
        printf("boston wifi: not ready after %d ms (slave-kernel %#x): left running and polled; `wifi stop` to stop it\n", stats[6],
               gSlave);
    } else {
        stage(StReady);
        printf("boston wifi: the WPSS is ready after %d ms\n", stats[6]);
    }

    // 7. GLINK on the "wpss" edge, IPCRTR, and the board's QRTR router on it.
    if (!startGlink()) return stats[1];
    H::waitUntil(kWlfwMs, waitWlfw, nullptr);
    if (stats[14] < 0)
        printf("boston wifi: no WLFW (0x45) after %u ms: stage %d, slave-kernel %#x, glink %d/%d, services: %s\n", kWlfwMs, stats[0],
               gSlave, stats[7], stats[8], boston_wpss::services[0] ? boston_wpss::services : "none");
    return 0;
}

// Linux's adsp_stop for a WPSS without its sysmon: qcom_q6v5_request_stop (our "stop" bit, the WPSS's stop-ack waited for 5 s, the bit
// taken back), qcom_scm_pas_shutdown, load_state off, then the proxy votes if the WPSS never took over. HakiOS's dsp_ask_to_stop is the
// same handshake. A stop without the ack still shuts the WPSS down, but no start follows in this boot.
int boston_wpss::stop() {
    if (!gRunning) {printf("boston wifi: stop: the WPSS is not running (stage %d)\n", stats[0]); return -19;}
    service();   // the latest slave-kernel bits and edges
    bool acked = rose(kStopAck);
    if (acked) {
        printf("boston wifi: stop: slave-kernel %#x says stopped already\n", gSlave);
    } else if (gStop < 0 || !(gSlave & kReady) || rose(kFatal)) {
        printf("boston wifi: stop: not asked (slave-kernel %#x: not up, or crashed)\n", gSlave);
    } else {
        printf("boston wifi: stop: asking (master-kernel bit 0), waiting up to %u ms for stop-ack\n", kStopAckMs);
        setFlags(kFlagStopAsked);
        if (qcom_smp2p_update(&gP2p, gStop, kStopBit, kStopBit)) kickSmp2p();
        const uint64_t asked = mach_absolute_time();
        H::waitUntil(kStopAckMs, waitStopAck, nullptr);
        uint64_t ns = 0;
        absolutetime_to_nanoseconds(mach_absolute_time() - asked, &ns);
        acked = rose(kStopAck);
        printf("boston wifi: stop: %s after %llu ms (slave-kernel %#x)\n", acked ? "THE WPSS ACKNOWLEDGES THE STOP" :
               "THE WPSS DOES NOT ACKNOWLEDGE THE STOP", (unsigned long long)(ns / 1000000), gSlave);
        if (qcom_smp2p_update(&gP2p, gStop, kStopBit, 0)) kickSmp2p();   // taken back before the shutdown, as Linux does
    }
    if (acked) setFlags(kFlagStopAcked);
    if (void (*const state)(void *, int) = __atomic_load_n(&gModuleState, __ATOMIC_ACQUIRE))
        state(gModuleContext, 2);   // shutting down: ath10k's restart notifier (normally detached by now)
    int32_t x0 = 0;
    const int rc = H::pasShutdown(kPasWpss, &x0);
    stats[10] = x0;
    printf("boston wifi: stop: PAS shutdown %s (x0 %d)\n", rc ? "FAILED" : "done", x0);
    if (rc) {
        // (Linux panics here.) The WPSS may still run: it keeps its votes, load state and link; `wifi stop` asks the shutdown again.
        setFlags(kFlagUnclean);
        fail(StStopped, -6);
        printf("boston wifi: stop: NOT CLEAN: the WPSS keeps its votes; no further start in this boot\n");
        return rc;
    }
    gRunning = false;
    gGlinkStarted = false;   // nobody is on the other side any more
    gChannel = nullptr;
    setFlags(kFlagShutdown);
    if (flag(kFlagLoadState)) {
        const int q = H::qmp("{class: image, res: load_state, name: wpss, val: off}");
        setFlags(0, kFlagLoadState);
        printf("boston wifi: aoss: load_state wpss off: %d\n", q);
    }
    dropVotes("stop");
    if (!acked) {
        setFlags(kFlagUnclean);
        fail(StStopped, -60);
        printf("boston wifi: stop: NOT CLEAN (no stop-ack): no further start in this boot (cold-boot the phone first)\n");
        return -60;
    }
    stage(StStopped);
    printf("boston wifi: stop: clean (stop acknowledged, PAS shut down)\n");
    return 0;
}

// ---- the router link for the WiFi module (M2), BostonWifiModule.cpp ----
// attach (any thread): from now on packets from the WPSS go to rx (on this file's thread; rx copies them), link changes to state (0 down,
// 1 up, 2 the WPSS is being shut down), and the services the board's router learnt are replayed once. -19 before the WPSS is ready.
int boston_wpss::moduleAttach(void (*rx)(void *, const uint8_t *, uint32_t), void (*state)(void *, int), void *context) {
    if (!gRunning || stats[0] < StReady) return -19;
    if (!gModuleLock && !(gModuleLock = IOLockAlloc())) return -12;
    IOLockLock(gModuleLock);
    gModuleContext = context;
    __atomic_store_n(&gModuleState, state, __ATOMIC_RELEASE);
    __atomic_store_n(&gModuleRx, rx, __ATOMIC_RELEASE);
    gModuleReplay = true;
    IOLockUnlock(gModuleLock);
    H::wake();
    printf("boston wifi: module: the QRTR link is handed to the WiFi module (the board's router stops answering)\n");
    return 0;
}
// detach (any thread, the module stopped): the board's router has the link again; packets still queued for the WPSS are dropped.
void boston_wpss::moduleDetach() {
    if (!gModuleLock) return;
    IOLockLock(gModuleLock);
    __atomic_store_n(&gModuleRx, (void (*)(void *, const uint8_t *, uint32_t))nullptr, __ATOMIC_RELEASE);
    __atomic_store_n(&gModuleState, (void (*)(void *, int))nullptr, __ATOMIC_RELEASE);
    gModuleReplay = false;   // (the context is not cleared: a call that loaded rx/state just before stays valid)
    while (gModuleCount) {
        IOFreeData(gModuleQueue[gModuleHead].data, gModuleQueue[gModuleHead].length);
        gModuleHead = (gModuleHead + 1) % kModuleQueue;
        gModuleCount--;
    }
    IOLockUnlock(gModuleLock);
    printf("boston wifi: module: detached (%u packets in, %u out, %u dropped)\n", gModuleIn, gModuleOut, gModuleDropped);
}
bool boston_wpss::moduleLinkUp() {return gRunning && gChannel && gChannel->up;}
// One packet for the WPSS (any thread): 0 queued, -11 the queue is full, -7 too big, -19 not attached.
int boston_wpss::moduleSend(const void *packet, uint32_t length) {
    if (!gModuleLock || !__atomic_load_n(&gModuleRx, __ATOMIC_ACQUIRE)) return -19;
    if (!length || length > kModulePacketMax) return -7;
    uint8_t *copy = static_cast<uint8_t *>(IOMallocData(length));
    if (!copy) return -12;
    memcpy(copy, packet, length);
    IOLockLock(gModuleLock);
    const bool room = gModuleCount < kModuleQueue;
    if (room) {gModuleQueue[(gModuleHead + gModuleCount) % kModuleQueue] = {copy, length}; gModuleCount++;}
    IOLockUnlock(gModuleLock);
    if (!room) {IOFreeData(copy, length); return -11;}
    H::wake();
    return 0;
}
bool boston_wpss::moduleAttached() {return __atomic_load_n(&gModuleRx, __ATOMIC_ACQUIRE) != nullptr;}
void boston_wpss::moduleCounters(uint32_t *in, uint32_t *out, uint32_t *dropped) {*in = gModuleIn; *out = gModuleOut; *dropped = gModuleDropped;}
