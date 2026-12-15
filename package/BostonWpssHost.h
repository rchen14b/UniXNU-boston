// SPDX-License-Identifier: BSD-2-Clause-Patent
// BostonWpssHost.h - what boston's Wi-Fi processor bring-up (BostonWpssProbe.cpp) needs from its host thread (BostonWifiWpss.cpp), and
// what the host calls in it. From UniXNU-asteroids/ruan package/AsteroidsRemote.h (filipnavara/UniXNU-asteroids 9f07af3), renamed into
// boston namespaces so the two ports can never meet in one link. Every function here runs on the host's thread ("boston-wifi") only,
// except boston_wpss::stats and the text buffers, which the USB console reads.
#ifndef BOSTON_WPSS_HOST_H
#define BOSTON_WPSS_HOST_H
#include <stddef.h>
#include <stdint.h>
#include "QcomSmem.h"

namespace boston_wpss_host {
// IPCC client of the WPSS (live DT qcom,smp2p-wpss mboxes <&ipcc 0x18 2>, glink-edge mboxes <&ipcc 0x18 0>).
constexpr uint32_t kIpccWpss = 24;
// Rings client:signal (a write to the IPCC send register; nothing is enabled or drained on the receive side).
void ring(uint32_t client, uint32_t signal);
// Services the WPSS (boston_wpss::service) every few milliseconds until done(context) holds or ms pass; returns done(context).
bool waitUntil(uint32_t ms, bool (*done)(void *), void *context);
// Wakes the host thread (any thread): packets for the WPSS were queued.
void wake();
// The SMEM window; an item allocated in a partition under the TCSR hardware mutex (0, also when it exists, or a QcomSmem error);
// an item's address (null when absent).
const QcomSmem &smem();
int allocItem(const QcomSmemPartition &part, uint16_t item, uint32_t size);
volatile uint8_t *item(const QcomSmemPartition &part, uint16_t id, uint32_t *size);
// One message to the AOSS (QMP); 0 when the AOP took it within a second, else negative.
int qmp(const char *message);
// Votes two RPMh ARC resources (cmd-db names) to at least the given levels (0 drops the vote) through active TCS 1. 0 or negative.
int voteRails(const char *a, const char *b, uint32_t level_a, uint32_t level_b);
// The PAS image in two halves, so a missing or bad file is found before anything is written:
//   pasOpen   opens and parses the image (path as sheng_fw_open takes it). 0, an errno from the open (ENXIO: the UFS driver is not
//             up yet; ENOENT: no such image), or 1000 - a QcomMdt error. *kib: the file's size in KiB.
//   pasBoot   init_image (metadata), mem_setup, the segments into base/size, auth_and_reset. 0, or -step (3 init_image, 4 mem_setup,
//             5 load, 6 auth_and_reset, 7 not opened, 8 the carveout is not the WPSS's). A failure after init_image shuts the image
//             down again (the processor never ran). *scm_x0: the last secure call's x0.
//   pasClose  closes the file and frees the metadata (after pasBoot, whatever it returned).
int pasOpen(const char *path, int32_t *kib);
int pasBoot(uint32_t pas, uint64_t base, uint64_t size, int32_t *scm_x0);
void pasClose();
// PAS shutdown; 0 when the secure world returned 0/0.
int pasShutdown(uint32_t pas, int32_t *scm_x0);
}  // namespace boston_wpss_host

namespace boston_wpss {
// [0] stage (Stage in BostonWpssProbe.cpp; negative: the step that failed), [1] last error, [2] service passes, [3] the WPSS's
// slave-kernel bits (-1 no item), [4] items (bit 0 SMP2P in 617, 1 out 616, 2 GLINK 478, 3 479, 4 480, 8 the apps/WPSS partition),
// [5] image KiB, [6] ms from auth_and_reset to "ready", [7] GLINK messages in, [8] out, [9] IPCRTR up | version agreed << 14 | link
// broken << 15, [10] last SCM x0, [11] QRTR packets in, [12] the WPSS's QRTR node (-1 before its hello), [13] services announced,
// [14] WLFW (0x45) instance (-1 none), [15] flags (see kFlag* in BostonWpssProbe.cpp) | inbound "wlan" bits << 24
extern volatile int32_t stats[16];
extern char text[96];        // the last note ("fw: ...", "crash: ...", "open: ...")
extern char services[160];   // "45:1 2b:19 ..." (service:instance, hex)
extern char crash[224];      // the WPSS's crash reason (SMEM item 626), when it gave one
// Called by the host thread.
void survey();               // reads only: SMEM partition and items, the WPSS's SMP2P entries, its crash reason; logs them
int boot();                  // M1: SMP2P out, load_state, cx/mx, PAS 6, ready, GLINK IPCRTR, QRTR hello (0 when it got to "ready")
int stop();                  // SMP2P stop -> stop-ack (5 s) -> PAS shutdown -> votes off -> load_state off (0 when acked and shut down)
void service();              // one polling pass (SMP2P, GLINK, QRTR); a no-op unless running
bool running();              // between a successful auth_and_reset and the stop
bool pending();              // packets wait for the WPSS
bool restartAllowed();       // false once a start was tried this boot, unless the last stop was acknowledged and boston-wifi-again=1
// M2: the WPSS's QRTR link for the WiFi module (BostonWifiModule.cpp), raw packets both ways. attach/detach/send from any thread;
// rx and state are called on the host thread (rx copies; state: 0 link down, 1 up, 2 the WPSS is being shut down).
int moduleAttach(void (*rx)(void *, const uint8_t *, uint32_t), void (*state)(void *, int), void *context);
void moduleDetach();
int moduleSend(const void *packet, uint32_t length);
bool moduleLinkUp();
bool moduleAttached();
void moduleCounters(uint32_t *in, uint32_t *out, uint32_t *dropped);
}  // namespace boston_wpss

// BostonWifiModule.cpp: the WiFi module's thread ("boston-wlan"). Called by BostonWifiWpss.cpp.
namespace boston_wlan {
// mode 2: up to FW_READY (M2; ath10k's power-up of the copy engines is refused, nothing past QMI touches the chip), 3: on through
// WMI ready to the wiphy (M3; needs the SMMU pass-through and the DMA window). 0 started, else negative.
int start(unsigned mode);
void requestStop();          // asks the thread to stop the module (nw_wifi_stop), then rails off, link detached
bool running();              // the thread runs the module (from start until the stop is done)
void statusLine(char *out, size_t size);
unsigned logLine(unsigned i, char *out, unsigned len);   // the module's recent log lines, newest last; 0 when there is none
int scan();                  // M4: asks the module for a scan of every network (queued; 0 or a negative errno)
void scanLine(char *out, size_t size);   // the station's state and the networks heard so far, strongest first (as many as fit)
}  // namespace boston_wlan
#endif
