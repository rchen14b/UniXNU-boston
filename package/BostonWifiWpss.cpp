// SPDX-License-Identifier: BSD-2-Clause-Patent
// BostonWifiWpss.cpp - boston (Moto G Stylus 5G 2024, SM7435 "parrot"): the host thread of the Wi-Fi processor (WPSS) bring-up and the
// USB console's `wifi` command. Milestone M1 of the Wi-Fi plan: the WPSS boots and the WLAN firmware's QMI service WLFW (0x45) appears.
// M2/M3 (`wifi up`): the WiFi module (BostonWifiModule.cpp, thread "boston-wlan") is started over the WPSS's QRTR link once WLFW is there.
// From UniXNU-asteroids/ruan package/RuanWifiWpss.cpp (the ruan port's host for filipnavara/UniXNU-asteroids 9f07af3 WpssProbe.cpp:
// polled thread, ruan_smc_call from RuanZap.h for the secure calls, AdspFirmware.c's "modem:NAME" images read in place from modem_a),
// with boston's values and these changes:
//   - Nothing runs unless asked: boston-wifi=N (default 0) or the console. N = 1 surveys (reads only), 2 also boots (M1); the console's
//     `wifi survey`, `wifi boot`, `wifi stop` are the same stages, one at a time, on this file's thread "boston-wifi", so the console
//     never waits for them (the reply says "started"; the progress is in the kernel log as "boston wifi: ...").
//   - IPCC: only the send register is written (doorbells to the WPSS and the AOP). No receive signal is enabled and RECV_ID is never
//     cleared here: BostonAdsp.cpp drains RECV_ID in its own handler (IPCC client 3), and everything here is polled from SMEM and the
//     AOSS message RAM, so the two cannot steal each other's doorbells.
//   - RPMh: TCS 1 (BostonTouch.c owns TCS 0, the WCN rails will take TCS 2), shared with BostonAdsp.cpp's lcx/lmx votes, which must not
//     run at the same time (boston_wifi_busy() says when this file uses it). A request waits for the TCS to be idle first, and counts as
//     done on its status bit or, when BostonAdsp's RSC handler took that bit, on the TCS reading idle again.
//   - The PAS metadata goes to a contiguous kernel buffer (one 16 KiB page holds wpss.mdt's 4684 bytes) or, failing that, to
//     mpss_region + 1 MiB (0x8bd00000; BostonAdsp.cpp uses 0x8bc00000): mpss_region lies in uefi-boston's "PIL Reserved" range and the
//     modem is never started. The only other memory written is the WPSS carveout (wpss_region, checked against the DT's base and size)
//     and SMEM items of the apps/WPSS partition. Never the MSA region (0x82a00000), never a pin.
//
// boston values, live DT device_info/boston.dts (line): smem_region@80900000 + 0x200000 (141); TCSR mutex syscon@1f40000 stride 0x1000,
// qcom,smem hwlocks <.. 3> -> 0x1f43000 (6266-6283); qcom,ipcc@ed18000 (6250); AOSS QMP power-controller@c300000 + 0x400, IPCC client 0
// signal 0 (6495); apps_rsc drv-2 at 0x17a20000, tcs-offset 0xd00, drv-id 2, tcs-config active x3 first (5141-5149);
// aop_cmd_db_region@80860000 + 0x20000 (110); mpss_region@8bc00000 + 0xf000000 (213); wpss_region@85300000 + 0x1900000 (171).
// cmd-db on the phone (BostonSurvey.c): cx.lvl 0x30000, mx.lvl 0x30010.
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <sys/errno.h>
#include <pexpert/pexpert.h>
extern "C" {
#include "QcomMdt.h"
#include "QcomQmp.h"
#include "QcomRpmh.h"
#include "QcomScm.h"
#include "QcomSmem.h"
int sheng_fw_open(const char *path, void **handle, uint64_t *size);   // AdspFirmware.c ("modem:NAME" or a VFS path)
int sheng_fw_read(void *handle, uint64_t offset, void *to, size_t length);
void sheng_fw_close(void *handle);
}
#include "RuanZap.h"          // ruan_smc_call (the SMC with x0..x7 in and out)
#include "BostonWpssHost.h"

namespace {
constexpr uint64_t kSmem = 0x80900000, kSmemSize = 0x200000, kMutex = 0x1f40000 + 3 * 0x1000, kIpcc = 0xed18000, kAoss = 0xc300000;
constexpr uint64_t kRscDrv = 0x17a20000, kRscTcs = 0xd00, kCmdDb = 0x80860000, kCmdDbSize = 0x20000;
constexpr uint64_t kMetaPa = 0x8bd00000;   // mpss_region@8bc00000 + 1 MiB (the fallback for the PAS metadata)
constexpr uint64_t kWpssRegion = 0x85300000, kWpssRegionSize = 0x1900000;
constexpr unsigned kTcs = 1, kPollMs = 5, kIdlePollMs = 20;
constexpr uint32_t kReqSurvey = 1, kReqBoot = 2, kReqStop = 4, kReqUp = 8;
constexpr unsigned kModulePollMs = 2;   // while the WiFi module has the link: QMI round trips wait for this thread's GLINK poll
constexpr uint32_t kModuleStopMs = 15000;
unsigned gUpMode = 2;                   // the mode of the next kReqUp (boston_wlan::start)
unsigned gAutoUp;                       // boston-wifi=3/4: the mode started after the boot reaches WLFW (2 or 3; 0 none)
enum {BusyNone = 0, BusySurvey = 1, BusyBoot = 2, BusyStop = 3};

struct Window {IOMemoryMap *map; volatile uint8_t *va;};
bool mapWindow(Window &w, uint64_t base, uint64_t size, IOOptionBits cache = kIOMapInhibitCache) {
    IODeviceMemory *memory = IODeviceMemory::withRange(base, size);
    w.map = memory ? memory->map(kIOMapAnywhere | cache) : nullptr;
    if (memory) memory->release();
    w.va = w.map ? reinterpret_cast<volatile uint8_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}
void unmap(Window &w) {if (w.map) w.map->release(); w = {};}
uint32_t rd(const Window &w, uint64_t at) {return *reinterpret_cast<volatile uint32_t *>(w.va + at);}
void wr(const Window &w, uint64_t at, uint32_t value) {*reinterpret_cast<volatile uint32_t *>(w.va + at) = value; __asm__ volatile("dsb sy" ::: "memory");}

Window gSmemW, gMutex, gIpcc, gAoss, gRsc;
bool gMapped;
QcomSmem gSmem;
QcomQmp gQmp;
bool gQmpInited;
QcomRscLayout gLayout;
uint8_t *gDb;        // cmd-db copy (128 KiB, heap: the kernel's __DATA is tight)
bool gDbRead;
int64_t gScmX0;
volatile uint32_t gRequest, gBusy, gThread;
unsigned gDelay;
// [0] mapped, [1] QMP state, [2] RPMh requests, [3] done by the TCS's status bit, [4] done by the TCS reading idle, [5] done not seen,
// [6] metadata (1 contiguous buffer, 2 fixed page), [7] TCS busy refusals
volatile int32_t gHost[8];
char gHostText[160];  // the survey's host line (IPCC, AOSS, RSC, cmd-db)

bool mapAll() {
    if (gMapped) return true;
    if (!mapWindow(gSmemW, kSmem, kSmemSize) || !mapWindow(gMutex, kMutex, 0x1000) || !mapWindow(gIpcc, kIpcc, 0x1000) ||
        !mapWindow(gAoss, kAoss, 0x1000) || !mapWindow(gRsc, kRscDrv, 0x10000)) {
        unmap(gSmemW); unmap(gMutex); unmap(gIpcc); unmap(gAoss); unmap(gRsc);
        printf("boston wifi: mapping SMEM/mutex/IPCC/AOSS/RSC failed\n");
        return false;
    }
    gSmem = {gSmemW.va, (uint32_t)kSmemSize};
    gLayout = qcom_rsc_layout(rd(gRsc, 0));
    gMapped = true;
    gHost[0] = 1;
    return true;
}
void kickAop(void *) {wr(gIpcc, QCOM_IPCC_SEND, qcom_ipcc_id(QCOM_IPCC_CLIENT_AOP, QCOM_IPCC_SIGNAL_GLINK_QMP));}

// ---- secure calls (PAS), resumed when interrupted, retried when busy (asteroids AdspProbe.cpp scm) ----
struct ScmResult {int64_t x0; uint64_t x1;};
ScmResult scm(uint32_t command, uint32_t arginfo, uint64_t a, uint64_t b, uint64_t c) {
    ScmResult result = {-1, 0};
    for (unsigned busy = 0; busy < 20; ++busy) {
        uint64_t session = 0, function = qcom_scm_fn(QCOM_SCM_SVC_PIL, command);
        for (unsigned resumes = 0;; ++resumes) {
            uint64_t r[8] = {function, arginfo, a, b, c, 0, session, 0};
            ruan_smc_call(r);
            result = {(int64_t)r[0], r[1]};
            if ((int64_t)r[0] != QCOM_SCM_INTERRUPTED || resumes > 100000) break;
            function = QCOM_SCM_INTERRUPTED;
            session = r[6];
        }
        if (result.x0 != QCOM_SCM_V2_EBUSY) break;
        IOSleep(30);
    }
    gScmX0 = result.x0;
    printf("boston wifi: scm pas %u (%#llx, %#llx): x0 %lld x1 %#llx\n", command, (unsigned long long)a, (unsigned long long)b,
           (long long)result.x0, (unsigned long long)result.x1);
    return result;
}
bool scmOk(const ScmResult &r) {return r.x0 == 0 && r.x1 == 0;}
void cleanToPoc(const void *start, size_t length) {
    uint64_t ctr;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    const uintptr_t line = static_cast<uintptr_t>(4) << ((ctr >> 16) & 15);
    for (uintptr_t a = reinterpret_cast<uintptr_t>(start) & ~(line - 1); a < reinterpret_cast<uintptr_t>(start) + length; a += line)
        __asm__ volatile("dc civac, %0" :: "r"(a) : "memory");
    __asm__ volatile("dsb sy" ::: "memory");
}

// ---- the image ----
struct Image {void *file; uint64_t size; QcomMdtImage mdt; IOBufferMemoryDescriptor *meta; Window fixedMeta;};
Image gImage;   // static: the segment table is a few KiB
int fileRead(void *context, uint64_t offset, void *to, size_t length) {return sheng_fw_read(context, offset, to, length);}
void release(Image &image) {
    if (image.file) sheng_fw_close(image.file);
    if (image.meta) image.meta->release();
    unmap(image.fixedMeta);
    image.file = nullptr;
    image.meta = nullptr;
}
// The metadata (ELF and program headers + hash segment: 404 + 4280 bytes for boston's wpss.mdt) in physically contiguous memory: a
// kernel buffer (it fits one page), else the fixed page (boston-wifi-meta=1 takes the fixed page at once).
int initImage(Image &image, uint32_t pas, unsigned metaMode) {
    const uint64_t bytes = qcom_mdt_metadata_size(&image.mdt);
    uint64_t phys = 0;
    if (!metaMode) {
        image.meta = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task, (IOOptionBits)kIODirectionInOut |
            (IOOptionBits)kIOMemoryPhysicallyContiguous, bytes, 0x0000fffffffff000ull);
        if (image.meta && image.meta->prepare() == kIOReturnSuccess) {
            uint8_t *va = static_cast<uint8_t *>(image.meta->getBytesNoCopy());
            if (qcom_mdt_metadata(&image.mdt, fileRead, image.file, va, bytes)) return -5;
            cleanToPoc(va, bytes);
            phys = image.meta->getPhysicalSegment(0, nullptr, kIOMemoryMapperNone);
            gHost[6] = 1;
        } else if (image.meta) {
            image.meta->release();
            image.meta = nullptr;
        }
    }
    if (!phys) {
        const uint64_t span = (bytes + 0xfff) & ~0xfffull;
        uint8_t *bounce = static_cast<uint8_t *>(IOMallocData(bytes));
        if (!bounce || !mapWindow(image.fixedMeta, kMetaPa, span)) {if (bounce) IOFreeData(bounce, bytes); return -12;}
        const int rc = qcom_mdt_metadata(&image.mdt, fileRead, image.file, bounce, bytes);
        for (uint64_t i = 0; !rc && i < bytes; ++i) image.fixedMeta.va[i] = bounce[i];   // byte stores: Device memory
        IOFreeData(bounce, bytes);
        if (rc) return -5;
        __asm__ volatile("dsb sy" ::: "memory");
        phys = kMetaPa;
        gHost[6] = 2;
    }
    printf("boston wifi: pas: metadata %llu bytes at %#llx (%s)\n", (unsigned long long)bytes, (unsigned long long)phys,
           gHost[6] == 1 ? "kernel buffer" : "fixed page");
    return scmOk(scm(QCOM_SCM_PAS_INIT_IMAGE, qcom_scm_args(2, QCOM_SCM_VAL, QCOM_SCM_RW, 0), pas, phys, 0)) ? 0 : -1;
}
// Aligned 8-byte stores where they fit, single bytes at the ends: no unaligned access even if the write-combined map is Device memory.
void copyOut(volatile uint8_t *to, const uint8_t *from, size_t n) {
    size_t k = 0;
    for (; k < n && (reinterpret_cast<uintptr_t>(to + k) & 7); ++k) to[k] = from[k];
    for (; k + 8 <= n; k += 8) {uint64_t w; memcpy(&w, from + k, 8); *reinterpret_cast<volatile uint64_t *>(to + k) = w;}
    for (; k < n; ++k) to[k] = from[k];
}
void zeroOut(volatile uint8_t *to, uint64_t n) {
    uint64_t k = 0;
    for (; k < n && (reinterpret_cast<uintptr_t>(to + k) & 7); ++k) to[k] = 0;
    for (; k + 8 <= n; k += 8) *reinterpret_cast<volatile uint64_t *>(to + k) = 0;
    for (; k < n; ++k) to[k] = 0;
}
// Each load segment at its offset in the carveout, the rest of its memory size zeroed; the carveout is unmapped again before the
// image is authenticated (the secure world takes it away from us then).
int loadSegments(Image &image, uint64_t base, uint64_t size) {
    Window region = {};
    if (!mapWindow(region, base, size, kIOMapWriteCombineCache)) return -12;
    constexpr size_t kChunk = 256 * 1024;
    uint8_t *bounce = static_cast<uint8_t *>(IOMallocData(kChunk));
    int rc = bounce ? 0 : -12;
    uint64_t written = 0;
    for (unsigned i = 0; !rc && i < image.mdt.count; ++i) {
        const QcomMdtSegment &s = image.mdt.segment[i];
        uint64_t at = 0;
        if (!s.load) continue;
        if (qcom_mdt_place(&image.mdt, i, base, size, &at)) {rc = -7; break;}
        volatile uint8_t *to = region.va + at;
        for (uint64_t done = 0; !rc && done < s.file_size;) {
            const size_t n = s.file_size - done < kChunk ? (size_t)(s.file_size - done) : kChunk;
            if (sheng_fw_read(image.file, s.file_offset + done, bounce, n)) {rc = -5; break;}
            copyOut(to + done, bounce, n);
            done += n;
        }
        if (!rc && s.memory_size > s.file_size) zeroOut(to + s.file_size, s.memory_size - s.file_size);
        written += s.memory_size;
    }
    __asm__ volatile("dsb sy" ::: "memory");
    if (bounce) IOFreeData(bounce, kChunk);
    unmap(region);
    printf("boston wifi: pas: segments %s (%llu KiB of the carveout written)\n", rc ? "FAILED" : "loaded",
           (unsigned long long)(written >> 10));
    return rc;
}

// ---- RPMh: one active request for two ARC resources on TCS 1, completion polled ----
int voteResources(const QcomRpmhResource &ra, const QcomRpmhResource &rb, uint32_t va, uint32_t vb) {
    const uint64_t block = kRscTcs + (uint64_t)gLayout.tcs_stride * kTcs;
    unsigned t = 0;
    for (; t < 10 && !rd(gRsc, block + gLayout.status); ++t) IOSleep(1);   // Linux tcs_is_free: STATUS reads non-zero when idle
    if (t == 10) {gHost[7] = gHost[7] + 1; return -16;}
    wr(gRsc, kRscTcs + 0, rd(gRsc, kRscTcs + 0) | 1u << kTcs);   // IRQ_ENABLE: the status bit follows it (the SPI stays unattached)
    const uint32_t addresses[2] = {ra.address, rb.address}, values[2] = {va, vb};
    QcomRpmhWrite writes[16];
    const unsigned n = qcom_rpmh_active_request(&gLayout, kTcs, addresses, values, 2, writes, 16);
    if (!n) return -22;
    for (unsigned i = 0; i < n; ++i) wr(gRsc, kRscTcs + writes[i].offset, writes[i].value);
    gHost[2] = gHost[2] + 1;
    int how = 0;
    for (t = 0; t < 100 && !how; ++t) {
        if (rd(gRsc, kRscTcs + gLayout.irq_status) & 1u << kTcs) how = 3;
        else if (t >= 2 && rd(gRsc, block + gLayout.status)) how = 4;
        else IOSleep(1);
    }
    gHost[how ? how : 5] = gHost[how ? how : 5] + 1;
    const unsigned m = qcom_rpmh_finish(&gLayout, kTcs, writes, 16);
    for (unsigned i = 0; i < m; ++i) wr(gRsc, kRscTcs + writes[i].offset, writes[i].value);
    return 0;
}
bool readCmdDb() {
    if (gDbRead) return true;
    Window db = {};
    if (!gDb) gDb = static_cast<uint8_t *>(IOMallocData(kCmdDbSize));
    if (!gDb || !mapWindow(db, kCmdDb, kCmdDbSize)) return false;
    for (uint64_t i = 0; i < kCmdDbSize; i += 4) {const uint32_t w = rd(db, i); memcpy(gDb + i, &w, 4);}
    unmap(db);
    return gDbRead = true;
}

// ---- AOSS QMP: opened on first use (a channel a boot stage or BostonAdsp.cpp left open is used as it is) ----
int openQmp() {
    if (gQmpInited && gQmp.state == QcomQmpOpen) return 0;
    if (!gQmpInited || gQmp.state < 0) {
        qcom_qmp_init(&gQmp, reinterpret_cast<volatile uint32_t *>(gAoss.va), 0x400, kickAop, nullptr);
        gQmpInited = true;
    }
    for (unsigned waited = 0;; waited += kPollMs) {
        const int s = qcom_qmp_step(&gQmp);
        gHost[1] = s;
        if (s == QcomQmpOpen) return 0;
        if (s < 0) return s;
        if (waited >= 4000) return -60;
        IOSleep(kPollMs);
    }
}

// ---- the survey's host part: reads only ----
void hostSurvey() {
    const uint32_t recv = rd(gIpcc, QCOM_IPCC_RECV_ID);   // the highest pending enabled doorbell; reading it clears nothing
    uint32_t q[15];
    for (unsigned i = 0; i < 15; ++i) q[i] = rd(gAoss, 4 * i);
    const uint32_t box = q[14], boxLength = !(box & 3) && box >= 0x3c && box + 4 <= 0x400 ? rd(gAoss, box) : ~0u;
    printf("boston wifi: survey: ipcc recv_id %#x%s\n", recv, recv == QCOM_IPCC_NONE ? " (none pending)" : "");
    printf("boston wifi: survey: aoss qmp magic %#x version %u | aop link %#x/%#x ch %#x/%#x | apps link %#x/%#x ch %#x/%#x box %#x+%#x "
           "holds %#x\n", q[0], q[1], q[3], q[4], q[5], q[6], q[9], q[10], q[11], q[12], q[14], q[13], boxLength);
    const uint32_t drv = rd(gRsc, 0);
    const uint64_t block = kRscTcs + (uint64_t)gLayout.tcs_stride * kTcs;
    const uint32_t irqEnable = rd(gRsc, kRscTcs + 0), irqStatus = rd(gRsc, kRscTcs + gLayout.irq_status);
    const uint32_t control = rd(gRsc, block + gLayout.control), status = rd(gRsc, block + gLayout.status),
                   cmdEnable = rd(gRsc, block + gLayout.cmd_enable);
    printf("boston wifi: survey: rsc drv-2 id %#x | irq enable %#x status %#x | tcs %u control %#x status %#x (%s) cmd_enable %#x\n", drv,
           irqEnable, irqStatus, kTcs, control, status, status ? "idle" : "busy", cmdEnable);
    snprintf(gHostText, sizeof gHostText, "ipcc %x qmp %x/%x/%x/%x box %x rsc %x tcs1 %s", recv, q[9], q[10], q[11], q[12], boxLength, drv,
             status ? "idle" : "busy");
    if (readCmdDb()) {
        static const char *const names[2] = {"cx.lvl", "mx.lvl"};
        for (const char *name : names) {
            QcomRpmhResource r;
            uint32_t index = 0;
            if (qcom_cmd_db_find(gDb, kCmdDbSize, name, &r)) {printf("boston wifi: survey: cmd-db %s: missing\n", name); continue;}
            const int lr = qcom_rpmh_level_index(&r, 0x180, &index);
            char levels[96] = "";
            for (unsigned i = 0; i < r.level_count; ++i) {
                char one[8];
                snprintf(one, sizeof one, "%s%x", i ? " " : "", r.levels[i]);
                strlcat(levels, one, sizeof levels);
            }
            printf("boston wifi: survey: cmd-db %s at %#x, levels [%s]; level 0x180 -> index %u (%d)\n", name, r.address, levels, index, lr);
        }
    } else {
        printf("boston wifi: survey: cmd-db not readable\n");
    }
    // The image: opened and parsed (reads the firmware partition only).
    char chosen[96] = "";
    const char *path = PE_parse_boot_argn("boston-wifi-fw", chosen, sizeof chosen) && chosen[0] ? chosen : "modem:adrastea/wpss";
    int32_t kib = 0;
    const int rc = boston_wpss_host::pasOpen(path, &kib);
    printf("boston wifi: survey: image %s: %d (%d KiB)%s\n", path, rc, kib, rc == ENXIO ? " (the UFS driver is not up yet)" : "");
    boston_wpss_host::pasClose();
}

// ---- the thread ----
void post(uint32_t request) {
    __atomic_fetch_or(&gRequest, request, __ATOMIC_ACQ_REL);
    thread_wakeup((event_t)&gRequest);
}
void waitRequest(uint32_t ms) {
    if (__atomic_load_n(&gRequest, __ATOMIC_ACQUIRE)) return;
    assert_wait_timeout((event_t)&gRequest, THREAD_UNINT, ms, kMillisecondScale);
    if (__atomic_load_n(&gRequest, __ATOMIC_ACQUIRE)) {clear_wait(current_thread(), THREAD_AWAKENED); return;}
    thread_block(THREAD_CONTINUE_NULL);
}
void worker(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "boston-wifi");
    if (gDelay) {
        printf("boston wifi: waiting %u s before the boot-time stages\n", gDelay);
        IOSleep(gDelay * 1000);
    }
    for (;;) {
        const uint32_t request = __atomic_exchange_n(&gRequest, 0, __ATOMIC_ACQ_REL);
        if (request && !mapAll()) {
            printf("boston wifi: request %#x dropped: no mappings\n", request);
        } else {
            if (request & kReqSurvey) {
                gBusy = BusySurvey;
                printf("boston wifi: survey (reads only) ---------------------------------------------\n");
                hostSurvey();
                boston_wpss::survey();
                printf("boston wifi: survey done\n");
            }
            if (request & kReqBoot) {
                gBusy = BusyBoot;
                printf("boston wifi: boot (M1: PAS 6, SMP2P, GLINK IPCRTR, QRTR) ------------------------------\n");
                const int rc = boston_wpss::boot();
                printf("boston wifi: boot returned %d: stage %d\n", rc, boston_wpss::stats[0]);
                if (gAutoUp && boston_wpss::stats[0] == 11 && !boston_wlan::running()) {   // boston-wifi=3/4: on to M2/M3
                    printf("boston wifi: up (boot-arg: M%u) ---------------------------------------------------------------\n", gAutoUp);
                    printf("boston wifi: up: %d\n", boston_wlan::start(gAutoUp));
                }
            }
            if ((request & kReqUp) && !(request & kReqStop)) {
                if (!boston_wpss::running() || boston_wpss::stats[0] != 11) {
                    printf("boston wifi: up: refused: WLFW (0x45) is not there (stage %d); `wifi boot` first\n", boston_wpss::stats[0]);
                } else {
                    printf("boston wifi: up (M%u: the WiFi module over the WPSS's QRTR link) -------------------------------\n", gUpMode);
                    const int rc = boston_wlan::start(gUpMode);
                    printf("boston wifi: up: %d\n", rc);
                }
            }
            if (request & kReqStop) {
                gBusy = BusyStop;
                printf("boston wifi: stop ---------------------------------------------------------------------\n");
                if (boston_wlan::running()) {
                    // The module first (WLAN mode off over QMI, its sockets closed): this thread keeps the link polled meanwhile.
                    boston_wlan::requestStop();
                    const bool stopped = boston_wpss_host::waitUntil(kModuleStopMs, [](void *) {return !boston_wlan::running();}, nullptr);
                    printf("boston wifi: stop: the WiFi module %s\n", stopped ? "stopped" : "DID NOT STOP in time (the WPSS is stopped anyway)");
                    boston_wpss::moduleDetach();
                }
                const int rc = boston_wpss::stop();
                printf("boston wifi: stop returned %d: stage %d\n", rc, boston_wpss::stats[0]);
            }
            gBusy = BusyNone;
        }
        if (boston_wpss::running()) {
            boston_wpss::service();
            waitRequest(boston_wpss::pending() ? 1 : boston_wpss::moduleAttached() ? kModulePollMs : kIdlePollMs);
        } else {
            waitRequest(3600u * 1000u);
        }
    }
}
bool ensureThread() {
    uint32_t expected = 0;
    if (!__atomic_compare_exchange_n(&gThread, &expected, 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) return true;
    thread_t thread = nullptr;
    if (kernel_thread_start(worker, nullptr, &thread) != KERN_SUCCESS) {
        __atomic_store_n(&gThread, 0u, __ATOMIC_RELEASE);
        printf("boston wifi: no thread\n");
        return false;
    }
    thread_deallocate(thread);
    return true;
}
}  // namespace

// ---- what BostonWpssProbe.cpp uses (on the thread above only) ----
namespace boston_wpss_host {
void ring(uint32_t client, uint32_t signal) {wr(gIpcc, QCOM_IPCC_SEND, qcom_ipcc_id(client, signal));}
void wake() {thread_wakeup((event_t)&gRequest);}
bool waitUntil(uint32_t ms, bool (*done)(void *), void *context) {
    for (uint32_t waited = 0; !done(context); waited += kPollMs) {
        if (waited >= ms) return done(context);
        boston_wpss::service();
        IOSleep(boston_wpss::pending() ? 1 : boston_wpss::moduleAttached() ? kModulePollMs : kPollMs);
    }
    return true;
}
const QcomSmem &smem() {return gSmem;}
int allocItem(const QcomSmemPartition &part, uint16_t id, uint32_t size) {
    bool locked = false;
    for (unsigned i = 0; i < 1000 && !locked; ++i) {wr(gMutex, 0, 1); locked = rd(gMutex, 0) == 1; if (!locked) IODelay(10);}
    if (!locked) return -16;
    const int rc = qcom_smem_alloc(&gSmem, &part, id, size);
    wr(gMutex, 0, 0);
    return rc == QcomSmemExists ? 0 : rc;
}
volatile uint8_t *item(const QcomSmemPartition &part, uint16_t id, uint32_t *size) {
    uint32_t at = 0, bytes = 0;
    if (qcom_smem_find(&gSmem, &part, id, &at, &bytes)) return nullptr;
    if (size) *size = bytes;
    return gSmemW.va + at;
}
int qmp(const char *message) {
    int rc = openQmp();
    if (rc) return rc;
    for (unsigned tries = 0; tries < 20; ++tries) {   // another sender's message may still be in the mailbox
        rc = qcom_qmp_send(&gQmp, message);
        if (rc != QcomQmpBusy) break;
        IOSleep(50);
    }
    if (rc < 0) return rc;
    if (!waitUntil(1000, [](void *) {return qcom_qmp_step(&gQmp) == QcomQmpOpen;}, nullptr)) {qcom_qmp_abandon(&gQmp); return -60;}
    return 0;
}
int voteRails(const char *a, const char *b, uint32_t level_a, uint32_t level_b) {
    QcomRpmhResource ra, rb;
    uint32_t ia = 0, ib = 0;
    if (!readCmdDb()) return -19;
    if (qcom_cmd_db_find(gDb, kCmdDbSize, a, &ra) || qcom_cmd_db_find(gDb, kCmdDbSize, b, &rb)) return -2;
    if (qcom_rpmh_level_index(&ra, level_a, &ia) || qcom_rpmh_level_index(&rb, level_b, &ib)) return -22;
    printf("boston wifi: rpmh: %s %#x <- index %u, %s %#x <- index %u\n", a, ra.address, ia, b, rb.address, ib);
    return voteResources(ra, rb, ia, ib);
}
int pasOpen(const char *path, int32_t *kib) {
    release(gImage);
    bzero(&gImage, sizeof gImage);
    int rc = sheng_fw_open(path, &gImage.file, &gImage.size);
    if (rc) {gImage.file = nullptr; return rc;}
    if (kib) *kib = (int32_t)(gImage.size >> 10);
    rc = qcom_mdt_parse(&gImage.mdt, gImage.size, fileRead, gImage.file);
    if (rc) {release(gImage); return 1000 - rc;}
    unsigned loads = 0;
    for (unsigned i = 0; i < gImage.mdt.count; ++i) loads += gImage.mdt.segment[i].load;
    printf("boston wifi: image %s: %llu bytes, %u headers, %u loads, %s, span %#llx, metadata %llu bytes\n", path,
           (unsigned long long)gImage.size, gImage.mdt.count, loads, gImage.mdt.relocatable ? "relocatable" : "fixed",
           (unsigned long long)qcom_mdt_span(&gImage.mdt), (unsigned long long)qcom_mdt_metadata_size(&gImage.mdt));
    if (qcom_mdt_span(&gImage.mdt) > kWpssRegionSize) {release(gImage); return 1000 + 99;}
    return 0;
}
int pasBoot(uint32_t pas, uint64_t base, uint64_t size, int32_t *scm_x0) {
    unsigned order = 0, metaMode = 0;
    PE_parse_boot_argn("boston-wifi-order", &order, sizeof order);
    PE_parse_boot_argn("boston-wifi-meta", &metaMode, sizeof metaMode);
    if (!gImage.file) return -7;
    if (base != kWpssRegion || size != kWpssRegionSize) return -8;   // only the carveout the DT gives the WPSS
    gScmX0 = 0;
    int rc = 0;
    if (order == 1 && loadSegments(gImage, base, size)) rc = -5;
    if (!rc && initImage(gImage, pas, metaMode)) rc = -3;
    const bool inited = !rc;
    if (!rc && gImage.mdt.relocatable &&
        !scmOk(scm(QCOM_SCM_PAS_MEM_SETUP, qcom_scm_args(3, 0, 0, 0), pas, base, qcom_mdt_span(&gImage.mdt))))
        rc = -4;
    if (!rc && order != 1 && loadSegments(gImage, base, size)) rc = -5;
    if (!rc && !scmOk(scm(QCOM_SCM_PAS_AUTH_AND_RESET, qcom_scm_args(1, 0, 0, 0), pas, 0, 0))) rc = -6;
    if (scm_x0) *scm_x0 = (int32_t)gScmX0;
    if (rc && inited) {   // the monitor holds the image after init_image: let it go (the processor was not released)
        printf("boston wifi: pas: step %d failed after init_image: shutting the image down\n", -rc);
        scm(QCOM_SCM_PAS_SHUTDOWN, qcom_scm_args(1, 0, 0, 0), pas, 0, 0);
    }
    return rc;
}
void pasClose() {release(gImage);}
int pasShutdown(uint32_t pas, int32_t *scm_x0) {
    const ScmResult r = scm(QCOM_SCM_PAS_SHUTDOWN, qcom_scm_args(1, 0, 0, 0), pas, 0, 0);
    if (scm_x0) *scm_x0 = (int32_t)r.x0;
    return scmOk(r) ? 0 : -1;
}
}  // namespace boston_wpss_host

// ---- entry points ----
namespace {
bool word(const char *text, const char *name) {
    const size_t n = strlen(name);
    return !strncmp(text, name, n) && (!text[n] || text[n] == ' ' || text[n] == '\t' || text[n] == '\r' || text[n] == '\n');
}
// The reply always ends in "\r\n", also when it had to be cut.
int endLine(char *out, size_t size, int n) {
    if (size < 3) {if (size) out[0] = 0; return 0;}
    if (n < 0) n = 0;
    if ((size_t)n > size - 3) n = (int)(size - 3);
    out[n] = '\r'; out[n + 1] = '\n'; out[n + 2] = 0;
    return n + 2;
}
const char *stageName(int stage) {
    static const char *const names[13] = {"-", "partition", "survey", "smp2p", "load_state", "rails", "started", "ready", "glink",
                                          "ipcrtr", "hello", "wlfw", "stopped"};
    const int a = stage < 0 ? -stage : stage;
    return a < 13 ? names[a] : "?";
}
void statusLine(char *out, size_t size) {
    const volatile int32_t *s = boston_wpss::stats;
    static const char *const busy[4] = {"", " (survey running)", " (boot running)", " (stop running)"};
    if (!gThread) {
        endLine(out, size, snprintf(out, size, "[usb] WIFI: idle (boston-wifi=0): `wifi survey` reads, `wifi boot` starts the WPSS"));
        return;
    }
    char wlfw[12] = "-";
    if (s[14] >= 0) snprintf(wlfw, sizeof wlfw, "%x", s[14]);
    const int n = snprintf(out, size, "[usb] WIFI: st %d %s%s%s err %d | slave %x items %x kib %d ready %dms | glink %d/%d ch %x | qrtr %d "
                           "node %d svc %d wlfw %s | scm %d flags %x | rsc %d/%d/%d/%d meta %d qmp %d | svc %s",
                           s[0], s[0] < 0 ? "FAILED at " : "", stageName(s[0]), busy[gBusy & 3], s[1], s[3], s[4], s[5], s[6], s[7],
                           s[8], s[9], s[11], s[12], s[13], wlfw, s[10], (uint32_t)s[15], gHost[2], gHost[3], gHost[4], gHost[5],
                           gHost[6], gHost[1], boston_wpss::services[0] ? boston_wpss::services : "none");
    endLine(out, size, n);
}
}  // namespace

// BostonInput.c's boston_input_init(): boston-wifi=N (default 0: nothing, not even the thread). 1 surveys, 2 surveys and boots (M1),
// after boston-wifi-delay=S seconds (default 20, so the UFS driver and the firmware partition are up). Higher N: as 2 for now.
extern "C" void boston_wifi_init(void) {
    unsigned mode = 0, delay = 20;
    PE_parse_boot_argn("boston-wifi", &mode, sizeof mode);
    if (!mode) return;
    PE_parse_boot_argn("boston-wifi-delay", &delay, sizeof delay);
    if (mode > 4) printf("boston wifi: boston-wifi=%u: stages are 1 (survey), 2 (boot), 3 (boot + M2), 4 (boot + M3); running 4\n", mode);
    if (mode >= 3) gAutoUp = mode >= 4 ? 3 : 2;   // boot, then boston_wlan::start(gAutoUp)
    gDelay = delay;
    __atomic_fetch_or(&gRequest, kReqSurvey | (mode >= 2 ? kReqBoot : 0), __ATOMIC_ACQ_REL);
    if (ensureThread()) {
        post(0);
        printf("boston wifi: boston-wifi=%u: %s in %u s on thread boston-wifi\n", mode,
               mode >= 4 ? "survey + boot + M3" : mode == 3 ? "survey + boot + M2" : mode == 2 ? "survey + boot" : "survey", delay);
    }
}

// The USB console's `wifi` (args: what follows "wifi", may start with a space). One line back, at most size bytes, ending in "\r\n";
// the work runs on the thread and its progress goes to the kernel log ("boston wifi: ...").
//   wifi            the status line          wifi survey   reads SMEM/SMP2P/GLINK items, IPCC, AOSS, RSC, cmd-db, the image (no writes)
//   wifi boot       M1 (start once a boot)   wifi stop     SMP2P stop -> stop-ack -> PAS shutdown -> load_state off -> votes off
//   wifi svc        services, note, crash    wifi help     this list
extern "C" int boston_wifi_command(const char *args, char *out, size_t size) {
    if (!out || !size) return -22;
    while (args && (*args == ' ' || *args == '\t')) ++args;
    if (!args || !*args || *args == '\r' || *args == '\n' || word(args, "status")) {
        statusLine(out, size);
        return 0;
    }
    if (word(args, "help")) {
        endLine(out, size, snprintf(out, size, "[usb] WIFI: wifi [status|survey|boot|up [2|3]|lx|down|stop|svc]; boot-args boston-wifi=1 "
                                    "(survey) / 2 (boot) / 3 (boot + M2) / 4 (boot + M3) boston-wifi-delay=S boston-wifi-fw=PATH "
                                    "boston-wifi-again=1 boston-wifi-meta=1 boston-wifi-order=1; boston-wlan-* (BostonWifiModule.cpp)"));
        return 0;
    }
    if (word(args, "svc") || word(args, "services")) {
        endLine(out, size, snprintf(out, size, "[usb] WIFI.SVC: %s | %s | crash: %s | %s",
                                    boston_wpss::services[0] ? boston_wpss::services : "none", boston_wpss::text,
                                    boston_wpss::crash[0] ? boston_wpss::crash : "none", gHostText));
        return 0;
    }
    if (word(args, "survey")) {
        if (!ensureThread()) {endLine(out, size, snprintf(out, size, "[usb] WIFI: no thread")); return -12;}
        post(kReqSurvey);
        endLine(out, size, snprintf(out, size, "[usb] WIFI: survey started (reads only): \"boston wifi: survey\" lines in the log, then `wifi`"));
        return 0;
    }
    if (word(args, "boot") || word(args, "start")) {
        if (boston_wpss::running()) {
            endLine(out, size, snprintf(out, size, "[usb] WIFI: running already (st %d); `wifi stop` first", boston_wpss::stats[0]));
            return -16;
        }
        if (gBusy == BusyBoot || (__atomic_load_n(&gRequest, __ATOMIC_ACQUIRE) & kReqBoot)) {
            endLine(out, size, snprintf(out, size, "[usb] WIFI: a boot is in progress (st %d)", boston_wpss::stats[0]));
            return -16;
        }
        if (!boston_wpss::restartAllowed()) {
            endLine(out, size, snprintf(out, size, "[usb] WIFI: refused: the WPSS was started once this boot (flags %x); cold-boot the "
                                        "phone, or boston-wifi-again=1 after a clean stop", (uint32_t)boston_wpss::stats[15]));
            return -16;
        }
        if (!ensureThread()) {endLine(out, size, snprintf(out, size, "[usb] WIFI: no thread")); return -12;}
        post(kReqBoot);
        endLine(out, size, snprintf(out, size, "[usb] WIFI: boot started; \"boston wifi:\" lines in the log, `wifi` for the stage "
                                    "(st 11 wlfw = M1 passed)"));
        return 0;
    }
    if (word(args, "up")) {
        const char *m = args + 2;
        while (*m == ' ') ++m;
        const unsigned mode = *m == '3' ? 3 : 2;
        if (!boston_wpss::running() || boston_wpss::stats[0] != 11) {
            endLine(out, size, snprintf(out, size, "[usb] WIFI: up refused: WLFW is not there (st %d %s); `wifi boot` first",
                                        boston_wpss::stats[0], stageName(boston_wpss::stats[0])));
            return -19;
        }
        if (boston_wlan::running()) {endLine(out, size, snprintf(out, size, "[usb] WIFI: the module runs already; `wifi lx`")); return -16;}
        gUpMode = mode;
        post(kReqUp);
        endLine(out, size, snprintf(out, size, "[usb] WIFI: up started (M%u: %s); `wifi lx` for the module's stage, \"boston wlan:\" lines "
                                    "in the log", mode, mode == 3 ? "through WMI ready to the wiphy" : "QMI to FW_READY, no copy engine power-up"));
        return 0;
    }
    if (word(args, "lx") || word(args, "wlan")) {
        boston_wlan::statusLine(out, size);
        return 0;
    }
    if (word(args, "scan")) {   // M4: one scan of every network; results with `wifi list` a few seconds later
        const int rc = boston_wlan::scan();
        endLine(out, size, snprintf(out, size, rc ? "[usb] WIFI: scan not started (%d)" : "[usb] WIFI: scan asked (%d); `wifi list` in a few seconds", rc));
        return rc;
    }
    if (word(args, "list")) {
        boston_wlan::scanLine(out, size);
        return 0;
    }
    if (word(args, "down")) {
        if (!boston_wlan::running()) {endLine(out, size, snprintf(out, size, "[usb] WIFI: the module is not running")); return -19;}
        boston_wlan::requestStop();
        endLine(out, size, snprintf(out, size, "[usb] WIFI: module stop asked (the WPSS keeps running; `wifi stop` stops both)"));
        return 0;
    }
    if (word(args, "stop")) {
        const bool booting = gBusy == BusyBoot || (__atomic_load_n(&gRequest, __ATOMIC_ACQUIRE) & kReqBoot);
        if (!boston_wpss::running() && !booting) {
            endLine(out, size, snprintf(out, size, "[usb] WIFI: not running (st %d %s)", boston_wpss::stats[0],
                                        stageName(boston_wpss::stats[0])));
            return -19;
        }
        post(kReqStop);
        endLine(out, size, snprintf(out, size, "[usb] WIFI: stop started%s: SMP2P stop, up to 5 s for stop-ack, PAS shutdown, load_state "
                                    "off, votes off; see the log", booting ? " (after the boot in progress)" : ""));
        return 0;
    }
    endLine(out, size, snprintf(out, size, "[usb] WIFI: unknown \"%.24s\"; wifi [status|survey|boot|up|lx|down|stop|svc|help]", args));
    return -22;
}

// USB `wifi.log` (if the console routes it here): line i, 0 when there is none. 0 the note, 1 the services, 2 the crash reason, 3 the
// survey's host line.
extern "C" unsigned boston_wifi_log(unsigned i, char *out, unsigned len) {
    static const char *const names[4] = {"note", "services", "crash", "host"};
    const char *lines[4] = {boston_wpss::text, boston_wpss::services, boston_wpss::crash, gHostText};
    if (!out || !len) return 0;
    if (i >= 4) return boston_wlan::logLine(i - 4, out, len);   // then the WiFi module's recent lines
    return (unsigned)endLine(out, len, snprintf(out, len, "[usb] WIFI.%s: %s", names[i], lines[i][0] ? lines[i] : "-"));
}

// For BostonAdsp.cpp (or anything else on TCS 1, the AOSS mailbox or the SMEM mutex): 1 while a boot or a stop runs here.
extern "C" int boston_wifi_busy(void) {return gBusy == BusyBoot || gBusy == BusyStop;}
