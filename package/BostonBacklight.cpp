// SPDX-License-Identifier: BSD-2-Clause-Patent
// BostonBacklight.cpp - panel brightness for iOS 16 on boston (Moto G Stylus 5G 2024, SM7435). boston-bl=0 turns it off.
//
// The panel is an OLED (CSOT VTDR6115, DSI0, DSC, video mode, live DT qcom,mdss_dsi_mot_csot_vtdr6115_667_1080x2400_dsc_120hz_vid_v1),
// so there is no backlight chip: the brightness is the panel's own DCS set_display_brightness (0x51) with a 12-bit level, most
// significant byte first (qcom,mdss-dsi-bl-inverted-dbv; the DT's hbm-off command is "51 0d ba", hbm-on "51 0f ff"):
//   qcom,mdss-dsi-bl-min-level 1, -bl-max-level 0xfff, -bl-default-level 0x6dd, bl_ctrl_dcs, brightness command in HS mode.
// 0x0dba is the top of the normal range (Motorola's HBM-off level), 0x0fff is high-brightness mode; the default top here is 0x0dba
// (boston-bl-max=N up to 0xfff, boston-bl-min=N for the lowest lit level).
//
// How the command reaches the panel: the DSI controller (qcom,mdss_dsi_ctrl0@ae94000, "qcom,dsi-ctrl-hw-v2.6") that the boot loader
// left running the panel in video mode. Nothing of its setup changes; one command DMA is added through the controller's test-pattern
// command FIFO, the path Qualcomm's SDE driver takes where it does not fetch commands from memory (dsi_ctrl_hw_cmn.c
// dsi_ctrl_hw_cmn_kickoff_fifo_command, register offsets from dsi_ctrl_reg.h), so no buffer has to be reachable through the display
// SMMU (whether or not dpu-scanout owns its bank). The same sequence as HakiOS's backlight.c (oosexgang/hakios-xnu-kernel
// drivers/board/backlight.c, backend dcs, used on SM7435 garnet):
//   wait for VIDEO_DONE (end of the active lines) -> command engine on (DSI_CTRL bit 2, as the SDE driver does for a video panel)
//   -> FIFO reset -> TPG_CTRL = CMD_DMA_TPG_EN | TPG_DMA_FIFO_MODE | pattern 3 -> the packet words -> DMA_CTRL embedded, HS, no
//   broadcast -> DMA_CMD_LENGTH -> SW trigger -> CMD_DMA_DONE -> FIFO reset, DMA_CTRL and command engine as found.
// The packet in the controller's embedded format (mainline dsi_host.c dsi_cmd_dma_add): word count low, high, data id (0x39 DCS long
// write, VC 0), flags (bit 7 last, bit 6 long), then the payload 51 hi lo and 0xff padding: two words, so no extra zero word.
// If the controller is not on, not in video mode, older than 2.2, or a command is not sent within 40 ms, nothing more is written.
//
// What iOS sees: vegas26's CoreBrightness service (UniXNU-vegas26 package/UsbLink.cpp V26Backlight, itself the ruan port's
// AppleARMBacklight.cpp), unchanged: a plain IOService whose copied vtable answers AppleARMBacklight's metaclass (CoreBrightness takes
// a backlight-control service for the built-in display only when it conforms to that class), IODisplayParameters brightness 0..4095,
// a marketing table and calibration in nits. setProperties only records the newest request; this file's thread ramps the panel to it
// over the fade period, so backboardd's brightness thread never waits on the DSI controller.
// One addition to vegas26's service: new-backlight-architecture = true, as a real AppleARMBacklight has. CoreBrightness then drives
// brightness-nits (16.16 nits, about 60 per second during its own fades, each sent at once); without it CoreBrightness's legacy path
// leaves DisplayBrightness a float and every slider release kills backboardd (see blThread). boston-bl-arch=0 publishes it no more.
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSSymbol.h>
#include <libkern/c++/OSCollectionIterator.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <string.h>

extern "C" vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern "C" void boston_backlight_init(void);
extern "C" int boston_backlight_command(const char *args, char *out, size_t size);

// [0] stage (1 thread started, 2 DSI checked, 3 published, 4 published as AppleARMBacklight; negative: the check that refused)
// [1] CoreBrightness requests [2] last goal (0..4095) [3] last raw level sent [4] commands sent [5] commands not sent in time
// [6] controller errors seen after a command [7] longest VIDEO_DONE wait (us) [8] longest CMD_DMA_DONE wait (us) [9] VIDEO_DONE timeouts
// [10] DSI_HW_VERSION [11] DSI_CTRL found [12] DMA_CTRL found [13] TRIG_CTRL found [14] INT_CTRL found [15] INT_CTRL after the last send
extern "C" {volatile int32_t boston_bl_stats[16];}

namespace {
// DSI controller registers (downstream dsi_ctrl_reg.h; mainline dsi.xml.h + 4, its 6G register shift)
constexpr uint64_t kDsiPhys = 0x0ae94000;
constexpr uint32_t kDsiSize = 0x1000;
constexpr uint32_t DSI_HW_VERSION = 0x000, DSI_CTRL = 0x004, DSI_STATUS = 0x008, DSI_VIDEO_MODE_CTRL = 0x010, DSI_ACTIVE_V = 0x028,
    DSI_TOTAL = 0x02c, DSI_COMMAND_MODE_DMA_CTRL = 0x03c, DSI_DMA_CMD_LENGTH = 0x04c, DSI_ACK_ERR = 0x068, DSI_TRIG_CTRL = 0x084,
    DSI_CMD_MODE_DMA_SW_TRIGGER = 0x090, DSI_INT_CTRL = 0x110, DSI_TEST_PATTERN_GEN_CTRL = 0x15c,
    DSI_TEST_PATTERN_GEN_CMD_DMA_INIT_VAL = 0x17c, DSI_TPG_DMA_FIFO_STATUS = 0x1dc, DSI_TPG_DMA_FIFO_RESET = 0x1ec;
constexpr uint32_t CTRL_ENABLE = 1u << 0, CTRL_VIDEO = 1u << 1, CTRL_CMD = 1u << 2;
constexpr uint32_t DMA_EMBEDDED = 1u << 28, DMA_LOW_POWER = 1u << 26, DMA_BROADCAST = 3u << 30;
constexpr uint32_t TPG_CMD_DMA_FIFO = (1u << 1) | (1u << 2) | (3u << 16);   // CMD_DMA_TPG_EN, TPG_DMA_FIFO_MODE, custom pattern
constexpr uint32_t INT_CMD_DMA_DONE = 1u << 0, INT_VIDEO_DONE = 1u << 16, INT_ERROR = 1u << 24;
// INT_CTRL's status bits (write 1 clears; dsi_ctrl_hw_cmn_clear_interrupt_status); the others are interrupt enables, kept as found
constexpr uint32_t INT_STATUS_BITS = 0x1u | 0x100u | 0x400u | 0x1000u | 0x4000u | 0x10000u | 0x100000u | 0x1000000u | 0x10000000u |
    0x40000000u;
constexpr uint32_t TRIG_SW = 4;   // DSI_TRIG_CTRL DMA_TRIGGER_SEL: software (dsi_ctrl_hw_cmn_init_cmddma_trig_ctrl trigger_map)

// iOS side (vegas26's numbers; the level range is the panel's 12 bits)
constexpr uint32_t kBlMax = 4095, kBlMinNits = 2, kBlMidNits = 140, kBlMaxNits = 500;
constexpr uint32_t kBlMaxCurrent = 20u << 16, kBlMidCurrent = (uint32_t)(((uint64_t)kBlMaxCurrent * kBlMidNits) / kBlMaxNits);

volatile uint32_t *gDsi;
bool gBroken, gFoundKnown, gFoundCmd;
uint32_t gFoundDma;
uint32_t gRawMin = 8, gRawMax = 0x0dba, gShownRaw = 0x6dd;
uint32_t gNewArch = 1;          // publish new-backlight-architecture (boston-bl-arch=0: CoreBrightness's legacy path)
volatile int32_t gIgnored;      // requests with no brightness key: only the first 40 are logged
volatile uint64_t gBlRequest;   // bit 63: new; goal << 16 | fade milliseconds
volatile uint32_t gUsbRaw;      // bit 31: a raw level from the USB terminal (backlight N), sent by the thread
char gStatus[96] = "not started";

uint32_t rd(uint32_t reg) {return gDsi[reg / 4];}
void wr(uint32_t reg, uint32_t value) {gDsi[reg / 4] = value; __asm__ volatile("dsb sy" ::: "memory");}
uint64_t nowUs() {
    uint64_t t = 0, ns = 0;
    clock_get_uptime(&t);
    absolutetime_to_nanoseconds(t, &ns);
    return ns / 1000;
}
void intClear(uint32_t bits) {wr(DSI_INT_CTRL, (rd(DSI_INT_CTRL) & ~INT_STATUS_BITS) | bits);}
// microseconds waited until `bit` was set, or -1 after `limit` microseconds
int64_t intWait(uint32_t bit, uint64_t limit) {
    const uint64_t start = nowUs();
    for (;;) {
        if (rd(DSI_INT_CTRL) & bit) return (int64_t)(nowUs() - start);
        if (nowUs() - start > limit) return -1;
        IODelay(20);
    }
}
void bumpMax(int index, int64_t value) {if (value > boston_bl_stats[index]) boston_bl_stats[index] = (int32_t)value;}

// Maps DSI0 and checks it read-only: a 2.2+ controller (it has the command FIFO), on, running a video-mode panel.
bool dsiCheck() {
    if (!gDsi) gDsi = reinterpret_cast<volatile uint32_t *>(ml_io_map(kDsiPhys, kDsiSize));
    if (!gDsi) {strlcpy(gStatus, "DSI0 map failed", sizeof gStatus); boston_bl_stats[0] = -1; return false;}
    const uint32_t version = rd(DSI_HW_VERSION), control = rd(DSI_CTRL);
    boston_bl_stats[10] = (int32_t)version; boston_bl_stats[11] = (int32_t)control;
    boston_bl_stats[12] = (int32_t)rd(DSI_COMMAND_MODE_DMA_CTRL); boston_bl_stats[13] = (int32_t)rd(DSI_TRIG_CTRL);
    boston_bl_stats[14] = (int32_t)rd(DSI_INT_CTRL);
    if (version >> 28 != 2 || ((version >> 16) & 0xfff) < 2) {
        snprintf(gStatus, sizeof gStatus, "DSI0 version %#x: not 2.2+ (no command FIFO)", version); boston_bl_stats[0] = -2; return false;
    }
    if ((control & (CTRL_ENABLE | CTRL_VIDEO)) != (CTRL_ENABLE | CTRL_VIDEO)) {
        snprintf(gStatus, sizeof gStatus, "DSI0 ctrl %#x: not on in video mode", control); boston_bl_stats[0] = -3; return false;
    }
    snprintf(gStatus, sizeof gStatus, "DSI0 v%u.%u ctrl %#x, video", version >> 28, (version >> 16) & 0xfff, control);
    return true;
}

// One DCS set_display_brightness to the panel. Returns false when it was not sent.
bool dcsSend(uint32_t raw) {
    if (gBroken || !gDsi) return false;
    if (raw > 0xfff) raw = 0xfff;
    const uint32_t control = rd(DSI_CTRL);
    if ((control & (CTRL_ENABLE | CTRL_VIDEO)) != (CTRL_ENABLE | CTRL_VIDEO)) {
        snprintf(gStatus, sizeof gStatus, "DSI0 ctrl %#x: switched off, no more commands", control);
        gBroken = true;
        return false;
    }
    // between two frames: the end of one, then the command in the vertical blanking after it (at 120 Hz a frame is 8.3 ms)
    intClear(INT_VIDEO_DONE);
    const int64_t videoWait = intWait(INT_VIDEO_DONE, 40000);
    if (videoWait < 0) boston_bl_stats[9] = boston_bl_stats[9] + 1; else bumpMax(7, videoWait);
    if (!gFoundKnown) {gFoundDma = rd(DSI_COMMAND_MODE_DMA_CTRL); gFoundCmd = (control & CTRL_CMD) != 0; gFoundKnown = true;}
    if ((rd(DSI_TRIG_CTRL) & 0xf) != TRIG_SW) wr(DSI_TRIG_CTRL, (rd(DSI_TRIG_CTRL) & ~(0xfu | (1u << 16))) | TRIG_SW);
    if (!gFoundCmd) wr(DSI_CTRL, control | CTRL_CMD);
    intClear(INT_CMD_DMA_DONE | INT_ERROR);
    wr(DSI_TEST_PATTERN_GEN_CTRL, 0);
    wr(DSI_TPG_DMA_FIFO_RESET, 1); IODelay(1); wr(DSI_TPG_DMA_FIFO_RESET, 0);
    // [wc lo, wc hi, 0x39, last|long] [0x51, hi, lo, 0xff]
    const uint32_t words[2] = {0x03u | 0x00u << 8 | 0x39u << 16 | 0xc0u << 24, 0x51u | (raw >> 8) << 8 | (raw & 0xff) << 16 | 0xffu << 24};
    wr(DSI_TEST_PATTERN_GEN_CTRL, TPG_CMD_DMA_FIFO);
    for (uint32_t w : words) wr(DSI_TEST_PATTERN_GEN_CMD_DMA_INIT_VAL, w);
    wr(DSI_COMMAND_MODE_DMA_CTRL, (gFoundDma & ~(DMA_BROADCAST | DMA_LOW_POWER)) | DMA_EMBEDDED);
    wr(DSI_DMA_CMD_LENGTH, sizeof words);
    wr(DSI_CMD_MODE_DMA_SW_TRIGGER, 1);
    const int64_t dmaWait = intWait(INT_CMD_DMA_DONE, 40000);
    const uint32_t after = rd(DSI_INT_CTRL);
    boston_bl_stats[15] = (int32_t)after;
    if (dmaWait < 0) {
        // Leave the command engine and the DMA as they are: turning the engine off while the DMA still waits for a blanking line can
        // leave it waiting for good (the SDE driver's note on DMA scheduling in video mode). Nothing more is sent this boot.
        boston_bl_stats[5] = boston_bl_stats[5] + 1;
        gBroken = true;
        snprintf(gStatus, sizeof gStatus, "level %#x NOT SENT in 40 ms (int %#x, status %#x): stopped", raw, after, rd(DSI_STATUS));
        printf("boston backlight: %s\n", gStatus);
        return false;
    }
    bumpMax(8, dmaWait);
    wr(DSI_TEST_PATTERN_GEN_CTRL, 0);
    wr(DSI_TPG_DMA_FIFO_RESET, 1); IODelay(1); wr(DSI_TPG_DMA_FIFO_RESET, 0);
    wr(DSI_COMMAND_MODE_DMA_CTRL, gFoundDma);
    if (!gFoundCmd) wr(DSI_CTRL, rd(DSI_CTRL) & ~CTRL_CMD);
    if (after & INT_ERROR) boston_bl_stats[6] = boston_bl_stats[6] + 1;
    intClear(INT_CMD_DMA_DONE);
    boston_bl_stats[3] = (int32_t)raw;
    boston_bl_stats[4] = boston_bl_stats[4] + 1;
    gShownRaw = raw;
    return true;
}

uint32_t rawForLevel(uint32_t level) {
    if (!level) return 0;   // CoreBrightness turning the display off (power button, idle): the panel dark
    return gRawMin + (uint32_t)(((uint64_t)(level - 1) * (gRawMax - gRawMin)) / (kBlMax - 1));
}
uint32_t levelForRaw(uint32_t raw) {
    if (raw <= gRawMin) return raw ? 1 : 0;
    const uint64_t level = 1 + ((uint64_t)(raw - gRawMin) * (kBlMax - 1)) / (gRawMax - gRawMin);
    return level > kBlMax ? kBlMax : (uint32_t)level;
}

const OSMetaClass *gAppleBacklightClass;
const OSMetaClass *appleMetaClass(const OSMetaClassBase *) {return gAppleBacklightClass;}

class BostonBacklight : public IOService {
public:
    void publish(uint32_t value) {
        OSDictionary *brightness = OSDictionary::withCapacity(3), *milli = OSDictionary::withCapacity(3), *params = OSDictionary::withCapacity(2);
        OSNumber *mn = OSNumber::withNumber(0ULL, 32), *mx = OSNumber::withNumber(kBlMax, 32), *cur = OSNumber::withNumber(value, 32);
        OSNumber *mnm = OSNumber::withNumber(kBlMinNits * 1000ULL, 32), *mxm = OSNumber::withNumber(kBlMaxNits * 1000ULL, 32);
        OSNumber *curm = OSNumber::withNumber((uint64_t)value * kBlMaxNits * 1000 / kBlMax, 32);
        if (brightness && milli && params && mn && mx && cur && mnm && mxm && curm) {
            brightness->setObject("min", mn); brightness->setObject("max", mx); brightness->setObject("value", cur);
            milli->setObject("min", mnm); milli->setObject("max", mxm); milli->setObject("value", curm);
            params->setObject("brightness", brightness);
            params->setObject("BrightnessMilliNits", milli);
            setProperty("IODisplayParameters", params);
        }
        OSSafeReleaseNULL(mn); OSSafeReleaseNULL(mx); OSSafeReleaseNULL(cur); OSSafeReleaseNULL(mnm); OSSafeReleaseNULL(mxm);
        OSSafeReleaseNULL(curm); OSSafeReleaseNULL(brightness); OSSafeReleaseNULL(milli); OSSafeReleaseNULL(params);
    }
    // CoreBrightness's Display.m needs a marketing table (signed 16.16 nits) and calibration parameters describing the same range;
    // DisplayCreateWithID reads every calibration number with CFNumberGetValue and no NULL check (vegas26).
    void publishCalibration() {
        const int32_t table[] = {(int32_t)(kBlMinNits << 16), (int32_t)(kBlMidNits << 16), (int32_t)(kBlMaxNits << 16)};
        if (OSData *marketing = OSData::withBytes(table, sizeof(table))) {setProperty("backlight-marketing-table", marketing); marketing->release();}
        if (OSData *lmax = OSData::withBytes(&table[2], sizeof(table[2]))) {setProperty("LmaxProduct", lmax); lmax->release();}
        if (OSNumber *n = OSNumber::withNumber(kBlMinNits, 32)) {setProperty("LminProduct", n); n->release();}
        if (OSNumber *n = OSNumber::withNumber(kBlMidNits, 32)) {setProperty("LmidProduct", n); n->release();}
        if (OSDictionary *cal = OSDictionary::withCapacity(9)) {
            const struct {const char *key; uint32_t fixed;} fields[] = {{"lMinProduct", kBlMinNits << 16}, {"lMidProduct", kBlMidNits << 16},
                {"lMaxProduct", kBlMaxNits << 16}, {"lMinPanel", kBlMinNits << 16}, {"lMidPanel", kBlMidNits << 16},
                {"lMaxPanel", kBlMaxNits << 16}, {"current-for-max-backlight", kBlMaxCurrent},
                {"current-for-mid-backlight", kBlMidCurrent}, {"hardware-max-current-limit", kBlMaxCurrent}};
            for (const auto &f : fields)
                if (OSNumber *n = OSNumber::withNumber(f.fixed, 32)) {cal->setObject(f.key, n); n->release();}
            setProperty("backlight-calibration-parameters", cal);
            cal->release();
        }
    }
    static uint32_t levelForNits(int32_t fixed) {
        if (fixed <= 0) return 0;
        const uint64_t scale = (uint64_t)kBlMaxNits << 16;
        const uint64_t level = ((uint64_t)fixed * kBlMax + scale / 2) / scale;
        return level < 1 ? 1 : level > kBlMax ? kBlMax : (uint32_t)level;
    }
    // the console line for one request: its keys and numbers, then what it became (the first 64, and every one that turns the panel dark)
    static void logRequest(OSDictionary *d, const char *what, uint32_t goal, uint64_t ms) {
        char keys[192] = "";
        if (OSCollectionIterator *it = OSCollectionIterator::withCollection(d)) {
            while (const OSSymbol *k = OSDynamicCast(OSSymbol, it->getNextObject())) {
                char one[64];
                OSNumber *n = OSDynamicCast(OSNumber, d->getObject(k));
                if (n) snprintf(one, sizeof one, "%s=%#llx ", k->getCStringNoCopy(), n->unsigned64BitValue());
                else snprintf(one, sizeof one, "%s ", k->getCStringNoCopy());
                strlcat(keys, one, sizeof keys);
            }
            it->release();
        }
        printf("boston backlight: %s #%d [%s] goal %u fade %llu ms\n", what, boston_bl_stats[1], keys, goal, ms);
    }
    IOReturn setProperties(OSObject *properties) override {
        OSDictionary *d = OSDynamicCast(OSDictionary, properties);
        if (!d) return kIOReturnBadArgument;
        uint32_t goal;
        uint64_t ms = 0;
        if (OSNumber *nits = OSDynamicCast(OSNumber, d->getObject("brightness-nits"))) {
            goal = levelForNits((int32_t)nits->unsigned32BitValue());
        } else if (OSNumber *b = OSDynamicCast(OSNumber, d->getObject("brightness"))) {
            const int32_t requested = (int32_t)b->unsigned32BitValue();
            goal = requested < 0 ? 0 : (uint32_t)requested > kBlMax ? kBlMax : (uint32_t)requested;
            if (OSNumber *fade = OSDynamicCast(OSNumber, d->getObject("FadePeriod"))) ms = ((uint64_t)fade->unsigned32BitValue() * 1000) >> 16;
            if (ms > 5000) ms = 5000;
        } else {
            if (__atomic_add_fetch(&gIgnored, 1, __ATOMIC_RELAXED) <= 40) logRequest(d, "ignored", 0, 0);
            return kIOReturnSuccess;
        }
        boston_bl_stats[1] = boston_bl_stats[1] + 1;
        boston_bl_stats[2] = (int32_t)goal;
        if (boston_bl_stats[1] <= 64 || !goal) logRequest(d, "request", goal, ms);
        __atomic_store_n(&gBlRequest, 1ULL << 63 | (uint64_t)goal << 16 | ms, __ATOMIC_RELEASE);
        publish(goal);
        return kIOReturnSuccess;
    }
    bool impersonate() {
        enum {kSlots = 168, kGetMetaClass = 7};   // IOService's slots on XNU 8796; OSMetaClassBase::getMetaClass is the eighth
        const OSSymbol *name = OSSymbol::withCString("AppleARMBacklight");
        gAppleBacklightClass = name ? OSMetaClass::getMetaClassWithName(name) : nullptr;
        OSSafeReleaseNULL(name);
        if (!gAppleBacklightClass) return false;
        uintptr_t *table = *reinterpret_cast<uintptr_t **>(this);
        // the slot must answer IOService's metaclass for this (metaclass-less) object before it is replaced
        if (reinterpret_cast<const OSMetaClass *(*)(const OSMetaClassBase *)>(table[kGetMetaClass])(this) != &IOService::gMetaClass) return false;
        uintptr_t *copy = static_cast<uintptr_t *>(IOMalloc(kSlots * sizeof(uintptr_t)));
        if (!copy) return false;
        memcpy(copy, table, kSlots * sizeof(uintptr_t));
        copy[kGetMetaClass] = reinterpret_cast<uintptr_t>(&appleMetaClass);
        __asm__ volatile("dmb ish" ::: "memory");
        *reinterpret_cast<uintptr_t **>(this) = copy;
        return true;
    }
};

void blThread(void *, wait_result_t) {
    IOSleep(2000);
    boston_bl_stats[0] = 1;
    const bool dsiOk = dsiCheck();
    if (dsiOk) boston_bl_stats[0] = 2; else gBroken = true;   // a controller that failed the checks is never written
    printf("boston backlight: %s\n", gStatus);
    BostonBacklight *bl = nullptr;
    for (unsigned tries = 0; tries < 60 && !bl; ++tries) {   // AppleARMPlatform's classes: wait for its metaclass
        const OSSymbol *name = OSSymbol::withCString("AppleARMBacklight");
        const bool ready = name && OSMetaClass::getMetaClassWithName(name);
        OSSafeReleaseNULL(name);
        if (!ready) {IOSleep(500); continue;}
        bl = new BostonBacklight;
        if (!bl || !bl->init()) {OSSafeReleaseNULL(bl); break;}
    }
    if (!bl) {strlcpy(gStatus, "no service (AppleARMBacklight class missing)", sizeof gStatus); printf("boston backlight: %s\n", gStatus); return;}
    const bool impersonated = bl->impersonate();
    if (impersonated) {
        bl->setProperty("NativeSandboxGrantProcess", "backboardd");
        bl->setProperty("backlight-control", true);
        // CoreBrightness's DisplayCreateWithID: without new-backlight-architecture = true it runs the legacy brightness thread, which
        // never replaces its initial DisplayBrightness float with the dictionary __DisplayUpdateSlider builds, and every slider
        // commit then kills backboardd: -[CBSliderCommitTelemetry fillEntry:...] sends objectForKey:@"NitsPhysical" to that float
        // (crash report backboardd-2026-12-13-061831.ips, lastExceptionBacktrace). With it, brightness comes as brightness-nits (16.16).
        if (gNewArch) bl->setProperty("new-backlight-architecture", true);
    }
    uint32_t shown = levelForRaw(gShownRaw);
    bl->publishCalibration();
    bl->publish(shown);
    IOService *platform = IOService::getPlatform();
    if (!platform || !bl->attach(platform) || !bl->start(platform)) {
        strlcpy(gStatus, "service attach failed", sizeof gStatus); printf("boston backlight: %s\n", gStatus); return;
    }
    bl->registerService();
    if (dsiOk) boston_bl_stats[0] = impersonated ? 4 : 3;
    printf("boston backlight: service published (%s), raw %#x .. %#x, panel %s\n", impersonated ? "as AppleARMBacklight" : "NOT impersonating",
           gRawMin, gRawMax, dsiOk ? "reachable" : "NOT reachable");
    uint32_t from = shown, goal = shown;
    uint64_t start = 0, span = 0;
    unsigned ramps = 0;
    for (;;) {
        IOSleep(16);
        const uint32_t usb = __atomic_exchange_n(&gUsbRaw, 0u, __ATOMIC_ACQ_REL);
        if (usb >> 31) {
            dcsSend(usb & 0xfff);
            continue;
        }
        const uint64_t request = __atomic_exchange_n(&gBlRequest, 0ULL, __ATOMIC_ACQ_REL);
        if (request >> 63) {
            from = shown;
            goal = (uint32_t)(request >> 16) & 0xffff;
            span = request & 0xffff;
            start = nowUs() / 1000;
        }
        if (shown == goal) continue;
        const uint64_t elapsed = nowUs() / 1000 - start;
        const uint32_t level = !span || elapsed >= span ? goal
            : (uint32_t)((int64_t)from + ((int64_t)goal - (int64_t)from) * (int64_t)elapsed / (int64_t)span);
        const uint32_t raw = rawForLevel(level);
        if (raw != gShownRaw && !dcsSend(raw)) {
            if (gBroken) {shown = goal; continue;}   // nothing more is sent: stop ramping
        }
        shown = level;
        if (shown == goal && ++ramps <= 64)
            printf("boston backlight: at level %u raw %#x (%d sent, %d errors, %s)\n", shown, gShownRaw, boston_bl_stats[4], boston_bl_stats[6],
                   gBroken ? gStatus : "ok");
    }
}
}  // namespace

extern "C" void boston_backlight_init(void) {
    uint32_t enabled = 1, value = 0;
    PE_parse_boot_argn("boston-bl", &enabled, sizeof enabled);
    if (!enabled) {strlcpy(gStatus, "off (boston-bl=0)", sizeof gStatus); return;}
    PE_parse_boot_argn("boston-bl-arch", &gNewArch, sizeof gNewArch);
    if (PE_parse_boot_argn("boston-bl-max", &value, sizeof value) && value >= 0x100 && value <= 0xfff) gRawMax = value;
    if (PE_parse_boot_argn("boston-bl-min", &value, sizeof value) && value >= 1 && value < gRawMax) gRawMin = value;
    thread_t thread = nullptr;
    if (kernel_thread_start(blThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
}

// USB terminal: "backlight" the state; "backlight N" sends raw level N (0..4095) to the panel; "backlight regs" the DSI registers.
extern "C" int boston_backlight_command(const char *args, char *out, size_t size) {
    while (*args == ' ') args++;
    if (!strncmp(args, "regs", 4)) {
        if (!gDsi) {snprintf(out, size, "[usb] BACKLIGHT: DSI0 not mapped (%s)\r\n", gStatus); return 0;}
        snprintf(out, size, "[usb] BACKLIGHT DSI0: ver %08x ctrl %08x status %08x vmode %08x active_v %08x total %08x dma %08x trig %08x "
                 "int %08x ack %08x tpg %08x fifo %08x\r\n", rd(DSI_HW_VERSION), rd(DSI_CTRL), rd(DSI_STATUS), rd(DSI_VIDEO_MODE_CTRL),
                 rd(DSI_ACTIVE_V), rd(DSI_TOTAL), rd(DSI_COMMAND_MODE_DMA_CTRL), rd(DSI_TRIG_CTRL), rd(DSI_INT_CTRL), rd(DSI_ACK_ERR),
                 rd(DSI_TEST_PATTERN_GEN_CTRL), rd(DSI_TPG_DMA_FIFO_STATUS));
        return 0;
    }
    const char *note = "";
    if (*args >= '0' && *args <= '9') {
        uint32_t raw = 0;
        if (args[0] == '0' && (args[1] == 'x' || args[1] == 'X')) {
            for (args += 2; (*args >= '0' && *args <= '9') || ((*args | 0x20) >= 'a' && (*args | 0x20) <= 'f'); args++)
                raw = raw * 16 + (uint32_t)(*args <= '9' ? *args - '0' : (*args | 0x20) - 'a' + 10);
        } else {
            for (; *args >= '0' && *args <= '9'; args++) raw = raw * 10 + (uint32_t)(*args - '0');
        }
        if (raw > 0xfff) raw = 0xfff;
        __atomic_store_n(&gUsbRaw, 1u << 31 | raw, __ATOMIC_RELEASE);
        note = " (queued)";
    }
    const volatile int32_t *s = boston_bl_stats;
    snprintf(out, size, "[usb] BACKLIGHT%s: stage %d requests %d goal %d raw %#x sent %d unsent %d errors %d video_wait_max %dus "
             "dma_wait_max %dus video_timeouts %d | ver %08x ctrl %08x dma %08x trig %08x int %08x/%08x | %s\r\n", note, s[0], s[1], s[2],
             s[3], s[4], s[5], s[6], s[7], s[8], s[9], s[10], s[11], s[12], s[13], s[14], s[15], gStatus);
    return 0;
}
