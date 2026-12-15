// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * BostonBtHost.cpp - boston (Moto G Stylus 5G 2024, SM7435) Bluetooth milestone 5: iOS 16.7.16's own bluetoothd drives the
 * WCN3988-class controller ("APACHE_VER_1_2_1") that package/BostonBluetooth.cpp brings up. Started as the `host` stage
 * (USB `bt host [3m]`, or boston-bt=5 at boot); `bt off` ends it.
 *
 * The iOS 16 (20H392) contract, as daimile2/renoir_xnu_bluethooth (2b9d59c) documents and proves it on XNU 8796 + 20H392:
 *   - an IOService "bluetooth" (here /arm-io/bluetooth from the board DTS, published by ArmDTPlatform as a nub; without that node
 *     this file registers one itself) with transport-encoding 1 (H4), transport-speed = the line's real rate and
 *     local-mac-address = the controller's address; /chosen/mac-address-bluetooth0 the same;
 *   - XPC com.apple.BlueTool answering RunBuiltinScript boot/init/deepsleep with the kernel's real bring-up result (the BlueTool
 *     replacement reads kern.qbt_power_on, which blocks until this loop answers);
 *   - the kernel control com.apple.uart.sk.bluetooth whose Skywalk kernel pipe carries raw H4 between bluetoothd and the UART.
 * The last two kernel interfaces are drivers/QcaBluetooth src/qbt_transport.c (APSL-2.0, derived from renoir's
 * renoir_bluetooth_transport.inc), compiled unchanged; this file only implements its BSD-2-Clause-Patent interface
 * (qbt_transport.h: wake / power callbacks, receive / tx_take). No GPL code (qbt_core, qbt_geni, btqca) is used.
 *
 * Transport on boston:
 *   - The UART is BostonGeniUart.c's polled FIFO-mode engine (QUP1 SE5, RTS/CTS, IBS and deep sleep off in the NVM), so the
 *     controller never sleeps and no wake bytes exist: bytes go through unchanged. BostonBtH4.c only finds packet boundaries, so
 *     a bluetoothd session that ends in the middle of a packet never leaves half a command in the controller and a new session
 *     never starts in the middle of an event.
 *   - RX: the stage thread drains the RX FIFO into a packet buffer and hands whole packets to the session's FIFO; when that FIFO
 *     is full it stops reading, the RX FIFO fills and the GENI's RFR deasserts RTS, so the controller waits (no data is lost).
 *   - TX: whole packets from the session's FIFO, at most 512 bytes per write (boston_bt_geni_write waits for the engine).
 *   - Waiting: polled (1 ms after recent traffic, else boston-bt-poll-ms, default 5; RFR covers the gaps), or with
 *     boston-bt-irq=1 the SE5 interrupt (GIC SPI 0x166 = INTID 390, level) through ArmCpu's armcpu_spi_attach: the handler only
 *     masks the line and wakes this thread, which acknowledges the GENI status and unmasks it again when it waits. An interrupt
 *     storm (over 2000 empty wake-ups in one second) turns it back to polling.
 *   - Power: up at once when the stage starts, so BlueTool's first "boot" (bluetoothd starts ~35 s after the kernel) finds it
 *     ready; again on any later power request while it is down. boston-bt-idle-off=S powers it down after S seconds without a
 *     bluetoothd session (default 0: it stays up). Three TX failures in a row power it down with EIO; the next BlueTool "boot"
 *     brings it up again.
 * Privacy: packet contents are never logged (they carry other devices' addresses); only counts are.
 */
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IOPlatformExpert.h>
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
#include "BostonBtH4.h"
#include "BostonBtHost.h"
#include "BostonGeniUart.h"
#include "qbt_transport.h"

extern "C" int armcpu_spi_attach(uint32_t, bool, void (*)(void *), void *, uint32_t *, uint64_t *) __attribute__((weak_import));
extern "C" int armcpu_spi_mask(uint32_t, bool) __attribute__((weak_import));

namespace {

constexpr uint32_t kUartIntid = 32 + 0x166;     // qcom,qup_uart@a94000: GIC SPI 0x166, level high
constexpr size_t kTxBurst = 512;
enum Request : uint32_t { kNoRequest = 0, kPowerOn = 1, kPowerOff = 2 };

struct Host {
    const boston_bt_host_link *link;
    bool powered, session, irq, irqAttached, irqArmed;
    uint32_t baud;
    char firmware[64];
    unsigned pollMs, idleOffS;
    uint64_t lastSessionMs, lastTrafficMs, nextStatsMs, irqWindowMs;
    uint32_t irqEmpty, txFailRun, sessionGen;
    uint64_t nextPhaseMs;
    uint32_t powerOns, powerOffs, sessions, txBytes, rxBytes, txWrites, txFailures, irqWakes, faults;
    uint32_t lastReported[4];
    boston_bt_h4_rx rx;
    boston_bt_h4_tx tx;
};
Host h;
volatile uint32_t gRunning;     // the loop runs: power requests are queued, else refused
volatile uint32_t gRequest;
volatile uint32_t gPending;     // wake flag of the stage thread
volatile uint32_t gIrqCount;
bool gTransportReady;
IOService *gRadio;              // our own "bluetooth" IOService, only when the ADT has no /arm-io/bluetooth nub

uint64_t nowMs() {
    uint64_t ns;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000u;
}

void note(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void note(const char *fmt, ...) {
    char line[200];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof line, fmt, ap);
    va_end(ap);
    if (h.link && h.link->note) h.link->note(h.link->context, line);
    else printf("boston bt host: %s\n", line);
}

void phase(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void phase(const char *fmt, ...) {
    char text[64];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(text, sizeof text, fmt, ap);
    va_end(ap);
    if (h.link && h.link->phase) h.link->phase(h.link->context, text);
}

bool aborted() {return h.link && h.link->aborted && h.link->aborted(h.link->context);}

// ---- waking the stage thread (any context, including the primary interrupt handler) -----------------------------------------

void wake() {
    __atomic_store_n(&gPending, 1u, __ATOMIC_RELEASE);
    thread_wakeup((event_t)&gPending);
}

void waitMs(unsigned ms) {
    if (__atomic_exchange_n(&gPending, 0u, __ATOMIC_ACQ_REL)) return;
    uint64_t interval, deadline;
    nanoseconds_to_absolutetime((uint64_t)ms * 1000000u, &interval);
    deadline = mach_absolute_time() + interval;
    assert_wait_deadline((event_t)&gPending, THREAD_UNINT, deadline);
    if (__atomic_exchange_n(&gPending, 0u, __ATOMIC_ACQ_REL)) clear_wait(current_thread(), THREAD_AWAKENED);
    else thread_block(THREAD_CONTINUE_NULL);
}

void uartIrq(void *) {
    // Primary interrupt context: no locks, no SE access. The thread acknowledges the GENI status and unmasks.
    (void)armcpu_spi_mask(kUartIntid, true);
    __atomic_add_fetch(&gIrqCount, 1u, __ATOMIC_RELAXED);
    wake();
}

void irqMask(bool masked) {
    if (!h.irqAttached || !&armcpu_spi_mask) return;
    (void)armcpu_spi_mask(kUartIntid, masked);
    h.irqArmed = !masked;
}

// ---- qbt_transport.h callbacks (bluetoothd's threads, BlueTool's sysctl, UART.SK connect) -------------------------------------

void transportWake(void *) {wake();}

// "Queue power transition on the UART worker; never call back inline." The latest wish wins; a running bring-up answers every
// waiter when it ends (qbt_transport_power_result).
int transportPower(void *, bool enabled) {
    if (!__atomic_load_n(&gRunning, __ATOMIC_ACQUIRE)) return ENXIO;   // `bt host` is not running
    __atomic_store_n(&gRequest, enabled ? (uint32_t)kPowerOn : (uint32_t)kPowerOff, __ATOMIC_RELEASE);
    wake();
    return 0;
}

uint32_t deliver(void *, const uint8_t *bytes, uint32_t n) {return qbt_transport_receive(bytes, n);}

// ---- the registry: what bluetoothd reads --------------------------------------------------------------------------------------

OSData *cstringData(const char *s) {return OSData::withBytes(s, (unsigned)strlen(s) + 1);}

// /chosen/mac-address-bluetooth0, then /arm-io/bluetooth (the ADT node and, through ArmDTPlatform, its "bluetooth" nub):
// local-mac-address and transport-speed. Without that node (board DTS not updated) and with create, an IOService "bluetooth" of
// our own under the platform expert with the same properties (package/RuanBluetooth.cpp's fallback).
void publish(const uint8_t a[6], uint32_t speed, bool create) {
    uint8_t address[6];
    memcpy(address, a, 6);
    uint32_t encoding = 1, rate = speed;
    IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
    if (chosen) {
        chosen->setProperty("mac-address-bluetooth0", address, 6);
        chosen->release();
    }
    IORegistryEntry *node = IORegistryEntry::fromPath("/arm-io/bluetooth", gIODTPlane);
    bool nub = false;
    if (node) {
        node->setProperty("local-mac-address", address, 6);
        node->setProperty("transport-speed", &rate, 4);
        if (!node->getProperty("transport-encoding")) node->setProperty("transport-encoding", &encoding, 4);
        nub = OSDynamicCast(IOService, node) != nullptr;
        node->release();
    }
    if (nub) return;
    if (gRadio) {
        gRadio->setProperty("local-mac-address", address, 6);
        gRadio->setProperty("transport-speed", &rate, 4);
        return;
    }
    if (!create) return;
    IOService *radio = new IOService;
    IOService *platform = IOService::getPlatform();
    if (!radio || !radio->init() || !platform) {
        if (radio) radio->release();
        note("registry: no /arm-io/bluetooth nub, and our own \"bluetooth\" IOService could not be made");
        return;
    }
    radio->setName("bluetooth");
    OSData *type = cstringData("bluetooth"), *compatible = cstringData("qcom,wcn3988-bt");
    if (type) {radio->setProperty("device_type", type); type->release();}
    if (compatible) {radio->setProperty("compatible", compatible); compatible->release();}
    radio->setProperty("transport-encoding", &encoding, 4);
    radio->setProperty("transport-speed", &rate, 4);
    radio->setProperty("local-mac-address", address, 6);
    if (!radio->attach(platform)) {
        radio->release();
        note("registry: our own \"bluetooth\" IOService did not attach");
        return;
    }
    radio->registerService();
    gRadio = radio;     // keeps the reference for the platform's lifetime
    note("registry: no /arm-io/bluetooth in the ADT: registered our own \"bluetooth\" IOService (encoding 1, %u baud)", speed);
}

// ---- power ----------------------------------------------------------------------------------------------------------------------

void armIrqSource() {
    if (!h.irq || h.irqAttached) return;
    if (!&armcpu_spi_attach || !&armcpu_spi_mask) {
        h.irq = false;
        note("irq: ArmCpu's SPI interface is not linked: polling");
        return;
    }
    uint32_t readback = 0;
    uint64_t router = 0;
    const int rc = armcpu_spi_attach(kUartIntid, false, uartIrq, nullptr, &readback, &router);
    if (rc) {
        h.irq = false;
        note("irq: armcpu_spi_attach(INTID %u) failed %#x: polling", kUartIntid, (unsigned)rc);
        return;
    }
    h.irqAttached = true;
    h.irqArmed = true;
    note("irq: SE5 interrupt INTID %u attached (readback %#x router %#llx)", kUartIntid, readback, (unsigned long long)router);
}

int powerOn(unsigned why) {
    static const char *const reasons[] = {"start of the host stage", "a power request (BlueTool or UART.SK connect)"};
    uint32_t baud = h.link->speed;
    char firmware[64] = "";
    phase("bring-up for bluetoothd");
    note("host: controller bring-up (%s), %u baud asked", reasons[why ? 1 : 0], h.link->speed);
    const uint64_t start = nowMs();
    const int rc = h.link->power_on(h.link->context, firmware, sizeof firmware, &baud);
    if (rc) {
        note("host: bring-up failed %d after %u ms; bluetoothd's BlueTool gets the error", rc, (unsigned)(nowMs() - start));
        qbt_transport_power_result(true, -rc, firmware, baud);
        return rc;
    }
    h.powered = true;
    h.powerOns++;
    h.baud = baud;
    strlcpy(h.firmware, firmware, sizeof h.firmware);
    boston_bt_h4_rx_reset(&h.rx);
    boston_bt_h4_tx_reset(&h.tx);
    h.txFailRun = 0;
    h.lastSessionMs = h.lastTrafficMs = nowMs();
    publish(h.link->address, baud, true);
    armIrqSource();
    if (h.irq && h.irqAttached) {   // (a handler from an earlier run with boston-bt-irq=1 stays registered, masked)
        (void)boston_bt_geni_irq_ack();
        irqMask(false);
    }
    // Answers BlueTool (kern.qbt_power_on / qbt_boot) and, the first time, registers com.apple.uart.sk.bluetooth.
    qbt_transport_power_result(true, 0, h.firmware, baud);
    gTransportReady = true;
    note("host: controller up at %u baud in %u ms (%s): UART.SK com.apple.uart.sk.bluetooth serves bluetoothd", baud,
        (unsigned)(nowMs() - start), h.firmware);
    if (baud != h.link->speed) note("host: the line runs at %u, not the %u asked: transport-speed says %u", baud, h.link->speed, baud);
    return 0;
}

void powerOff(int error, const char *why) {
    irqMask(true);
    h.link->power_off(h.link->context);
    h.powered = false;
    h.session = false;
    h.powerOffs++;
    boston_bt_h4_rx_reset(&h.rx);
    boston_bt_h4_tx_reset(&h.tx);
    // error 0: the controller is off on purpose (qbt_boot reads ENETDOWN, BlueTool's deepsleep answers success).
    qbt_transport_power_result(false, error, h.firmware, h.baud);
    note("host: controller powered down (%s, error %d)", why, error);
}

// ---- moving bytes ---------------------------------------------------------------------------------------------------------------

// One pass: session state, controller -> bluetoothd, bluetoothd -> controller. Returns true when it moved anything (the loop then
// looks again at once), and sets *blocked when the session's FIFO refused bytes.
bool service(bool *blocked) {
    bool moved = false;
    // qbt_transport_activity[2] counts UART.SK connects: a session closed and reopened between two passes is still a new one.
    const uint32_t generation = __atomic_load_n(&qbt_transport_activity[2], __ATOMIC_ACQUIRE);
    const bool active = qbt_transport_active();
    if (active && h.session && generation != h.sessionGen) {
        boston_bt_h4_tx_session_end(&h.tx);
        boston_bt_h4_rx_session_end(&h.rx);
        h.sessions++;
        note("host: bluetoothd session replaced (session %u)", h.sessions);
    }
    h.sessionGen = generation;
    if (active != h.session) {
        h.session = active;
        if (active) {
            h.sessions++;
        } else {
            boston_bt_h4_tx_session_end(&h.tx);
            boston_bt_h4_rx_session_end(&h.rx);
        }
        note("host: bluetoothd session %s (session %u)", active ? "opened" : "closed", h.sessions);
    }
    if (active) h.lastSessionMs = nowMs();

    // Controller -> bluetoothd: what is buffered first, then the RX FIFO when there is room for a FIFO's worth.
    *blocked = boston_bt_h4_rx_drain(&h.rx, active, deliver, nullptr);
    if (!*blocked) {
        size_t room = 0;
        uint8_t *tail = boston_bt_h4_rx_tail(&h.rx, &room);
        if (room >= BOSTON_BT_H4_READ_ROOM) {
            const size_t n = boston_bt_geni_read(tail, room);
            if (n) {
                boston_bt_h4_rx_commit(&h.rx, n);
                h.rxBytes += (uint32_t)n;
                moved = true;
                *blocked = boston_bt_h4_rx_drain(&h.rx, active, deliver, nullptr);
            }
        }
    }

    // bluetoothd -> controller: whole packets only.
    if (active) {
        size_t room = 0;
        uint8_t *tail = boston_bt_h4_tx_tail(&h.tx, &room);
        if (room) {
            const uint32_t n = qbt_transport_tx_take(tail, (uint32_t)(room > 0xffffffffu ? 0xffffffffu : room));
            if (n) boston_bt_h4_tx_commit(&h.tx, n);
        }
    }
    const size_t ready = boston_bt_h4_tx_ready(&h.tx, kTxBurst);
    if (ready) {
        // 10 bits per byte at the line rate, twice, plus 300 ms for a controller that holds CTS for a moment.
        const unsigned timeout = 300u + (unsigned)((ready * 20000u) / (h.baud ? h.baud : 115200u));
        const int rc = boston_bt_geni_write(h.tx.buf, ready, timeout);
        boston_bt_h4_tx_consume(&h.tx, ready);
        moved = true;
        h.txWrites++;
        if (rc) {
            h.txFailures++;
            h.txFailRun++;
            note("host: UART write of %u bytes failed %d (%s), %u in a row", (unsigned)ready, rc, boston_bt_geni_error(), h.txFailRun);
        } else {
            h.txFailRun = 0;
            h.txBytes += (uint32_t)ready;
        }
    }
    if (moved) h.lastTrafficMs = nowMs();
    return moved;
}

void stats(bool force) {
    const uint64_t t = nowMs();
    if (!force && t < h.nextStatsMs) return;
    h.nextStatsMs = t + 60000u;
    const uint32_t now[4] = {h.rxBytes, h.txBytes, h.sessions, h.powerOns};
    if (!force && !memcmp(now, h.lastReported, sizeof now)) return;
    memcpy(h.lastReported, now, sizeof now);
    struct boston_bt_uart_stats u;
    boston_bt_geni_stats(&u);
    const boston_bt_h4_counts &r = h.rx.counts, &x = h.tx.counts;
    note("host stats: %s %u baud, session %s (%u), rx %u B: ev %u acl %u sco %u iso %u, dropped %u, resync %u, blocked %u; "
        "tx %u B in %u writes: cmd %u acl %u sco %u, failed %u, partial dropped %u; uart line err %u overruns %u; irq %s %u",
        h.powered ? "up" : "down", h.baud, h.session ? "open" : "none", h.sessions, h.rxBytes, r.packets[4], r.packets[2], r.packets[3],
        r.packets[5], r.dropped_packets, r.resync_bytes, r.blocked, h.txBytes, h.txWrites, x.packets[1], x.packets[2], x.packets[3],
        h.txFailures, x.partial_dropped, u.line_errors, u.rx_overruns, h.irq ? "on" : "off", __atomic_load_n(&gIrqCount, __ATOMIC_RELAXED));
    const uint32_t *a = (const uint32_t *)qbt_transport_activity;
    note("host stats: transport power requests %u, boot reads %u, connects %u, channel specs %u; power-ons %u, power-offs %u, faults %u",
        a[0], a[1], a[2], a[3], h.powerOns, h.powerOffs, h.faults);
}

// How long to sleep before the next pass, and the interrupt re-arm when it is used.
void idle(bool blocked) {
    if (!h.powered) {waitMs(1000); return;}
    if (blocked) {
        irqMask(true);  // the RX FIFO stays above its watermark until the session makes room (it wakes us through transportWake)
        waitMs(10);
        return;
    }
    if (h.irq && h.irqAttached) {
        const uint64_t t = nowMs();
        if (t - h.irqWindowMs >= 1000) {h.irqWindowMs = t; h.irqEmpty = 0;}
        (void)boston_bt_geni_irq_ack();
        if (boston_bt_geni_rx_words()) return;          // arrived since the last read: one more pass first
        irqMask(false);
        const uint32_t before = __atomic_load_n(&gIrqCount, __ATOMIC_RELAXED);
        waitMs(100);
        if (__atomic_load_n(&gIrqCount, __ATOMIC_RELAXED) != before) {
            h.irqWakes++;
            if (!boston_bt_geni_rx_words() && ++h.irqEmpty > 2000) {
                irqMask(true);
                h.irq = false;
                note("irq: over 2000 wake-ups without data in one second: back to polling");
            }
        }
        return;
    }
    waitMs(nowMs() - h.lastTrafficMs < 100 ? 1u : h.pollMs);
}

}  // namespace

extern "C" int boston_bt_host_run(const struct boston_bt_host_link *link, char *result, size_t size) {
    if (!link || !link->power_on || !link->power_off) return -EINVAL;
    const uint32_t irqCount = __atomic_load_n(&gIrqCount, __ATOMIC_RELAXED);
    const bool attached = h.irqAttached;
    memset(&h, 0, sizeof h);
    h.irqAttached = attached;   // ArmCpu keeps a registered handler for the platform's lifetime
    h.link = link;
    __atomic_store_n(&gIrqCount, irqCount, __ATOMIC_RELAXED);
    unsigned irq = 0, idleOff = 0, poll = 5;
    PE_parse_boot_argn("boston-bt-irq", &irq, sizeof irq);
    PE_parse_boot_argn("boston-bt-idle-off", &idleOff, sizeof idleOff);
    PE_parse_boot_argn("boston-bt-poll-ms", &poll, sizeof poll);
    h.irq = irq != 0;
    h.idleOffS = idleOff;
    h.pollMs = poll < 1 ? 1 : poll > 20 ? 20 : poll;

    static bool transportInit;
    if (!transportInit) {
        static const qbt_transport_ops ops = {nullptr, transportWake, transportPower};
        const int e = qbt_transport_init(&ops);
        if (e && e != EALREADY) {
            snprintf(result, size, "host: qbt_transport_init failed %d", e);
            return -e;
        }
        transportInit = true;
    }
    publish(link->address, link->speed, false);
    note("host: %02x:%02x:%02x:%02x:%02x:%02x published (/chosen/mac-address-bluetooth0, /arm-io/bluetooth local-mac-address); "
        "%u baud asked, %s, idle power-off %s", link->address[0], link->address[1], link->address[2], link->address[3], link->address[4],
        link->address[5], link->speed, h.irq ? "SE5 interrupt" : "polled", idleOff ? "on" : "off");
    __atomic_store_n(&gRequest, (uint32_t)kPowerOn, __ATOMIC_RELEASE);
    __atomic_store_n(&gRunning, 1u, __ATOMIC_RELEASE);

    int rc = 0, lastError = 0;
    unsigned startTries = 0;
    bool started = false;
    while (!aborted()) {
        const uint32_t request = __atomic_exchange_n(&gRequest, (uint32_t)kNoRequest, __ATOMIC_ACQ_REL);
        if (request == kPowerOn) {
            if (h.powered) {
                qbt_transport_power_result(true, 0, h.firmware, h.baud);   // already up: the waiter gets its answer at once
            } else {
                lastError = powerOn(started ? 1 : 0);
                // The first bring-up gets three tries, 5 s apart (the UFS may still be settling, a pulse may be missed).
                if (lastError && !started && ++startTries < 3 && !aborted()) {
                    for (unsigned i = 0; i < 50 && !aborted(); i++) waitMs(100);
                    uint32_t expected = kNoRequest;
                    (void)__atomic_compare_exchange_n(&gRequest, &expected, (uint32_t)kPowerOn, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
                    continue;
                }
                started = true;
            }
        } else if (request == kPowerOff && h.powered) {
            powerOff(0, "power-off request");
        }
        bool blocked = false;
        if (h.powered) {
            const bool moved = service(&blocked);
            if (h.txFailRun >= 3) {
                h.faults++;
                powerOff(EIO, "three UART writes failed in a row");
                continue;
            }
            if (h.idleOffS && !h.session && nowMs() - h.lastSessionMs > 1000ull * h.idleOffS) {
                powerOff(0, "no bluetoothd session");
                continue;
            }
            if (nowMs() >= h.nextPhaseMs) {
                h.nextPhaseMs = nowMs() + 250;
                phase("serving %u baud, %s, rx %u tx %u", h.baud, h.session ? "session" : "no session", h.rxBytes, h.txBytes);
            }
            stats(false);
            if (moved && !blocked) continue;
        } else {
            phase("controller down (%d), waiting for BlueTool", lastError);
        }
        idle(blocked);
    }

    __atomic_store_n(&gRunning, 0u, __ATOMIC_RELEASE);
    stats(true);
    if (h.powered) powerOff(ECANCELED, "bt off");
    else qbt_transport_power_result(false, ECANCELED, h.firmware, h.baud);   // a BlueTool waiter gets an answer
    snprintf(result, size, "host: stopped by `bt off` after %u power-on(s), %u session(s), rx %u B, tx %u B, %u TX failure(s), %u fault(s)%s",
        h.powerOns, h.sessions, h.rxBytes, h.txBytes, h.txFailures, h.faults, gTransportReady ? "; UART.SK stays registered" : "");
    rc = h.powerOns ? 0 : (lastError ? lastError : -ECANCELED);
    h.link = nullptr;
    return rc;
}

extern "C" void boston_bt_host_status(char *out, size_t size) {
    if (!out || !size) return;
    if (!__atomic_load_n(&gRunning, __ATOMIC_ACQUIRE)) {
        snprintf(out, size, "host off%s", gTransportReady ? " (UART.SK registered)" : "");
        return;
    }
    snprintf(out, size, "host %s %u baud, session %s (%u), rx %u B, tx %u B, power-ons %u, faults %u, irq %s", h.powered ? "up" : "down",
        h.baud, h.session ? "open" : "none", h.sessions, h.rxBytes, h.txBytes, h.powerOns, h.faults, h.irq ? "on" : "off");
}
