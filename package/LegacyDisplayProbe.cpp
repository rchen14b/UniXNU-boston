// SPDX-License-Identifier: BSD-2-Clause-Patent
// vegas26 (Moto G Power 2026, MT6835): the board half of the GopFramebuffer port, from the dizi port's
// package/LegacyDisplayProbe.cpp (https://github.com/vildangil/UniXNU-Dizi-Ruan, a7a5c28), itself the ruan port's.
// Removed for vegas26: the Adreno GPU hand-off and accelerator publication (frames are copied by the CPU), the HID
// publisher, the USB debug link and the ruan backlight/Wi-Fi/audio hooks. What is left:
//   - native_legacy_display_probe(): registers the class (bsd_init, offline-legacy-register=1) and keeps the instance
//     until bsd_autoconf has published IOBSD.
//   - native_legacy_display_late_probe(): binds it to the firmware framebuffer (UEFI GOP, 1080x2388, stride 4352)
//     through a NativeGOPFramebuffer nub under /arm-io (phase 4) once IOKitBSDInit() returned.
//   - the *_observed hooks NativeLegacyDisplay.cpp imports: counters and optional panel bands only.
//   - the link stubs a static kernel link needs for the driver's weak imports.
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOUserClient.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSSerialize.h>
#include <libkern/c++/OSData.h>
#include <kern/task.h>
#include <kern/thread_call.h>
#include <kern/thread.h>
#include <sys/proc.h>
#include <sys/proc_internal.h>
#include <pexpert/pexpert.h>
#include <console/video_console.h>
#include <mach/kmod.h>
#include <machine/machine_routines.h>

extern "C" struct vc_info vinfo;
extern "C" kmod_info_t g_kernel_kmod_info;
extern "C" void native_legacy_display_static_init(void) __asm__("__GLOBAL__sub_I_NativeLegacyDisplay.cpp");
extern "C" IOService *native_legacy_display_allocate(void);
extern "C" kern_return_t OSKextLoadKextWithIdentifier(const char *identifier);

static IOService *pendingLegacyDisplay;

// Everything NativeLegacyDisplay.cpp calls is declared extern "C" there, so this block stays open to the end of the file.
extern "C" {
volatile uint32_t native_legacy_stage;
volatile int native_legacy_meta_status = -1;
volatile uint32_t native_legacy_init_result, native_legacy_start_result, native_legacy_probe_match;
volatile uint32_t native_legacy_dt_attached, native_legacy_released;
volatile uint64_t native_legacy_object, native_legacy_video_base;
volatile int native_legacy_surface_status = -1;
volatile uint32_t native_legacy_surface_found;
volatile uint32_t native_legacy_pm_stage, native_legacy_pm_calls;
volatile int native_legacy_pm_status = -1;
volatile uint32_t native_legacy_swap_accepted_count, native_legacy_swap_rejected_count, native_legacy_swap_validation_reason;
volatile uint64_t native_legacy_rej_surface[7];
volatile uint32_t native_legacy_frame_count, native_legacy_transfer_calls, native_legacy_registration_calls;
volatile int native_legacy_transfer_status = -1;
volatile uint64_t native_legacy_transfer_bytes, native_legacy_copy_n, native_legacy_copy_last, native_legacy_copy_max;
volatile uint32_t native_legacy_client_calls, native_legacy_retirement_calls, native_legacy_gpu_fallbacks;
volatile int native_legacy_client_pid, native_legacy_client_status = -1;
volatile uint64_t native_legacy_gop_physical, native_legacy_gop_bytes;
volatile uint64_t native_legacy_gop_virtual;   // the scanout mapping: package/UsbDebugCdc.cpp screen.snapshot reads it
volatile uint32_t native_legacy_gop_width, native_legacy_gop_height;
volatile uint64_t native_legacy_vsync_events[6];

// ---- link stubs: the driver imports these weak, and a static kernel link still needs a definition ----
// No Adreno driver on ruan: no fence to wait for, so direct display declines and the CPU copy stays.
__attribute__((weak)) bool native_adreno_fences(uint32_t *, uint32_t *) { return false; }
__attribute__((weak)) bool native_adreno_fences_detail(uint32_t *, uint32_t *, uint32_t *) { return false; }
// No GPU trace ring (GopFramebuffer NativeGpuTrace.h, gpu-trace=1 needs the Adreno driver): tracing reports off.
__attribute__((weak)) int native_gpu_trace_enabled(void) { return 0; }
__attribute__((weak)) void native_gpu_trace_record(uint32_t, uint32_t, const uint64_t *, uint32_t) {}
// No NativeUfs DPU window (dpu-scanout stays 0): a zero state and a mapper that maps nothing decline direct scanout.
__attribute__((weak)) volatile uint32_t native_ufs_dpu_state;
__attribute__((weak)) uint32_t native_ufs_dpu_map(unsigned, const uint64_t *, unsigned) { return 0; }

// The compositor's IOSurface stride field can hold pixels while the driver compares it with width*4 (UniXNU-alioth
// LinkStubs.c): take it as pixels when the allocation and the row count prove it. The raw getter is bound by
// build-gop-legacy-display.py to the original IOSurface accessor.
uint64_t native_legacy_surface_stride_raw(OSObject *);
uint64_t native_legacy_surface_allocation(OSObject *);
uint64_t native_legacy_surface_height(OSObject *);
uint64_t native_legacy_surface_stride(OSObject *surface) {
	uint64_t stride = native_legacy_surface_stride_raw(surface);
	uint64_t allocation = native_legacy_surface_allocation(surface), height = native_legacy_surface_height(surface);
	return stride && allocation && height && stride <= allocation / height / 4 ? stride * 4 : stride;
}

// ---- scanout arbitration with the boot-progress page (package/BootProgress.c) ----
// Weak: BootProgress.c's strong definition wins when it is linked (it yields the panel for good); without it, always go.
__attribute__((weak)) int boot_progress_prepare_scanout(void) { return 1; }
__attribute__((weak)) void boot_progress_cancel_scanout(void) {}

static volatile unsigned native_legacy_prepare_failures;
bool native_legacy_prepare_scanout(void) {
	if (ml_at_interrupt_context() || !ml_get_interrupts_enabled()) {
		return false;
	}
	for (unsigned attempt = 0; attempt < 2000; ++attempt) {  // up to ~2 s: a boot-page draw in progress finishes first
		if (boot_progress_prepare_scanout()) {
			return true;
		}
		IOSleep(1);
	}
	native_legacy_prepare_failures = native_legacy_prepare_failures + 1;
	boot_progress_cancel_scanout();
	return false;
}

// ---- panel bands (offline-legacy-reached=1 only): 7 grey service registered, 8 violet a swap arrived, 9 white a
// frame was copied into the scanout. One photo then tells "no client" from "client, frames refused" from "frames copied".
// Each band is painted once: the next frame copy covers it, so the bands never stay over the UI (gts7xlwifi v23).
static void native_legacy_paint_band(unsigned index, uint32_t colour) {
	static volatile uint32_t painted;
	unsigned enabled = 0;
	if (!PE_parse_boot_argn("offline-legacy-reached", &enabled, sizeof(enabled)) || !enabled ||
	    (__atomic_fetch_or(&painted, 1u << index, __ATOMIC_RELAXED) & (1u << index))) {
		return;
	}
	uint64_t base = vinfo.v_baseaddr;
	uint32_t rowbytes = vinfo.v_rowbytes, width = vinfo.v_width, height = vinfo.v_height;
	if (!base || vinfo.v_depth != 32 || !width || !height || rowbytes < width * 4u) {
		return;
	}
	for (uint64_t row = height * index / 16u; row < height * (index + 1u) / 16u; row++) {
		volatile uint32_t *line = (volatile uint32_t *)((volatile uint8_t *)base + row * rowbytes);
		for (uint32_t column = 0; column < width; column++) {
			line[column] = colour;
		}
	}
	__asm__ volatile("dsb sy" ::: "memory");
}

// ---- observation hooks the driver imports (counters only; nothing here changes a verdict) ----
__attribute__((noinline)) void native_legacy_display_checkpoint(void) { __asm__ volatile("" ::: "memory"); }

void native_legacy_pm_observed(unsigned stage, IOReturn status, unsigned long) {
	native_legacy_pm_stage = stage;
	native_legacy_pm_status = status;
	native_legacy_pm_calls = native_legacy_pm_calls + 1;
}

void native_legacy_surface_rejected(uint64_t width, uint64_t height, uint32_t format, uint32_t planes,
    uint64_t stride, uint64_t allocation, uint64_t bytes) {
	const uint64_t v[7] = {width, height, format, planes, stride, allocation, bytes};
	for (unsigned i = 0; i < 7; ++i) {
		native_legacy_rej_surface[i] = v[i];
	}
}

void native_legacy_frame_observed(unsigned, uint64_t, uint64_t, uint64_t, uint64_t, uint64_t) {
	native_legacy_frame_count = native_legacy_frame_count + 1;
}
void native_legacy_frame_colors_observed(const uint32_t *, const uint64_t *, uint64_t) {}
void native_legacy_swap_stage(unsigned) {}

void native_legacy_swap_validation_observed(bool accepted, unsigned reason, const void *, const void *) {
	native_legacy_paint_band(8, 0xFF8000FFu);
	if (accepted) {
		native_legacy_swap_accepted_count = native_legacy_swap_accepted_count + 1;
	} else {
		native_legacy_swap_rejected_count = native_legacy_swap_rejected_count + 1;
		native_legacy_swap_validation_reason = reason;
	}
}

void native_legacy_copy_timing_observed(uint64_t ticks, uint64_t) {
	native_legacy_copy_n = native_legacy_copy_n + 1;
	native_legacy_copy_last = ticks;
	if (ticks > native_legacy_copy_max) {
		native_legacy_copy_max = ticks;
	}
}

void native_legacy_transfer_observed(IOReturn status, const void *, uint64_t bytes) {
	native_legacy_transfer_calls = native_legacy_transfer_calls + 1;
	native_legacy_transfer_status = status;
	native_legacy_transfer_bytes = bytes;
	if (status == kIOReturnSuccess) {
		native_legacy_paint_band(9, 0xFFFFFFFFu);
	}
}

// boston: the A710 copies each frame into the GOP framebuffer (boot-arg fb-gpu-stream=1, OFF by default). Measured 2026-12-13: it works
// (frames reach the panel through the GPU) but CP_MEMCPY is the CP's own microcode loop, about 87 ms per 1080x2400 frame against
// 3.3 ms for the CPU copy, and some frames hit blit_wait's 250 ms timeout; the swap waits then time out and the screen stalls on
// every wake. A real speed-up needs the A7xx 2D blit engine instead of CP_MEMCPY. Without the boot-arg every frame takes the CPU copy. Ported from dizi's iPadOS offer (package/dizi-ipados/LegacyDisplayProbe.cpp) for the 1080x2400 panel:
//  - the GPU comes up once (package/RuanGpuPower.c gpu 16: GMU, GX, hw_init, CP and its self-tests) on a thread of its own, started
//    by the first offered frame; until it is ready, and whenever a copy fails, the frame takes the CPU copy (the offer returns false);
//  - each compositor surface's pages are mapped once into the GPU's stream-0 table (4 slots of 16 MiB from GPU VA 0x60000000, reused
//    while the surface comes back), its cached lines are cleaned to memory, and one CP_MEMCPY writes the frame to GPU VA 0x50000000
//    (the framebuffer at 0xB8000000). A surface whose rows are padded past 4320 bytes is copied one row per CP_MEMCPY;
//  - the swap is completed through native_legacy_gpu_complete on a thread call, once NativeLegacyDisplay has left its gate.
// The copy itself waits for the GPU's fence (RuanGpuPower.c blit_wait), so a frame is in the framebuffer when the swap completes.
#include "UsbDebugGpuFrame.h"
void flush_dcache64(addr64_t addr, unsigned count, int phys);
void native_legacy_gpu_complete(void *display, int status);
volatile uint64_t native_legacy_gpu_blits = 0;
volatile uint32_t native_legacy_gpu_last_ticks = 0;
volatile int native_legacy_gpu_last_fallback_reason = 0;
// [0] bring-up state (0 not started, 1 running, 2 ready, 3 failed), [1] rc of gpu 16, [2] surfaces mapped, [3] row-by-row copies,
// [4] last source stride, [5] copies that failed (fell back to the CPU)
volatile uint32_t boston_gpu_fb[6];
void native_legacy_gpu_fallback_observed(int status);
enum { BOSTON_FB_W = 1080, BOSTON_FB_H = 2400, BOSTON_FB_STRIDE = BOSTON_FB_W * 4, BOSTON_GPU_FB_VA = 0x50000000u,
       BOSTON_GPU_SRC_VA = 0x60000000u, BOSTON_GPU_SLOT_BYTES = 0x01000000u, BOSTON_NGP_BGRX8888 = 1 };
struct BostonGpuSlot {
	IOMemoryDescriptor *descriptor;
	IOMemoryMap *map;
	uint32_t gpu_va;
	uint64_t last_use;
};
static BostonGpuSlot boston_gpu_slots[4];
static uint64_t boston_gpu_use;
static thread_call_t boston_gpu_complete_call;

static void boston_gpu_bringup(void *, wait_result_t) {
	const int rc = ruan_gpu_run(16, NULL, NULL);
	boston_gpu_fb[1] = (uint32_t)rc;
	boston_gpu_fb[0] = rc == 0 && ruan_gpu_is_s5_ready() ? 2 : 3;
}

static void boston_gpu_deferred_complete(thread_call_param_t display, thread_call_param_t) {
	native_legacy_gpu_complete((void *)display, 0);
}

static void boston_gpu_drop_slot(BostonGpuSlot &slot) {
	if (slot.map) {slot.map->release(); slot.map = nullptr;}
	if (slot.descriptor) {slot.descriptor->complete(); slot.descriptor->release(); slot.descriptor = nullptr;}
	slot.gpu_va = 0;
}

bool native_legacy_gpu_offer(void *display, IOMemoryDescriptor *memory, uint64_t sourceStride, uint32_t width, uint32_t height,
    uint32_t format) {
	static int enabled = -1;
	if (enabled < 0) {unsigned v = 0; PE_parse_boot_argn("fb-gpu-stream", &v, sizeof(v)); enabled = v == 1;}
	if (!enabled) {native_legacy_gpu_fallback_observed(-1); return false;}
	if (boston_gpu_fb[0] != 2) {
		if (boston_gpu_fb[0] == 0 && &ruan_gpu_run && &ruan_gpu_is_s5_ready) {
			thread_t thread;
			boston_gpu_fb[0] = 1;
			if (kernel_thread_start(boston_gpu_bringup, NULL, &thread) == KERN_SUCCESS) thread_deallocate(thread);
			else boston_gpu_fb[0] = 3;
		}
		native_legacy_gpu_fallback_observed(-2);
		return false;
	}
	if (!memory || !display || width != BOSTON_FB_W || height != BOSTON_FB_H || format != BOSTON_NGP_BGRX8888 ||
	    sourceStride < BOSTON_FB_STRIDE || sourceStride * height > BOSTON_GPU_SLOT_BYTES || memory->getLength() > BOSTON_GPU_SLOT_BYTES) {
		native_legacy_gpu_fallback_observed(-4);
		return false;
	}
	if (!boston_gpu_complete_call) boston_gpu_complete_call = thread_call_allocate(boston_gpu_deferred_complete, NULL);
	if (!boston_gpu_complete_call) {native_legacy_gpu_fallback_observed(-8); return false;}
	boston_gpu_fb[4] = (uint32_t)sourceStride;
	boston_gpu_use++;
	int index = -1;
	for (int i = 0; i < 4; i++)
		if (boston_gpu_slots[i].descriptor == memory) {index = i; break;}
	if (index < 0) {   // a new surface: the least recently used slot (or an empty one) takes it
		index = 0;
		for (int i = 0; i < 4; i++) {
			if (!boston_gpu_slots[i].descriptor) {index = i; break;}
			if (boston_gpu_slots[i].last_use < boston_gpu_slots[index].last_use) index = i;
		}
		BostonGpuSlot &slot = boston_gpu_slots[index];
		boston_gpu_drop_slot(slot);
		const uint32_t base = BOSTON_GPU_SRC_VA + (uint32_t)index * BOSTON_GPU_SLOT_BYTES;
		if (memory->prepare() != kIOReturnSuccess) {native_legacy_gpu_fallback_observed(-7); return false;}
		bool ok = true;
		for (IOByteCount offset = 0; offset < memory->getLength() && ok;) {
			IOByteCount length = 0;
			const addr64_t pa = memory->getPhysicalSegment(offset, &length, kIOMemoryMapperNone);
			if (!pa || !length || ruan_gpu_stream0_map_page(base + (uint32_t)offset, pa, (uint32_t)length) != 0) ok = false;
			offset += length;
		}
		if (!ok) {memory->complete(); native_legacy_gpu_fallback_observed(-7); return false;}
		ruan_gpu_stream0_tlb_flush();
		memory->retain();
		slot.descriptor = memory;
		slot.map = memory->map(kIOMapAnywhere | kIOMapReadOnly | kIOMapCopybackCache);
		slot.gpu_va = base;
		boston_gpu_fb[2] = boston_gpu_fb[2] + 1;
	}
	BostonGpuSlot &slot = boston_gpu_slots[index];
	slot.last_use = boston_gpu_use;
	// The compositor drew with the CPU: its lines may still be in the caches. Clean them so the GPU reads this frame from memory.
	if (slot.map && slot.map->getVirtualAddress())
		flush_dcache64((addr64_t)slot.map->getVirtualAddress(), (unsigned)slot.map->getLength(), false);
	uint64_t t0, t1;
	__asm__ volatile("isb\n\tmrs %0, cntvct_el0" : "=r"(t0));
	int rc;
	if (sourceStride == BOSTON_FB_STRIDE) {
		rc = ruan_gpu_dma_blit_frame(slot.gpu_va, BOSTON_GPU_FB_VA, BOSTON_FB_W * BOSTON_FB_H);
	} else {
		rc = ruan_gpu_dma_blit_rows(slot.gpu_va, (uint32_t)sourceStride, BOSTON_GPU_FB_VA, BOSTON_FB_STRIDE, BOSTON_FB_W, BOSTON_FB_H);
		boston_gpu_fb[3] = boston_gpu_fb[3] + 1;
	}
	__asm__ volatile("isb\n\tmrs %0, cntvct_el0" : "=r"(t1));
	if (rc != 0) {
		boston_gpu_fb[5] = boston_gpu_fb[5] + 1;
		native_legacy_gpu_fallback_observed(rc);
		return false;
	}
	native_legacy_gpu_blits = native_legacy_gpu_blits + 1;
	native_legacy_gpu_last_ticks = (uint32_t)(t1 - t0);
	thread_call_enter1(boston_gpu_complete_call, (thread_call_param_t)display);
	return true;
}

void native_legacy_gpu_fallback_observed(int reason) {
	native_legacy_gpu_fallbacks = native_legacy_gpu_fallbacks + 1;
	native_legacy_gpu_last_fallback_reason = reason;
}
void native_legacy_retirement_observed(IOService *) { native_legacy_retirement_calls = native_legacy_retirement_calls + 1; }

void native_legacy_vsync_observed(unsigned event, unsigned) {
	if (event < 6) {
		native_legacy_vsync_events[event] = native_legacy_vsync_events[event] + 1;
	}
}

void native_legacy_registration_observed(IOService *) {
	native_legacy_registration_calls = native_legacy_registration_calls + 1;
	native_legacy_paint_band(7, 0xFF808080u);
}

void native_legacy_client_enter(task_t task, uint32_t) {
	native_legacy_client_calls = native_legacy_client_calls + 1;
	native_legacy_client_pid = task ? proc_pid((proc_t)get_bsdtask_info(task)) : 0;
}
void native_legacy_client_observed(IOReturn status, IOUserClient *) { native_legacy_client_status = status; }

bool native_legacy_gop_mapping_observed(IOService *object, IOMemoryMap *mapping, uint32_t width, uint32_t height) {
	if ((uintptr_t)object != native_legacy_object) {
		panic("NativeLegacyDisplay: wrong mapping owner");
	}
	native_legacy_gop_physical = mapping->getPhysicalAddress();
	native_legacy_gop_virtual = mapping->getVirtualAddress();
	native_legacy_gop_bytes = mapping->getLength();
	native_legacy_gop_width = width;
	native_legacy_gop_height = height;
	return true;
}

// A guarded backend leaf was reached: stop and name it, the panic screen is ruan's only log.
__attribute__((noreturn, noinline)) void native_legacy_backend_guard(unsigned slot, void *, void *caller) {
	// prep: hand-offs the boot page refused; copy NotReady with prep=0 means the console/surface check refused the frame.
	panic("NativeLegacyDisplay: leaf=%u caller=%llx stage=%u PM=%u swaps=%u/%u copy=%d bytes=%llu prep=%u calls=%u",
	    slot, (uint64_t)(uintptr_t)caller, native_legacy_stage, native_legacy_pm_stage, native_legacy_swap_accepted_count,
	    native_legacy_swap_rejected_count, native_legacy_transfer_status, native_legacy_transfer_bytes,
	    native_legacy_prepare_failures, native_legacy_transfer_calls);
}

// offline-legacy-verdict=1: a failed bring-up step panics with its name instead of leaving the boot page untouched.
__attribute__((noinline)) static void native_legacy_verdict(const char *where) {
	unsigned enabled = 0;
	if (PE_parse_boot_argn("offline-legacy-verdict", &enabled, sizeof(enabled)) && enabled) {
		panic("NativeLegacyDisplay: %s stage=%u meta=%d init=%u probe=%u start=%u dt=%u surface=%d/%u video=%llx",
		    where, native_legacy_stage, native_legacy_meta_status, native_legacy_init_result, native_legacy_probe_match,
		    native_legacy_start_result, native_legacy_dt_attached, native_legacy_surface_status, native_legacy_surface_found,
		    native_legacy_video_base);
	}
	native_legacy_display_checkpoint();
}

// The firmware console must be a plain 32-bit, unrotated, single-plane framebuffer (ruan: 1600x2560 BGRX at 0xB8000000).
static bool usable_console(PE_Video *video) {
	return !PE_current_console(video) && video->v_baseAddr && video->v_width && video->v_height && video->v_depth == 32 &&
	       !video->v_rotate && video->v_width <= 16384 && video->v_height <= 16384 &&
	       video->v_rowBytes >= video->v_width * 4 && video->v_rowBytes <= UINT64_MAX / video->v_height;
}

// vegas26: v26-disp=S prints one status line every S seconds (the USB debug link carries it to the Mac): bring-up stage, start
// result, the client (pid, opens, status), swaps accepted/rejected and the last rejection reason, transfers (calls, status, bytes),
// frames, PM stage/status, vsync events and the scanout mapping.
static void native_legacy_status_thread(void *argument, wait_result_t) {
	const unsigned period = (unsigned)(uintptr_t)argument;
	for (unsigned beat = 0; beat < 4000; ++beat) {
		IOSleep(period * 1000);
		printf("v26 disp stage=%u start=%u probe=%u dt=%u surf=%d/%u client=%d/%u/%x reg=%u swaps=%u/%u why=%u xfer=%u/%d/%llu "
		    "frames=%u copy=%llu/%llu pm=%u/%d/%u vsync=%llu/%llu/%llu gop=%llx+%llx %ux%u rej=%llux%llu/%llx/%llu\n",
		    native_legacy_stage, native_legacy_start_result, native_legacy_probe_match, native_legacy_dt_attached,
		    native_legacy_surface_status, native_legacy_surface_found, native_legacy_client_pid, native_legacy_client_calls,
		    (unsigned)native_legacy_client_status, native_legacy_registration_calls, native_legacy_swap_accepted_count,
		    native_legacy_swap_rejected_count, native_legacy_swap_validation_reason, native_legacy_transfer_calls,
		    native_legacy_transfer_status, (unsigned long long)native_legacy_transfer_bytes, native_legacy_frame_count,
		    (unsigned long long)native_legacy_copy_n, (unsigned long long)native_legacy_copy_max, native_legacy_pm_stage,
		    native_legacy_pm_status, native_legacy_pm_calls, (unsigned long long)native_legacy_vsync_events[0],
		    (unsigned long long)native_legacy_vsync_events[1], (unsigned long long)native_legacy_vsync_events[2],
		    (unsigned long long)native_legacy_gop_physical, (unsigned long long)native_legacy_gop_bytes, native_legacy_gop_width,
		    native_legacy_gop_height, (unsigned long long)native_legacy_rej_surface[0], (unsigned long long)native_legacy_rej_surface[1],
		    (unsigned long long)native_legacy_rej_surface[2], (unsigned long long)native_legacy_rej_surface[4]);
	}
}

static void native_legacy_status_start(void) {
	unsigned period = 0;
	if (!PE_parse_boot_argn("v26-disp", &period, sizeof(period)) || !period || period > 600) {
		return;
	}
	thread_t thread = nullptr;
	if (kernel_thread_start(native_legacy_status_thread, (void *)(uintptr_t)period, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}

// bsd_init (offline-component-load-probes.patch), after IOMobileGraphicsFamily loaded, with offline-legacy-register=1.
void native_legacy_display_probe(void) {
	if (native_legacy_stage) {
		return;  // two call sites; the class registers once
	}
	native_legacy_stage = 1;
	native_legacy_status_start();
	void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
	if (!handle) {
		return native_legacy_verdict("preModLoad");
	}
	native_legacy_display_static_init();
	native_legacy_meta_status = OSMetaClass::postModLoad(handle);
	if (native_legacy_meta_status) {
		return native_legacy_verdict("postModLoad");
	}
	PE_Video video = {};
	native_legacy_stage = 2;
	if (!usable_console(&video)) {
		return native_legacy_verdict("console");
	}
	IOService *display = native_legacy_display_allocate();
	native_legacy_object = (uintptr_t)display;
	if (!display) {
		return native_legacy_verdict("allocate");
	}
	native_legacy_stage = 3;
	native_legacy_init_result = display->init();
	unsigned phase = 1;
	PE_parse_boot_argn("offline-legacy-phase", &phase, sizeof(phase));
	if (native_legacy_init_result && phase == 4) {
		pendingLegacyDisplay = display;  // IOSurface needs IOBSD, published later by bsd_autoconf
		return;
	}
	display->release();
	native_legacy_released = 1;
	native_legacy_verdict("init");
}

// bsd_autoconf (offline-legacy-start.patch), after IOKitBSDInit().
// boston: the accelerator Metal discovery and Turnip find through IOServiceMatching("IOAcceleratorES"), from the ruan port
// (UniXNU-Redmi-Pad-Pro-5G package/LegacyDisplayProbe.cpp ruan_gpu_publish_accelerator / native_adreno_new_user_client). The class
// (package/NativeAdrenoAccelerator.cpp) is bound to the original 20H392 IOAcceleratorES by scripts/build-adreno-accelerator-20H392.py;
// its static initializer runs here, after IOGPUFamily has loaded. Opens go to the Adreno driver (RuanAdrenoGlue.cpp's
// NativeAdrenoPublish.cpp, renamed ruan_adreno_driver_new_user_client), which answers kIOReturnNotReady until gpu 18 has run.
// The USB `gpu` command prints the stage and counters (METAL row).
void native_adreno_accelerator_static_init(void) __asm__("__GLOBAL__sub_I_NativeAdrenoAccelerator.cpp") __attribute__((weak_import));
IOService *native_adreno_accelerator_allocate(void) __attribute__((weak_import));
unsigned native_adreno_accelerator_instance_size(void) __attribute__((weak_import));
IOUserClient *native_adreno_user_client_create(task_t, void *, UInt32, OSDictionary *) __attribute__((weak_import));
IOReturn ruan_adreno_driver_new_user_client(IOService *, task_t, void *, UInt32, OSDictionary *, IOUserClient **, unsigned)
    __attribute__((weak_import));
void boot_progress_stage(const char *s);
volatile uint32_t ruan_metal_stage = 0;
volatile int ruan_metal_status = -1;
volatile uint32_t ruan_metal_registered = 0;
volatile uint32_t native_adreno_metal_opens = 0;
volatile uint32_t native_adreno_metal_property_reads = 0;
char native_adreno_last_property[64] = {};
char native_adreno_last_client[64] = {};
uint32_t ruan_adreno_marks_seen[0x7000 / 32];
static IOService *boston_accelerator;

void native_adreno_note_property_read(const char *key) {
	native_adreno_metal_property_reads = native_adreno_metal_property_reads + 1;
	if (key) strlcpy(native_adreno_last_property, key, sizeof(native_adreno_last_property));
}

IOReturn native_adreno_new_user_client(IOService *provider, task_t owningTask, void *securityID, UInt32 type, OSDictionary *properties,
    IOUserClient **handler, unsigned limit) {
	if (handler) *handler = nullptr;
	native_adreno_metal_opens = native_adreno_metal_opens + 1;
	if (owningTask) {
		proc_t p = (proc_t)get_bsdtask_info(owningTask);
		if (p) proc_name(proc_pid(p), native_adreno_last_client, sizeof(native_adreno_last_client));
	}
	// Progress markers (open types 0x4147xxxx, xxxx < 0x7000) as a bitmap: the driver's own ring keeps only the newest 16.
	if ((type >> 16) == 0x4147u && (type & 0xffffu) && (type & 0xffffu) < 0x7000u) {
		const uint32_t v = type & 0xffffu;
		__atomic_fetch_or(&ruan_adreno_marks_seen[v >> 5], 1u << (v & 31), __ATOMIC_RELAXED);
	}
	if (&ruan_adreno_driver_new_user_client)
		return ruan_adreno_driver_new_user_client(provider, owningTask, securityID, type, properties, handler, limit);
	if (!handler || !&native_adreno_user_client_create) return kIOReturnUnsupported;
	IOUserClient *client = native_adreno_user_client_create(owningTask, securityID, type, properties);
	if (!client) return kIOReturnNoMemory;
	if (provider && !client->attach(provider)) {client->release(); return kIOReturnNotAttached;}
	if (provider && !client->start(provider)) {client->detach(provider); client->release(); return kIOReturnError;}
	*handler = client;
	return kIOReturnSuccess;
}

static void boston_gpu_publish_accelerator(void) {
	if (boston_accelerator) return;
	if (!&native_adreno_accelerator_static_init || !&native_adreno_accelerator_allocate || !&native_adreno_accelerator_instance_size) {
		ruan_metal_status = kIOReturnUnsupported;
		return;
	}
	ruan_metal_stage = 1;
	const int kext = OSKextLoadKextWithIdentifier("com.apple.iokit.IOGPUFamily");
	if (kext != kIOReturnSuccess && kext != kOSReturnSuccess) {ruan_metal_status = kext; return;}
	const OSSymbol *name = OSSymbol::withCString("IOAcceleratorES");
	const OSMetaClass *parent = name ? OSMetaClass::getMetaClassWithName(name) : nullptr;
	OSSafeReleaseNULL(name);
	if (!parent || parent->getClassSize() != 136) {ruan_metal_status = kIOReturnNotFound; return;}
	ruan_metal_stage = 2;
	void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
	if (!handle) {ruan_metal_status = kIOReturnNoResources; return;}
	native_adreno_accelerator_static_init();
	ruan_metal_status = OSMetaClass::postModLoad(handle);
	if (ruan_metal_status != kIOReturnSuccess && ruan_metal_status != kOSReturnSuccess) return;
	if (native_adreno_accelerator_instance_size() != 136) {ruan_metal_status = kIOReturnInvalid; return;}
	ruan_metal_stage = 3;
	IOService *accelerator = native_adreno_accelerator_allocate();
	if (!accelerator) {ruan_metal_status = kIOReturnNoMemory; return;}
	if (!accelerator->init()) {accelerator->release(); ruan_metal_status = kIOReturnError; return;}
	accelerator->setProperty("MetalPluginName", "NativeAdrenoMetal");
	accelerator->setProperty("MetalPluginClassName", "NativeAdrenoMetalDevice");
	// Every Metal client gets this accelerator's user client in place of the sandbox verdict (zzw-native-adreno-sandbox-grant.patch).
	accelerator->setProperty("NativeSandboxGrantProcess", "*");
	ruan_metal_stage = 4;
	if (!accelerator->attach(IOService::getPlatform())) {accelerator->release(); ruan_metal_status = kIOReturnNotAttached; return;}
	accelerator->registerService();
	boston_accelerator = accelerator;
	ruan_metal_registered = 1;
	ruan_metal_stage = 5;
	ruan_metal_status = kIOReturnSuccess;
}

void native_legacy_display_late_probe(void) {
	IOService *display = pendingLegacyDisplay;
	if (!display) {
		return native_legacy_verdict("no-pending-instance");
	}
	pendingLegacyDisplay = nullptr;
	native_legacy_surface_status = OSKextLoadKextWithIdentifier("com.apple.iokit.IOSurface");
	OSDictionary *matching = IOService::nameMatching("IOCoreSurfaceRoot");
	IOService *surface = matching ? IOService::waitForMatchingService(matching, 5000000000ULL) : nullptr;
	native_legacy_surface_found = surface != nullptr;
	OSSafeReleaseNULL(surface);
	OSSafeReleaseNULL(matching);
	PE_Video video = {};
	if (native_legacy_surface_status || !native_legacy_surface_found || !usable_console(&video)) {
		display->release();
		native_legacy_released = 1;
		return native_legacy_verdict("late-surface-or-console");
	}
	native_legacy_video_base = video.v_baseAddr;
	// The real firmware framebuffer as the nub's only memory: no invented panel timing, compatible or register.
	native_legacy_stage = 4;
	IOPlatformDevice *nub = new IOPlatformDevice;
	IOService *parent = IOService::getResourceService();
	IODeviceMemory *memory = IODeviceMemory::withRange(video.v_baseAddr, video.v_rowBytes * video.v_height);
	OSArray *ranges = OSArray::withCapacity(1);
	IORegistryEntry *arm_io = IORegistryEntry::fromPath("/arm-io", gIODTPlane);
	bool nubAttached = false, nubStarted = false, attached = false, started = false;
	if (nub && memory && ranges && parent && arm_io && nub->init()) {
		ranges->setObject(memory);
		nub->setDeviceMemory(ranges);
		nub->setName("NativeGOPFramebuffer");
		nubAttached = nub->attach(parent);
		nubStarted = nubAttached && nub->start(parent);
		// Phase 4: a display-subsystem node under the ADT's /arm-io, where the system looks for the display.
		const char type[] = "display-subsystem";
		OSData *data = OSData::withBytes(type, sizeof(type));
		if (nubStarted && data && nub->setProperty("device_type", data)) {
			nub->setName("gop-display", gIODTPlane);
			native_legacy_dt_attached = nub->attachToParent(arm_io, gIODTPlane);
		}
		OSSafeReleaseNULL(data);
		SInt32 score = 0;
		native_legacy_probe_match = native_legacy_dt_attached && display->probe(nub, &score) == display;
		attached = native_legacy_probe_match && display->attach(nub);
		if (attached) {
			native_legacy_stage = 5;
			started = display->start(nub);
			native_legacy_start_result = started;
		}
	}
	if (started) {
		native_legacy_stage = 10;
		OSSafeReleaseNULL(arm_io);
		// Buttons: the HID publisher (package/NativeHidInput.cpp + HidInputProbe.cpp, from dizi), started once the display is
		// up (offline-hid-input=1 offline-hid-home=1); package/UsbLink.cpp feeds it the hardware keys.
		extern void native_hid_input_probe(void);
		native_hid_input_probe();
		// boston: the Metal accelerator (IOAcceleratorES -> NativeAdrenoMetal); its opens answer "not ready" until gpu 18 has run.
		boston_gpu_publish_accelerator();
		return native_legacy_display_checkpoint();  // nub, memory and ranges stay owned by the registry
	}
	native_legacy_stage = 6;
	if (attached) display->detach(nub);
	if (native_legacy_dt_attached) nub->detachFromParent(arm_io, gIODTPlane);
	if (nubStarted) nub->stop(parent);
	if (nubAttached) nub->detach(parent);
	OSSafeReleaseNULL(ranges);
	OSSafeReleaseNULL(memory);
	OSSafeReleaseNULL(nub);
	OSSafeReleaseNULL(arm_io);
	display->release();
	native_legacy_released = 1;
	native_legacy_verdict(native_legacy_probe_match ? "attach-or-start" : nubStarted ? "probe" : "nub");
}
}
