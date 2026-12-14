// SPDX-License-Identifier: BSD-2-Clause-Patent
// boston: the A710 calls the per-frame GPU copy uses (package/LegacyDisplayProbe.cpp native_legacy_gpu_offer), all defined by
// package/RuanGpuPower.c. Weak imports in a UsbDebug*.h header, so scripts/build-usb-debug.py gives each one a weak stand-in when
// RuanGpuPower.c is left out (no .cache/gpu-fw): the offer then sees no GPU and every frame takes the CPU copy.
#ifndef BOSTON_USB_DEBUG_GPU_FRAME_H
#define BOSTON_USB_DEBUG_GPU_FRAME_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
int ruan_gpu_is_s5_ready(void) __attribute__((weak_import));
void ruan_gpu_survey(void) __attribute__((weak_import));   // boot-time run: ruan-gpu=<mode> (boston default 18: driver + zap + publish)
int ruan_gpu_run(unsigned mode, int (*trace)(void *, const char *), void *ctx) __attribute__((weak_import));
int ruan_gpu_stream0_map_page(uint32_t va_addr, uint64_t pa_addr, uint32_t bytes) __attribute__((weak_import));
void ruan_gpu_stream0_tlb_flush(void) __attribute__((weak_import));
int ruan_gpu_dma_blit_frame(uint32_t src_va, uint32_t dst_va, uint32_t total_dwords) __attribute__((weak_import));
int ruan_gpu_dma_blit_rows(uint32_t src_va, uint32_t src_stride, uint32_t dst_va, uint32_t dst_stride, uint32_t row_dwords,
    uint32_t rows) __attribute__((weak_import));
#ifdef __cplusplus
}
#endif
#endif
