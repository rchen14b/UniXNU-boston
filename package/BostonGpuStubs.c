// SPDX-License-Identifier: BSD-2-Clause-Patent
// boston: what package/RuanGpuPower.c links against but boston does not build yet. XNU's static link leaves no weak import
// undefined, so each one gets a weak definition here; a real one elsewhere in the kernel still wins.
//  - ruan_adreno_glue_run: UniXNU's Adreno740 driver on the A710 (gpu 17/18, package/RuanAdrenoGlue.cpp and
//    scripts/build-ruan-adreno.py). boston stops at the power-up stages (gpu 1..16) until those pass on the phone.
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "RuanAdrenoGlue.h"

__attribute__((weak)) int ruan_adreno_glue_run(unsigned stage, const struct ruan_adreno_glue_io *io, char *row, size_t row_bytes)
{
	(void)stage, (void)io;
	if (row && row_bytes) strlcpy(row, "glue not built on boston", row_bytes);
	return -1;
}

__attribute__((weak)) int ruan_adreno_zap_retry(unsigned mode, char *row, size_t row_bytes)
{
	(void)mode;
	if (row && row_bytes) strlcpy(row, "zap retry: glue not built", row_bytes);
	return -1;
}
