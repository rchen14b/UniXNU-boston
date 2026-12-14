/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * BostonPartFile.h - whole files from an ext4 firmware partition of boston's UFS (bluetooth_a/_b, ...), read only and in place
 * through the UFS driver (native_ufs_part_find / native_ufs_part_read, weak imports), with the read-only Ext4Volume reader. Nothing
 * is installed and nothing is embedded in the boot image. Stateless: every call mounts the volume for itself and lets it go again,
 * so callers on different threads do not share a block cache.
 *
 * The partition access is AdspFirmware.c's (the coordinator's modem_a reader): whole 4096-byte blocks straight into the caller's
 * buffer, the ends of a range through a one-block cache.
 */
#ifndef BOSTON_PART_FILE_H
#define BOSTON_PART_FILE_H
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

/* Reads the whole regular file path (names separated by '/', e.g. "image/apbtfw11.tlv") of the ext4 volume in GPT partition
 * `partition` (e.g. "bluetooth_a"). On success *data is an IOMallocData buffer of exactly *size bytes (free it with
 * boston_part_file_free). Returns 0 or an errno: ENXIO (the UFS driver is missing or not ready, or no such partition), EFTYPE (not
 * an ext4 volume this reader handles, or not a regular file, or empty), EFBIG (larger than max_bytes), ENOENT (no such file), EIO
 * (a read failed or the volume is damaged), ENOMEM. */
int boston_part_file_read(const char *partition, const char *path, size_t max_bytes, uint8_t **data, size_t *size);
void boston_part_file_free(uint8_t *data, size_t size);
/* The names in directory path of that volume, space separated, as many as fit (for a log line); 0 or an errno as above. */
int boston_part_file_list(const char *partition, const char *path, char *out, size_t cap);

#ifdef __cplusplus
}
#endif
#endif
