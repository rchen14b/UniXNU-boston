/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * BostonPartFile.c - see BostonPartFile.h. The partition reader (partitionRead and its one-block cache, the weak UFS imports) is
 * package/AdspFirmware.c's, copied so that file stays untouched; the mount is per call here.
 */
#include <sys/errno.h>
#include <sys/systm.h>
#include <string.h>
#include <IOKit/IOLib.h>
#include "Ext4Volume.h"
#include "BostonPartFile.h"

extern int native_ufs_part_find(const char *name, uint32_t *lun, uint64_t *first, uint64_t *blocks) __attribute__((weak_import));
extern int native_ufs_part_read(uint32_t lun, uint64_t lba, uint32_t blocks, void *dst) __attribute__((weak_import));

#define PART_BLOCK      4096u

struct part {
	uint32_t lun;
	uint64_t first, blocks;
	uint64_t cached;                /* the block in block[] (UINT64_MAX: none) */
	uint8_t block[PART_BLOCK];
};

/* Bytes of the partition: whole blocks straight into to, the ends of a range through the one-block cache. Ext4Volume never asks
 * for bytes past the size it was mounted with (blocks * 4096), so every LBA here is inside the partition. */
static int partition_read(void *context, uint64_t offset, void *to, size_t length)
{
	struct part *p = context;
	uint8_t *out = to;

	while (length) {
		const uint64_t lba = offset / PART_BLOCK;
		const size_t within = (size_t)(offset % PART_BLOCK);
		if (lba >= p->blocks) return EIO;
		if (!within && length >= PART_BLOCK) {
			uint64_t n = length / PART_BLOCK;
			if (n > 256) n = 256;
			if (n > p->blocks - lba) n = p->blocks - lba;
			if (!native_ufs_part_read(p->lun, p->first + lba, (uint32_t)n, out)) return EIO;
			out += (size_t)n * PART_BLOCK;
			offset += n * PART_BLOCK;
			length -= (size_t)n * PART_BLOCK;
			continue;
		}
		if (p->cached != lba) {
			p->cached = UINT64_MAX;     /* a failed read leaves no stale block behind */
			if (!native_ufs_part_read(p->lun, p->first + lba, 1, p->block)) return EIO;
			p->cached = lba;
		}
		const size_t take = PART_BLOCK - within < length ? PART_BLOCK - within : length;
		memcpy(out, p->block + within, take);
		out += take;
		offset += take;
		length -= take;
	}
	return 0;
}

static int ext4_errno(int rc)
{
	switch (rc) {
	case Ext4Ok: return 0;
	case Ext4NotFound: return ENOENT;   /* also a link or a device node: not followed */
	case Ext4NotDirectory: return ENOENT;
	case Ext4NotExt4: return EFTYPE;
	case Ext4IsDirectory: return EFTYPE;
	default: return EIO;                /* read error, damaged metadata, range */
	}
}

/* Finds and mounts partition; *p and *v are the caller's to free. */
static int part_mount(const char *partition, struct part **pp, Ext4Volume **vp)
{
	*pp = NULL;
	*vp = NULL;
	if (!partition || !native_ufs_part_find || !native_ufs_part_read) return ENXIO;
	struct part *p = IOMallocType(struct part);
	Ext4Volume *v = IOMallocType(Ext4Volume);
	if (!p || !v) {
		if (p) IOFreeType(p, struct part);
		if (v) IOFreeType(v, Ext4Volume);
		return ENOMEM;
	}
	*pp = p;
	*vp = v;
	p->cached = UINT64_MAX;
	if (!native_ufs_part_find(partition, &p->lun, &p->first, &p->blocks) || !p->blocks) return ENXIO;
	if (p->blocks > UINT64_MAX / PART_BLOCK) return EFTYPE;
	return ext4_errno(ext4_mount(v, p->blocks * PART_BLOCK, partition_read, p));
}

static void part_unmount(struct part *p, Ext4Volume *v)
{
	if (p) IOFreeType(p, struct part);
	if (v) IOFreeType(v, Ext4Volume);
}

int boston_part_file_read(const char *partition, const char *path, size_t max_bytes, uint8_t **data, size_t *size)
{
	struct part *p;
	Ext4Volume *v;
	Ext4File file;
	uint8_t *bytes = NULL;

	memset(&file, 0, sizeof(file));
	*data = NULL;
	*size = 0;
	if (!path) return ENOENT;
	int rc = part_mount(partition, &p, &v);
	if (!rc) rc = ext4_errno(ext4_open(v, path, &file));
	if (!rc && file.directory) rc = EFTYPE;
	if (!rc && !file.size) rc = EFTYPE;
	if (!rc && file.size > max_bytes) rc = EFBIG;
	if (!rc && !(bytes = IOMallocData((size_t)file.size))) rc = ENOMEM;
	if (!rc) rc = ext4_errno(ext4_read(v, &file, 0, bytes, (size_t)file.size));
	part_unmount(p, v);
	if (rc) {
		if (bytes) IOFreeData(bytes, (size_t)file.size);
		return rc;
	}
	*data = bytes;
	*size = (size_t)file.size;
	return 0;
}

void boston_part_file_free(uint8_t *data, size_t size)
{
	if (data) IOFreeData(data, size);
}

int boston_part_file_list(const char *partition, const char *path, char *out, size_t cap)
{
	struct part *p;
	Ext4Volume *v;

	if (!out || !cap) return EINVAL;
	out[0] = 0;
	int rc = part_mount(partition, &p, &v);
	if (!rc) rc = ext4_errno(ext4_list(v, path ? path : "", out, cap));
	part_unmount(p, v);
	return rc;
}
