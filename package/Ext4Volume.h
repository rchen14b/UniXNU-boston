/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* A read-only ext4 volume over a byte read callback, the counterpart of FatVolume.h for phones whose firmware partitions are ext4
 * (boston: modem_a and bluetooth_a). Enough to find a file by path and read any range of it: the superblock, 32- or 64-byte group
 * descriptors, inodes, extent trees (any depth, uninitialized extents read as zeros) and directories (linear and hash-indexed ones,
 * read linearly; checksums are not verified). Files mapped by the old indirect blocks and volumes with inline data, encryption or
 * meta_bg are refused. The metadata is untrusted: block numbers are checked against the volume, depths and counts are bounded, so a
 * damaged volume gives an error, never a loop or a read outside the partition. No allocation: two block buffers live in the volume. */
#ifndef EXT4_VOLUME_H
#define EXT4_VOLUME_H
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
/* Reads length bytes at offset (from the partition start) into to; returns 0 on success. */
typedef int (*Ext4Read)(void *context, uint64_t offset, void *to, size_t length);
enum {
    Ext4Ok = 0,
    Ext4ReadError = -1,
    Ext4NotExt4 = -2,       /* no ext2/3/4 superblock, or features this reader does not handle */
    Ext4NotFound = -3,
    Ext4NotDirectory = -4,
    Ext4IsDirectory = -5,
    Ext4Damaged = -6,       /* metadata points outside the volume, or an extent tree is malformed */
    Ext4Range = -7,         /* the read goes past the end of the file */
};
typedef struct {
    Ext4Read read;
    void *context;
    uint64_t size;                      /* partition bytes */
    uint32_t block_bytes, inode_bytes, desc_bytes, inodes_per_group, groups;
    uint64_t blocks, gdt_offset;
    uint8_t is64;
    uint64_t cached_block;              /* in block[]; UINT64_MAX: nothing */
    uint8_t block[4096];                /* directory and partial data blocks */
    uint8_t node[4096];                 /* extent tree index/leaf blocks */
} Ext4Volume;
typedef struct {
    uint32_t inode, flags;
    uint64_t size;
    uint8_t directory;
    uint8_t extents[60];                /* i_block: the extent tree's root */
} Ext4File;
int ext4_mount(Ext4Volume *v, uint64_t size, Ext4Read read, void *context);
/* path: names separated by '/', matched exactly ("image/adsp.b00"). */
int ext4_open(Ext4Volume *v, const char *path, Ext4File *file);
int ext4_read(Ext4Volume *v, const Ext4File *file, uint64_t offset, void *to, size_t length);
/* The names in a directory, space separated (directories end in '/'), as many as fit in out. */
int ext4_list(Ext4Volume *v, const char *path, char *out, size_t cap);
#ifdef __cplusplus
}
#endif
#endif
