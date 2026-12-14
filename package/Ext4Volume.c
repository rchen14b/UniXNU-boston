/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Ext4Volume.c - see Ext4Volume.h. Written from the ext4 on-disk format (the kernel's Documentation/filesystems/ext4 layout
 * description): superblock at byte 1024, group descriptors in the block after the first data block, inode tables, extent trees
 * (header magic 0xf30a), directory entries (inode, rec_len, name_len, file type, name). */
#include "Ext4Volume.h"
#include <string.h>

#define SB_OFFSET           1024u
#define SB_MAGIC            0xef53u
#define INCOMPAT_FILETYPE   0x2u
#define INCOMPAT_RECOVER    0x4u
#define INCOMPAT_META_BG    0x10u
#define INCOMPAT_EXTENTS    0x40u
#define INCOMPAT_64BIT      0x80u
#define INCOMPAT_MMP        0x100u
#define INCOMPAT_FLEX_BG    0x200u
#define INCOMPAT_CSUM_SEED  0x2000u
#define INCOMPAT_LARGEDIR   0x4000u
#define INCOMPAT_HANDLED    (INCOMPAT_FILETYPE | INCOMPAT_RECOVER | INCOMPAT_EXTENTS | INCOMPAT_64BIT | INCOMPAT_MMP | INCOMPAT_FLEX_BG | \
                             INCOMPAT_CSUM_SEED | INCOMPAT_LARGEDIR)
#define INODE_EXTENTS_FL    0x80000u
#define INODE_INLINE_FL     0x10000000u
#define S_IFMT_             0xf000u
#define S_IFDIR_            0x4000u
#define S_IFREG_            0x8000u
#define EXTENT_MAGIC        0xf30au
#define MAX_DEPTH           5u
#define ROOT_INODE          2u

static uint16_t le16(const uint8_t *p) {return (uint16_t)(p[0] | p[1] << 8);}
static uint32_t le32(const uint8_t *p) {return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;}
static int fits(uint64_t offset, uint64_t length, uint64_t size) {return offset <= size && length <= size - offset;}

static int vread(Ext4Volume *v, uint64_t offset, void *to, size_t length)
{
    if (!fits(offset, length, v->size)) return Ext4Damaged;
    return v->read(v->context, offset, to, length) ? Ext4ReadError : Ext4Ok;
}

static int read_block(Ext4Volume *v, uint64_t block, uint8_t *to)
{
    if (block >= v->blocks) return Ext4Damaged;
    return vread(v, block * v->block_bytes, to, v->block_bytes);
}

int ext4_mount(Ext4Volume *v, uint64_t size, Ext4Read read, void *context)
{
    uint8_t sb[512];
    if (!v || !read) return Ext4ReadError;
    memset(v, 0, sizeof *v);
    v->read = read; v->context = context; v->size = size;
    v->cached_block = UINT64_MAX;
    if (size < SB_OFFSET + sizeof sb) return Ext4NotExt4;
    if (vread(v, SB_OFFSET, sb, sizeof sb)) return Ext4ReadError;
    if (le16(sb + 56) != SB_MAGIC) return Ext4NotExt4;
    const uint32_t log_block = le32(sb + 24), incompat = le32(sb + 96);
    if (log_block > 2) return Ext4NotExt4;                     /* 1, 2 or 4 KiB blocks: the buffers hold 4 KiB */
    v->block_bytes = 1024u << log_block;
    if (incompat & ~INCOMPAT_HANDLED) return Ext4NotExt4;      /* inline data, encryption, meta_bg, compression, ... */
    const uint32_t rev = le32(sb + 76);
    v->inode_bytes = rev ? le16(sb + 88) : 128;
    if (v->inode_bytes < 128 || v->inode_bytes > v->block_bytes || (v->inode_bytes & (v->inode_bytes - 1))) return Ext4NotExt4;
    v->is64 = (incompat & INCOMPAT_64BIT) != 0;
    v->desc_bytes = v->is64 ? le16(sb + 254) : 32;
    if (v->desc_bytes < 32 || v->desc_bytes > v->block_bytes || (v->desc_bytes & (v->desc_bytes - 1))) return Ext4NotExt4;
    v->blocks = le32(sb + 4) | (v->is64 ? (uint64_t)le32(sb + 0x150) << 32 : 0);
    const uint32_t blocks_per_group = le32(sb + 32), first_data = le32(sb + 20);
    v->inodes_per_group = le32(sb + 40);
    if (!v->blocks || !blocks_per_group || !v->inodes_per_group || first_data >= v->blocks) return Ext4NotExt4;
    if (v->blocks * v->block_bytes > size) return Ext4Damaged;  /* the volume claims more than its partition */
    const uint64_t groups = (v->blocks - first_data + blocks_per_group - 1) / blocks_per_group;
    if (!groups || groups > 0x100000) return Ext4NotExt4;
    v->groups = (uint32_t)groups;
    v->gdt_offset = ((uint64_t)first_data + 1) * v->block_bytes;
    if (!fits(v->gdt_offset, (uint64_t)v->groups * v->desc_bytes, size)) return Ext4Damaged;
    return Ext4Ok;
}

/* The inode's mode, size, flags and extent root. */
static int read_inode(Ext4Volume *v, uint32_t inode, Ext4File *file)
{
    uint8_t desc[64], raw[128];
    if (!inode) return Ext4Damaged;
    const uint32_t group = (inode - 1) / v->inodes_per_group, index = (inode - 1) % v->inodes_per_group;
    if (group >= v->groups) return Ext4Damaged;
    int rc = vread(v, v->gdt_offset + (uint64_t)group * v->desc_bytes, desc, v->desc_bytes < sizeof desc ? v->desc_bytes : sizeof desc);
    if (rc) return rc;
    const uint64_t table = le32(desc + 8) | (v->is64 && v->desc_bytes >= 64 ? (uint64_t)le32(desc + 0x28) << 32 : 0);
    if (!table || table >= v->blocks) return Ext4Damaged;
    if ((rc = vread(v, table * v->block_bytes + (uint64_t)index * v->inode_bytes, raw, sizeof raw))) return rc;
    const uint16_t mode = le16(raw);
    memset(file, 0, sizeof *file);
    file->inode = inode;
    file->flags = le32(raw + 32);
    file->size = le32(raw + 4) | (uint64_t)le32(raw + 108) << 32;
    file->directory = (mode & S_IFMT_) == S_IFDIR_;
    if (!file->directory && (mode & S_IFMT_) != S_IFREG_) return Ext4NotFound;   /* links, devices: not followed */
    if (file->flags & INODE_INLINE_FL) return Ext4NotExt4;
    if (!(file->flags & INODE_EXTENTS_FL)) return Ext4NotExt4;                   /* indirect block maps: not handled */
    memcpy(file->extents, raw + 40, sizeof file->extents);
    return Ext4Ok;
}

/* Where logical block lblock of the file is: *physical (0 = a hole or an uninitialized extent: zeros) and how many blocks from there
 * on are contiguous (*run, at least 1). */
static int map_block(Ext4Volume *v, const Ext4File *file, uint64_t lblock, uint64_t *physical, uint64_t *run)
{
    const uint8_t *node = file->extents;
    uint32_t node_bytes = sizeof file->extents;
    for (uint32_t level = 0;; level++) {
        if (node_bytes < 12 || le16(node) != EXTENT_MAGIC) return Ext4Damaged;
        const uint32_t entries = le16(node + 2), depth = le16(node + 6);
        if (level > MAX_DEPTH || depth > MAX_DEPTH || 12 + (uint64_t)entries * 12 > node_bytes) return Ext4Damaged;
        if (depth == 0) {
            uint64_t next = UINT64_MAX;
            for (uint32_t i = 0; i < entries; i++) {
                const uint8_t *e = node + 12 + 12 * i;
                const uint32_t first = le32(e);
                uint32_t length = le16(e + 4);
                const int uninit = length > 32768;
                if (uninit) length -= 32768;
                const uint64_t start = (uint64_t)le16(e + 6) << 32 | le32(e + 8);
                if (lblock >= first && lblock < (uint64_t)first + length) {
                    const uint64_t within = lblock - first;
                    if (!uninit && (start + length > v->blocks)) return Ext4Damaged;
                    *physical = uninit ? 0 : start + within;
                    *run = length - within;
                    return Ext4Ok;
                }
                if (first > lblock && first < next) next = first;
            }
            *physical = 0;                                   /* a hole up to the next extent */
            *run = next == UINT64_MAX ? 1 : next - lblock;
            return Ext4Ok;
        }
        /* an index node: the last entry whose first block is <= lblock */
        const uint8_t *chosen = NULL;
        for (uint32_t i = 0; i < entries; i++) {
            const uint8_t *e = node + 12 + 12 * i;
            if (le32(e) <= lblock) chosen = e;
        }
        if (!chosen) {*physical = 0; *run = 1; return Ext4Ok;}
        const uint64_t child = (uint64_t)le16(chosen + 8) << 32 | le32(chosen + 4);
        int rc = read_block(v, child, v->node);
        if (rc) return rc;
        node = v->node;
        node_bytes = v->block_bytes;
    }
}

int ext4_read(Ext4Volume *v, const Ext4File *file, uint64_t offset, void *to, size_t length)
{
    uint8_t *out = to;
    if (!fits(offset, length, file->size)) return Ext4Range;
    while (length) {
        const uint64_t lblock = offset / v->block_bytes;
        const size_t within = (size_t)(offset % v->block_bytes);
        uint64_t physical = 0, run = 0;
        int rc = map_block(v, file, lblock, &physical, &run);
        if (rc) return rc;
        if (!within && length >= v->block_bytes) {           /* whole blocks straight into the caller's buffer */
            uint64_t blocks = length / v->block_bytes;
            if (blocks > run) blocks = run;
            if (blocks > 256) blocks = 256;
            const size_t bytes = (size_t)blocks * v->block_bytes;
            if (physical) {
                if (physical + blocks > v->blocks) return Ext4Damaged;
                if ((rc = vread(v, physical * v->block_bytes, out, bytes))) return rc;
            } else {
                memset(out, 0, bytes);
            }
            out += bytes; offset += bytes; length -= bytes;
            continue;
        }
        const size_t take = v->block_bytes - within < length ? v->block_bytes - within : length;
        if (!physical) {
            memset(out, 0, take);
        } else {
            if (v->cached_block != physical) {
                v->cached_block = UINT64_MAX;
                if ((rc = read_block(v, physical, v->block))) return rc;
                v->cached_block = physical;
            }
            memcpy(out, v->block + within, take);
        }
        out += take; offset += take; length -= take;
    }
    return Ext4Ok;
}

/* Calls visit for every entry of directory dir until it returns nonzero (that value is returned); 0 after the last entry. */
typedef int (*Visit)(void *context, uint32_t inode, uint8_t type, const char *name, uint32_t length);
static int walk_directory(Ext4Volume *v, const Ext4File *dir, Visit visit, void *context)
{
    if (!dir->directory) return Ext4NotDirectory;
    const uint64_t blocks = (dir->size + v->block_bytes - 1) / v->block_bytes;
    if (blocks > 1u << 20) return Ext4Damaged;
    for (uint64_t b = 0; b < blocks; b++) {
        uint64_t physical = 0, run = 0;
        int rc = map_block(v, dir, b, &physical, &run);
        if (rc) return rc;
        if (!physical) continue;
        v->cached_block = UINT64_MAX;
        if ((rc = read_block(v, physical, v->block))) return rc;
        v->cached_block = physical;
        for (uint32_t at = 0; at + 8 <= v->block_bytes;) {
            const uint8_t *e = v->block + at;
            const uint32_t inode = le32(e), rec_len = le16(e + 4), name_len = e[6];
            if (rec_len < 8 || (rec_len & 3) || at + rec_len > v->block_bytes || 8 + name_len > rec_len) break;   /* damaged block: next */
            if (inode && name_len) {
                const int r = visit(context, inode, e[7], (const char *)e + 8, name_len);
                if (r) return r;
            }
            at += rec_len;
        }
    }
    return 0;
}

struct find_context {const char *name; uint32_t length, inode;};
static int find_visit(void *context, uint32_t inode, uint8_t type, const char *name, uint32_t length)
{
    struct find_context *f = context;
    (void)type;
    if (length == f->length && !memcmp(name, f->name, length)) {f->inode = inode; return 1;}
    return 0;
}

int ext4_open(Ext4Volume *v, const char *path, Ext4File *file)
{
    int rc = read_inode(v, ROOT_INODE, file);
    if (rc) return rc;
    while (*path) {
        while (*path == '/') path++;
        if (!*path) break;
        const char *end = path;
        while (*end && *end != '/') end++;
        if (!file->directory) return Ext4NotDirectory;
        struct find_context f = {path, (uint32_t)(end - path), 0};
        rc = walk_directory(v, file, find_visit, &f);
        if (rc < 0) return rc;
        if (!f.inode) return Ext4NotFound;
        if ((rc = read_inode(v, f.inode, file))) return rc;
        path = end;
    }
    return Ext4Ok;
}

struct list_context {Ext4Volume *v; char *out; size_t cap, used;};
static int list_visit(void *context, uint32_t inode, uint8_t type, const char *name, uint32_t length)
{
    struct list_context *l = context;
    (void)inode;
    if ((length == 1 && name[0] == '.') || (length == 2 && name[0] == '.' && name[1] == '.')) return 0;
    const size_t need = length + (type == 2 ? 2 : 1);
    if (l->used + need + 1 > l->cap) return 1;
    memcpy(l->out + l->used, name, length);
    l->used += length;
    if (type == 2) l->out[l->used++] = '/';
    l->out[l->used++] = ' ';
    l->out[l->used] = 0;
    return 0;
}

int ext4_list(Ext4Volume *v, const char *path, char *out, size_t cap)
{
    Ext4File dir;
    if (!cap) return Ext4Range;
    out[0] = 0;
    int rc = ext4_open(v, path, &dir);
    if (rc) return rc;
    struct list_context l = {v, out, cap, 0};
    rc = walk_directory(v, &dir, list_visit, &l);
    return rc < 0 ? rc : Ext4Ok;
}
