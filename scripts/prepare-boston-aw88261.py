#!/usr/bin/env python3
"""Generate the speaker amplifiers' "Music" profiles for the kernel build from boston's own Awinic configuration file.

    prepare-boston-aw88261.py [--acf PATH] [--out DIR]

Reads aw882xx_acf.bin (default .cache/firmware/aw882xx_acf.bin of the device repository: copy it there from the phone's vendor
partition, /vendor/firmware/aw882xx_acf.bin) and writes DIR/BostonAwProfile.h (default .cache/boston-audio/) for
package/BostonAudioReach.c: for each of the two AW88261s (the file's device 0 = aw_dev_0 = I2C 0x35, the earpiece; device 1 =
aw_dev_1 = 0x34, the bottom speaker) the (register, value) list of its "Music" profile. The file is Motorola's (vendor firmware): the
header is generated, never committed (.cache/ is ignored), as scripts/make-gpu-fw-header.py does for the GPU firmware. Without the
header the kernel builds anyway and `audio tone` says the profile is missing.

The ACF layout (Awinic's "ACF" container; the field facts from Linux sound/soc/codecs/aw88395/aw88395_lib.c, GPL, and HakiOS's
drivers/board/speaker.c acf_profiles, APSL-2.0: facts only): header with the entry table's size, count and offset at 0x34/0x38/0x3c;
an entry has the chip name at +4 (16 bytes), the device at +20, the profile id at +26, the data type at +28 (4 = registers, 10 = the
monitor), the block's length at +32 and offset at +36, the profile name at +44; a register block has its checksum (the byte sum of
what follows it) at +0, the data length at +0x10, register and value widths at +0x20/+0x24 (2 and 2) and the count at +0x3c, then
count (register, value) pairs of little-endian 16-bit words.
"""
import argparse
import hashlib
import struct
import sys
from pathlib import Path

DEVICE = Path(__file__).resolve().parents[1]
ACF_DEFAULT = DEVICE / '.cache/firmware/aw882xx_acf.bin'
OUT_DEFAULT = DEVICE / '.cache/boston-audio'
CHIP, PROFILE, REGISTERS, BLOCK_HEADER = b'aw88261', 'Music', 4, 0x3c
# What boston's file had when this was written (Motorola's 2936-byte aw882xx_acf.bin); another file is accepted if it parses and passes
# every check below, and the script says so.
KNOWN = {'811b3e60199af25ab6fc57933e2c32dbd2b9cef36b3e6fffff03509d9f1f1a25'}


def fail(why):
    sys.exit('prepare-boston-aw88261: ' + why)


def le32(data, at):
    return struct.unpack_from('<I', data, at)[0]


def music_profiles(data):
    if len(data) < 0x50 or len(data) > 0x100000:
        fail(f'{len(data)} bytes: not an Awinic ACF')
    entry_size, entries, at = le32(data, 0x34), le32(data, 0x38), le32(data, 0x3c)
    if not entries or entries > 64 or entry_size % entries or entry_size // entries < 0x30 or at + entry_size > len(data):
        fail(f'entry table ({entries} entries, {entry_size} bytes at {at:#x}) is not of the shape known')
    one = entry_size // entries
    found = {}
    for e in range(entries):
        entry = data[at + e * one: at + (e + 1) * one]
        chip = entry[4:20].split(b'\0')[0]
        device = struct.unpack_from('<H', entry, 20)[0]
        kind, length, offset = struct.unpack_from('<III', entry, 28)
        name = entry[44:76].split(b'\0')[0].decode('ascii', 'replace') if one >= 76 else ''
        if chip != CHIP or kind != REGISTERS or name != PROFILE:
            continue
        if offset + length > len(data) or length < BLOCK_HEADER + 4:
            fail(f'entry {e} (device {device}) does not fit in the file')
        block = data[offset:offset + length]
        data_length, count = le32(block, 0x10), le32(block, BLOCK_HEADER)
        if BLOCK_HEADER + data_length > length or data_length != 4 + 4 * count or not count or count > 64:
            fail(f'device {device}: {data_length} bytes for {count} registers')
        if le32(block, 0x20) != 2 or le32(block, 0x24) != 2:
            fail(f'device {device}: not 16-bit registers and values')
        if sum(block[4:BLOCK_HEADER + data_length]) != le32(block, 0):
            fail(f'device {device}: checksum mismatch')
        pairs = [struct.unpack_from('<HH', block, BLOCK_HEADER + 4 + 4 * i) for i in range(count)]
        regs = [r for r, _ in pairs]
        if any(r == 0x00 or r >= 0x70 for r in regs) or len(set(regs)) != len(regs):
            fail(f'device {device}: writes the reset or fuse registers, or one register twice')
        for need in (0x04, 0x05, 0x08):
            if need not in regs:
                fail(f'device {device}: no register {need:#04x}')
        volume = dict(pairs)[0x05] & 0x3ff
        if ((volume >> 6) * 48 + (volume & 0x3f)) >= 720:
            fail(f'device {device}: the Music level is at mute')
        if device in found:
            fail(f'device {device}: two Music profiles')
        found[device] = pairs
    if sorted(found) != [0, 1]:
        fail(f'Music profiles for devices {sorted(found)}, expected 0 and 1')
    if len(found[0]) != len(found[1]) or [r for r, _ in found[0]] != [r for r, _ in found[1]]:
        fail('the two devices\' Music profiles list different registers')
    return found


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--acf', type=Path, default=ACF_DEFAULT)
    parser.add_argument('--out', type=Path, default=OUT_DEFAULT)
    args = parser.parse_args()
    if not args.acf.is_file():
        fail(f'{args.acf} is missing: copy /vendor/firmware/aw882xx_acf.bin of the phone there')
    data = args.acf.read_bytes()
    digest = hashlib.sha256(data).hexdigest()
    found = music_profiles(data)
    count = len(found[0])
    rows = []
    for device in (0, 1):
        where = '0x35, the earpiece (aw_dev_0, sound-channel 0)' if device == 0 else '0x34, the bottom speaker (aw_dev_1, sound-channel 1)'
        rows.append(f'    {{   /* device {device}: {where} */\n' +
                    '\n'.join('        ' + ' '.join(f'{{0x{r:02x}, 0x{v:04x}}},' for r, v in found[device][i:i + 8])
                              for i in range(0, count, 8)) + '\n    },')
    text = (f'/* From aw882xx_acf.bin (Motorola, vendor firmware: never commit), sha256 {digest}. Generated by\n'
            f' * scripts/prepare-boston-aw88261.py for package/BostonAudioReach.c: the "Music" profile of each AW88261, indexed by the\n'
            f' * file\'s device number (0: I2C 0x35, 1: I2C 0x34), as (register, value) pairs in the file\'s order. */\n'
            '#include <stdint.h>\n'
            f'#define BOSTON_AW_PROFILE_SOURCE "aw882xx_acf.bin sha256 {digest[:16]}"\n'
            f'#define BOSTON_AW_MUSIC_COUNT {count}u\n'
            f'static const uint16_t boston_aw_music[2][{count}][2] = {{\n' + '\n'.join(rows) + '\n};\n')
    args.out.mkdir(parents=True, exist_ok=True)
    out = args.out / 'BostonAwProfile.h'
    out.write_text(text)
    vols = {d: dict(found[d])[0x05] for d in (0, 1)}
    print(f'{out}: Music profile, {count} registers per device; 0x05 {vols[0]:#06x}/{vols[1]:#06x}, 0x06 '
          f'{dict(found[0])[0x06]:#06x}/{dict(found[1])[0x06]:#06x}; sha256 {digest}'
          + ('' if digest in KNOWN else ' (not the file this was written against: checked, accepted)'))


if __name__ == '__main__':
    main()
