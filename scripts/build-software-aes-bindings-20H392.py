#!/usr/bin/env python3
"""vegas26 / iOS 16.7.16 (20H392): bind SoftwareAES's NativeAES to the original IOAESAccelerator of the 20H392 kernelcache.

The arm64 profile's build-software-aes-bindings.py has no audit JSON on this board and falls back to
scripts/data/native-aes-original-bindings.S, whose absolute addresses belong to the 21H461 kernelcache. On any other
kernelcache they point into unrelated code (NX769J on 16.5: undefined instruction in the constructor call). This step
measures the same symbol set from the 20H392 kernelcache instead (method adapted from NX769J scripts/scan-prelink-aes.py):

  dispatch table  the IOAESAccelerator vtable in com.apple.iokit.IOCryptoAcceleratorFamily __DATA_CONST whose kernel-export
                  slots (IOService methods, named by the compiled NativeAES.o vtable) equal the kernel's exports and whose
                  last 13 slots point into the kext's own code
  gMetaClass      the adrp/add target of its getMetaClass slot; confirmed by the static initializer that names
                  "IOAESAccelerator" next to it with instance size 0x120 (SoftwareAES OriginalAESABI.h static_assert)
  C2              the protected constructor that stores the table's address point (one or two identical copies)
  D2              the one-instruction tail call four bytes before D1 (slot 0), reaching the same parent as D1
  methods         every slot that is neither a kernel export nor overridden is bound by its IOAESAccelerator name

Each address is moved by the profile's prelink slide (-0x1000000). The symbol set must equal the recorded 21H461 one
(scripts/data/native-aes-original-bindings.S), so the archive answers exactly the imports NativeAES.o has. Writes
build/software-aes/{original-bindings.S, original-bindings.o, libSoftwareAES.a, bindings.json}. Run from the tree root as a
[kernel] archives step after component:SoftwareAES (which compiles NativeAES.o).
"""
import hashlib
import json
import os
import struct
import subprocess
import sys
from pathlib import Path

ROOT = Path.cwd()
sys.path.insert(0, str(ROOT / 'kits/XnuPrelink'))
sys.path.insert(0, str(ROOT / 'scripts'))
import native_prelink as np                     # noqa: E402
from kernel_target import TRIPLE                 # noqa: E402

BUILD = '20H392'
KERNELCACHE_SHA256 = '2ec297bac95bcba01046fd0148e97e7e5885c05a6c18827f39f534ba375c1221'
SLIDE = -0x1000000
KEXT = 'com.apple.iokit.IOCryptoAcceleratorFamily'
CLASS = 'IOAESAccelerator'
MANGLED = '16' + CLASS
LOCAL = '9NativeAES'
INSTANCE_SIZE = 0x120
OUT = ROOT / 'build/software-aes'


def fail(message):
    raise SystemExit('build-software-aes-bindings-20H392: ' + message)


def kernelcache():
    if os.environ.get('UNIXNU_IPSW_BUILD', BUILD) != BUILD:
        fail(f'this step binds the {BUILD} kernelcache; the selected OS profile is {os.environ["UNIXNU_IPSW_BUILD"]}')
    path = ROOT.resolve().parents[3] / 'ipsw' / BUILD / 'kernelcache.decompressed'
    if not path.is_file():
        fail(f'{path} missing; run unixnu build kernel once (it extracts the kernelcache from the IPSW)')
    data = path.read_bytes()
    if hashlib.sha256(data).hexdigest() != KERNELCACHE_SHA256:
        fail(f'{path} is not the qualified {BUILD} kernelcache')
    return path, data


def vtable_names(path):
    obj = path.read_bytes()
    image = np.macho(obj)
    symtab = next(at for command, at, _ in image['commands'] if command == 2)
    symoff, count, stroff, _ = struct.unpack_from('<4I', obj, symtab + 8)
    symbols = []
    for index in range(count):
        name_at, _, _, _, value = struct.unpack_from('<IBBHQ', obj, symoff + index * 16)
        symbols.append((obj[stroff + name_at:obj.index(b'\0', stroff + name_at)].decode(), value))
    vtable = next((value for name, value in symbols if name == '__ZTV' + LOCAL), None)
    if vtable is None:
        fail(f'{path} does not define the NativeAES vtable')
    relocations = {}
    for segment in image['segments']:
        for section in segment['sections']:
            if section['va'] <= vtable < section['va'] + section['size']:
                reloff, relcount = struct.unpack_from('<II', obj, section['command_offset'] + 56)
                for index in range(relcount):
                    address, word = struct.unpack_from('<II', obj, reloff + index * 8)
                    if word >> 27 & 1 and word >> 28 == 0 and word >> 25 & 3 == 3:
                        relocations[section['va'] + address] = symbols[word & 0xFFFFFF][0]
    names = []
    while vtable + 16 + len(names) * 8 in relocations:
        names.append(relocations[vtable + 16 + len(names) * 8])
    if len(names) < 100 or not names[0].endswith('D1Ev'):
        fail('the compiled NativeAES vtable does not look like an IOService subclass')
    return names, obj


def page_target(address, adrp, add):
    immediate = ((adrp >> 5 & 0x7ffff) << 2) | (adrp >> 29 & 3)
    if immediate & 0x100000:
        immediate -= 0x200000
    return (address & ~4095) + immediate * 4096 + (add >> 10 & 4095)


def main():
    kc_path, fat = kernelcache()
    parent = np.macho(fat)
    info = next(s for s in parent['segments'] if s['name'] == '__PRELINK_INFO')
    at = np.backed_offset(parent['segments'], info['va'], info['filesize'], len(fat))
    entries = {e.get('CFBundleIdentifier'): e for e in np.unserialize_xml(fat[at:at + info['filesize']])['_PrelinkInfoDictionary']}
    if KEXT not in entries:
        fail(f'{KEXT} is not in the kernelcache')
    base = int(entries[KEXT]['_PrelinkExecutableLoadAddr'])

    def read(address, length):
        offset = np.backed_offset(parent['segments'], address, length, len(fat))
        return fat[offset:offset + length]

    kext = np.macho(fat, np.backed_offset(parent['segments'], base, 64, len(fat)))
    segments = {segment['name']: segment for segment in kext['segments'] if segment['size']}
    text, const, data = segments['__TEXT_EXEC'], segments['__DATA_CONST'], segments['__DATA']

    names, obj = vtable_names(OUT / 'NativeAES.o')
    slots = len(names)
    export_at = {}
    for address, exported in np.exports(fat, parent).items():
        for name in exported:
            export_at.setdefault(name, address)
    checks = [index for index, name in enumerate(names) if name in export_at]
    if len(checks) < slots // 4:
        fail(f'only {len(checks)} of {slots} slot names are kernel exports')

    blob = read(const['va'], const['size'])
    found = []
    for offset in range(0, len(blob) - (slots + 2) * 8 + 1, 8):
        if blob[offset:offset + 16] != bytes(16):
            continue
        pointers = struct.unpack_from('<' + 'Q' * slots, blob, offset + 16)
        if all(pointers[index] == export_at[names[index]] for index in checks):
            found.append((const['va'] + offset, pointers))
    # The parent IOCryptoAccelerator table overrides nothing past the IOService slots; IOAESAccelerator's own do.
    tail = [c for c in found if all(text['va'] <= c[1][i] < text['va'] + text['size'] for i in range(slots - 13, slots))]
    if len(tail) != 1:
        fail(f'found {len(tail)} {CLASS} dispatch tables in {KEXT} (of {len(found)} candidates); expected exactly 1')
    table, pointers = tail[0]

    getter = next(index for index, name in enumerate(names) if 'getMetaClass' in name)
    adrp, add, ret = struct.unpack('<3I', read(pointers[getter], 12))
    if not (adrp & 0x9f00001f == 0x90000000 and add & 0xffc003ff == 0x91000000 and ret == 0xd65f03c0):
        fail('the getMetaClass slot is not a metaclass getter')
    metaclass = page_target(pointers[getter], adrp, add)
    if not data['va'] <= metaclass < data['va'] + data['size']:
        fail(f'the metaclass {metaclass:#x} is outside the kext __DATA')

    code = read(text['va'], text['size'])
    words = struct.unpack('<' + 'I' * (len(code) // 4), code)
    sizes = []
    for index in range(len(words) - 8):
        if words[index] & 0x9f00001f != 0x90000000 or (words[index + 1] >> 22) != 0x244:
            continue
        if page_target(text['va'] + index * 4, words[index], words[index + 1]) != metaclass:
            continue
        name, size = None, None
        for near in range(max(0, index - 10), min(len(words) - 1, index + 11)):
            word = words[near]
            if word & 0x9f00001f == 0x90000001 and (words[near + 1] >> 22) == 0x244:
                try:
                    name = read(page_target(text['va'] + near * 4, word, words[near + 1]), 32).split(b'\0')[0]
                except ValueError:
                    pass
            if word & 0xffe0001f == 0x52800003:
                size = word >> 5 & 0xffff
        if name == CLASS.encode():
            sizes.append(size)
    if not sizes or set(sizes) != {INSTANCE_SIZE}:
        fail(f'{CLASS} is not confirmed at instance size {INSTANCE_SIZE:#x}: {sizes}')

    address_point = table + 16
    constructors = []
    for index in range(len(words) - 8):
        form = words[index:index + 8]
        if (form[:2] != (0xa9bf7bfd, 0x910003fd) or form[2] & 0xfc000000 != 0x94000000 or
                form[3] & 0x9f00001f != 0x90000008 or form[4] & 0xffc003ff != 0x91000108 or
                form[5:] != (0xf9000008, 0xa8c17bfd, 0xd65f03c0)):
            continue
        if page_target(text['va'] + (index + 3) * 4, form[3], form[4]) == address_point:
            constructors.append(text['va'] + index * 4)
    if not constructors or len(constructors) > 2:
        fail(f'found {len(constructors)} protected constructors')
    if len(constructors) == 2:
        for left, right in zip(struct.unpack('<8I', read(constructors[0], 32)), struct.unpack('<8I', read(constructors[1], 32))):
            if left != right and left & 0xfc000000 != 0x94000000:
                fail('the two protected constructors differ beyond their relative call')

    def tail_call(address):
        word = struct.unpack('<I', read(address, 4))[0]
        if word & 0xfc000000 != 0x14000000:
            fail(f'{address:#x} is not a one-instruction destructor')
        delta = word & 0x3ffffff
        return address + (delta - (1 << 26) if delta & (1 << 25) else delta) * 4
    if tail_call(pointers[0] - 4) != tail_call(pointers[0]):
        fail('D1 and D2 do not reach the same parent destructor')

    bindings = {f'__ZN{MANGLED}10gMetaClassE': metaclass, f'__ZN{MANGLED}C2EPK11OSMetaClass': constructors[0],
                f'__ZN{MANGLED}D2Ev': pointers[0] - 4}
    for index, name in enumerate(names):
        if name in export_at:
            continue
        own = name.replace(LOCAL, MANGLED)
        if MANGLED not in own:
            fail(f'slot {index} ({name}) is neither a kernel export nor this class')
        bindings[own] = pointers[index]
    recorded = ROOT / 'scripts/data/native-aes-original-bindings.S'
    expected = {line.split()[1].rstrip(',') for line in recorded.read_text().splitlines() if line.startswith('.set')}
    if set(bindings) != expected:
        fail(f'symbol set differs: missing {sorted(expected - set(bindings))}, extra {sorted(set(bindings) - expected)}')

    OUT.mkdir(parents=True, exist_ok=True)
    lines = [f'// {CLASS} in {KEXT}, measured by build-software-aes-bindings-20H392.py from the {BUILD} kernelcache',
             f'// (sha256 {KERNELCACHE_SHA256}), moved by the prelink slide {SLIDE:#x}.']
    for name, value in sorted(bindings.items()):
        lines += [f'.globl {name}', f'.set {name}, {(value + SLIDE) & ((1 << 64) - 1):#x}']
    source = OUT / 'original-bindings.S'
    source.write_text('\n'.join(lines) + '\n')
    subprocess.run(['xcrun', 'clang', '-target', TRIPLE, '-Werror', '-Wno-incompatible-sysroot', '-c', source,
                    '-o', OUT / 'original-bindings.o'], check=True)
    archive = OUT / 'libSoftwareAES.a'
    archive.unlink(missing_ok=True)
    subprocess.run(['xcrun', 'ar', 'rcs', archive, OUT / 'NativeAES.o', OUT / 'original-bindings.o'], check=True)
    (OUT / 'bindings.json').write_text(json.dumps(dict(
        build=BUILD, kernelcache=str(kc_path), kernelcache_sha256=KERNELCACHE_SHA256, slide=hex(SLIDE),
        table=hex(table), metaclass=hex(metaclass), protected_constructors=[hex(c) for c in constructors],
        instance_size=hex(INSTANCE_SIZE), compiled_subclass_slots=slots, compiled_subclass_sha256=hashlib.sha256(obj).hexdigest(),
        bindings={name: hex((value + SLIDE) & ((1 << 64) - 1)) for name, value in sorted(bindings.items())},
        original_instructions_modified=False), indent=2) + '\n')
    print(f'PASS: {len(bindings)} native AES bindings measured from {BUILD}: table {table:#x}, metaclass {metaclass:#x}, '
          f'constructor {constructors[0]:#x} (original VAs; bound at slide {SLIDE:#x})')


if __name__ == '__main__':
    main()
