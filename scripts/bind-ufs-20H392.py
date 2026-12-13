#!/usr/bin/env python3
"""vegas26: bind NativeUfsBlock's IOBlockStorageDevice imports to the original IOStorageFamily.

NativeUfsBlock (drivers/ShengUfs, vegas26 fork) subclasses IOBlockStorageDevice, which exists only in the
binary IOStorageFamily kext of the target kernelcache. UniXNU's build-virtio-mmio-bindings.py binds
NativeVirtioBlock and NativeRamBlock from its qualified interface audit; this board has no audit, so the
same addresses are recovered directly from the kernelcache the prelinker uses:

  gMetaClass   x0 of IOStorageFamily's OSMetaClass::OSMetaClass(this, "IOBlockStorageDevice", ...) call
  vtable       the slot array whose getMetaClass entry returns that gMetaClass
  C2 / D2      the functions that store that vtable and call IOService::IOService(meta) / ~IOService()
  methods      the compiled subclass's own vtable gives each inherited method's slot

Each address is the original kernelcache's minus XnuPrelink's fixed slide (-0x1000000). The archive is
rewritten as NativeUfs.o + original-bindings.o, as the upstream bindings step does. Run from the tree root
after component:ShengUfs.
"""
import json
import os
import re
import struct
import subprocess
import sys
from pathlib import Path

ROOT = Path.cwd()
sys.path.insert(0, str(ROOT / 'kits/XnuPrelink'))
sys.path.insert(0, str(ROOT / 'scripts'))
import native_prelink as np                     # noqa: E402
from kernel_target import TRIPLE                 # noqa: E402

SLIDE = -0x1000000
CLASS = 'NativeUfsBlock'
BASE = 'IOBlockStorageDevice'
OUT = ROOT / 'build/sheng-ufs'


def fail(message):
    raise SystemExit('bind-ufs-20H392: ' + message)


def kernelcache_path():
    # tree = out/<device>/<os>/<config>/tree; the prelink input is out/ipsw/<build>/kernelcache.decompressed. With more than
    # one OS build under out/ipsw (21H461 and 20H392), the one of the selected OS profile ([ipsw] build, which unixnu build
    # kernel exports as UNIXNU_IPSW_BUILD) is taken.
    out = ROOT.resolve().parents[3]
    build = os.environ.get('UNIXNU_IPSW_BUILD')
    if build:
        found = [path for path in [out / 'ipsw' / build / 'kernelcache.decompressed'] if path.is_file()]
    else:
        found = sorted(out.glob('ipsw/*/kernelcache.decompressed'))
    if len(found) != 1:
        fail(f'expected one original kernelcache under out/ipsw (build {build or "any"}), found {len(found)}')
    return found[0]


# ---------------------------------------------------------------- compiled subclasses: slot -> symbol
# NativeUfsBlock always; NativeRamBlock too when component:RamBlock ran first (build/ram-block/NativeRamBlock.o). Both subclass
# IOBlockStorageDevice and are linked statically into one kernel, so one bindings object (in libShengUfs.a) answers the union of
# their imports; a second copy in libRamBlock.a would be a duplicate definition.
mangled_base = str(len(BASE)) + BASE


def subclass(path, cls):
    obj = path.read_bytes()
    oimg = np.macho(obj)
    symoff = next(at for cmd, at, size in oimg['commands'] if cmd == 2)
    sy, count, st, _ = struct.unpack_from('<4I', obj, symoff + 8)
    symbols = []
    for i in range(count):
        ix, kind, _, _, value = struct.unpack_from('<IBBHQ', obj, sy + i * 16)
        symbols.append((obj[st + ix:obj.index(b'\0', st + ix)].decode(), value, kind))
    mangled = str(len(cls)) + cls
    vtable_sym = next((v for name, v, k in symbols if name == '__ZTV' + mangled), None)
    if vtable_sym is None:
        fail(f'{path.name} has no {cls} vtable')
    relocations = {}
    for segment in oimg['segments']:
        for section in segment['sections']:
            if section['va'] <= vtable_sym < section['va'] + section['size']:
                ro, rc = struct.unpack_from('<II', obj, section['command_offset'] + 56)
                for i in range(rc):
                    address, word = struct.unpack_from('<II', obj, ro + i * 8)
                    if word >> 27 & 1 and word >> 28 == 0 and word >> 25 & 3 == 3:
                        relocations[section['va'] + address] = symbols[word & 0xffffff][0]
    slots = []
    while vtable_sym + 16 + len(slots) * 8 in relocations:
        slots.append(relocations[vtable_sym + 16 + len(slots) * 8])
    undefined = {name for name, value, kind in symbols if kind == 1 and mangled_base in name}
    return slots, undefined, mangled


slots, undefined_set, mangled_class = subclass(OUT / 'NativeUfs.o', CLASS)
getmeta = slots.index('__ZNK' + mangled_class + '12getMetaClassEv')
slot_of = {name: index for index, name in enumerate(slots) if mangled_base in name}
RAM_OBJECT = ROOT / 'build/ram-block/NativeRamBlock.o'
ram_imports = 0
if RAM_OBJECT.is_file():
    ram_slots, ram_undefined, _ = subclass(RAM_OBJECT, 'NativeRamBlock')
    if len(ram_slots) != len(slots):
        fail(f'NativeRamBlock has {len(ram_slots)} vtable slots, NativeUfsBlock {len(slots)}')
    for index, name in enumerate(ram_slots):
        if mangled_base in name:
            if slot_of.get(name, index) != index:
                fail(f'{name} sits in different slots')
            slot_of[name] = index
    ram_imports = len(ram_undefined)
    undefined_set |= ram_undefined
undefined = sorted(undefined_set)

# ---------------------------------------------------------------- original kernelcache
kc_path = kernelcache_path()
kc = kc_path.read_bytes()
img = np.macho(kc)
segments = img['segments']


def to_off(va, length=4):
    for s in segments:
        if s['va'] <= va and va + length <= s['va'] + s['filesize']:
            return s['fileoff'] + va - s['va']
    return None


def q(va):
    off = to_off(va, 8)
    return None if off is None else struct.unpack_from('<Q', kc, off)[0]


exports = np.exports(kc, img)
by_name = {n: a for a, names in exports.items() for n in names}
OSMETA_C2 = by_name['__ZN11OSMetaClassC2EPKcPKS_j']
SERVICE_C2 = by_name['__ZN9IOServiceC2EPK11OSMetaClass']
SERVICE_D2 = by_name['__ZN9IOServiceD2Ev']

# IOStorageFamily's text from __PRELINK_INFO and its own Mach-O header.
info_seg = next(s for s in segments if s['name'] == '__PRELINK_INFO')
blob = kc[info_seg['fileoff']:info_seg['fileoff'] + info_seg['filesize']]
blob = blob[:blob.index(b'\0')] if b'\0' in blob else blob
plist = np.unserialize_xml(blob)
kexts = plist['_PrelinkInfoDictionary'] if isinstance(plist, dict) else plist
kext = next(k for k in kexts if k.get('CFBundleIdentifier') == 'com.apple.iokit.IOStorageFamily')
header = kext['_PrelinkExecutableLoadAddr']
kimg = np.macho(kc, to_off(header))
ktext = next(s for s in kimg['segments'] if s['name'] == '__TEXT_EXEC')
kdata = [s for s in kimg['segments'] if s['name'] in ('__DATA_CONST', '__DATA')]
string_off = kc.find(b'\0' + BASE.encode() + b'\0', to_off(header)) + 1
string_va = next(s['va'] + string_off - s['fileoff'] for s in segments
                 if s['fileoff'] <= string_off < s['fileoff'] + s['filesize'])


def decode(word, pc):
    """(kind, rd, value) for adrp/add/b/bl/str/ret, else None."""
    if (word & 0x9F000000) == 0x90000000:
        imm = ((((word >> 5) & 0x7FFFF) << 2) | ((word >> 29) & 3)) << 12
        if imm & (1 << 32):
            imm -= 1 << 33
        return ('adrp', word & 31, (pc & ~0xFFF) + imm)
    if (word & 0xFF800000) == 0x91000000:
        return ('add', word & 31, ((word >> 5) & 31, (word >> 10) & 0xFFF))
    if (word & 0xFC000000) in (0x94000000, 0x14000000):
        imm = word & 0x3FFFFFF
        if imm & (1 << 25):
            imm -= 1 << 26
        return ('bl' if word >> 31 else 'b', None, pc + imm * 4)
    if (word & 0xFFC00000) == 0xF9000000:          # str xT, [xN, #imm]
        return ('str', word & 31, ((word >> 5) & 31, ((word >> 10) & 0xFFF) * 8))
    if word == 0xD65F03C0:
        return ('ret', None, None)
    if (word & 0xFFE0FFE0) == 0xAA0003E0:          # mov xd, xm (orr xd, xzr, xm)
        return ('mov', word & 31, (word >> 16) & 31)
    return None


_stubs = {}


def through_stub(target):
    """Kext calls into the kernel go through `adrp x16; ldr x16, [x16, #o]; br x16` GOT stubs."""
    if target in _stubs:
        return _stubs[target]
    result = target
    off = to_off(target, 12)
    if off is not None:
        w0, w1, w2 = struct.unpack_from('<3I', kc, off)
        if (w0 & 0x9F00001F) == 0x90000010 and (w1 & 0xFFC003FF) == 0xF9400210 and w2 == 0xD61F0200:
            page = decode(w0, target)[2]
            slot = page + ((w1 >> 10) & 0xFFF) * 8
            value = q(slot)
            if value is not None:
                result = value
    _stubs[target] = result
    return result


start = to_off(ktext['va'])
code = kc[start:start + ktext['filesize']]
regs = {}
gmeta = None
ctor_stores, dtor_stores = [], []    # (function-local pc, stored value)
last_store = None
for i in range(0, len(code) - 4, 4):
    pc = ktext['va'] + i
    d = decode(struct.unpack_from('<I', code, i)[0], pc)
    if d is None:
        continue
    kind, rd, value = d
    if kind == 'adrp':
        regs[rd] = value
    elif kind == 'add':
        rn, imm = value
        regs[rd] = regs[rn] + imm if regs.get(rn) is not None else None
    elif kind == 'mov':
        regs[rd] = regs.get(value)
    elif kind == 'str' and value[1] == 0 and regs.get(rd) is not None:
        last_store = (pc, regs[rd])
        if ctor_stores and ctor_stores[-1][1] is None and pc - ctor_stores[-1][0] < 48:
            ctor_stores[-1] = (ctor_stores[-1][0], regs[rd], ctor_stores[-1][2])
    elif kind in ('bl', 'b'):
        value = through_stub(value)
        if value == OSMETA_C2 and regs.get(1) == string_va:
            gmeta = regs.get(0)
        if value == SERVICE_C2:
            ctor_stores.append((pc, None, regs.get(1)))
        if value == SERVICE_D2 and last_store and pc - last_store[0] < 48:
            dtor_stores.append((pc, last_store[1]))
        regs = {}
    elif kind == 'ret':
        regs = {}
if gmeta is None:
    fail('IOBlockStorageDevice OSMetaClass registration not found')


def returns_address(function):
    """True if function is `adrp x0; add x0; ret` producing gMetaClass."""
    if function is None or to_off(function) is None:
        return False
    vals = {}
    for k in range(4):
        word = struct.unpack_from('<I', kc, to_off(function) + 4 * k)[0]
        d = decode(word, function + 4 * k)
        if d is None:
            return False
        if d[0] == 'adrp':
            vals[d[1]] = d[2]
        elif d[0] == 'add':
            vals[d[1]] = vals.get(d[2][0], 0) + d[2][1]
        elif d[0] == 'ret':
            return vals.get(0) == gmeta
    return False


slot_arrays = {store for _, store, _ in ctor_stores if store} | {store for _, store in dtor_stores}
matches = [a for a in slot_arrays if returns_address(q(a + 8 * getmeta))]
if len(matches) != 1:
    fail(f'expected one IOBlockStorageDevice vtable, found {len(matches)}')
slots_va = matches[0]
vtable_va = slots_va - 16
c2_sites = [pc for pc, store, x1 in ctor_stores if store == slots_va and x1 is None]
d2_sites = [pc for pc, store in dtor_stores if store == slots_va]
if len(c2_sites) != 1 or len(d2_sites) != 1:
    fail(f'constructor/destructor ambiguity: C2 {len(c2_sites)} D2 {len(d2_sites)}')


def function_start(pc):
    """First instruction after the previous ret, unconditional b or brk (these functions are short and straight-line)."""
    off = to_off(pc)
    for back in range(4, 1024, 4):
        word = struct.unpack_from('<I', kc, off - back)[0]
        if word == 0xD65F03C0 or (word & 0xFC000000) == 0x14000000 or (word & 0xFFE0001F) == 0xD4200000:
            first = pc - back + 4
            while struct.unpack_from('<I', kc, to_off(first))[0] in (0xD503201F, 0):   # nop / padding
                first += 4
            return first
    fail(f'no function boundary before {pc:#x}')


def words(va, n=6):
    return ' '.join(f'{struct.unpack_from("<I", kc, to_off(va) + 4 * k)[0]:08x}' for k in range(n))


original = {
    '__ZN' + mangled_base + '10gMetaClassE': gmeta,
    '__ZTV' + mangled_base: vtable_va,
    '__ZN' + mangled_base + 'C2EPK11OSMetaClass': function_start(c2_sites[0]),
    '__ZN' + mangled_base + 'D2Ev': function_start(d2_sites[0]),
}
for name, index in sorted(slot_of.items(), key=lambda item: item[1]):
    if name in undefined:
        target = q(slots_va + 8 * index)
        if target is None or to_off(target) is None or not (ktext['va'] <= target < ktext['va'] + ktext['size']):
            fail(f'slot {index} ({name}) does not point into IOStorageFamily text: {target}')
        original[name] = target
missing = [name for name in undefined if name not in original]
if missing:
    fail('unresolved imports: ' + ', '.join(missing))

bindings = {name: value + SLIDE for name, value in original.items() if name in undefined}
assembly = OUT / 'original-bindings.S'
assembly.write_text(''.join(f'.globl {name}\n.set {name}, {value:#x}\n' for name, value in sorted(bindings.items())))
subprocess.run(['xcrun', 'clang', '-target', TRIPLE, '-Werror', '-Wno-incompatible-sysroot', '-c', str(assembly),
                '-o', str(OUT / 'original-bindings.o')], check=True)
archive = OUT / 'libShengUfs.a'
archive.unlink(missing_ok=True)
subprocess.run(['xcrun', 'ar', 'rcs', str(archive), str(OUT / 'NativeUfs.o'), str(OUT / 'original-bindings.o')], check=True)
report = dict(kernelcache=str(kc_path), slide=SLIDE, gmetaclass=hex(gmeta), vtable=hex(vtable_va), subclass_slots=len(slots),
              getmetaclass_slot=getmeta, bindings={n: hex(v) for n, v in sorted(bindings.items())},
              original={n: hex(v) for n, v in sorted(original.items())},
              c2_words=words(original['__ZN' + mangled_base + 'C2EPK11OSMetaClass']),
              d2_words=words(original['__ZN' + mangled_base + 'D2Ev']))
(OUT / 'ufs-bindings.json').write_text(json.dumps(report, indent=2) + '\n')
print(f'bind-ufs-20H392: {len(bindings)} IOBlockStorageDevice imports bound (vtable {vtable_va + SLIDE:#x}, '
      f'{len(slots)} subclass slots, NativeRamBlock imports {ram_imports})')
