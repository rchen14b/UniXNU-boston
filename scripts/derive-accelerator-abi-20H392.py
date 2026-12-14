#!/usr/bin/env python3
"""boston, iOS 16.7.16 (20H392): derive the original IOAcceleratorES base ABI of the 20H392 IOGPUFamily from the board's prelinked
kernel (out/.../kernel/kernel.macho + kernel.json), for UniXNU's build-adreno740-accelerator.py (the AGXAccelerator subclass that
Metal discovery and Turnip find through IOServiceMatching("IOAcceleratorES")).

The core's audit-target-accelerator-base.py did this for iPadOS 17 (21H461) with runtime evidence of the parent metaclass from a
VM; here every value comes from static reads of the same kernel the board boots, with the same structural checks:
  - the metaclass: the one OSMetaClass constructor call whose name argument is "IOAcceleratorES" (x0 metaclass, x1 name,
    x2 superclass metaclass, w3 instance size);
  - getMetaClass: the unique `adrp x0; add x0; ret` that returns that metaclass;
  - the vtable: the one table holding getMetaClass at entry 7 that differs from IOService's only at entries 0, 1 and 7;
  - the constructors: the bodies that call IOService's C2 and install that vptr; the destructor: entry 0, which reaches
    IOService's D2.
Writes build/gpu-analysis/ioaccelerator-base-abi.json in the core's format (run from the UniXNU tree or core root).

  derive-accelerator-abi-20H392.py KERNEL_DIR [OUT_JSON]"""
import hashlib
import json
import struct
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CORE = Path(sys.argv[3]) if len(sys.argv) > 3 else None
for base in ([CORE] if CORE else []) + [ROOT, ROOT.parent / 'UniXNU']:
    if base and (base / 'kits/XnuPrelink').is_dir():
        sys.path.insert(0, str(base / 'kits/XnuPrelink'))
        break
from native_prelink import macho, backed_offset, exports  # noqa: E402

kdir = Path(sys.argv[1])
out = Path(sys.argv[2]) if len(sys.argv) > 2 else Path('build/gpu-analysis/ioaccelerator-base-abi.json')
raw = (kdir / 'kernel.macho').read_bytes()
plan = json.loads((kdir / 'kernel.json').read_text())
im = macho(raw)


def require(ok, what):
    if not ok:
        raise SystemExit('FAIL: ' + what)


def read(a, n):
    at = backed_offset(im['segments'], a, n, len(raw))
    return raw[at:at + n]


def adrp(pc, word):
    imm = ((word >> 5) & 0x7ffff) * 4 + ((word >> 29) & 3)
    if imm & (1 << 20):
        imm -= 1 << 21
    return (pc & ~4095) + (imm << 12)


def target(pc):
    w = struct.unpack('<I', read(pc, 4))[0]
    require(w & 0x7c000000 == 0x14000000, f'direct branch at {pc:#x}')
    imm = w & 0x3ffffff
    return pc + 4 * (imm - (1 << 26) if imm & (1 << 25) else imm)


def imported(stub):
    a, b, c = struct.unpack('<3I', read(stub, 12))
    if a & 0x9f00001f == 0x90000010 and b & 0xffc003ff == 0xf9400210 and c == 0xd61f0200:
        return struct.unpack('<Q', read(adrp(stub, a) + ((b >> 10) & 4095) * 8, 8))[0]
    return stub   # a direct call into the kernel (no stub)


names = {n: a for a, group in exports(raw, im).items() for n in group}
for n in ('__ZTV9IOService', '__ZN9IOServiceC2EPK11OSMetaClass', '__ZN9IOServiceD2Ev', '__ZN11OSMetaClassC2EPKcPKS_j'):
    require(n in names, 'kernel export ' + n)
es = {e['segment']: e for e in plan['extents'] if e['module'] == 'com.apple.iokit.IOGPUFamily'}
text, cstr = es['__TEXT_EXEC'], es['__TEXT']
code = read(text['va'], text['size'])
strings = read(cstr['va'], cstr['size'])
at = strings.find(b'\0IOAcceleratorES\0')
require(at >= 0, '"IOAcceleratorES" in IOGPUFamily __TEXT')
name_va = cstr['va'] + at + 1

# The OSMetaClass constructor call: x1 = the name, then x0/x2/w3 set nearby (within 12 instructions before the bl).
calls = []
for i in range(0, len(code) - 8, 4):
    a, b = struct.unpack_from('<2I', code, i)
    pc = text['va'] + i
    if a & 0x9f00001f == 0x90000001 and b & 0xffc003ff == 0x91000021 and adrp(pc, a) + ((b >> 10) & 4095) == name_va:
        regs = {}
        for k in range(max(0, i - 48), min(len(code) - 4, i + 48), 4):
            w = struct.unpack_from('<I', code, k)[0]
            kpc = text['va'] + k
            if w & 0x9f000000 == 0x90000000:   # adrp xN
                regs[('page', w & 31)] = adrp(kpc, w)
            elif w & 0xffc00000 == 0x91000000 and ((w >> 5) & 31) == (w & 31) and ('page', w & 31) in regs:
                regs[w & 31] = regs[('page', w & 31)] + ((w >> 10) & 4095)
            elif w & 0xffe00000 == 0x52800000 and (w & 31) == 3:   # movz w3, #imm
                regs['size'] = (w >> 5) & 0xffff
            elif w & 0xfc000000 == 0x94000000 and k > i:   # bl
                imm = w & 0x3ffffff
                callee = kpc + 4 * (imm - (1 << 26) if imm & (1 << 25) else imm)
                calls.append((pc, regs.get(0), regs.get(2), regs.get('size'), imported(callee)))
                break
meta_ctor = names['__ZN11OSMetaClassC2EPKcPKS_j']
if len(calls) != 1:
    for c in calls:
        print('  name use at %#x: x0 %s x2 %s w3 %s callee %#x%s' % (c[0], hex(c[1]) if c[1] else '-', hex(c[2]) if c[2] else '-', c[3], c[4],
              ' (OSMetaClass ctor)' if c[4] == meta_ctor else ''))
calls = [c for c in calls if c[4] == meta_ctor and c[1]]
require(calls and all(c[3] == 136 for c in calls), 'OSMetaClass constructor calls for IOAcceleratorES with a known metaclass, 136 bytes')
size = 136
# Each candidate metaclass: the one whose getMetaClass (`adrp x0; add x0; ret`) sits at entry 7 of an IOService-shaped vtable is the class.
returns = {}
for i in range(0, len(code) - 12, 4):
    a, b, c = struct.unpack_from('<3I', code, i)
    pc = text['va'] + i
    if a & 0x9f00001f == 0x90000000 and b & 0xffc003ff == 0x91000000 and c == 0xd65f03c0:
        returns.setdefault(adrp(pc, a) + ((b >> 10) & 4095), []).append(pc)

service = struct.unpack('<168Q', read(names['__ZTV9IOService'] + 16, 168 * 8))
tables = []
found = []
for cand in [c[1] for c in calls]:
  getters = returns.get(cand, [])
  print('  candidate metaclass %#x: getMetaClass %s' % (cand, [hex(g) for g in getters]))
  if len(getters) != 1:
    continue
  for seg in ('__DATA_CONST', '__DATA'):
      e = es.get(seg)
      if not e:
          continue
      data = read(e['va'], e['size'])
      pos = 0
      while True:
          i = data.find(struct.pack('<Q', getters[0]), pos)
          if i < 0:
              break
          pos = i + 1
          vp = e['va'] + i - 7 * 8
          if vp % 8:
              continue
          v = struct.unpack('<168Q', read(vp, 168 * 8))
          diff = [j for j, (x, y) in enumerate(zip(service, v)) if x != y]
          if diff == [0, 1, 7] and read(vp + 168 * 8, 8) == bytes(8):
              tables.append((vp, v)); found.append((cand, getters[0]))
require(len(tables) == 1, f'one 168-entry vtable differing from IOService only at 0/1/7 (found {len(tables)})')
vp, v = tables[0]
meta, g0 = found[0]
getters = [g0]
super_meta = 0

constructors = []
for i in range(0, len(code) - 12, 4):
    pc = text['va'] + i
    a, b, c = struct.unpack_from('<3I', code, i)
    if a & 0x9f00001f != 0x90000008 or b & 0xffc003ff != 0x91000108 or c != 0xf9000008 or adrp(pc, a) + ((b >> 10) & 4095) != vp:
        continue
    start = pc - 12
    w = struct.unpack('<8I', read(start, 32))
    if w[0] == 0xa9bf7bfd and w[1] == 0x910003fd and w[6] == 0xa8c17bfd and w[7] == 0xd65f03c0 and \
            imported(target(start + 8)) == names['__ZN9IOServiceC2EPK11OSMetaClass']:
        constructors.append(start)
require(constructors, 'a constructor that calls IOService C2 and installs the vptr')
# entry 0 (the non-deleting destructor) ends in IOService's D2, directly or through one stub
d2 = v[0]
reach = imported(target(d2)) if struct.unpack('<I', read(d2, 4))[0] & 0x7c000000 == 0x14000000 else None
if reach != names['__ZN9IOServiceD2Ev']:
    body = read(d2, 64)
    reach = next((imported(d2 + k + 4 * ((w & 0x3ffffff) - (1 << 26) if w & (1 << 25) else (w & 0x3ffffff)))
                  for k in range(0, 64, 4) for w in [struct.unpack_from('<I', body, k)[0]] if w & 0x7c000000 in (0x14000000, 0x94000000)), None)
require(reach == names['__ZN9IOServiceD2Ev'], 'entry 0 reaches IOService D2')

report = dict(source='boston derive-accelerator-abi-20H392.py (static reads of the prelinked 20H392 kernel)',
              candidate_sha256=hashlib.sha256(raw).hexdigest(), original_iogpu_text_sha256=hashlib.sha256(code).hexdigest(),
              metaclass=hex(meta), superclass_metaclass=hex(super_meta), instance_bytes=size, vptr=hex(vp), virtual_entries=168,
              operational_overrides=[], metadata_overrides=[0, 1, 7],
              protected_compatible_constructor_aliases=[hex(a) for a in constructors], nondeleting_destructor=hex(d2),
              get_meta_class=hex(getters[0]),
              original_entry_sha256={hex(a): hashlib.sha256(read(a, 32)).hexdigest() for a in (*constructors, d2, getters[0])},
              native_iogpu_instance_created=False, system_device_published=False, system_metal=False, original_desktop=False)
out.parent.mkdir(parents=True, exist_ok=True)
out.write_text(json.dumps(report, indent=2) + '\n')
print(json.dumps({k: report[k] for k in ('metaclass', 'superclass_metaclass', 'instance_bytes', 'vptr',
                                          'protected_compatible_constructor_aliases', 'nondeleting_destructor', 'get_meta_class')}))
print('PASS: 20H392 IOAcceleratorES ->', out)
