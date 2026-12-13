#!/usr/bin/env python3
"""vegas26, iOS 16.7.16 (20H392, XNU 8796): bind the owned GOP backend (UniXNU GopFramebuffer NativeLegacyDisplay.cpp with
package/gopfb-*.patch, then package/gopfb8796-*.patch) to the unchanged original IOMobileFramebufferLegacy of the 20H392
kernelcache, and the HID publisher (package/NativeHidInput.cpp) to its original IOHIDDevice; archive both with
package/LegacyDisplayProbe.cpp and package/HidInputProbe.cpp as build/native-legacy-display/libNativeLegacyDisplay.late.a, which
build-xnu-4k-baseline.sh force-loads with CONFIG_XNU_NATIVE_LEGACY_DISPLAY=y.

The 20H392 sibling of scripts/build-gop-legacy-display.py (21H461). The class ABI was derived for the same kernelcache by
wh1stl3/UniXNU-nuwa (scripts/derive-nuwa-display-abi.py, package/nuwa-display-abi.json) and every value used here was re-read
from this board's prelinked kernel (collection slide -0x1000000) on 2026-12-12:
  - IOMobileFramebufferLegacy: vptr 0xfffffff005def8e0, 338 slots, pure [211,212,242,243,292,293,321,322,329], instance 0x1660,
    metaclass 0xfffffff006a45540, C2 0xfffffff004c0bbbc, D2 0xfffffff004c0bc08.
  - 21H461 -> 20H392 slots: 184/188 same, supportedFrameInfo 213 -> 212 (three arguments: the selector-74 caller at
    0xfffffff004bfec58 passes w1, &count, key), getDisplayDimensions 249 -> 246, startHardware 288 -> 274, kickSwapQueue 290 -> 276,
    completeCurrentSwap 295 -> 281, validateSwap 296 -> 282, getRefreshAttributes 301 -> 287, collectCompletionReports 337 -> 321,
    cancelSwapsAfterTimeout 345 -> 329 (called through +0xa48 right after "CommandWake didn't happen even after 5 seconds ...
    cancelling swaps" at 0xfffffff004c11980; nuwa guarded it as a leaf, which is what panicked on the ruan port), applyStateRequest
    354 -> 336.
  - fields: width/height 5208/5212, swap current/head/tail 4872/4880/4888, request links 2408/2416, vsync clients 4992, state
    5236/5240, request surfaces 2184 (masks, rects, options, dims unchanged).
  - IOSurface getters (IOSurface of 20H392: width/height/stride/allocation are 32-bit fields).
  - vsync sender 0xfffffff004c1b838 and setDisplayRefreshProperties 0xfffffff004c23610 (nuwa left both unbound).
  - IOHIDDevice: vptr 0xfffffff005cbe2d0, 207 slots, pure [180], metaclass 0xfffffff006a128e0, C2/D2 0xfffffff004726b9c/bbc.
    IOHIDEventService::dispatchEvent stays slot 198 and IOHIDEvent's 37 slots are unchanged (the NativeHidInput edge wrapper's).
"""
import hashlib
import json
import os
import shutil
import struct
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'build/native-legacy-display'
OUT.mkdir(parents=True, exist_ok=True)
sys.path.insert(0, str(ROOT / 'kits/XnuPrelink'))
from native_prelink import macho, backed_offset, exports  # noqa: E402

SLOTS = 338
PURE = [211, 212, 242, 243, 292, 293, 321, 322, 329]
LEGACY_VPTR = 0xfffffff005def8e0
FAMILY_TEXT_SHA = '03e4c4d80e4f9c78d4ad03366cd3f1d5894d054ae53cdf06b1a43c81a2eab1cd'


def llvm_tool(name):
    """llvm-objcopy / llvm-ar: PATH first, then Homebrew's llvm (not on PATH by default on this Mac)."""
    found = shutil.which(name)
    if found:
        return found
    for prefix in ('/opt/homebrew/opt/llvm/bin', '/usr/local/opt/llvm/bin'):
        if Path(prefix, name).is_file():
            return str(Path(prefix, name))
    raise SystemExit(name + ' not found (brew install llvm)')


def run(cmd, **kw):
    return subprocess.check_output([str(x) for x in cmd], timeout=300, **kw)


def require(value, message):
    if not value:
        raise SystemExit(message)


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def write_synced(path, text):
    with path.open('w') as stream:
        stream.write(text)
        stream.flush()
        os.fsync(stream.fileno())


packages = sorted(ROOT.glob('kits/*/LegacyDisplayProbe.cpp'))
require(len(packages) == 1, 'Expected one device package with LegacyDisplayProbe.cpp')
PROBE_SOURCE = packages[0]

# The reference candidate is this board's previous prelinked 20H392 kernel (out/.../kernel): the original families are prelinked
# unchanged in every build; the family's instruction hash is checked before anything is read from it.
prelink = ROOT / 'build/xnu-prelink'
prelink.mkdir(parents=True, exist_ok=True)
for suffix in ('.macho', '.json'):
    source = ROOT.parent / 'kernel' / ('kernel' + suffix)
    require(source.is_file(), 'No previous kernel to serve as the reference candidate: ' + str(source))
    shutil.copyfile(source, prelink / ('native-owner-mobile-graphics-candidate' + suffix))
candidate = prelink / 'native-owner-mobile-graphics-candidate.macho'
original = candidate.read_bytes()
original_image = macho(original)
plan = json.loads(candidate.with_suffix('.json').read_text())
names = {name: address for address, group in exports(original, original_image).items() for name in group}


def read(address, length):
    at = backed_offset(original_image['segments'], address, length, len(original))
    return original[at:at + length]


def q(address):
    return struct.unpack('<Q', read(address, 8))[0]


def module_text(module, sha256):
    require(plan['original_executable_sha256'][module] == sha256, 'Exact original ' + module)
    text = next(e for e in plan['extents'] if e['module'] == module and e['segment'] == '__TEXT_EXEC')
    require(hashlib.sha256(read(text['va'], text['size'])).hexdigest() == sha256, 'Original instructions unchanged: ' + module)
    return text


module_text('com.apple.iokit.IOMobileGraphicsFamily', FAMILY_TEXT_SHA)
pure_target = names['___cxa_pure_virtual']
methods = [q(LEGACY_VPTR + 8 * i) for i in range(SLOTS)]
require(q(LEGACY_VPTR + 8 * SLOTS) == 0 and all(methods), 'Exact original 338-slot Legacy vtable')
require([i for i, a in enumerate(methods) if a == pure_target] == PURE, 'Exact original abstract Legacy slots')
pure = PURE

# Opaque ABI storage for the exact original class (20H392 offsets, see the docstring).
header = '''// SPDX-License-Identifier: BSD-2-Clause-Patent
// Generated by scripts/build-gop-legacy-display-20H392.py. Do not edit.
#pragma once
#include <IOKit/IOService.h>
#include <libkern/libkern.h>
struct OriginalLegacySwapRequest;
struct OriginalLegacyStateRequest;
class IOMobileFramebufferLegacy : public IOService {
 OSDeclareAbstractStructors(IOMobileFramebufferLegacy)
 unsigned char originalPrivate[0x1660-sizeof(IOService)];
public:
 void installBootDimensions(uint32_t width,uint32_t height) {
  *reinterpret_cast<uint32_t *>(reinterpret_cast<unsigned char *>(this)+5208)=width;
  *reinterpret_cast<uint32_t *>(reinterpret_cast<unsigned char *>(this)+5212)=height;
 }
 const OriginalLegacySwapRequest *pendingSwapRequest() const {
  const OriginalLegacySwapRequest *request=nullptr;
  memcpy(&request,reinterpret_cast<const unsigned char *>(this)+4880,sizeof(request));return request;
 }
 bool activateOnlyPendingSwap(const OriginalLegacySwapRequest *request) {
  auto self=reinterpret_cast<unsigned char *>(this);
  auto bytes=reinterpret_cast<const unsigned char *>(request);
  const void *current=nullptr,*head=nullptr,*tail=nullptr,*next=nullptr,*previous=nullptr;
  memcpy(&current,self+4872,8);memcpy(&head,self+4880,8);memcpy(&tail,self+4888,8);
  if(!request || current || head!=request)return false;
  memcpy(&next,bytes+2408,8);memcpy(&previous,bytes+2416,8);
  if(previous!=self+4880)return false;
  if(next) {
   const void *link=self+4880;
   memcpy(const_cast<unsigned char *>(reinterpret_cast<const unsigned char *>(next))+2416,&link,8);
  } else if(tail!=bytes+2408)return false;
  memcpy(self+4872,&request,8);
  if(next) {memcpy(self+4880,&next,8);}
  else {const void *empty=nullptr,*emptyTail=self+4880;memcpy(self+4880,&empty,8);memcpy(self+4888,&emptyTail,8);}
  return true;
 }
 void free() override;
 bool init(OSDictionary *properties=nullptr) override;
 IOReturn setProperties(OSObject *) override;
 void systemWillShutdown(IOOptionBits) override;
 IOService *probe(IOService *,SInt32 *) override;
 bool start(IOService *) override;
 void stop(IOService *) override;
 IOWorkLoop *getWorkLoop() const override;
 IOReturn newUserClient(task_t,void *,UInt32,IOUserClient **) override;
 IOReturn setPowerState(unsigned long,IOService *) override;
'''
NAMED = {184: ' virtual bool isMainDisplay();\n', 188: ' virtual IOReturn getDotPitch(uint32_t *);\n',
         212: ' virtual IOReturn supportedFrameInfo(uint32_t,uint32_t *,char *)=0;\n',
         246: ' virtual void getDisplayDimensions(uint32_t *,uint32_t *);\n', 276: ' virtual void kickSwapQueue();\n',
         282: ' virtual bool validateSwap(const OriginalLegacySwapRequest *);\n', 281: ' virtual void completeCurrentSwap();\n',
         321: ' virtual IOReturn collectCompletionReports(uint32_t,void *,uint32_t *,uint32_t)=0;\n',
         274: ' virtual bool startHardware();\n', 287: ' virtual bool getRefreshAttributes(uint64_t *,bool);\n',
         336: ' virtual int applyStateRequest(OriginalLegacyStateRequest *,bool);\n',
         # 21H461 slot 345 (dizi): the abstract boolean the family calls when a swap-wait gives up after 5 s.
         329: ' virtual bool cancelSwapsAfterTimeout()=0;\n'}
for i in range(168, SLOTS):
    header += NAMED.get(i) or (f' virtual __attribute__((noreturn)) void opaque{i}()=0;\n' if i in pure else
                               f' virtual __attribute__((deprecated("Unclassified ABI: never call from source"))) void opaque{i}();\n')
header += '};\nstatic_assert(sizeof(IOMobileFramebufferLegacy)==0x1660,"Actual original instance extent");\n'
header += ('enum : unsigned {kRequestSurfaces = 2184, kRequestMasks = 792, kRequestRect0 = 17,\n'
           '                  kRequestRect1 = 81, kRequestOptions = 804, kRequestDims = 816};\n')
header += '#define NATIVE_LEGACY_LEAVES(LEAF) ' + ' '.join('LEAF(%d)' % i for i in pure if i not in (212, 321, 329)) + '\n'
header += ('enum : unsigned {kLegacyStateRequested = 5236, kLegacyStatePowered = 5240};\n'
           '// Slot 336 reads the first 17 bytes; 28 is the size this port chose (alignment), not an original ABI fact.\n'
           'struct OriginalLegacyStateRequest {\n'
           '  uint32_t skipRequested, requested, skipPowered, powered;\n'
           '  uint8_t changed, pad[11];\n'
           '};\n'
           'static_assert(sizeof(OriginalLegacyStateRequest) == 28, "the size this port chose");\n')
header += ('enum : unsigned {kLegacyVsyncClients = 4992,\n'
           '                 kRequestBytes = 2416 + sizeof(void *)};\n'
           'struct OriginalLegacySwapRequest { unsigned char bytes[kRequestBytes]; };\n'
           'static_assert(sizeof(OriginalLegacySwapRequest) >= kRequestSurfaces + 32, "covers the highest offset read");\n')
write_synced(OUT / 'OriginalLegacyFramebufferABI.h', header)

# The kernel's C++ recipe (the IOPlatformExpert compile record), for the owned backend and the board half alike.
record = json.loads((ROOT / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT/IOPlatformExpert.cpo.json')
                    .read_text().strip().rstrip(','))


def compile_cxx(source, obj):
    # From a local copy, so a concurrent edit of the source cannot be half-read by the compiler.
    # Same basename: clang names the static initializer after it (__GLOBAL__sub_I_<file>), which the probe calls.
    staged = OUT / 'staged' / Path(source).name
    staged.parent.mkdir(exist_ok=True)
    shutil.copyfile(source, staged)
    require(sha(staged) == sha(source), f'{source} changed while it was copied; rerun the build')
    command, suppressions, arguments, i = [], [], record['arguments'], 0
    while i < len(arguments):
        value = arguments[i]
        if value == record['file']:
            command.append(str(staged))
        elif value == '-o':
            command += ['-o', str(obj)]
            i += 1
        elif value == '-Xclang' and arguments[i + 1].startswith('-W'):
            i += 1
        elif value.startswith('-Wno-'):
            suppressions.append(value)
        elif not value.startswith(('-W', '-DXNU_BOOT_PROGRESS=')):
            command.append(value)
        i += 1
    # The display backend handles slot 329 (cancelSwapsAfterTimeout) instead of panicking.
    if Path(source).name == 'NativeLegacyDisplay.cpp':
        command += ['-DNATIVE_LEGACY_CANCEL_SWAPS=1']
    command += ['-mgeneral-regs-only', '-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter',
                '-Wno-unnecessary-virtual-specifier', '-Wno-c99-designator', '-Wno-reorder-init-list',
                '-Wno-deprecated-enum-enum-conversion', '-Wno-missing-designated-field-initializers',
                '-I', str(record['directory']), '-I', str(ROOT / '.cache/xnu-work/osfmk'), '-I', str(OUT),
                '-I', str(Path(source).resolve().parent), *suppressions]
    run(command, cwd=record['directory'])
    return obj


# The ported fixes (package/gopfb-*.patch, as on iPadOS), then the 20H392 ABI deltas (package/gopfb8796-*.patch), into a staged copy.
GOPFB = OUT / 'GopFramebuffer'
shutil.rmtree(GOPFB, ignore_errors=True)
shutil.copytree(ROOT / 'drivers/GopFramebuffer', GOPFB, ignore=shutil.ignore_patterns('.git', 'Test'))
GOPFB_PATCHES = sorted(PROBE_SOURCE.parent.glob('gopfb-*.patch')) + sorted(PROBE_SOURCE.parent.glob('gopfb8796-*.patch'))
for patch in GOPFB_PATCHES:
    run(['patch', '-p1', '--forward', '--no-backup-if-mismatch', '-d', GOPFB, '-i', patch.resolve()])
obj = compile_cxx(GOPFB / 'NativeLegacyDisplay.cpp', OUT / 'NativeLegacyDisplay.o')


def symbols_of(raw, image):
    symbol_table = next(p for c, p, _ in image['commands'] if c == 2)
    symbols_at, count, strings, _ = struct.unpack_from('<4I', raw, symbol_table + 8)
    result = []
    for i in range(count):
        index, kind, section, _, address = struct.unpack_from('<IBBHQ', raw, symbols_at + i * 16)
        result.append((raw[strings + index:raw.index(b'\0', strings + index)].decode(), address, kind))
    return result


def compiled_vtable(raw, image, symbols, vtable_name, count):
    vtable = next(address for name, address, _ in symbols if name == vtable_name)
    relocations = {}
    for segment in image['segments']:
        for section in segment['sections']:
            if section['va'] <= vtable < section['va'] + section['size']:
                relocation_offset, relocation_count = struct.unpack_from('<2I', raw, section['command_offset'] + 56)
                for i in range(relocation_count):
                    offset, bits = struct.unpack_from('<2I', raw, relocation_offset + i * 8)
                    if bits >> 27 & 1 and bits >> 28 == 0 and bits >> 25 & 3 == 3:
                        relocations[section['va'] + offset] = symbols[bits & 0xffffff][0]
    entries = [relocations.get(vtable + 16 + i * 8) for i in range(count)]
    require(all(entries) and vtable + 16 + count * 8 not in relocations, f'Exact owned {count}-entry vtable {vtable_name}')
    return entries


# The owned vtable in slot order: every one of the 338 entries must be a real relocation.
raw = obj.read_bytes()
image = macho(raw)
symbols = symbols_of(raw, image)
compiled = compiled_vtable(raw, image, symbols, '__ZTV19NativeLegacyDisplay', SLOTS)

bindings = {
    '__ZN25IOMobileFramebufferLegacyC2EPK11OSMetaClass': 0xfffffff004c0bbbc,
    '__ZN25IOMobileFramebufferLegacyD2Ev': 0xfffffff004c0bc08,
    '__ZN25IOMobileFramebufferLegacy10gMetaClassE': 0xfffffff006a45540,
    '__ZTV25IOMobileFramebufferLegacy': LEGACY_VPTR - 16,
}
# Own Legacy-range overrides: the named slots above (184 isMainDisplay, 188 getDotPitch, 274 startHardware, 276 kickSwapQueue,
# 282 validateSwap, 287 getRefreshAttributes) and the pure slots (the three implemented, the rest guarded leaves).
OWNED_LEGACY = [184, 188, 274, 276, 282, 287]
owned, native = [], []
for i, name in enumerate(compiled):
    expected = methods[i]
    if name.startswith(('__ZN19NativeLegacyDisplay', '__ZNK19NativeLegacyDisplay')):
        owned.append(i)
        require(i < 168 or i in OWNED_LEGACY or i in pure, f'Only qualified own methods and guarded leaves override (slot {i})')
    elif '25IOMobileFramebufferLegacy' in name:
        require(i not in pure, 'No unresolved original abstract backend target')
        bindings[name] = expected
    else:
        require(i < 168 and names.get(name) == expected, 'Actual inherited native base symbol ' + str(i))
        native.append(i)
require([i for i in owned if i >= 168] == sorted(OWNED_LEGACY + pure), 'Exact owned Legacy method set')
undefined = {name for name, _, kind in symbols if kind == 1 and 'IOMobileFramebufferLegacy' in name}
require(undefined == set(bindings), 'All and only actual original-class imports qualified')

# Original IOSurface getters (ldr <field>; ret), the targets of the family's own stubs (20H392 IOSurface).
for name, address, field, wide in [
        ('descriptor', 0xfffffff004a4e724, 56, True), ('width', 0xfffffff004a4e7f4, 144, False),
        ('height', 0xfffffff004a4e7fc, 148, False), ('stride', 0xfffffff004a4e80c, 152, False),
        ('allocation', 0xfffffff004a4e834, 172, False), ('format', 0xfffffff004a4e7e4, 164, False),
        ('planes', 0xfffffff004a4e82c, 176, False)]:
    expected = (0xf9400000 if wide else 0xb9400000) | ((field // (8 if wide else 4)) << 10)
    require(read(address, 8) == struct.pack('<2I', expected, 0xd65f03c0), 'Exact original surface getter ' + name)
    bindings['_native_legacy_surface_stride_raw' if name == 'stride' else '_native_legacy_surface_' + name] = address

# Vsync sender: (display, timestamp, continuous time, interval), the +4992 client queue, six words sent drop-allowed.
require(read(0xfffffff004c1b838, 16) == bytes.fromhex('ff0302d1fd7b07a9fdc30191a0831ff8') and
        read(0xfffffff004c1b948, 4) == bytes.fromhex('08c149f9') and
        read(0xfffffff004c1b974, 16) == bytes.fromhex('e2230091c300805224008052368aff97'),
        'Original vsync sender, its +4992 queue and six-word drop-allowed async send')
bindings['_native_legacy_vsync_notify'] = 0xfffffff004c1b838
require(methods[287] == 0xfffffff004c234b4 and read(0xfffffff004c234c0, 8) == bytes.fromhex('888888d28888a0f2'),
        'Original slot-287 refresh words with the 1/60 s minimum')
require(read(0xfffffff004c23610, 16) == bytes.fromhex('ff0302d1fd7b07a9fdc30191a0031ff8') and
        read(0xfffffff004c236a8, 8) == bytes.fromhex('080040f9087d44f9'),
        'Original setDisplayRefreshProperties publishing IOMFBDisplayRefresh (calls slot 287)')
bindings['_native_legacy_set_refresh_properties'] = 0xfffffff004c23610


def branch(pc):
    word = struct.unpack('<I', read(pc, 4))[0]
    require(word & 0xfc000000 == 0x94000000, 'Actual protected base call')
    value = word & 0x3ffffff
    return pc + 4 * (value - (1 << 26) if value & (1 << 25) else value)


require(branch(0xfffffff004c0bbec) == 0xfffffff004c0186c and branch(0xfffffff004c0bc20) == 0xfffffff004c018b8,
        'Original protected Legacy C2/D2 really call their original Service bases')
require(read(0xfffffff004c0d5d4, 16) == bytes.fromhex('080040f9084944f900013fd6e0000037'),
        'Original bool start_hardware() call (+0x890) and result check')
getter = methods[246]
for offset, field in [(0x30, 5208), (0x58, 5212)]:
    require(struct.unpack('<I', read(getter + offset, 4))[0] == 0xb9400000 | ((field // 4) << 10) | (8 << 5) | 8,
            'Actual original width/height getter fields')
require(methods[281] == 0xfffffff004c1ace4 and read(0xfffffff004c1acf4, 16)[:12] == bytes.fromhex('e00740f92800805201010012'),
        'Actual original slot-281 passes true to the normal current completion body')
require(read(0xfffffff004c1023c, 24) == bytes.fromhex('080040f9080545f9030080d2e20303aa0400805200013fd6'),
        'Original completion calls optional report slot 321 with null outputs and zero limit')
require(read(0xfffffff004bfe528, 16)[:12] == bytes.fromhex('080040f908e142f900013fd6'),
        'Original isMainDisplay dispatch uses only self and tests boolean bit zero')
require(read(0xfffffff004c1197c, 12) == bytes.fromhex('080040f9082545f900013fd6'),
        'Original swap-wait timeout calls slot 329 (cancelSwapsAfterTimeout)')

assembly = OUT / 'original-bindings.S'
write_synced(assembly, ''.join(f'.globl {name}\n.set {name}, {va:#x}\n' for name, va in sorted(bindings.items())))
run([shutil.which('clang'), '-target', 'arm64-apple-ios16.0', '-c', assembly, '-o', OUT / 'original-bindings.o'])

# The class's static initializer runs from the probe between preModLoad and postModLoad, not from __mod_init_func.
late = OUT / 'NativeLegacyDisplay.late.o'
run([llvm_tool('llvm-objcopy'), '--remove-section=__DATA,__mod_init_func',
     '--globalize-symbol=__GLOBAL__sub_I_NativeLegacyDisplay.cpp', obj, late])


def code(data):
    info = macho(data)
    section = next(s for g in info['segments'] for s in g['sections'] if s['name'] == '__text')
    return data[section['fileoff']:section['fileoff'] + section['size']]


require(code(raw) == code(late.read_bytes()), 'Only owned initializer section registration changes')

# The board half, with the same recipe.
probe_obj = compile_cxx(PROBE_SOURCE, OUT / 'LegacyDisplayProbe.o')

# ---- Touch and buttons: the HID publisher (package/NativeHidInput.cpp) bound to the unchanged original 20H392 IOHIDDevice.
HID_TEXT = module_text('com.apple.iokit.IOHIDFamily', plan['original_executable_sha256']['com.apple.iokit.IOHIDFamily'])
hid_vptr = 0xfffffff005cbe2d0
hid_methods = struct.unpack('<207Q', read(hid_vptr, 207 * 8))
service_base = struct.unpack('<168Q', read(names['__ZTV9IOService'] + 16, 168 * 8))
require([i for i in range(168) if hid_methods[i] != service_base[i]] ==
        [0, 1, 7, 12, 14, 21, 23, 76, 81, 82, 86, 87, 91, 92, 93, 101, 132, 140], 'Exact original HID native-base overrides')
require([i for i, a in enumerate(hid_methods) if a == pure_target] == [180] and all(hid_methods) and
        read(hid_vptr + 207 * 8, 8) == bytes(8), 'Exact original 207-slot abstract device')
require(read(0xfffffff004726b9c, 0x20) == bytes.fromhex('fd7bbfa9fd030091c2d60094c8ac009008410b91080000f9fd7bc1a8c0035fd6'),
        'Original protected constructor and exact vptr store')
require(read(0xfffffff004727190, 0x34) == bytes.fromhex('680240f908a142f9e00313aae10314aa00013fd6803d0036680240f908d142f9e1630091'
                                                        'e00313aa00013fd6a02d0035e00f40f9'),
        'Original handleStart and report-descriptor ABI')
require(hid_methods[181] == 0xfffffff00472a730 and
        read(0xfffffff00472a77c, 28) == bytes.fromhex('680240f9081543f9e00313aae20316aae30315aae40314aa00013fd6'),
        'Original handleReport forwards timestamp, report, type and options')
hid_header = """// Generated by scripts/build-gop-legacy-display-20H392.py from the qualified original image; opaque private storage only.
#pragma once
#include <IOKit/IOService.h>
#include <IOKit/IOMemoryDescriptor.h>
class IOHIDDevice : public IOService {
 OSDeclareAbstractStructors(IOHIDDevice)
 unsigned char originalPrivate[0xd0-sizeof(IOService)];
public:
 using IOService::setProperty;
 IOReturn Dispatch(IORPC) override;
 void free() override;
 bool init(OSDictionary *properties=nullptr) override;
 bool setProperty(const OSSymbol *,OSObject *) override;
 bool willTerminate(IOService *,IOOptionBits) override;
 IOReturn configureReport(IOReportChannelList *,IOReportConfigureAction,void *,void *) override;
 IOReturn updateReport(IOReportChannelList *,IOReportUpdateAction,void *,void *) override;
 bool start(IOService *) override;
 void stop(IOService *) override;
 bool handleOpen(IOService *,IOOptionBits,void *) override;
 void handleClose(IOService *,IOOptionBits) override;
 bool handleIsOpen(const IOService *) const override;
 bool matchPropertyTable(OSDictionary *,SInt32 *) override;
 IOReturn message(UInt32,IOService *,void *) override;
 IOReturn newUserClient(task_t,void *,UInt32,OSDictionary *,IOUserClient **) override;
"""
for i in range(168, 207):
    hid_header += {171: ' virtual OSString *newTransportString() const;\n', 173: ' virtual OSString *newProductString() const;\n',
                   180: ' virtual IOReturn newReportDescriptor(IOMemoryDescriptor **) const=0;\n',
                   181: ' virtual IOReturn handleReport(IOMemoryDescriptor *,unsigned,IOOptionBits);\n'}.get(
        i, f' virtual __attribute__((deprecated("Unqualified prototype: never call from source"))) void opaque{i}();\n')
hid_header += '};\nstatic_assert(sizeof(IOHIDDevice)==0xd0,"Original device instance size");\n'
write_synced(OUT / 'OriginalHidDeviceABI.h', hid_header)
HID_SOURCE = PROBE_SOURCE.parent / 'NativeHidInput.cpp'
hid_obj = compile_cxx(HID_SOURCE, OUT / 'NativeHidInput.o')
hid_raw = hid_obj.read_bytes()
hid_image = macho(hid_raw)
hid_symbols = symbols_of(hid_raw, hid_image)
hid_compiled = compiled_vtable(hid_raw, hid_image, hid_symbols, '__ZTV14NativeHidInput', 207)
hid_bindings = {'__ZN11IOHIDDeviceC2EPK11OSMetaClass': 0xfffffff004726b9c, '__ZN11IOHIDDeviceD2Ev': 0xfffffff004726bbc,
                '__ZN11IOHIDDevice10gMetaClassE': 0xfffffff006a128e0, '__ZTV11IOHIDDevice': hid_vptr - 16}
hid_owned = []
for i, name in enumerate(hid_compiled):
    if name.startswith(('__ZN14NativeHidInput', '__ZNK14NativeHidInput')):
        hid_owned.append(i)
    elif '11IOHIDDevice' in name:
        hid_bindings[name] = hid_methods[i]
    else:
        require(i < 168 and names.get(name) == hid_methods[i], 'Actual inherited native HID base method ' + str(i))
require([i for i in hid_owned if i >= 168] == [171, 173, 180], 'Only qualified HID methods overridden')
require({n for n, _, k in hid_symbols if k == 1 and '11IOHIDDevice' in n} == set(hid_bindings), 'All and only original HID imports bound')
hid_asm = OUT / 'hid-original-bindings.S'
write_synced(hid_asm, ''.join(f'.globl {n}\n.set {n}, {a:#x}\n' for n, a in sorted(hid_bindings.items())))
run([shutil.which('clang'), '-target', 'arm64-apple-ios16.0', '-c', hid_asm, '-o', OUT / 'hid-original-bindings.o'])
hid_late = OUT / 'NativeHidInput.late.o'
run([llvm_tool('llvm-objcopy'), '--remove-section=__DATA,__mod_init_func',
     '--globalize-symbol=__GLOBAL__sub_I_NativeHidInput.cpp', hid_obj, hid_late])
require(code(hid_raw) == code(hid_late.read_bytes()), 'Owned HID code unchanged by deferred metaclass registration')
hid_probe_obj = compile_cxx(PROBE_SOURCE.parent / 'HidInputProbe.cpp', OUT / 'HidInputProbe.o')
print(f'PASS: NativeHidInput bound to the original 20H392 IOHIDDevice ({len(hid_bindings)} bindings, owned {hid_owned})')

archive = OUT / 'libNativeLegacyDisplay.late.a'
archive.unlink(missing_ok=True)
run([llvm_tool('llvm-ar'), 'rcs', archive, late, OUT / 'original-bindings.o', probe_obj,
     hid_late, OUT / 'hid-original-bindings.o', hid_probe_obj])

sources = [GOPFB / 'NativeLegacyDisplay.cpp', GOPFB / 'NativeLegacyRequest.h',
           GOPFB / 'OriginalMobileFramebufferABI.h', PROBE_SOURCE, OUT / 'OriginalLegacyFramebufferABI.h', *GOPFB_PATCHES,
           HID_SOURCE, PROBE_SOURCE.parent / 'HidInputProbe.cpp', OUT / 'OriginalHidDeviceABI.h']
(OUT / 'build-report.json').write_text(json.dumps(dict(
    os='ios-16.7.16-20H392',
    source_sha256={str(path.relative_to(ROOT)): sha(path) for path in sources},
    original_candidate_sha256=sha(candidate),
    compiled_object_sha256=sha(obj), late_object_sha256=sha(late), probe_object_sha256=sha(probe_obj),
    archive_sha256=sha(archive), bindings={name: hex(value) for name, value in bindings.items()},
    virtual_entries=SLOTS, owned_entries=owned, inherited_native_entries=native,
    guarded_backend_leaves=[i for i in pure if i not in (212, 321, 329)],
    original_instructions_modified=False, display_presented=False), indent=2) + '\n')
print(f'PASS: libNativeLegacyDisplay.late.a {sha(archive)} (owned {len(owned)} slots, {len(bindings)} bindings)')
