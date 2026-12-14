#!/usr/bin/env python3
"""boston, iOS 16.7.16 (20H392): the AGXAccelerator that Metal discovery and Turnip find through IOServiceMatching("IOAcceleratorES")
(package/NativeAdrenoAccelerator.cpp, the ruan port's stand-in: MetalPluginName -> /System/Library/Extensions/NativeAdrenoMetal.bundle,
its opens go to the Adreno driver through LegacyDisplayProbe.cpp native_adreno_new_user_client), bound to the original IOAcceleratorES
of the 20H392 IOGPUFamily, as build/adreno-accelerator/libAdrenoAccelerator.late.a (force-loaded, boston_ios16_defconfig).

The 20H392 sibling of UniXNU's build-adreno740-accelerator.py (iPadOS 17, 21H461). The original base ABI is recorded in
scripts/data/ioaccelerator-base-abi-20H392.json, derived by scripts/derive-accelerator-abi-20H392.py from the board's prelinked
kernel (metaclass 0xfffffff006bb6448, vptr 0xfffffff005fc9e78, 136 bytes, 168 entries, no operational overrides). The class's static
initializer is removed from __mod_init_func and exported: LegacyDisplayProbe.cpp runs it after IOGPUFamily has loaded, since the parent
metaclass does not exist before that. Run as a [kernel] archives step (cwd = the UniXNU tree)."""
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path('.').resolve()
DEVICE = Path(os.environ.get('UNIXNU_DEVICE', Path(__file__).resolve().parents[1]))
CORE = Path(os.path.realpath(ROOT / 'components.toml')).parent if (ROOT / 'components.toml').exists() else ROOT
OUT = ROOT / 'build/adreno-accelerator'
OUT.mkdir(parents=True, exist_ok=True)
plan = json.loads((DEVICE / 'scripts/data/ioaccelerator-base-abi-20H392.json').read_text())
if plan['instance_bytes'] != 136 or plan['virtual_entries'] != 168 or plan['operational_overrides']:
    sys.exit('the recorded 20H392 IOAcceleratorES is not the expected 136-byte, 168-entry class without operational overrides')

record = json.loads((ROOT / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT/IOPlatformExpert.cpo.json').read_text().strip().rstrip(','))
source = DEVICE / 'package/NativeAdrenoAccelerator.cpp'
# The source includes "../AdrenoMetal/OriginalAcceleratorABI.h": compile a copy that sits beside the core's drivers/AdrenoMetal.
staged = OUT / 'src/Adreno740/NativeAdrenoAccelerator.cpp'
staged.parent.mkdir(parents=True, exist_ok=True)
shutil.copyfile(source, staged)
abi = OUT / 'src/AdrenoMetal'
abi.mkdir(parents=True, exist_ok=True)
shutil.copyfile(CORE / 'drivers/AdrenoMetal/OriginalAcceleratorABI.h', abi / 'OriginalAcceleratorABI.h')
obj = OUT / 'NativeAdrenoAccelerator.o'
cmd, i, args = [], 0, record['arguments']
while i < len(args):
    v = args[i]
    if v == record['file']:
        cmd.append(str(staged))
    elif v == '-o':
        cmd += ['-o', str(obj)]
        i += 1
    elif v == '-Xclang' and args[i + 1].startswith('-W'):
        i += 1
    elif not v.startswith('-W') and v not in ('-MD', '-MP', '-MF', '-MJ'):
        cmd.append(v)
    if v in ('-MF', '-MJ'):
        i += 1
    i += 1
cmd += ['-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter', '-Wno-unnecessary-virtual-specifier', '-Wno-c99-designator',
        '-Wno-reorder-init-list', '-Wno-deprecated-enum-enum-conversion', '-Wno-overloaded-virtual',
        '-Wno-missing-designated-field-initializers', '-Wno-unknown-warning-option', '-I', str(ROOT / '.cache/xnu-work/osfmk')]
result = subprocess.run(cmd, cwd=record['directory'], capture_output=True, text=True)
if result.returncode:
    sys.exit(result.stdout + result.stderr)

nm = subprocess.run(['xcrun', 'nm', '-u', str(obj)], capture_output=True, text=True, check=True).stdout.split()
base = '15IOAcceleratorES'
bindings = {f'__ZN{base}C2EPK11OSMetaClass': int(plan['protected_compatible_constructor_aliases'][0], 16),
            f'__ZN{base}D2Ev': int(plan['nondeleting_destructor'], 16),
            f'__ZN{base}10gMetaClassE': int(plan['metaclass'], 16)}
undefined = {n for n in nm if base in n}
if undefined - set(bindings) or not undefined:
    sys.exit('unexpected original-base imports: %s' % sorted(undefined - set(bindings)))
asm = OUT / 'original-bindings.S'
asm.write_text(''.join(f'.globl {n}\n.set {n}, {a:#x}\n' for n, a in sorted(bindings.items()) if n in undefined))
sdk = subprocess.check_output(['xcrun', '--sdk', 'iphoneos', '--show-sdk-path'], text=True).strip()
subprocess.run(['xcrun', 'clang', '-target', 'arm64-apple-ios16.0', '-isysroot', sdk, '-c', str(asm), '-o', str(OUT / 'original-bindings.o')],
               check=True)
llvm = Path(subprocess.check_output(['brew', '--prefix', 'llvm'], text=True).strip()) / 'bin'
late = OUT / 'NativeAdrenoAccelerator.late.o'
subprocess.run([str(llvm / 'llvm-objcopy'), '--remove-section=__DATA,__mod_init_func',
                '--globalize-symbol=__GLOBAL__sub_I_NativeAdrenoAccelerator.cpp', str(obj), str(late)], check=True)
archive = OUT / 'libAdrenoAccelerator.late.a'
archive.unlink(missing_ok=True)
subprocess.run(['xcrun', 'ar', 'rcs', str(archive), str(late), str(OUT / 'original-bindings.o')], check=True)
print('PASS: %s (IOAcceleratorES 20H392: %s)' % (archive.relative_to(ROOT), ', '.join(f'{n} {a:#x}' for n, a in bindings.items() if n in undefined)))
