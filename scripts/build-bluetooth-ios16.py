#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""boston Bluetooth milestone 5, userland: builds the iOS 16.7.16 (20H392) Bluetooth runtime into a GPU addon and an owner trust
bundle for `unixnu build payload --gpu-addon ... --owner-trust-cache ...`. Local build only: no device, no flashing.

  build-bluetooth-ios16.py OUTPUT_DIR --os-root MOUNTED_20H392_OS [--renoir CHECKOUT] [--gpu-addon IN.bin] [--owner-trust IN.bundle]
                           [--core UNIXNU_TREE] [--fetch-renoir]

What it makes (all signed ad hoc with 4 KiB pages, their CDHashes appended to the owner trust bundle as one new module):
  bluetooth-bin/bluetoothd           the original 20H392 /usr/sbin/bluetoothd (sha256 8b7c0a0b...3a8f) patched by
                                     daimile2/renoir_xnu_bluethooth tools/patch-renoir-bluetoothd.py (controller type 0 =
                                     THIRD_PARTY_DONGLE, H4 pre-stop, LC_LOAD_DYLIB /usr/lib/RenoirBTType0.dylib), re-signed with
                                     its own identifier, entitlements (seatbelt profile BTServer) and flags
  bluetooth-bin/BlueTool             drivers/QcaBluetooth userland/BlueTool.c for arm64-apple-ios16.0: com.apple.BlueTool's
                                     RunBuiltinScript boot/init/deepsleep answered from kern.qbt_power_on / kern.qbt_boot
  bluetooth-bin/BostonBluetooth.runtime  marker the kernel's /usr/sbin union looks for (patches/xnu-8796/8796-boston-bluetooth-runtime.patch)
  bluetooth-lib/RenoirBTType0.dylib  renoir userland/renoir_bt_type0.c (type-0 capabilities from the controller's own HCI reports)
  daemons/com.apple.bluetoothd.plist the OS's own job file, replacing the GPU addon's adrenoprobed "shadow" in the Data volume (the
                                     kernel only writes addon files, it never deletes one; iOS 16's launchd ignores the directory
                                     anyway and reads /System/Library/xpc/launchd.plist)
The launchd jobs stay the OS's own (signed cache): com.apple.bluetoothd runs /usr/sbin/bluetoothd as mobile, com.apple.BlueTool runs
/usr/sbin/BlueTool -R as mobile on demand; with boston-bt=5 the kernel shows bluetooth-bin over /usr/sbin and bluetooth-lib over
/usr/lib, so those paths reach these files. Boot with no-lc=1 as well: AMFI's launch constraints refuse an owner-trusted binary at a
system path (its trust entry's constraint category is not the platform one).

Outputs in OUTPUT_DIR: bluetooth-addon-ios16.bin, bluetooth-owner-trust-ios16.bundle, report.json and the staged tree.
Licences: renoir's patcher and type-0 library are BSD-3-Clause (copyright daimile2 and contributors; kept as they are, read from
the checkout, not copied into this repository); BlueTool.c is BSD-2-Clause-Patent. The Apple binary and everything derived from it
stay local build products: never commit or publish them.
"""
import argparse
import hashlib
import json
import os
import plistlib
import re
import shutil
import struct
import subprocess
import sys
from pathlib import Path

DEVICE = Path(__file__).resolve().parents[1]
RENOIR_REPOSITORY = 'https://github.com/daimile2/renoir_xnu_bluethooth.git'
RENOIR_COMMIT = '2b9d59c921c9ec803462b2be8deb6980f7297c22'
# Inputs read from the renoir checkout, by content (BSD-3-Clause).
RENOIR_FILES = {
    'tools/patch-renoir-bluetoothd.py': 'd7fa6e4d9f976b1a065c997017590342e1d6d28a963dcd32012aaed19268ec59',
    'userland/renoir_bt_type0.c': 'bb66ba844f06ccbba1702399f52191fc53154af94e2db224dd7f6fd7630af479',
    'LICENSE': None,
}
QCA_BLUETOOL_SHA256 = '452fbd09d87ef97d4e0537458650122f8e1d3a26bcffb7d99b10c8806bf0481c'   # QcaBluetooth 986d631
BLUETOOTHD_SHA256 = '8b7c0a0bea51544db82269d7f2775ab7996b8740927283428c4753e032df3a8f'      # 20H392 /usr/sbin/bluetoothd
BLUETOOTHD_UUID = 'AA9424E8-0648-34E2-B3CF-E6C793B9D471'
BLUETOOTHD_JOB_SHA256 = '50c41740a1b925dd5035787a4e95aea23de548bc464421f452f80ac8aa6192d7'   # its LaunchDaemons plist
TYPE0_INSTALL_NAME = '/usr/lib/RenoirBTType0.dylib'
TARGET = 'arm64-apple-ios16.0'   # iPhone10,3 (A11): arm64, not arm64e


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def run(*command, **kwargs):
    return subprocess.run([str(c) for c in command], check=True, **kwargs)


def signature(path):
    detail = subprocess.run(['codesign', '--display', '--verbose=4', str(path)], check=True, capture_output=True, text=True).stderr
    cdhash = re.search(r'^CDHash=([0-9a-f]{40})$', detail, re.M)
    ident = re.search(r'^Identifier=(.+)$', detail, re.M)
    page = re.search(r'^Page size=(\d+)$', detail, re.M)
    if not cdhash or not ident or not page:
        raise SystemExit(f'{path}: incomplete code signature')
    if page[1] != '4096':
        raise SystemExit(f'{path}: signed with {page[1]}-byte pages, the kernel wants 4096')
    return dict(cdhash=cdhash[1], identifier=ident[1])


def entitlements(path):
    out = subprocess.run(['codesign', '--display', '--entitlements', ':-', str(path)], check=True, capture_output=True).stdout
    return plistlib.loads(out) if out.strip() else {}


def macho_info(path):
    """cputype, cpusubtype, LC_UUID, dylib load commands of a thin 64-bit Mach-O."""
    data = Path(path).read_bytes()
    magic, cputype, subtype, _, ncmds, _, _, _ = struct.unpack_from('<IiiIIIII', data, 0)
    if magic != 0xfeedfacf:
        raise SystemExit(f'{path}: not a thin 64-bit Mach-O')
    at, uuid, dylibs = 32, None, []
    for _ in range(ncmds):
        cmd, size = struct.unpack_from('<II', data, at)
        if cmd == 0x1b:
            raw = data[at + 8:at + 24].hex().upper()
            uuid = f'{raw[:8]}-{raw[8:12]}-{raw[12:16]}-{raw[16:20]}-{raw[20:]}'
        elif cmd in (0xc, 0x80000018, 0xd):   # LC_LOAD_DYLIB, LC_LOAD_WEAK_DYLIB, LC_ID_DYLIB
            name_at = struct.unpack_from('<I', data, at + 8)[0]
            dylibs.append((cmd, data[at + name_at:at + size].split(b'\0')[0].decode()))
        at += size
    return dict(cputype=cputype, subtype=subtype & 0xffffff, uuid=uuid, dylibs=dylibs)


def checkout_renoir(path, fetch):
    if not (path / '.git').exists():
        if not fetch:
            raise SystemExit(f'{path}: no renoir_xnu_bluethooth checkout (pass --renoir PATH, or --fetch-renoir to clone {RENOIR_COMMIT[:7]})')
        path.mkdir(parents=True, exist_ok=True)
        run('git', 'init', '-q', path)
        run('git', '-C', path, 'fetch', '--depth=1', RENOIR_REPOSITORY, RENOIR_COMMIT)
        run('git', '-C', path, 'checkout', '-q', '--detach', 'FETCH_HEAD')
    head = subprocess.check_output(['git', '-C', str(path), 'rev-parse', 'HEAD'], text=True).strip()
    if head != RENOIR_COMMIT:
        raise SystemExit(f'{path}: renoir checkout at {head}, expected the audited {RENOIR_COMMIT}')
    for name, want in RENOIR_FILES.items():
        if not (path / name).is_file():
            raise SystemExit(f'{path}: {name} missing')
        if want and sha256(path / name) != want:
            raise SystemExit(f'{path / name}: content differs from the audited one')


def build(args):
    out = args.output.resolve()
    if out.exists() and any(out.iterdir()) and not args.force:
        raise SystemExit(f'{out} is not empty (pass --force to rebuild into it)')
    out.mkdir(parents=True, exist_ok=True)
    work = out / 'build'
    shutil.rmtree(work, ignore_errors=True)
    work.mkdir()
    for d in ('bluetooth-bin', 'bluetooth-lib', 'daemons'):
        shutil.rmtree(out / d, ignore_errors=True)
        (out / d).mkdir()
    os_root, renoir, qca, core = args.os_root.resolve(), args.renoir.resolve(), args.qca.resolve(), args.core.resolve()

    # 1. Inputs.
    version = plistlib.loads((os_root / 'System/Library/CoreServices/SystemVersion.plist').read_bytes())
    if version.get('ProductBuildVersion') != '20H392':
        raise SystemExit(f'{os_root}: build {version.get("ProductBuildVersion")}, this script is for 20H392 only')
    original = os_root / 'usr/sbin/bluetoothd'
    if sha256(original) != BLUETOOTHD_SHA256:
        raise SystemExit(f'{original}: not the audited 20H392 bluetoothd')
    info = macho_info(original)
    if info['uuid'] != BLUETOOTHD_UUID or info['cputype'] != 0x100000c or info['subtype'] != 0:
        raise SystemExit(f'{original}: unexpected UUID or architecture {info}')
    job = os_root / 'System/Library/LaunchDaemons/com.apple.bluetoothd.plist'
    if sha256(job) != BLUETOOTHD_JOB_SHA256:
        raise SystemExit(f'{job}: not the 20H392 job file')
    checkout_renoir(renoir, args.fetch_renoir)
    bluetool_source = qca / 'userland/BlueTool.c'
    if sha256(bluetool_source) != QCA_BLUETOOL_SHA256:
        raise SystemExit(f'{bluetool_source}: differs from QcaBluetooth 986d631 (review it, then update QCA_BLUETOOL_SHA256)')
    for name in ('scripts/addon-add-dir.py', 'scripts/trust-append-module.py'):
        if not (core / name).is_file():
            raise SystemExit(f'{core}: no {name} (pass --core UNIXNU_TREE)')
    for path in (args.gpu_addon, args.owner_trust):
        if not path.is_file():
            raise SystemExit(f'{path}: missing')
    sdk = subprocess.check_output(['xcrun', '--sdk', 'iphoneos', '--show-sdk-path'], text=True).strip()
    clang = ['xcrun', '--sdk', 'iphoneos', 'clang', '-target', TARGET, '-isysroot', sdk, '-O2', '-Wall', '-Wextra', '-Werror']

    # 2. bluetoothd: the audited offline patch (it re-checks the original's hash and every patch site), then re-signed.
    patched = work / 'bluetoothd'
    report_patch = subprocess.run([sys.executable, '-I', str(renoir / 'tools/patch-renoir-bluetoothd.py'), str(original), str(patched)],
                                  check=True, capture_output=True, text=True).stdout
    daemon = out / 'bluetooth-bin/bluetoothd'
    shutil.copyfile(patched, daemon)
    daemon.chmod(0o755)
    run('codesign', '--force', '--sign', '-', '--pagesize', '4096', '--preserve-metadata=identifier,entitlements,flags', daemon)
    run('codesign', '--verify', '--strict', daemon)
    if entitlements(daemon) != entitlements(original) or signature(daemon)['identifier'] != 'com.apple.bluetoothd':
        raise SystemExit('re-signed bluetoothd lost its identifier or entitlements')
    di = macho_info(daemon)
    if di['uuid'] != BLUETOOTHD_UUID or [d for c, d in di['dylibs'] if d == TYPE0_INSTALL_NAME] != [TYPE0_INSTALL_NAME]:
        raise SystemExit(f'patched bluetoothd: UUID changed or the {TYPE0_INSTALL_NAME} load command is not there exactly once')

    # 3. The type-0 library (its constructor checks the main image's UUID before it touches anything).
    dylib = out / 'bluetooth-lib/RenoirBTType0.dylib'
    run(*clang, '-dynamiclib', '-Wl,-no_warn_inits', '-install_name', TYPE0_INSTALL_NAME, renoir / 'userland/renoir_bt_type0.c', '-o', dylib)
    run('codesign', '--force', '--sign', '-', '--pagesize', '4096', '--identifier', 'org.unixnu.bluetooth.RenoirBTType0', dylib)
    run('codesign', '--verify', '--strict', dylib)

    # 4. BlueTool (QcaBluetooth's XPC adapter; launchd's com.apple.BlueTool job runs it as /usr/sbin/BlueTool -R, user mobile).
    tool = out / 'bluetooth-bin/BlueTool'
    run(*clang, '-fblocks', '-fstack-protector-strong', bluetool_source, '-o', tool)
    ents = work / 'BlueTool.entitlements.plist'
    ents.write_bytes(plistlib.dumps({'com.apple.private.security.no-container': True}))
    run('codesign', '--force', '--sign', '-', '--pagesize', '4096', '--identifier', 'org.unixnu.bluetooth.BlueTool', '--entitlements', ents, tool)
    run('codesign', '--verify', '--strict', tool)
    for path in (dylib, tool):
        mi = macho_info(path)
        if mi['cputype'] != 0x100000c or mi['subtype'] != 0:
            raise SystemExit(f'{path}: not arm64')

    # 5. The marker for the kernel's /usr/sbin union and the OS's own bluetoothd job file (undoes the GPU addon's shadow on Data).
    (out / 'bluetooth-bin/BostonBluetooth.runtime').write_text(
        'boston Bluetooth milestone 5 runtime: bluetoothd (renoir type-0 patch), BlueTool (QcaBluetooth), RenoirBTType0.dylib\n')
    shutil.copyfile(job, out / 'daemons/com.apple.bluetoothd.plist')
    (out / 'daemons/com.apple.bluetoothd.plist').chmod(0o644)

    # 6. The addon: the GPU addon's files plus these (same-name entries replaced), with the core's own writer.
    addon = out / 'bluetooth-addon-ios16.bin'
    addon.unlink(missing_ok=True)
    run(sys.executable, core / 'scripts/addon-add-dir.py', args.gpu_addon, addon, 'bluetooth-bin', out / 'bluetooth-bin',
        'bluetooth-lib', out / 'bluetooth-lib', 'daemons', out / 'daemons')

    # 7. The trust bundle: every original module unchanged, one appended module with the hashes it does not have yet.
    hashes = {name: signature(path)['cdhash'] for name, path in
              (('bluetoothd', daemon), ('BlueTool', tool), ('RenoirBTType0.dylib', dylib))}
    data = args.owner_trust.read_bytes()
    count = struct.unpack_from('<I', data)[0]
    offsets = list(struct.unpack_from(f'<{count}I', data, 4)) + [len(data)]
    known = set()
    for i in range(count):
        module = data[offsets[i]:offsets[i + 1]]
        version_, _, entries = struct.unpack_from('<I16sI', module)
        stride = {0: 20, 1: 22, 2: 24}.get(version_)
        if stride is None or len(module) != 24 + entries * stride:
            raise SystemExit(f'{args.owner_trust}: module {i} is not a trust cache this script knows')
        known.update(module[24 + k * stride:44 + k * stride].hex() for k in range(entries))
    missing = sorted(set(hashes.values()) - known)
    trust = out / 'bluetooth-owner-trust-ios16.bundle'
    trust.unlink(missing_ok=True)
    if missing:
        run(sys.executable, core / 'scripts/trust-append-module.py', args.owner_trust, trust, *missing)
    else:
        shutil.copyfile(args.owner_trust, trust)

    report = dict(
        built=True, hardware_verified=False, target=TARGET,
        inputs=dict(bluetoothd=BLUETOOTHD_SHA256, bluetoothd_uuid=BLUETOOTHD_UUID, renoir_commit=RENOIR_COMMIT,
                    renoir_files={k: v for k, v in RENOIR_FILES.items() if v}, bluetool_c=QCA_BLUETOOL_SHA256,
                    gpu_addon=sha256(args.gpu_addon), owner_trust=sha256(args.owner_trust)),
        renoir_patch=dict(line.split(' ', 1) for line in report_patch.split('\n') if ' ' in line),
        cdhashes=hashes, appended_trust_hashes=missing,
        outputs={p.name: sha256(p) for p in (addon, trust)},
        addon_files=['bluetooth-bin/bluetoothd', 'bluetooth-bin/BlueTool', 'bluetooth-bin/BostonBluetooth.runtime',
                     'bluetooth-lib/RenoirBTType0.dylib', 'daemons/com.apple.bluetoothd.plist'],
        boot_args=['boston-bt=5', 'gpu-addon=1', 'no-lc=1 (launch constraints: owner-trusted binaries at system paths)',
                   '(optional) boston-bt-3m=1', '(optional) boston-bt-irq=1'],
        payload=f'unixnu build payload ... --gpu-addon {addon} --owner-trust-cache {trust}')
    (out / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
    shutil.rmtree(work)
    print(f'PASS: {addon.name} and {trust.name} in {out}')
    print('CDHashes: ' + ', '.join(f'{k} {v}' for k, v in hashes.items()) + f'; {len(missing)} appended to the trust bundle')


def main():
    core_default = Path(os.environ.get('UNIXNU_CORE', DEVICE.parents[3] / 'mtk_research/g_power_2026/ios_flash_research/UniXNU'))
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('output', type=Path)
    p.add_argument('--os-root', type=Path, required=True, help='the mounted 20H392 OS volume (the one with usr/sbin/bluetoothd)')
    p.add_argument('--renoir', type=Path, default=DEVICE / '.cache/renoir-bt', help='renoir_xnu_bluethooth checkout at 2b9d59c')
    p.add_argument('--fetch-renoir', action='store_true', help='clone the pinned renoir commit into --renoir when it is not there')
    p.add_argument('--qca', type=Path, default=DEVICE / 'drivers/QcaBluetooth')
    p.add_argument('--core', type=Path, default=core_default, help='the UniXNU core tree (scripts/addon-add-dir.py, trust-append-module.py)')
    p.add_argument('--gpu-addon', type=Path, default=core_default / 'build/gpuaddon-ios16.bin')
    p.add_argument('--owner-trust', type=Path, default=core_default / 'build/owner-trust-ios16.bundle')
    p.add_argument('--force', action='store_true')
    build(p.parse_args())


if __name__ == '__main__':
    main()
