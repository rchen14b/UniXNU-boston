#!/usr/bin/env python3
"""Compile the WiFi module's ath10k build (drivers/Ath12kWifi with tools/sources-ath10k.txt: Linux ath10k_snoc for boston's WCN39xx,
whose WLAN firmware runs on the WPSS) to kernel objects, link them into one relocatable object and archive it.

Usage:
  build-ath10k-wifi.py <module dir> <output dir> [--kernel KERNEL]
      prints one line "OBJ <path>" per object, like build-ath12k-wifi.py; also <output dir>/libAth10kWifi.a
  build-ath10k-wifi.py [--kernel KERNEL]
      as a board [kernel] archives step (cwd = the UniXNU tree): module = the device repository's drivers/Ath12kWifi, output =
      build/ath10k-wifi/libAth10kWifi.a, linked through CONFIG_XNU_EXTRA_LD_ARCHIVES

The flags are build-ath12k-wifi.py's (the same kernel target, freestanding, -w), with the ath10k shim (shim/ath10k, -include
lx_ath10k.h) and CONFIG_ATH10K_DEBUG. The module fetches its pinned public sources with tools/fetch-sources.sh and lays out its
generated include trees with tools/prepare.sh and tools/prepare-ath10k.sh first. Every global name but the entry points the board
uses gets the prefix nwk_ (the module's sock_release, kernel_sendmsg, ... are common names in a kernel). Then all objects are linked
with ld -r: a duplicate definition fails there, and an undefined symbol that is not an XNU export (the kernel's symbol table with
--kernel, else the module's known XNU imports) fails the build, as HakiOS's tools/mk-ath10k.py does: no stubs are generated."""
import hashlib, json, os, shlex, shutil, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
from kernel_target import TRIPLE

args = [a for a in sys.argv[1:]]
kernel = None
if '--kernel' in args:
    i = args.index('--kernel'); kernel = Path(args[i + 1]).resolve(); del args[i:i + 2]
if len(args) == 2:
    module, out, archive_step = Path(args[0]).resolve(), Path(args[1]).resolve(), False
elif not args:
    device = Path(os.environ.get('UNIXNU_DEVICE', Path(__file__).resolve().parents[1]))
    module, out, archive_step = (device / 'drivers/Ath12kWifi').resolve(), (Path('.') / 'build/ath10k-wifi').resolve(), True
else:
    raise SystemExit(__doc__)
if not (module / 'tools/sources-ath10k.txt').is_file():
    raise SystemExit(f'{module}: no tools/sources-ath10k.txt (the module without the ath10k build)')
out.mkdir(parents=True, exist_ok=True)
(out / 'build-report.json').unlink(missing_ok=True)
raw = out / 'raw'
raw.mkdir(exist_ok=True)
subprocess.run(['bash', str(module / 'tools/fetch-sources.sh')], check=True, stdout=subprocess.DEVNULL)
subprocess.run(['bash', str(module / 'tools/prepare.sh')], check=True, stdout=subprocess.DEVNULL)
subprocess.run(['bash', str(module / 'tools/prepare-ath10k.sh')], check=True, stdout=subprocess.DEVNULL)
clang = subprocess.run(['xcrun', '-f', 'clang'], check=True, capture_output=True, text=True).stdout.strip()
resource = subprocess.run([clang, '-print-resource-dir'], check=True, capture_output=True, text=True).stdout.strip() + '/include'
flags = ['-target', TRIPLE, '-mkernel', '-O2', '-g0', '-ffreestanding', '-fno-builtin', '-fno-common', '-fno-strict-aliasing', '-fwrapv',
         '-fno-stack-protector', '-Wno-incompatible-pointer-types', '-Wno-error', '-fno-delete-null-pointer-checks', '-mgeneral-regs-only', '-momit-leaf-frame-pointer', '-std=gnu11', '-w',
         '-DCONFIG_ATH10K_DEBUG', '-DCONFIG_CFG80211=1', '-DCONFIG_MAC80211=1',
         '-DCONFIG_MAC80211_STA_HASH_MAX_SIZE=0', '-DCONFIG_MAC80211_RC_DEFAULT=""',
         '-nostdinc', '-isystem', str(module / 'shim/libc'), '-isystem', resource, '-I', str(module / 'shim/ath10k'),
         '-include', 'lx_pci.h', '-include', 'lx_ath10k.h',
         '-I', str(module / 'shim/include'), '-I', str(module / 'include'), '-I', str(module / 'out/pinned'), '-I', str(module / 'src')]
flags += ['-I', str(module / 'out')]
trees = {'ath10k': ['-I', str(module / 'out/ath10k-src')], 'qmi': ['-I', str(module / 'out/os-src')]}
trees.update({name: ['-I', str(module / 'out' / name)] for name in ('mac80211', 'cfg80211')})
trees['generated'] = trees['cfg80211']
trees['crypto'] = ['-I', str(module / 'shim/crypto'), '-I', str(module / 'out/crypto')]

jobs = []
for line in (module / 'tools/sources-ath10k.txt').read_text().splitlines():
    line = line.strip()
    if not line or line.startswith('#'):
        continue
    tree, _, name = line.partition(':') if ':' in line else ('', '', line)
    if tree == 'ath10k':
        src = module / 'out/ath10k-src' / name
    elif tree == 'qmi':
        src = module / 'out/os-src' / name
    elif tree in ('mac80211', 'cfg80211', 'crypto'):
        src = module / 'out' / tree / name
    elif tree == 'generated':
        src = module / 'out' / name
    else:
        src = module / name
    obj = out / ((tree + '_' if tree else '') + src.stem + '.o')
    extra = trees.get(tree, trees['ath10k'] if name.startswith('src/') else [])
    if name.startswith('src/nw_cfg80211_'): extra = trees['cfg80211']
    if name == 'src/nw_fils.c': extra = trees['mac80211']
    if name == 'src/nw_crypto_mac80211.c': extra = trees['crypto'] + trees['mac80211']
    if tree == 'crypto' and name == 'aes-siv.c':
        extra = [*extra, '-Daes_siv_encrypt=nw_aes_siv_encrypt', '-Daes_siv_decrypt=nw_aes_siv_decrypt']
    jobs.append((src, obj, extra))

def build(job):
    src, obj, extra = job
    raw_obj = raw / obj.name
    dependencies = raw_obj.with_suffix('.d')
    identity = raw_obj.with_suffix('.inputs.json')
    command = [clang, '-c', *extra, *flags, '-MD', '-MF', str(dependencies), str(src), '-o', str(raw_obj)]
    if raw_obj.exists() and identity.exists():
        record = json.loads(identity.read_text())
        if record.get('schema') == 1 and record.get('command') == command and record.get('object_sha256') == hashlib.sha256(raw_obj.read_bytes()).hexdigest() and all(
            Path(path).is_file() and hashlib.sha256(Path(path).read_bytes()).hexdigest() == digest
            for path, digest in record.get('dependencies', {}).items()):
            return raw_obj
    r = subprocess.run(command, capture_output=True, text=True)
    if r.returncode:
        sys.stderr.write(r.stderr)
        raise SystemExit(f'compile failed: {src}')
    obj.with_suffix('.command.json').write_text(json.dumps(command) + '\n')
    header_paths = shlex.split(dependencies.read_text().replace('\\\n', '').partition(':')[2])
    identity.write_text(json.dumps({'schema': 1, 'command': command, 'object_sha256': hashlib.sha256(raw_obj.read_bytes()).hexdigest(),
        'dependencies': {str(Path(path).absolute()): hashlib.sha256(Path(path).read_bytes()).hexdigest() for path in header_paths}}, sort_keys=True) + '\n')
    return raw_obj

with ThreadPoolExecutor(8) as pool:
    raw_objects = list(pool.map(build, jobs))

# The entry points the board uses keep their names; every other global name of the module gets the prefix nwk_.
keep = {'_nw_wifi_start', '_nw_wifi_step', '_nw_wifi_stop', '_nw_wifi_stats', '_nw_wifi_set_events', '_nw_wifi_scan', '_nw_wifi_bss_count',
        '_nw_wifi_bss_get', '_nw_wifi_connect', '_nw_wifi_disconnect', '_nw_wifi_tx', '_nw_wifi_status_get', '_nw_wifi_where',
        '_nw_wifi_power', '_nw_wifi_tx_packet', '_nw_wifi_link_state',
        '_nw_wifi_tx_reasons', '_nw_wifi_buffer_stats_get', '_nw_wifi_buffer_pool_configure', '_nw_wifi_buffer_pool_trim',
        '_nw_wifi_irq_mode', '_nw_wifi_irq_pending', '_nw_wifi_wait_ms', '_nw_wifi_poll',
        '_nw_wifi_control_transport_set', '_nw_wifi_control_attach', '_nw_wifi_control_detach',
        '_nw_wifi_control_receive', '_nw_wifi_control_writable', '_nw_wifi_control_stats_get', '_nw_wifi_set_platform',
        # the SNOC build's own (include/nw_abi.h)
        '_nw_wifi_qrtr_rx', '_nw_wifi_qrtr_down', '_nw_wifi_qrtr_up', '_nw_wifi_debug_mask', '_nw_wifi_snoc_ssr',
        '_nw_wifi_irq_vectors', '_nw_wifi_irq_enabled', '_nw_wifi_snoc_status'}
objs = [o for _, o, _ in jobs]
names = set()
llvm = Path(subprocess.run(['brew', '--prefix', 'llvm'], check=True, capture_output=True, text=True).stdout.strip()) / 'bin'
for o in raw_objects:
    r = subprocess.run([str(llvm / 'llvm-nm'), '-g', '--defined-only', str(o)], check=True, capture_output=True, text=True)
    for line in r.stdout.splitlines():
        parts = line.split()
        if len(parts) == 3 and parts[2] not in keep:
            names.add(parts[2])
mapping = out / 'rename.txt'
mapping.write_text(''.join(f'{n} _nwk{n}\n' for n in sorted(names)))
for o in objs:
    shutil.copyfile(raw / o.name, o)
    subprocess.run([str(llvm / 'llvm-objcopy'), f'--redefine-syms={mapping}', str(o)], check=True)

# One relocatable object: duplicates fail in ld -r; what stays undefined must be the kernel's.
linked = out / 'ath10k-wifi.o'
subprocess.run(['xcrun', 'ld', '-r', '-arch', TRIPLE.split('-')[0], *map(str, objs), '-o', str(linked)], check=True)
undefined = sorted(set(subprocess.run([str(llvm / 'llvm-nm'), '-u', str(linked)], check=True, capture_output=True, text=True).stdout.split()))
if kernel:
    exports = {line.split()[-1] for line in subprocess.run([str(llvm / 'llvm-nm'), '-g', '--defined-only', str(kernel)], check=True,
                                                            capture_output=True, text=True).stdout.splitlines() if line.strip()}
    allowed_from = f'{kernel.name} exports'
else:
    # The ath12k build's 13 XNU imports (tools/check-mainline-link.py on sheng and boston kernels) and what ath10k adds.
    exports = {'_bzero', '_memcmp', '_memcpy', '_memmove', '_memset', '_snprintf', '_sscanf', '_strchr', '_strcmp', '_strlen', '_strncpy',
               '_strtoul', '_vsnprintf', '_strlcat', '_strrchr', '_strncmp', '_strnlen', '_memchr'}
    allowed_from = 'the known XNU imports (pass --kernel for the kernel itself)'
missing = [s for s in undefined if s not in exports]
defined_entry = set(subprocess.run([str(llvm / 'llvm-nm'), '-g', '--defined-only', str(linked)], check=True, capture_output=True,
                                   text=True).stdout.split())
missing_entries = sorted(k for k in keep if k not in defined_entry)
report = {
    'runtime': 'mainline', 'driver': 'ath10k_snoc', 'legacy_station_linked': False, 'hardware_verified': False,
    'objects': [{'path': str(obj), 'source': str(src), 'source_sha256': hashlib.sha256(src.read_bytes()).hexdigest(),
                 'object_sha256': hashlib.sha256(obj.read_bytes()).hexdigest()} for src, obj, _ in jobs],
    'source_identity': json.loads((module / 'out/source-identity.json').read_text()),
    'ath10k_patches': json.loads((module / 'out/ath10k-patches.json').read_text()),
    'flags': flags, 'linked': str(linked), 'imports': undefined, 'imports_checked_against': allowed_from,
    'imports_missing': missing, 'entry_points_missing': missing_entries,
}
(out / 'build-report.json').write_text(json.dumps(report, indent=2) + '\n')
if missing or missing_entries:
    raise SystemExit(f'link check failed: undefined {missing} (not in {allowed_from}); entry points not defined {missing_entries}')
archive = out / 'libAth10kWifi.a'
archive.unlink(missing_ok=True)
subprocess.run([shutil.which('llvm-ar') or str(llvm / 'llvm-ar'), 'rcs', str(archive), *map(str, objs)], check=True)
sys.stderr.write(f'ath10k-wifi: {len(objs)} objects, {len(undefined)} XNU imports ({", ".join(s.lstrip("_") for s in undefined)}), '
                 f'0 missing; {archive}\n')
if not archive_step:
    for o in objs:
        print(f'OBJ {o}')
