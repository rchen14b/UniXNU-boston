#!/usr/bin/env python3
"""boston: the live USB CDC-ACM debug terminal (package/UsbDebugCdc.cpp, the ruan/dizi SM7435 port of UniXNU-j716f's DWC3
driver) as build/usb-debug/libUsbDebug.a, linked through CONFIG_XNU_EXTRA_LD_ARCHIVES and started from bsd_init by
patches/xnu-8796/8796-boston-usb-debug.patch (ruan-usbdbg=1). Compiled with the kernel's IOKit C++ recipe (the
IOPlatformExpert compile record), as the G Power 2026 port's build-usb-link.py does. Its board hooks (backlight, battery,
touch, display counters) are weak imports and stay unset here. Run as a [kernel] archives step (cwd = the UniXNU tree).
"""
import json
import shutil
import subprocess
from pathlib import Path

ROOT = Path('.').resolve()
OUT = ROOT / 'build/usb-debug'
OUT.mkdir(parents=True, exist_ok=True)
SOURCE = next(iter(sorted(ROOT.glob('kits/*/UsbDebugCdc.cpp'))), None)
if SOURCE is None:
    raise SystemExit('Expected the device package with UsbDebugCdc.cpp under kits/')
record = json.loads((ROOT / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT/IOPlatformExpert.cpo.json')
                    .read_text().strip().rstrip(','))


def compile_cxx(source, obj, extra=()):
    """The kernel's IOKit C++ recipe; the record's -Wno- switches stay, since XNU's own headers need them under -Wextra."""
    command, suppressions, arguments, i = [], [], record['arguments'], 0
    while i < len(arguments):
        value = arguments[i]
        if value == record['file']:
            command.append(str(source))
        elif value in ('-o', '-MF', '-MT', '-MJ'):
            if value == '-o':
                command += ['-o', str(obj)]
            i += 1
        elif value == '-Xclang' and arguments[i + 1].startswith('-W'):
            i += 1
        elif value.startswith('-Wno-'):
            suppressions.append(value)
        elif not value.startswith('-W') and value not in ('-MD', '-MP'):
            command.append(value)
        i += 1
    command += ['-mgeneral-regs-only', '-Wno-unused-parameter', '-Wno-unused-function', '-Wno-unused-variable',
                '-I', str(record['directory']), '-I', str(ROOT / '.cache/xnu-work/osfmk'), '-I', str(OUT),
                '-I', str(SOURCE.parent), *suppressions, *extra]
    result = subprocess.run(command, cwd=record['directory'], capture_output=True, text=True)
    (OUT / (obj.stem + '.log')).write_text(result.stdout + result.stderr)
    if result.returncode:
        raise SystemExit(result.stdout + result.stderr)
    return obj


obj = compile_cxx(SOURCE, OUT / 'UsbDebugCdc.o')

# The driver's board hooks are weak imports, which XNU's static link does not allow to stay undefined. Give each one a weak
# definition (a function that returns 0, or 4 KiB of zeroes); a real definition elsewhere in the kernel still wins.
import re
names_func, names_data = set(), set()
decl = re.compile(r'([A-Za-z_][A-Za-z0-9_]*)\s*(\([^;]*?\))?\s*((?:\[[^\]]*\])*)\s*__attribute__\s*\(\(\s*weak_import\s*\)\)')
pointer_decl = re.compile(r'\(\*\s*([A-Za-z_][A-Za-z0-9_]*)\s*\)\s*(?:\[[^\]]*\])*\s*__attribute__\s*\(\(\s*weak_import')
for header in [SOURCE, *SOURCE.parent.glob('UsbDebug*.h'), *(SOURCE.parent / n for n in ('RuanBacklight.h', 'RuanBattery.h', 'SmmuBypass.h'))]:
    if not header.is_file():
        continue
    text = re.sub(r'//[^\n]*', '', header.read_text(errors='replace'))
    names_data.update(m.group(1) for m in pointer_decl.finditer(text))   # T (*name)[N]: a pointer variable
    for m in decl.finditer(text):
        name, args = m.group(1), m.group(2)
        if name in ('const', 'volatile', 'struct', 'unsigned', 'char', 'int', 'void') or name.endswith('_t'):
            continue
        if args and args[1:].lstrip().startswith('*'):
            continue   # "T (*name)[N]" is a pointer variable: pointer_decl has it
        (names_func if args else names_data).add(name)
    # A declarator list after the type: "T a __attribute__((weak_import)), b __attribute__((weak_import));"
    for m in re.finditer(r',\s*([A-Za-z_][A-Za-z0-9_]*)\s*(\[[^\]]*\])?\s*__attribute__\s*\(\(\s*weak_import', text):
        names_data.add(m.group(1))
names_data -= names_func

# boston: the power and volume keys (package/BostonButtons.c, HakiOS's garnet driver, read-only) and their glue to the HID
# publisher (package/BostonInput.c), C files compiled with the flags of XNU's kern_exec.c compile record (as dizi's
# build-boot-progress-ruan.py compiles RuanButtons.c).
c_record = json.loads((ROOT / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/bsd/DEVELOPMENT/kern_exec.o.json')
                      .read_text().strip().rstrip(','))
HAKIOS_C = ['-Wno-error', '-Wno-unused-function', '-Wno-unused-parameter', '-Wno-unused-variable',
            '-Wno-unused-but-set-variable', '-Wno-sign-compare', '-Wno-missing-prototypes']


def compile_c(source, obj, extra=()):
    command, arguments, i = [], c_record['arguments'], 0
    while i < len(arguments):
        value = arguments[i]
        if value == c_record['file']:
            command.append(str(source))
        elif value in ('-o', '-MF', '-MT', '-MJ'):
            if value == '-o':
                command += ['-o', str(obj)]
            i += 1
        elif value == '-Xclang' and arguments[i + 1].startswith('-W'):
            i += 1
        elif not value.startswith('-W') and value not in ('-MD', '-MP'):
            command.append(value)
        i += 1
    command += ['-I', str(SOURCE.parent), '-I', str(OUT), '-mgeneral-regs-only', '-Wall', '-Wextra', '-Werror', *extra]
    result = subprocess.run(command, cwd=c_record['directory'], capture_output=True, text=True)
    (OUT / (obj.stem + '.log')).write_text(result.stdout + result.stderr)
    if result.returncode:
        raise SystemExit(result.stdout + result.stderr)
    return obj


# The GT9916's firmware and config (Motorola's, from the vendor partition: never in git, package/touch-firmware/ is ignored).
# BostonTouch.c writes them to the chip when it reports no firmware ("NOCODE"); without the files the header is empty and it
# only says so.
fw_dir = SOURCE.parent / 'touch-firmware'
fw = sorted(fw_dir.glob('goodix-*-gt9916P-*.bin')) if fw_dir.is_dir() else []
cfg = sorted(fw_dir.glob('*_goodix_cfg_group.bin')) if fw_dir.is_dir() else []


def c_array(name, data):
    rows = (', '.join(f'0x{b:02x}' for b in data[i:i + 16]) for i in range(0, len(data), 16))
    return f'static const uint8_t {name}[{len(data)}] = {{\n' + ',\n'.join(rows) + '\n};\n'


header = '/* Generated by scripts/build-usb-debug.py from package/touch-firmware/ (not in git). */\n#include <stdint.h>\n'
if fw and cfg:
    header += (f'#define BOSTON_TOUCH_FW_PRESENT 1\n#define BOSTON_TOUCH_FW_NAME "{fw[0].name}"\n'
               f'#define BOSTON_TOUCH_CFG_NAME "{cfg[0].name}"\n' + c_array('boston_touch_fw', fw[0].read_bytes()) +
               c_array('boston_touch_cfg', cfg[0].read_bytes()))
    print(f'touch firmware: {fw[0].name} ({fw[0].stat().st_size} bytes), {cfg[0].name}')
else:
    header += '#define BOSTON_TOUCH_FW_PRESENT 0\n'
    print('touch firmware: none in package/touch-firmware/ (the GT9916 stays without firmware)')
(OUT / 'BostonTouchFirmware.h').write_text(header)

buttons_obj = compile_c(SOURCE.parent / 'BostonButtons.c', OUT / 'BostonButtons.o', HAKIOS_C)
input_obj = compile_c(SOURCE.parent / 'BostonInput.c', OUT / 'BostonInput.o')
touch_obj = compile_c(SOURCE.parent / 'BostonTouch.c', OUT / 'BostonTouch.o', HAKIOS_C + ['-Wno-sign-conversion'])
# boston: the battery (package/BostonBattery.c reads the PM7250B gauge, read-only) and its IOPMPowerSource (HakiosBattery.cpp)
battery_obj = compile_c(SOURCE.parent / 'BostonBattery.c', OUT / 'BostonBattery.o', HAKIOS_C + ['-Wno-sign-conversion'])
power_source_obj = compile_cxx(SOURCE.parent / 'HakiosBattery.cpp', OUT / 'HakiosBattery.o')
# boston: the OLED's brightness (DCS 0x51 through the DSI controller's command FIFO) and CoreBrightness's backlight service
backlight_obj = compile_cxx(SOURCE.parent / 'BostonBacklight.cpp', OUT / 'BostonBacklight.o')
# boston: a read-only survey of SMEM (ADSP/CDSP/WPSS SMP2P and GLINK items), cmd-db rails and pins, for sound, Wi-Fi and Bluetooth
smem_obj = compile_c(SOURCE.parent / 'QcomSmem.c', OUT / 'QcomSmem.o', HAKIOS_C + ['-Wno-sign-conversion'])
survey_obj = compile_c(SOURCE.parent / 'BostonSurvey.c', OUT / 'BostonSurvey.o', HAKIOS_C + ['-Wno-sign-conversion'])
# boston: the speaker path, staged on the USB `audio` command (package/BostonAudio.c)
audio_obj = compile_c(SOURCE.parent / 'BostonAudio.c', OUT / 'BostonAudio.o', HAKIOS_C + ['-Wno-sign-conversion'])
# boston: the audio DSP's PAS boot and GLINK host (package/BostonAdsp.cpp, from the ruan port's RuanAdsp.cpp) and the Qualcomm helpers
# it shares with the Wi-Fi processor's host: GLINK, MDT images, AOSS QMP, RPMh, SMP2P, firmware from modem_a (AdspFirmware.c + FatVolume.c)
adsp_objs = [compile_cxx(SOURCE.parent / 'BostonAdsp.cpp', OUT / 'BostonAdsp.o')]
adsp_objs += [compile_c(SOURCE.parent / f'{n}.c', OUT / f'{n}.o', HAKIOS_C + ['-Wno-sign-conversion'])
              for n in ('QcomGlink', 'QcomMdt', 'QcomQmp', 'QcomRpmh', 'QcomSmp2p', 'AdspFirmware', 'FatVolume', 'Ext4Volume', 'QcomQrtr', 'ShengQrtr')]
# boston: the Wi-Fi processor (WPSS) host and bring-up, USB `wifi` (package/BostonWifiWpss.cpp + BostonWpssProbe.cpp, from the ruan
# port's RuanWifiWpss.cpp + asteroids WpssProbe.cpp). Uses the Qcom*/AdspFirmware objects of adsp_objs and QcomSmem (smem_obj).
wifi_objs = [compile_cxx(SOURCE.parent / 'BostonWifiWpss.cpp', OUT / 'BostonWifiWpss.o'),
             compile_cxx(SOURCE.parent / 'BostonWpssProbe.cpp', OUT / 'BostonWpssProbe.o')]
# boston: Bluetooth stages 1-3 (WCN399x on QUP1 SE5): survey, clocks + GENI loopback, rails + pulses + EDL version (USB `bt <stage>`)
bt_objs = [compile_cxx(SOURCE.parent / 'BostonBluetooth.cpp', OUT / 'BostonBluetooth.o'),
           compile_c(SOURCE.parent / 'BostonGeniUart.c', OUT / 'BostonGeniUart.o', HAKIOS_C + ['-Wno-sign-conversion']),
           compile_c(SOURCE.parent / 'BostonRpmhVote.c', OUT / 'BostonRpmhVote.o', HAKIOS_C + ['-Wno-sign-conversion']),
           compile_c(SOURCE.parent / 'BostonBtFirmware.c', OUT / 'BostonBtFirmware.o', HAKIOS_C + ['-Wno-sign-conversion']),
           compile_c(SOURCE.parent / 'BostonPartFile.c', OUT / 'BostonPartFile.o', HAKIOS_C + ['-Wno-sign-conversion'])]
# boston: Bluetooth milestone 5, iOS's own bluetoothd (USB `bt host`, boston-bt=5): the host loop (package/BostonBtHost.cpp), H4
# packet boundaries (BostonBtH4.c) and QcaBluetooth's UART.SK transport compiled unchanged (drivers/QcaBluetooth src/qbt_transport.c,
# APSL-2.0: kernel control com.apple.uart.sk.bluetooth + Skywalk kernel pipe + kern.qbt_power_on/qbt_boot/qbt_firmware).
import os
QCA_BT = Path(os.environ.get('UNIXNU_DEVICE', Path(__file__).resolve().parents[1])) / 'drivers/QcaBluetooth'
bt_objs += [compile_c(SOURCE.parent / 'BostonBtH4.c', OUT / 'BostonBtH4.o', HAKIOS_C + ['-Wno-sign-conversion']),
            compile_cxx(SOURCE.parent / 'BostonBtHost.cpp', OUT / 'BostonBtHost.o', ('-I', str(QCA_BT / 'include'))),
            compile_c(QCA_BT / 'src/qbt_transport.c', OUT / 'QbtTransport.o', HAKIOS_C + ['-Wno-sign-conversion', '-I', str(QCA_BT / 'include')])]
# boston: the Adreno 710 power-up (the ruan port's package/RuanGpuPower.c + AdrenoHfi.c, stages gpu 1..16 of the USB `gpu`
# command). It embeds the GMU and SQE firmware from .cache/gpu-fw/RuanBuiltinFw.h (scripts/make-gpu-fw-header.py, vendor
# firmware, never in git); without that header the GPU objects are left out and `gpu` answers "not built".
import os
DEVICE = Path(os.environ.get('UNIXNU_DEVICE', Path(__file__).resolve().parents[1]))
GPU_FW = DEVICE / '.cache/gpu-fw'
gpu_objs = []
if (GPU_FW / 'RuanBuiltinFw.h').is_file():
    GPU_C = HAKIOS_C + ['-Wno-sign-conversion', '-I', str(GPU_FW)]
    gpu_objs = [compile_c(SOURCE.parent / 'AdrenoHfi.c', OUT / 'AdrenoHfi.o', GPU_C),
                compile_c(SOURCE.parent / 'RuanGpuPower.c', OUT / 'RuanGpuPower.o', GPU_C),
                compile_c(SOURCE.parent / 'BostonGpuStubs.c', OUT / 'BostonGpuStubs.o', GPU_C)]
    print('gpu: RuanGpuPower.c + AdrenoHfi.c with the firmware in .cache/gpu-fw')
else:
    print('gpu: no .cache/gpu-fw/RuanBuiltinFw.h (scripts/make-gpu-fw-header.py): the Adreno power-up is left out')
# boston: the WiFi module's thread (package/BostonWifiModule.cpp, M2/M3: USB `wifi up`), over the module's ath10k build, which the
# archives step scripts/build-ath10k-wifi.py makes into build/ath10k-wifi/libAth10kWifi.a (CONFIG_XNU_EXTRA_LD_ARCHIVES,
# boston_ios16_defconfig). It includes the module's nw_abi.h. firmware-5.bin (linux-firmware ath10k/WCN3990/hw1.0, a public
# 60-byte feature file, never in git) is built in from .cache/wifi-fw/firmware-5.bin when it is there; otherwise the file is read
# from /private/var/firmware/ath10k/WCN3990/hw1.0/ on the phone.
WIFI_MODULE = DEVICE / 'drivers/Ath12kWifi'
fw5 = DEVICE / '.cache/wifi-fw/firmware-5.bin'
fw5_header = '/* Generated by scripts/build-usb-debug.py from .cache/wifi-fw/firmware-5.bin (not in git). */\n#include <stdint.h>\n'
if fw5.is_file():
    import hashlib
    fw5_bytes = fw5.read_bytes()
    if fw5_bytes[:10] != b'QCA-ATH10K' or len(fw5_bytes) > 4096:
        raise SystemExit(f'{fw5}: not an ath10k firmware-N.bin')
    fw5_sha = hashlib.sha256(fw5_bytes).hexdigest()
    fw5_header += (f'#define BOSTON_WLAN_FW5_PRESENT 1\n#define BOSTON_WLAN_FW5_ORIGIN "sha256 {fw5_sha[:16]}"\n' +
                   c_array('boston_wlan_fw5', fw5_bytes))
    print(f'wifi: firmware-5.bin built in ({len(fw5_bytes)} bytes, sha256 {fw5_sha})')
else:
    fw5_header += '#define BOSTON_WLAN_FW5_PRESENT 0\n'
    print('wifi: no .cache/wifi-fw/firmware-5.bin: the module reads /private/var/firmware/ath10k/WCN3990/hw1.0/firmware-5.bin')
(OUT / 'BostonWlanFirmware.h').write_text(fw5_header)
wifi_objs.append(compile_cxx(SOURCE.parent / 'BostonWifiModule.cpp', OUT / 'BostonWifiModule.o', ('-I', str(WIFI_MODULE / 'include'))))
# boston: the speaker path's M3 (USB `audio gpr|tone|stop|path`, package/BostonAudioReach.c): the GPR client on adsp_apps
# (BostonGpr.c), the AudioReach packets (ShengGpr.c, ShengAudioReach.c), the AW88261 sequences (BostonAw88261.c). The amplifiers'
# Music profile is .cache/boston-audio/BostonAwProfile.h (scripts/prepare-boston-aw88261.py from the phone's aw882xx_acf.bin, never
# in git); without it everything builds and `audio tone` refuses.
AUDIO_PROFILE = DEVICE / '.cache/boston-audio'
audio_objs = [compile_c(SOURCE.parent / f'{n}.c', OUT / f'{n}.o', HAKIOS_C + ['-Wno-sign-conversion', '-I', str(AUDIO_PROFILE)])
              for n in ('BostonGpr', 'ShengGpr', 'ShengAudioReach', 'BostonAw88261', 'BostonAudioReach')]
print('audio: Music profile ' + ('built in' if (AUDIO_PROFILE / 'BostonAwProfile.h').is_file() else
                                 'missing (scripts/prepare-boston-aw88261.py): `audio tone` refuses'))
# The weak stubs come last: the archive is linked without -force_load, so a member is pulled in only for a symbol nothing else
# defines yet. A stub for a name that a real object here defines (RuanGpuPower.o's ruan_gpu_run, ...) would win that race and
# the real object would never be linked, so those names get no stub.
real_objs = [obj, buttons_obj, input_obj, touch_obj, battery_obj, power_source_obj, backlight_obj, smem_obj, survey_obj, audio_obj, *adsp_objs, *wifi_objs, *bt_objs, *gpu_objs, *audio_objs]
defined = set()
for o in real_objs:
    listing = subprocess.run(['xcrun', 'nm', '-g', '-U', str(o)], capture_output=True, text=True, check=True).stdout
    defined.update(line.split()[-1].lstrip('_') for line in listing.splitlines() if line.strip())
names_func -= defined
names_data -= defined
stubs = OUT / 'UsbDebugWeakStubs.cpp'
stubs.write_text('// Generated by scripts/build-usb-debug.py: weak definitions for UsbDebugCdc.cpp\'s optional board hooks.\n'
                 '#include <stdint.h>\nextern "C" {\n'
                 + ''.join(f'__attribute__((weak)) uintptr_t {n}(void) {{ return 0; }}\n' for n in sorted(names_func))
                 + ''.join(f'__attribute__((weak, aligned(16))) uint8_t {n}[4096];\n' for n in sorted(names_data))
                 + '}\n')
stub_obj = compile_cxx(stubs, OUT / 'UsbDebugWeakStubs.o')
print(f'weak stubs: {len(names_func)} functions, {len(names_data)} data symbols ({len(defined)} names defined by real objects)')
archive = OUT / 'libUsbDebug.a'
archive.unlink(missing_ok=True)
subprocess.run([shutil.which('llvm-ar') or 'ar', 'rcs', str(archive), str(obj), str(stub_obj), str(buttons_obj), str(input_obj),
                str(touch_obj), str(battery_obj), str(power_source_obj), str(backlight_obj), str(smem_obj), str(survey_obj), str(audio_obj), *map(str, adsp_objs), *map(str, wifi_objs), *map(str, bt_objs), *map(str, gpu_objs), *map(str, audio_objs)],
               check=True)
print(f'PASS: {archive.relative_to(ROOT)} ({archive.stat().st_size} bytes)')
