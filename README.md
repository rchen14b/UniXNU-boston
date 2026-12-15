# UniXNU-boston

[UniXNU](https://github.com/UniXNU/UniXNU) device repository for the **Motorola Moto G Stylus 5G (2024)**, codename
`boston` (XT2419), Qualcomm **Snapdragon 7s Gen 2** (SM7435, platform `parrot` / `netrani`, 4× A78 + 4× A55,
Adreno 710). The goal is to boot iOS (16.7.16, iPhone X image) through UEFI + DarwinBoot + XNU and get as much of the phone working as
possible. That includes the Qualcomm parts (modem, Wi-Fi, audio, GPU) that MediaTek ports cannot reach.

> Research project for an unlocked phone. Nothing here bypasses activation, carrier locks or Apple services.

## Status

**Started 2026-12-12; XNU already runs on boston up to the root mount.** The repository starts from the **dizi** port (Xiaomi Redmi Pad Pro). It runs the same
SM7435 SoC and already reaches the iPadOS lock screen and home screen with UFS root, display, touch, buttons, 8 cores
and a backlight service. Its status and boot notes are kept in [docs/dizi-base.md](docs/dizi-base.md). Nothing in
`board.toml` has been adapted to boston yet.

| Stage | boston |
| --- | --- |
| Hardware inventory from Android (DTB, memory map, panel, touch, PMIC, UFS) | done, see [docs/boston-inventory.md](docs/boston-inventory.md) |
| UEFI (Mu-Silicium `bostonPkg`, from `diziPkg`) booted with `fastboot boot` | **works** (2026-12-12), see [uefi-boston](https://github.com/rchen14b/uefi-boston) |
| UniXNU menu → DarwinBoot → XNU entry → `arm_init`, VM, IOKit, AMFI | **works** with dizi's 2026-11-14 payload: stops at `Failed to mount root device`, as on dizi |
| Our own iOS 16 payload (XNU 8796, board config for boston), UFS root on `userdata` (LUN 4) | **works** (2026-12-12): SpringBoard, lock screen and home screen |
| Display (GOP framebuffer), touch (GT9916, its firmware loaded at boot), power and volume keys | **works** (2026-12-12) |
| All 8 CPU cores (`smp=1`) | **works** (2026-12-13): `cpu_ttep` written back to memory before CPU_ON, and plain GICv3 SGIs for IPIs (`armcpu-spi-ipi=0`); see the SMP notes in [board.toml](board.toml) |
| Battery (level, charging and full state in the status bar) | **works** (2026-12-13): read-only from the PM7250B fuel gauge and charger over the SPMI observer channel (the ADSP still owns charging); see [package/BostonBattery.c](package/BostonBattery.c) |
| Display brightness (Control Center and Settings slider, power button, auto-lock) | **works** (2026-12-14): CoreBrightness's `brightness-nits` set the OLED's own 12-bit DCS brightness (0x51), sent between frames through DSI0's command FIFO; the service publishes `new-backlight-architecture`, without which every slider release killed backboardd. See [package/BostonBacklight.cpp](package/BostonBacklight.cpp) |
| Adreno 710 GPU driver | **works** (2026-12-13): GMU firmware, HFI, GX, hw_init, SQE, the zap shader's secure exit and UniXNU's Adreno740 driver (the ruan port's glue) come up at every boot; the Metal accelerator is bound to iOS 16's IOAcceleratorES |
| Metal (AdrenoMetal + Turnip) | **works** (2026-12-14): backboardd, SpringBoard, PosterBoard and the wallpaper renderer draw on the A710 through Metal (home screen, wallpaper, dock blur); the display's CPU copy waits for the GPU fences of each swap. The GPU runs at its speed bin's rated clocks (read from the qfprom fuse). With `dpu-scanout=2` the display engine scans CoreAnimation's surfaces out directly (VIG0 retargeted through the display SMMU bank, no CPU copy; [package/gopfb-zzzz-boston-dpu.patch](package/gopfb-zzzz-boston-dpu.patch)). Off by default: the GPU addon needs `gpu-addon=1` (plus `gpu-prime=0 gpu-prime-system=0 gpu-fence-wake=0 dpu-scanout=2`). Apps lay out for 360x800 points, which no iPhone has (the Phone keypad is compressed) |
| Bluetooth | **works** (2026-12-14): Settings turns it on and lists devices. The WCN3988-class controller (firmware read from the phone's own `bluetooth_a`) is brought up at boot and iOS 16's `bluetoothd` drives it over H4. Opt-in: `boston-bt=5 no-lc=1` and the Bluetooth add-on ([scripts/build-bluetooth-ios16.py](scripts/build-bluetooth-ios16.py)); see [package/BostonBtHost.cpp](package/BostonBtHost.cpp) |
| Sound | in progress: a test tone plays through the bottom speaker (USB `audio adsp`, `audio gpr`, `audio tone`): the audio DSP (its `adsp2` image, chosen by fuse), AudioReach and the AW88261 amplifiers. iOS has no audio device yet, so the volume keys and slider do nothing |
| Wi-Fi | in progress: the Wi-Fi processor boots and Linux ath10k reaches a registered wiphy (USB `wifi boot`, `wifi up 3`). No scan or join from iOS yet |
| Cellular | not yet |

What differs from dizi, to be measured on the phone first:
- **Bootloader.** Motorola ABL (MBM 3.0) instead of Xiaomi's. The stock image format is the same as dizi's (boot.img
  header v4, DTB appended to the kernel, separate vendor_boot), so dizi's Mu-Silicium boot-image recipe should apply.
  Whether Moto ABL accepts it through `fastboot boot` is the first test.
- **Board.** Phone, not tablet: panel and resolution, touch controller, buttons, PMIC wiring, UFS LUN layout and memory
  map all come from boston's own device tree.

## Target OS: iOS 16.7.16 (iPhone X), not iPadOS

boston is a phone, so it runs the iPhone OS. iOS 17 and later need an A12 or newer, whose userland is arm64e and
relies on pointer authentication. boston's Cortex-A78 / A55 cores don't implement PAC (`/proc/cpuinfo` lists no
`paca` / `pacg`). The newest iPhone OS that runs on such CPUs is therefore **iOS 16.7.16 for the iPhone X**
(`iPhone10,3/10,6`, build 20H392, XNU 8796). The Moto G Power 2026 port reached the home screen with that image.

Plan:
1. **Kernel to the root mount on iOS 16.** Use the XNU 8796 base series and the `ios-16.7.16-20H392` OS profile from the
   G Power 2026 port. Port the three SM7435 SoC patches (platform power, SMP secondaries, virtual timer) from XNU 10063
   to 8796.
2. **UFS root.** Use ShengUfs (same UFS host as dizi, 0x1d84000) with the root on `userdata` (UFS LUN 4 on boston, LUN 0
   on dizi), plus a Data seed with the iOS 16 fixes (keybag, `_UIStatusBarVisualProvider_Split1080`).
3. **Display, input, userspace.** The GOP legacy display binder for 20H392, Goodix touch, and buttons through the PMIC.

dizi's iPadOS-only pieces (its 10063 device patches) are ported only where boston needs them.

## Related work

- **Same SoC:** dizi: [vildangil/UniXNU-Dizi-Ruan](https://github.com/vildangil/UniXNU-Dizi-Ruan) (the `upstream` of
  this repository), SoC layer [vildangil/UniXNU-sm7435-common](https://github.com/vildangil/UniXNU-sm7435-common),
  UEFI [vildangil/Mu-Silicium](https://github.com/vildangil/Mu-Silicium) (`dizi-bringup`, `diziPkg` on
  `Silicon/Qualcomm/NetraniPkg`).
- **Same workflow, different SoC:** the Moto G Power 2026 port (MediaTek MT6835), which reached the iOS 16 home screen
  with a USB serial log link, a crash reporter, a quiet boot and battery / backlight drivers. These are worth reusing
  here.

## Contributing

Questions, hardware findings, test reports and pull requests are welcome. See [CONTRIBUTING.md](CONTRIBUTING.md).
Use **Discussions** for questions and ideas, **Issues** for bugs and concrete hardware findings, and **pull requests**
for changes.

## License

BSD-2-Clause-Patent, as in the UniXNU projects this builds on (see [LICENSE](LICENSE)). Files taken from other
projects keep their own license headers.
