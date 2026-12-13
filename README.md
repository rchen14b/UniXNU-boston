# UniXNU-boston

[UniXNU](https://github.com/UniXNU/UniXNU) device repository for the **Motorola Moto G Stylus 5G (2024)**, codename
`boston` (XT2419), Qualcomm **Snapdragon 7s Gen 2** (SM7435, platform `parrot` / `netrani`, 4× A78 + 4× A55,
Adreno 710). The goal is to boot iOS / iPadOS through UEFI + DarwinBoot + XNU and get as much of the phone working as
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
| Our own payload (board config for boston), UFS root on `userdata` (LUN 4) | next |
| Display, input, userspace | not started |

What differs from dizi, to be measured on the phone first:
- **Bootloader.** Motorola ABL (MBM 3.0) instead of Xiaomi's. The stock image format is the same as dizi's (boot.img
  header v4, DTB appended to the kernel, separate vendor_boot), so dizi's Mu-Silicium boot-image recipe should apply.
  Whether Moto ABL accepts it through `fastboot boot` is the first test.
- **Board.** Phone, not tablet: panel and resolution, touch controller, buttons, PMIC wiring, UFS LUN layout and memory
  map all come from boston's own device tree.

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
