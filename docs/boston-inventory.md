# boston hardware inventory

Measured on 2026-12-12 on a retail XT2419 (Moto G Stylus 5G 2024) running stock Android 14 (U2UB34.44-57-3,
bootloader MBM-3.0, unlocked, rooted). Sources: Android sysfs and procfs, the live device tree (`/sys/firmware/fdt`), the
stock `boot.img`, and the stock `uefi_a` partition unpacked with UEFIExtract. Values marked *same as dizi* match the
dizi port's Mu-Silicium configuration.

## SoC and CPU

| Item | Value |
| --- | --- |
| SoC | Qualcomm SM7435 (Snapdragon 7s Gen 2). Linux `soc0`: machine `PARROT`, soc_id 537, chip_name `SM_NETRANI`; Android `ro.soc.model` = SM6450, `ro.board.platform` = parrot |
| DT model / compatible | `boston` / `qcom,parrot-qrd`, `qcom,parrot`, `qcom,qrd`, `moto,boston` |
| CPUs | 4× Cortex-A55 (0xd05) + 4× Cortex-A78 (0xd41) |
| RAM | 8 GB (MemTotal 7.3 GiB) |

## Memory

DT `/memory` banks (base + size):

```
0x0_80000000 + 0x68e00000      0x0_f0900000 + 0x0f700000
0x8_00000000 + 0x3fc00000      0x8_40000000 + 0x40000000
0x8_80000000 + 0x3b300000      0x8_bb900000 + 0x01e00000
0x8_c0000000 + 0xc0000000
```

Notable `no-map` reservations: hyp 0x80000000+0x600000, smem 0x80900000+0x200000, wlan_fw 0x82a00000, camera
0x84b00000, wpss 0x85300000, video 0x86c00000, adsp 0x87300000, cdsp 0x89400000, mpss (modem) 0x8bc00000+0xf000000,
xbl_sc 0xa6e00000, cpusys_vm 0xe0600000, trust_ui_vm 0xe0b00000…, tags 0xe8900000, qtee 0xe8f80000. Free System RAM in the
low bank includes 0xa7000000–0xadffefff, where the stock UEFI loads (ELF entry 0xa7000000) and where dizi's
UEFI FD base (0xA7100000) falls.

## Boot chain

| Item | Value |
| --- | --- |
| Bootloader | Motorola ABL, `MBM-3.0-boston-…-240416` |
| boot.img | Android boot image **header v4**, kernel with appended DTB, separate `vendor_boot`. Same format as dizi's Mu-Silicium config (`header_version = 4`, gzip kernel, `append_dtb = true`) |
| DTB / DTBO index | `ro.boot.dtb_idx` 0, `ro.boot.dtbo_idx` 0 |
| Slots | A/B, running `_a` |
| Partitions (UFS) | LUN 1 `xbl_a`; LUN 3 `uefi_a`, `abl_a`, `boot_a`, `vendor_boot_a`, `dtbo_a`; LUN 4 `super`, `userdata` (~117 GB) |

## Display

| Item | Value |
| --- | --- |
| Panel | CSOT VTDR6115, 6.67", 1080×2400, DSC, 120 Hz, **video mode** (`msm_drm.dsi_display0=qcom,mdss_dsi_mot_csot_vtdr6115_667_1080x2400_dsc_120hz_vid_v1`). OLED, so brightness is a DSI command (no backlight IC) |
| Continuous splash | `cont_splash_region` 0xB8000000 + 0x2B00000 (*same as dizi's "Display Reserved"*) |
| Android density | 400 dpi |

## Input

`goodix_ts` (touch), `pmic_pwrkey` (Power), `pmic_resin` (Volume Down), `gpio-keys` (Volume Up), `pen_detect` (stylus
silo), Moto CapSense ch0–4, `double-tap`.

## Stock UEFI (`uefi_a`)

A Qualcomm-signed ELF (entry 0xa7000000) holding the UEFI firmware volume. Modules of interest for a Mu-Silicium
`bostonPkg` binary set:
- core: DxeCore, ArmCpuDxe, ArmGicDxe, ArmTimerDxe;
- platform: ClockDxe, PmicDxe, PmicGlinkDxe, SPMI, I2C, SPI, ButtonsDxe, RpmhDxe, CmdDbDxe, NpaDxe, ICBDxe, GpiDxe;
- display: DisplayDxe with panel XMLs, including `Panel_mot_csot_vtdr6115_667_1080x2400_dsc_120hz_vid_v1.xml`;
- storage and USB: UFSDxe, UsbfnDwc3Dxe, UsbDeviceDxe, UsbConfigDxe, UsbInitDxe;
- Motorola: MotBootFlagsDxe, MotCoreServicesDxe, MotHwIdDxe, MotStorageDxe, MotUtagsDxe, MotUtagsDictDxe, MbmModeDxe.

The stock images are not redistributed here. Contributors extract them from their own phone.

## Next

1. Create `bostonPkg` in Mu-Silicium from `diziPkg`:
   - binaries extracted from boston's `uefi_a`;
   - 1080×2400 framebuffer at 0xB8000000;
   - memory map from the reservations above;
   - boot image config copied from dizi's (v4, gzip, appended boston DTB).
2. `fastboot boot` the image (RAM only) and look for the UniXNU menu.
3. Then adapt `board.toml` (memory window, ADT, panel geometry, UFS LUN 4) and follow dizi's path to XNU.
