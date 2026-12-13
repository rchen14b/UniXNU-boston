# Contributing to UniXNU-boston

Thanks for helping port UniXNU to the Moto G Stylus 5G (2024).

## Where to post

| You have | Use |
| --- | --- |
| A question, an idea, or "has anyone tried…" | **Discussions** |
| A boot failure, crash or wrong behaviour you can reproduce | **Issue → Bug report** |
| A measured hardware fact (register, GPIO, panel, PMIC, memory region, DT node) | **Issue → Hardware finding** |
| A change | **Pull request** against `main` |

## Bug reports

Include:
- the commit you built, and the UniXNU core commit;
- the boot args (`kernel_args`), and whether the boot was quiet or verbose (`-v`);
- how far it got (UEFI menu, DarwinBoot bands, XNU probe text, Apple logo, lock screen…);
- a photo of the screen or a log.

## Hardware findings

Say how you measured it: Android sysfs, `/proc/iomem`, the stock DTB node, stock kernel module source or disassembly,
or a probe from XNU. Facts that come from boston's own firmware are worth far more than values copied from dizi or
other parrot devices.

## Pull requests

- Keep one topic per pull request, with a commit message that says what changed and why.
- Record new board facts in `porting.toml` (the UniXNU porting record) or in `docs/`.
- Do not commit device-unique or proprietary data: serial numbers, IMEIs, MAC addresses, `persist` / `modemst`
  contents, extracted firmware blobs or stock images. Reference stock images by SHA-256 in `proprietary-files.txt`.
- Say what you tested on a real boston (or that it is untested).

## Safety

Flashing a phone can brick it. Prefer `fastboot boot` (RAM only) for UEFI experiments. Keep the stock `boot.img`
for your exact firmware build. Never write modem, `persist` or `modemst` partitions while testing this port.
