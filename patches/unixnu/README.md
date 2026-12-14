# Patches to the UniXNU core checkout (GPU userland for iOS 16)

boston builds its kernel from the UniXNU core at **8542980** (the Moto G Power 2026 port's checkout). The GPU userland
(Turnip, the metal2vulkan bridge and the AdrenoMetal plugin) is built from that core with these changes:

| Patch | Apply in | What |
| --- | --- | --- |
| `core-8542980-boston-gpu.patch` | the core root | `--target ios16` (arm64-apple-ios16.0) for `build-turnip-darwin.py`, `build-adreno-metal-bridge.py` and `build-adreno-metal-plugin.py`; chained fixups for the iOS 16 Turnip link; the ruan port's Mesa patches `turnip-fd710.patch` (the Adreno 710 device entry, from Mesa main) and `turnip-darwin-open-report.patch`, recorded in `scripts/data/adreno-compiler-inputs.json`; the ruan bridge patch 0065 in the bridge's list |
| `adrenometal-boston-ios16.patch` | `drivers/AdrenoMetal` (c9ebd2f) | Metal 3.0 as the default language below iOS 17; no stderr `dup2` below iOS 17 (iOS 16's backboardd sandbox answers it with SIGKILL); the device open's exception or result in the `PUB no device` text; below iOS 17 no check of iPadOS 17's 536-byte `_MTLDevice` (iOS 16's is 528; the subclass adds no instance variables), reported as `PUB device: mtldev <bytes>`; a runtime device that is already open is reused instead of opening one more per cache directory; `bridge/patches/0065-ruan-ios-read-pages.patch` (ruan: `read_pages` for iOS) |

The ruan patches come from [F-e-n-y-x/UniXNU-Redmi-Pad-Pro-5G](https://github.com/F-e-n-y-x/UniXNU-Redmi-Pad-Pro-5G)
(`unixnu-ruan/patches/unixnu/core-local-8542980.patch`, BSD-2-Clause-Patent).

```sh
cd <core> && git apply <boston>/patches/unixnu/core-8542980-boston-gpu.patch
cd drivers/AdrenoMetal && git apply <boston>/patches/unixnu/adrenometal-boston-ios16.patch
# Mesa at the pin (sparse, cone mode) with every patch of scripts/data/adreno-compiler-inputs.json, then:
python3 scripts/build-turnip-darwin.py --target ios16
PATH="$(brew --prefix rustup)/bin:$PATH" python3 scripts/build-adreno-metal-plugin.py --target ios16 --no-replay
```

Host tools: `brew install glslang bison shaderc spirv-tools rustup llvm`, `rustup toolchain install 1.98.0 --target
aarch64-apple-ios --component rust-src`, and the core's `.cache/mesa-venv` from `scripts/requirements-adreno-compiler.txt`.
