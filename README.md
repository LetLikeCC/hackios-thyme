# HackiOS on Xiaomi Mi 10S (`thyme`)

**English** | [简体中文](README.zh-CN.md)

A device package that adds the **Xiaomi Mi 10S** (`thyme`, M2102J2SC, Snapdragon 870 / SM8250-AC, Adreno 650) to the HackiOS XNU tree — booting Apple's open-source XNU kernel (`xnu-8796.121.2`, iOS 16.5) on Android hardware and running unmodified iOS 16.5 (20F66) user space in **RAM-only** sessions over USB.

> **Branch note**: `thyme-local` (default) carries the active bring-up and real-hardware verification work on Mi 10S; `main` preserves the upstream `azzlantern/hackios-thyme` baseline (`be4e3ed`).

## Status

Experimental research software, verified on a real Xiaomi Mi 10S in **RAM-only** USB sessions (`fastboot boot` + `xl ramdisk`, no flash writes) with clean return to stock Android. It is **not** a flashable ROM and **not** a daily driver.

| Subsystem | Hardware-Verified Status (Mi 10S `thyme`) |
|---|---|
| RAM Boot & Recovery | UEFI + `xnuloader` → XNU (Darwin 22.5.0) on **4, 5, and 7 cores** (`cpus=7`, all 7 non-UEFI physical cores 1–7) → iOS 16.5 SpringBoard; timer and thermal orderly return + ADB-verified recovery back to stock Android |
| Display, Touch & GPU | 1080×2340 OLED panel (`0x9c000000`, Panel 0B `seq=1`), **native 90 Hz TE-synced refresh (`90.850 Hz`, `fb_hz=90`)**, **12-bit DCS `0x51` brightness & true OLED lock blanking** (`kern.hakios.brightness` / `backlight_factor`, 65 s locked standby `121–278 mA` vs `535–727 mA` lit, instant wake), ST FTS multitouch, Adreno 650 (`Mesa 25.0.7; FD650`, zap window `0x8c41a000`) |
| Keys, Battery & Thermal | PM8150 power & volume keys; PM8150B FG Gen4 battery telemetry; all **25/25** TSENS zones valid; battery glitch filtering (`>= 80 °C`) + debounced `thermal_battery_stop=` (`2000 ms`), controlled passive throttling (`thermal_passive=52/55`), and orderly thermal stop verified |
| CPUFreq & EPSS Calibration | Full-range EPSS hardware cycle calibration across all 3 domains on **4/5/7 cores** (`614.4–2841.6 MHz`, steady-state error ≤ ±0.8 ppm, 7-thread full saturation `236.7k blk/s`, +34.5% over 4-thread) + DVFS boost-threshold tuning; verified Silver `row 0` hardware floor (`403.2 MHz`) and multi-core Prime LMh clamp (`2841.6 MHz`) |
| Wi-Fi & LAN Debug | QCA6390 PCIe/ath11k scan, WPA2-PSK association, IPv4, HTTPS 200, **65 s lock/wake interface survival (`en0` up/running)**, clean Wi-Fi stop; public-key SSH & SFTP over LAN |
| Bluetooth | QCA6390 3 Mbaud H4 transport, BlueTool bring-up, A2DP short audio playback verified with UI remaining responsive |
| SLPI Sensors & HID Bridge | Hexagon SLPI DSP (`pil_slpi_region@88c00000`, TrustZone PIL start & clean shutdown), GLINK/QRTR/FastRPC, 73 SNS QMI responses (0 errors); live accelerometer, gyroscope, magnetometer, front/rear ALS, and barometer; `backboardd` virtual HID services (`overlays/userland/src/inject.c`) verified end-to-end with external iOS `IOHIDEventSystemClient` receiving live ACCEL / GYRO / COMPASS / ALS events |
| Native USB & `usbmux` / Lockdown | Explicit UEFI → XNU DWC_usb31 handoff (`fastboot oem run-no-usb`, `hakios.thyme_usb.c` + `hakios.thyme_usbmux.c`), driverless Windows inbox WinUSB (`VID 0x1209 / PID 0x0001`), verified USB 2.0 HS 512 B bulk loopback (`usb_gadget=1`, 768 transfers / 329 KB each way, 0 errors), `usbmux` v2 wire handshake (`usb_gadget=2`), and **all 7/7 userspace `lockdown-usb` services** over `tools/usbmux-winusb.py` on 7 cores: `QueryType`/`GetValue`, on-device 2048-bit RSA `Pair`/`ValidatePair` + mutual-TLS 1.2 (`ECDHE-RSA-AES256-GCM-SHA384`), `diagnostics_relay` (`InvalidMuxFrames=0`), RAM `AFC` DeviceInfo + file R/W round-trip, live `syslog_relay` kernel log streaming (`hdb_usb_log=1`), live `screenshotr` 1080×2400 SpringBoard Home Screen PNG capture (`hdb_screen=1`), and `installation_proxy` (`Browse` 172 registered apps, `Lookup`, `Install` → `PermissionDenied`); clean DWC3 quiesce & auto-reboot back to Android |
| Camera & Torch | Kona CamCC + CSIPHY + CSID480 + IFE-lite48x + SMMU DMA (`hakios.camera.c`, `hakios.thyme_umi_camera.c`, `hakios.thyme_camera_dma.c`, `hakios.torch.c`, `umi_rpmh.c`); verified on 7 cores: `PM8150L` flash LED via **`AVFlashlight` / `/dev/hakios-torch`** (`torch=3`, 25% pulse & clean off), **`AVFoundation` / `mediaserverd`** dual-camera registration (`cam=5 cam_real=1`), rear **`S5KHMX`** (`ID 0x1ad0`, `AK7377` VCM `0x18` verified) 27 MP (`6016×4512`) continuous stream (73 frames) + 3008×2256 RAW10/NV12, and live rear→front switch to **`S5K3T2`** (`ID 0x3142`) 1280×720 stream (**30/30 frames, 0 skipped**, live AE/AWB, `ecc=0/crc=0/SMMU=0/0`, NV12 PNG exported via `xl camera`) |

### Not Yet Working / Pending Verification

- **Charging control**: battery telemetry works (PM8150B FG Gen4), while active charging policy remains with existing firmware.
- **Interactive `Camera.app` UI gestures, cellular, GNSS & long standby**: rear `S5KHMX` + `AK7377` VCM, front `S5K3T2` live streaming/switching (`/dev/hakios-camera` + `AVFoundation`), and `AVFlashlight` (`torch=3`) are verified; foreground `Camera.app` photo/video saving, cellular, GNSS, and long standby remain pending.
- **GPU cold-reset caveat**: after a GPU session, TrustZone/GPU state may require a reboot before another GPU-enabled run.

## Acknowledgements

- **OOSEX GANG** — the HackiOS project this is built on: XNU patches, EFI loader, UEFI port, and Wi-Fi compatibility layer ([upstream](https://github.com/oosexgang/hackios-xnu-kernel)).
- **JopangJovan** — `hackios-xnu-kernel-umi` / `hackios-xnu-userland-umi`, the Mi 10 (`umi`) device package that this driver overlay derives from (ST FTS touch, Adreno 650, RPMh, display).
- **azzlantern** — `azzlantern/hackios-thyme`, the upstream Mi 10S device package baseline (`be4e3ed`).
- **printlndarling** — `printlndarling/hakios-thyme`, whose Mi 10S SLPI sensor DSP driver (`hakios.thyme_slpi.c`), `backboardd` HID bridge design, and DVFS threshold tuning informed this port.
- **DBC1349** — the Mi 10 Ultra (`cas`) port, the first kona phone where touch, GPU, and Wi-Fi worked on this code base.
- **chenbiwei520-alt** — the Mi 10S bring-up of 2026-10-25 (M1–M6), whose archive supplied the device tree, zap-window correction, and early command line (`docs/thyme-port-*.md`).
- **Project Silicium** — Mu-Silicium, the EDK2 UEFI port used to build the boot image.

## Layout

| Path | Description |
|---|---|
| `devices/thyme/` | Device package: driver overlays (`overlays/xnu`, `overlays/userland`, `overlays/wifi`), EFI loader source (`loader/`), build & staging scripts, and full hardware notes in [devices/thyme/THYME.md](devices/thyme/THYME.md) |
| `docs/thyme-port-plan.md` | Early Mi 10S porting plan (Chinese) |
| `docs/thyme-port-summary.md` | Initial M1–M6 hardware bring-up summary (Chinese) |
| `legacy/` | First bring-up archive (2026-10-24); superseded by `devices/thyme/`, kept for measurements and SM8250 UEFI artifacts |
| `AGENTS.md` | Conventions for contributors and coding agents |

This repository is a **device package, not a standalone kernel tree**: `devices/thyme` is applied onto a checkout of the HackiOS XNU workspace (`hackios-xnu-kernel-umi`).

## Build & Run (RAM-only)

Point `THYME_ROOT` at your HackiOS XNU checkout:

```sh
cd devices/thyme
THYME_ROOT=/path/to/hackios-xnu-kernel-umi ./build-loader.sh
THYME_ROOT=/path/to/hackios-xnu-kernel-umi ./build-kernel.sh
THYME_ROOT=/path/to/hackios-xnu-kernel-umi DEVICE=umi ./build-userland.sh
THYME_ROOT=/path/to/hackios-xnu-kernel-umi ./build-wifi.sh
THYME_ROOT=/path/to/hackios-xnu-kernel-umi ./run.sh enter
THYME_ROOT=/path/to/hackios-xnu-kernel-umi ./run.sh ramdisk /path/to/system.apfs
THYME_ROOT=/path/to/hackios-xnu-kernel-umi XL_SECS=180 ./run.sh run
```

Notes:
- Place your own Mi 10S `device-tree.dtb` at `devices/thyme/prebuilt/device-tree.dtb` (not tracked in Git).
- For Wi-Fi (`wifi=1`), pass `wifi_mac=<address>` from stock Android/HyperOS (`/sys/class/net/wlan0/address`).
- For SLPI sensors (`slpi=1`), extract your phone's signed `slpi.mdt`/`slpi.b00..b20` and vendor sensor configs into `fw/slpi.*` and `fw/sensors/*` inside the companion APFS image.
- Detailed boot arguments, hardware measurements, and troubleshooting traps are documented in [devices/thyme/THYME.md](devices/thyme/THYME.md).

## Safety

All bring-up and tests run strictly in **RAM** (`fastboot boot` + `xl ramdisk`); the system image is re-uploaded over USB after each reboot and no Android flash partitions are modified. Keep sessions RAM-only unless you have a verified full-partition backup and restore path.

## Licenses

- **No Apple/iOS files or proprietary vendor firmware blobs are included in this repository.** `ios165/fetch.sh` in the parent HackiOS tree downloads iOS 16.5 directly from Apple's CDN; vendor firmware (`a650_*`, QCA6390, SLPI, sensor configs) is extracted from the user's own device.
- XNU modifications are a derivative work of XNU and distributed under **APSL 2.0** (see [LICENSE](LICENSE)). Scripts and documentation added by this repository follow the same license unless noted otherwise.
- `legacy/prebuilt/uefi_sm8250/` retains upstream notices and hashes; review its `README.md` before redistributing.
- HackiOS is an independent research project and is not affiliated with, authorized, or endorsed by Apple Inc. iOS, iPhone, and Apple are trademarks of Apple Inc.
