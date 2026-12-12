# `devices/thyme` — Xiaomi Mi 10S

A device directory for the HackiOS XNU tree: the Mi 10S (`thyme`, M2102J2SC, SM8250-AC /
SD870, Adreno 650) port. It follows the layout of `devices/xiaomi-mi-10` (the Mi 10 `umi`
port) and keeps that port's code, because the two phones share the blocks that matter:

| Block | Why the Mi 10 code works on the Mi 10S |
|---|---|
| Touch | ST FTS at I²C 0x49, SDA 36 / SCL 37 / RESET 38 / IRQ 39 — the values `umi_touch.c` hardcodes |
| GPU | Adreno 650; `hakios.adreno.c` picks the A650 path from the `a650_*` firmware names |
| Display | 1080×2340, framebuffer at 0x9C000000, command-mode panel |
| SoC | kona: GIC 0x17A00000/0x17A60000, 8 cores, `io_base` 0x00400000 |

## What is different from the Mi 10 port

1. **Device tree** — `prebuilt/device-tree.dtb` is a real Mi 10S DTB (933 590 bytes):
   `/model` = `Qualcomm Technologies, Inc. xiaomi thyme`, `compatible` `qcom,kona-mtp`,
   touch at `/soc/i2c@a94000/fts@49` (`compatible = st,fts`, `st_fts_j2s_default.ftb`),
   `fts,x-max` 1080 / `fts,y-max` 2340.
2. **GPU zap window** — the RAM driver uses `ZAP_MEMORY_THYME 0x8c41a000` from the
   public THYME port. This address is in the EFI reserved region and passed TrustZone
   authentication on the local phone. Android's vendor kernel can relocate its own copy
   of the signed shader during Android startup.
3. **Command line** — the RAM boot baseline in `boot.args` runs XNU on four cores with
   `bootcpu=7 cpus=4 fb_scan=1 umi_touch=1 gpu=1 fb_filter=0 umi_keys=1 pmic_fg=1`. The loader stays on core 0 for USB
   logs and screenshots. The small APFS image supplies the signed A650 firmware and
   the Mesa/Freedreno userspace driver.
   The power and volume keys use the PM8150 observer. The PM8150B FG Gen4 observer
   supplies the iOS battery service with charge, voltage, net battery current and
   temperature. Charging policy stays with the existing firmware.
4. **UEFI package** — the Mi 10 port used `umiPkg`. For the Mi 10S build the package from its
   own `xbl` (`uefi/extract.py`); `extract.py` exits early on a `TzDxeLA` hash mismatch, in
   which case the `RawFiles` have to be copied by hand.
5. **Display controller** — the loader publishes `/chosen/hakios-board=thyme`. The display
   driver uses it to select the Kona registers. Thyme's TE phase counter wraps before it
   reaches the number of lines written by DMA. The driver checks those counts separately.

The userland build still uses `DEVICE=umi` and the loader still uses the `XNUP` payload
container. The UMI touch and key drivers also check the board property.

## Build and run

```sh
./build-loader.sh                  # EFI loader
./build-kernel.sh                  # prepare XNU and build the base kernel
./build-wifi.sh                    # optional: build the ath11k driver object
./build-kernel.sh                  # after build-wifi.sh: link ath11k into XNU
./build-userland.sh                # pack the RAM image with the available firmware
./run.sh enter                     # boot the RAM loader
./run.sh ramdisk "$THYME_ROOT/out/thyme/system.apfs"
XL_SECS=180 ./run.sh run           # allow SpringBoard time to reach the Home Screen
```

On the local Mi 10S, a single-core RAM run showed the Apple logo at the 82-second
capture and the iOS Home Screen at 118 seconds.

The default uses nearest-neighbour scaling (`fb_filter=0`) with the same iOS layout.
In six five-second Home Screen edit animation windows, it averaged 37.7 fps.
Use `fb_filter=1` in an explicit `XL_CMDLINE` to restore bilinear scaling for smoother
fine text and edges (28.3 fps in this test). The experimental arguments
`bootargs_loose=1 fbwidth=0 fbheight=0` let iOS render directly at the framebuffer size
(43.1 fps in the same animation). The latter changes the logical display size, so text
wrapping and icon positions can change.

`run.sh` expects the UEFI FD at `Mu-Silicium/Build/umiPkg/...`; to reuse the SM8250 image
already in this repository instead:

```sh
UEFI_FD=$PWD/legacy/prebuilt/uefi_sm8250/SILICIUM_UEFI.fd ./run.sh
```

## Sessions: the resident image

The system image is uploaded once per loader session, not once per run. `xl ramdisk
system.apfs` asks the loader for a window (`oem ramdisk`) and sends the image (~2.4 GB); it
stays in RAM, and every later `xl run` sends only the payload (~35 MB: kernel plus command
line) and takes seconds. `xl ramdisk none` drops the resident image.

Because it lives in RAM, a new upload is needed after a cold boot, `xl reboot`, or a fresh
`fastboot boot` of the loader. `xl` records who uploaded which file and how big it was, and
warns when a run would start against an image another working copy uploaded: a foreign image
of the right kind is harmless, a foreign one of another kind kills the run without saying
why.

Booting from a flashed image (the iOS root volume on the phone's flash, `ufs_write=1`) would
survive reboots, but it writes the phone's storage and has not been tried on this port.

## Loader

`loader/loader.c` is the loader source kept for this port: it carries `platform_thyme`
(framebuffer base 0x9C000000, GIC 0x17A00000/0x17A60000, 8 cores, small mask 0x0f). It speaks
the same resident-loader protocol the tree's `xl` drives (`oem ramdisk`, `stage`, `oem run`,
`get_staged`, `oem screenshot`), so it can replace the Mi 10 loader unchanged.
`loader/loader.umi.c` is the Mi 10 port's loader, kept for reference only — `build-loader.sh`
compiles `loader.c`.

Before the kernel starts, the loader checks that command line (`thyme_bootargs_ok()`): an
argument it does not know stops the run with one line naming it, instead of being passed on
silently and leaving a driver switched off. Values are checked too — `cpus=1..8`,
`bootcpu=0..7`, `gpu=`/`metal=`/`wifi=`/`fb_scan=` take `1`, `wifi_mac=` needs six hex
pairs — and `wifi=1` without `wifi_mac=` prints a warning. To try a new kernel argument
before adding it to the list, put `bootargs_loose=1` on the command line: unknown arguments
are then printed and passed through.

The timed return path stops the GPU in XNU and releases the signed shader through
TrustZone. The local Adreno diagnostic and hardware-rendered desktop both confirmed
this in the log before returning to Android.

## QCA6390 Wi-Fi

The loader identifies this board as `thyme`. The QCA6390 driver accepts that
identifier and the Mi 10 port's `umi` identifier. Build ath11k before the final
kernel link. Pack the phone's QCA6390 firmware from `fw-wifi/qca6390` in the
small APFS image. Add `wifi=1` to the normal boot arguments for an iOS session.
The runtime can append the device's MAC from `fw-wifi/mac`.

For a radio-only check, pass `bootargs_loose=1 umi_wifi_step=10 umi_wifi_return=1`
and the device MAC via `wifi_mac=`. This uses the small APFS image and returns
to the loader without running SpringBoard. On this Mi 10S the scan heard four
2.4 GHz and eight 5 GHz access points in 2.05 seconds.

The full iOS session registered `en0` with `configd`. A system-requested scan
heard five 2.4 GHz and ten 5 GHz access points. Settings joined a WPA2-PSK
network, and the driver recorded traffic in both directions.

The Mi 10S can retain CBAR at `0x1f300` when returning a previously free bank
to its saved state. The driver checks that the stream match is invalid, fault
routing has been restored and context translation is disabled. All other saved
registers must match before it treats this state as detached. The 2026-12-04
full iOS session recorded `detached=1 restored=0 cbar_retained=1`, and the Wi-Fi
service stopped with `errno=0`.

A follow-up RAM run obtained a non-link-local IPv4 address on `en0` and fetched
`https://example.com/` through NSURLSession with HTTP 200 in 2.08 seconds. The
run confirmed IPv4 and HTTPS. A direct DHCP lease record was not captured.


## SoC and battery temperature

Append `thermal=2` to the usual RAM boot arguments to enable read-only
TSENS telemetry with the normal CPU settings. The loader accepts a single
`thermal` argument in the range 0 to 2. Read `kern.hakios.thermal` for the
per-zone table and `kern.hakios.battery_temperature_c` for the PM8150B
battery temperature.

The 2026-12-05 control used the shared redwood temperature table and
returned readings from 24 of its 27 channels. The corrected thyme table
matches the 25 unique TSENS channels in `/soc/thermal-zones` of the stock
DTB. It includes GPU sensor `tsens0/15` and names the second block's
channels according to the actual board.

The corrected RAM test returned readings from all 25 channels in both
tables, took 18 samples and reached SpringBoard. Android reported 34.0 °C
at the battery before the run, and iOS reported 34 °C throughout the
sample window. Thermal pressure remained nominal with CPU caps disabled.
The test covered telemetry under a normal desktop boot.

Local comparison logs are `logs/thyme-20261205/thyme-thermal-watch.*`
and `logs/thyme-20261205/thyme-thermal-map.*`. The read-only probe,
EFI and test kernel are under the build directory recorded in
`out/thyme/thermal-watch.path`.


### Orderly thermal return

Set `thermal_stop=<Celsius>` to opt into an orderly RAM-session stop at
an absolute SoC temperature. The accepted range is 30–105 °C. The
guard uses the hottest valid mapped TSENS reading and requires eight
consecutive samples at or above the limit. It hands the request to the
ordinary loader shutdown path. A cool or invalid sample resets the
count. Omitting the argument leaves the guard disabled.

The 2026-12-05 RAM test used `thermal=2 thermal_stop=45` with the baseline
CPU settings. It reached SpringBoard, detected `cpuss-1` at 45.7 °C and
returned through the GPU cleanup and loader handoff before the 160 s
timer elapsed. ADB confirmed that Android finished booting. This run
validated the exit path with a deliberately low test threshold.
CPU throttling and higher-load protection remain to verify.

The device and host logs are `logs/thyme-20261205/thyme-thermal-return.*`.


### CPU frequency scaling

Add `cpufreq=1 cpufreq_dvfs=1` to enable the load-based EPSS governor
adapted from [the same-device implementation](https://github.com/printlndarling/hakios-thyme/blob/c5617f8bea9593f166619119e7020206c627ae61/devices/thyme/drivers/power/hakios.thyme_cpufreq.c).
The optional `cpufreq_startup=<seconds>` limits requests to 1.2 GHz
during startup and then releases one LUT row every 500 ms. The literal
`1` selects the upstream 60-second preset. Values from 2 through 600
specify the duration directly. `cpufreq_startup_khz=<600000..1200000>`
overrides the default 1.2 GHz ceiling for that window. Each domain requests
the highest available row at or below the ceiling. A domain whose minimum
hardware row is above the requested ceiling uses that minimum and logs it.
Thermal caps take priority.
`kern.hakios.cpu_dvfs_requested_khz` reports the register request for
Silver, Gold and Prime in that order, with zero for inactive domains.

The overnight RAM test started on 2026-12-05 with the normal four-core
layout, `cpufreq_startup=600` and an explicit `thermal_stop=55`. It
reached SpringBoard and finished the 8-second single-thread probe.
Gold and Prime requested 710.4 and 844.8 MHz throughout the idle sample
window. During the workload they reached 1056.0 and 1190.4 MHz,
respectively, and settled at their idle requests afterward. The 22
samples measure EPSS requests. Independent clock measurement, the
Silver domain and operation after the startup cap releases remain to
verify. The 200-second timer returned the phone to Android.

The logs and probe files are under `logs/thyme-20261205/thyme-epss-dvfs.*`
and the build directory recorded in `out/thyme/epss-dvfs.path`.


### CPU topology comparison

A 2026-12-06 five-core RAM run kept the same kernel, probe and system
image. `bootcpu=7 cpus=5` exposed one Silver, three Gold and one Prime
core. The Silver domain's initial request moved from firmware row 13
to row 9 (1171 MHz) under the startup ceiling. USB snapshots stopped
during SpringBoard startup, before the workload or cap release was
captured. Fastboot reported no link. ADB later confirmed that Android
finished booting.

The last live snapshot and host log are
`logs/thyme-20261206/thyme-epss-five-core.last-live.log` and
`logs/thyme-20261206/thyme-epss-five-core.host.log`.


The four-core control used the loader's experimental CPU mask (23),
which selected physical cores 7, 6, 5 and 3. It reached SpringBoard
with Silver present under the same 1.2 GHz ceiling. The 55 °C guard
requested an orderly return when `cpu-1-1` reached 55.8 °C, before
the workload and ceiling release. ADB confirmed Android booted. The
logs are `logs/thyme-20261206/thyme-epss-silver-control.*`.


The same four-core mask with `cpufreq_startup=160 cpufreq_startup_khz=905000`
reached SpringBoard and completed the 8-second probe. All 22 probe samples
stayed within the requested ceiling. Silver requested 883.2 MHz during
the workload and fell to 691.2 MHz in recovery. Physical CPU 3 was already
busy in the pre-load window. The highest temperature recorded by the
probe was 51.9 °C. The kernel then logged successful staged release,
including Gold and Prime requests above the startup ceiling. It returned
on the 215-second timer and ADB confirmed Android booted.
The cause of the five-core USB stall remains open.

Logs are `logs/thyme-20261206/thyme-epss-silver-capped.*`.


The post-release follow-up reused the same four-core mask, 905 MHz
startup ceiling and 55 °C return guard. The kernel logged completion of
the staged ceiling release before the probe started. The 24-second
single-thread workload completed and the probe captured 38 samples
across all phases. During load, the maximum Silver, Gold and Prime
requests were 979.2, 1670.4 and 1747.2 MHz. The second recovery sample
read 614.4, 710.4 and 844.8 MHz. The highest probed SoC temperature
was 54.6 °C. The phone returned on the 260-second timer and ADB verified
Android booted. Logs are `logs/thyme-20261206/thyme-epss-after-release.*`.

The [official Mi 10S Android EPSS driver](https://github.com/MiCode/Xiaomi_Kernel_OpenSource/blob/2fdca387269615872d4ff798e8da7d33345c1338/drivers/cpufreq/qcom-cpufreq-hw.c)
has a separate hardware cycle counter for the `qcom,cpufreq-hw-epss`
node present in the stock DTB. This is a reference for independent
clock measurement. The recorded iOS samples are performance requests.
Cycle-count calibration and sustained operation remain to verify.


### Experimental EPSS cycle snapshots

On thyme, `cpufreq=1 cpufreq_cycles=1` enables the read-only
`kern.hakios.cpu_epss_cycles` snapshot. Each physical CPU slot reports a
timestamp, cumulative idle time, a 32-bit EPSS cycle counter and the requested
LUT frequency. The register layout comes from Xiaomi's alioth-r-oss
`2fdca387` driver and the stock thyme DTB.

The first RAM run on 2026-12-06 lost USB after the probe printed its wait
message, before its first scheduled snapshot. The last live capture is
`logs/thyme-20261206/thyme-epss-clock.last-live.log`. ADB later confirmed
Android recovery.

A 32-second RAM control used the same kernel and EFI, sampled immediately
after the probe started, and deferred USB log retrieval until kernel return.
It recorded 124 intervals across physical CPUs 3, 5, 6 and 7, including
five 32-bit wraps. For intervals with matching requests at the two endpoints
and at least 90% busy time, counter delta divided by elapsed wall time
matched the requests at the reported precision. Observed points were
883.2 MHz on Silver, 710.4 and 825.6 MHz on Gold, and 844.8 MHz on Prime.
ADB confirmed Android completed booting after the timer return.

The working paths are `out/thyme/epss-clock.path` for the kernel and EFI
and `out/thyme/epss-clock-early.path` for the early probe image.
Logs are `logs/thyme-20261206/thyme-epss-clock-early.*`.

A 2026-12-07 225-second RAM run reused the same `out/thyme/epss-clock.path`
kernel, EFI and two-phase probe (`root-epss-clock.apfs`) without `XL_FOLLOW`
polling during the run (`cpumask=23`, `cpufreq_startup=160`,
`cpufreq_startup_khz=905000`, `thermal_stop=55`). Both phases completed,
recording 256 intervals and 15 32-bit wraps:
- Phase 1 (within the 905 MHz startup ceiling, 100% busy): Silver 883.2 MHz,
  Gold 825.6 MHz and Prime 844.8 MHz all matched EPSS requests within ±0.4 ppm;
  the 6-second single-thread worker completed 69,721 blocks.
- Phase 2 (after staged ceiling release): Silver held 614.4 MHz (0.0–8.9% busy),
  Gold stepped from 710.4 to 1286.4 MHz and returned, and Prime stepped from
  844.8 to 1516.8 MHz and returned. All steady intervals across 0.0–100% busy
  matched requested frequencies within ±0.4 ppm (confirming no WFI idle gating
  on the counter), transition intervals fell between start and end rates, and
  the 6-second worker reached 166,876 blocks (2.39×).
Peak minute thermal log was 48.4 °C (`cpuss-1`, nominal, 0 throttles). The run
returned on the 225-second timer (`result: returned 1441823 0`), rebooted back
to Android, and ADB confirmed `thyme` with `sys.boot_completed=1`. Logs are
`logs/thyme-20261207/thyme-epss-clock-post-release.*`.

A 2026-12-07 250-second follow-up (`out/thyme/epss-sustained.path`) kept the
same kernel and EFI with `thermal_stop=63` and ran a post-release sequence:
2 s idle, 12 s single-thread load, 4 s recovery, 4-thread full-core load (with
an in-probe 58.0 °C soft cutoff) and 10 s cooldown, recording 498 core
intervals (441 steady, 57 transitions, 30 32-bit wraps):
- 12 s single-thread load completed 335,886 blocks (27,990 blocks/s), raising
  `thermal_hottest` from 44.6 to 46.9 °C while migrating across Gold/Prime at
  1286.4/1516.8 MHz.
- 4-thread full-core load saturated all four active cores (100% busy) for
  3.25 s before hitting the probe's 58.0 °C soft stop (`hottest=58.1 °C`),
  completing 421,778 blocks (129,778 blocks/s, 4.64× single-thread rate).
  Silver reached 1804.8 MHz (3 steady windows avg 1,804,799.87 kHz, ±0.2 ppm),
  Gold reached 2419.2 MHz (steady 2,419,199.50 kHz on both cores, -0.2 ppm),
  and Prime stepped up to 2841.6 MHz (measured 2,791.0 MHz in transition).
- All 441 steady intervals across 614.4–2419.2 MHz matched requested clocks
  within ±0.4 ppm. After soft stop, all three domains dropped back to idle
  frequencies within 1 s and cooled to 44.9 °C within 10 s. The run returned
  on the 250-second timer (`result: returned 1441823 0`) and ADB confirmed
  Android recovery (`thyme`, `sys.boot_completed=1`). Logs are
  `logs/thyme-20261207/thyme-epss-sustained.*`.

Two 2026-12-07 250-second RAM tests (`out/thyme/epss-thermal-throttle.path`)
added an optional `thermal_passive=40..95` boot argument in `hakios.thermal.c`
and `loader.c` to verify active passive throttling under controlled safe limits:
- `thermal_passive=52`: boot heat (52.3 °C) triggered 53 throttle steps down
  to row 0 (`0/16 0/17 0/20`). A subsequent 16-second 4-thread full-core load
  held `thermal_hottest` flat at 48.0–48.8 °C, and cooldown below 47 °C stepped
  all domains back up 1 row/s to `16/16 17/17 20/20`. Cycle measurements at
  row 0 matched Gold 710.4 MHz (±0.6 ppm) and Prime 844.8 MHz (±1.0 ppm), while
  revealing a LUT decode mismatch on Silver row 0: the driver reported
  `ALTERNATE_KHZ` (300.0 MHz), whereas hardware cycles measured an exact
  `403,200.00 kHz` (`21 × 19.2 MHz`, ±0.8 ppm across 94 windows).
- `thermal_passive=55`: all three domains started unthrottled (`16/16 17/17
  20/20`). During 16 s of 4-thread full load (1,517,288 blocks), clocks climbed
  to Silver 1804.8 / Gold 2150.4 / Prime 2649.6 MHz (peak 59.3 °C at 3.0 s),
  then passive throttling actively stepped hardware clocks down (Gold
  2150→710.4 MHz, Prime 2649→2073.6→960.0 MHz, Silver 1804.8→1420.8 MHz),
  pulling full-load SoC temperature down into a 54.3–55.0 °C plateau without
  hitting any cutoff. Every steady throttled OPP matched EPSS requests within
  ±0.8 ppm (with one 250 ms cooldown frame on core 3 containing a mid-window
  883.2↔614.4 MHz DVFS switch). Cooldown stepped all caps back up to `16/16
  17/17 20/20` (`heavy -> moderate`).
Both runs returned cleanly on the 250-second timer (`result: returned 1441823 0`)
and ADB confirmed Android recovery (`thyme`, `sys.boot_completed=1`). Logs are
`logs/thyme-20261207/thyme-epss-thermal-throttle.*` and
`logs/thyme-20261207/thyme-epss-thermal-throttle-55.*`.

Checking stock Android `policy0/4/7/scaling_available_frequencies` via ADB
confirmed that the Mi 10S hardware LUT indeed has 17/18/21 rows matching the
driver (`policy0` row 0 = 300 MHz, row 1 = 403.2 MHz .. row 16 = 1804.8 MHz);
thus `ALTERNATE_KHZ = 300000` is correct and the measured `403.2 MHz` at row 0
is an EPSS hardware floor under the current RAM boot state. A 2026-12-07
250-second A/B comparison (`out/thyme/epss-dvfs-tuned.path`) then validated
the upstream `printlndarling/hakios-thyme` `6f7bcfcc` DVFS thresholds
(`>=90%` for 6 ticks, `>=50%`, `<25%`) against `epss-sustained`: boot-to-idle
DVFS transitions dropped 26.3% (38 to 28), 12 s single-thread Gold average
clock dropped 7.3% (1,267 to 1,175 MHz) with only 1.8% throughput difference
(335,886 vs 329,738 blocks), 4-core full-load ΔT fell from +12.4 to +11.7 °C,
and all 437 steady intervals matched within ±0.41 ppm. The run returned on the
timer and ADB confirmed Android recovery. Logs are
`logs/thyme-20261207/thyme-epss-dvfs-tuned.*`.

A follow-up 250-second five-core RAM run (`bootcpu=7 cpus=5`, physical cores
3, 4, 5, 6 and 7) using the same `epss-dvfs-tuned` kernel, `905 MHz` startup
ceiling and no live `XL_FOLLOW` polling completed cleanly without USB drop,
confirming the 2026-12-06 five-core stall was caused by the 1.2 GHz startup
ceiling and/or `XL_FOLLOW` polling rather than core 4 or five-core topology.
Physical cores 4, 5 and 6 (all three Gold cores) tracked synchronously up to
`2,419,200.49 kHz` (±0.21 ppm). XNU scheduled the 4-thread workload onto the
3 Gold + 1 Prime cores (leaving Silver core 3 at 10.7% busy), completing
739,697 blocks in 4.75 s (5.80× single-thread rate) before the 58.5 °C soft
stop. Under this 4-big-core saturation, requesting Prime row 20 (`3187.2 MHz`)
was clamped by hardware to an exact `2,841,600.00 kHz` (row 19, ±0.2 ppm across
three steady frames). The run cooled to 42.6 °C within 10 s, returned on the
timer (`result: returned 1441823 0`) and ADB confirmed Android recovery. Logs
are `logs/thyme-20261207/thyme-five-core-retest.*`.

## SLPI sensors

`hakios.thyme_slpi.c` and `hakios.thyme_slpi_dma.cpp` (imported from
`printlndarling/hakios-thyme` `a5d4cc7b` / `e2e17c5c`) bring up the Hexagon
SLPI sensor core on `slpi=1` using the phone's signed `slpi.mdt`/`slpi.b00..b20`
firmware (`fw-slpi/`) and vendor sensor configs (`fw-sensors/`). On this Mi 10S,
the stock DTB places `pil_slpi_region` at `0x88c00000` (size `0x2f00000`),
not `0x8e800000`; the initial 2026-12-08 run failed TrustZone `0x42000202` at
step 4 until `HAKIOS_SLPI_MEMORY` was aligned to `0x88c00000`.

The 2026-12-08 140-second five-core RAM test (`out/thyme/slpi-bringup.path`,
`cpus=5`, `cpufreq_startup_khz=905000`, `slpi=1`) brought SLPI up cleanly
(node 9, 8 QRTR services), served FastRPC reverse-tunnel reads from `/fw/sensors`,
completed 73 SNS QMI responses with zero errors, and produced live readings
across `flags=0x7b`:
- Accelerometer (LSM6DSO, 20 Hz): `seq=2325`, `(0.299, 0.110, 9.803) m/s²` (`|a|=1.000 g`)
- Gyroscope (LSM6DSO, 20 Hz): `seq=2325`, `(0.007, -0.003, -0.002) rad/s`
- Magnetometer (AK0991x + `mag_cal`): `seq=4639`, `(-72.9, -24.8, -130.5) µT`
- Front / rear ALS (TCS3701 / TSL2540): `seq=96` (`4–11 lux`), `seq=1` (`0 lux` face-up on desk)
- Barometer (BMP285, 1 Hz): `seq=92`, `989.325 hPa`
- Pedometer and `device_orient` registered SUIDs cleanly.

On timer return (`result: returned 1441823 0`), `hakios_slpi_stop()` shut down
the SLPI via TrustZone cleanly, and ADB confirmed Android recovery (`thyme`,
`sys.boot_completed=1`). Logs are `logs/thyme-20261208/thyme-slpi-bringup-v2.*`.

### `backboardd` HID sensor bridge (2026-12-08)

`overlays/userland/src/inject.c` adds `sensor_thread()` to `libhakios.dylib`
inside `backboardd`, polling `kern.hakios.sensor_state` (version 3) at 50 Hz
and exposing Apple vendor-defined virtual IOHID services (`0xff00`):
accelerometer (`0x0003`), ambient light (`0x0004`), magnetometer (`0x0006`,
with `ReportInterval = 20000` and `e2e17c5c` static hard-iron bias zeroing),
gyroscope (`0x0009`), and proximity (`0x000c`).

Two five-core full-desktop RAM runs (`out/thyme/slpi-hid.path`, `libhakios.dylib`
`52f3fdb7...`, `root-slpi-hid.apfs` `1e0c7b4f...`, `cpus=5`, `slpi=1`,
`cpufreq_startup_khz=905000`) verified the full kernel → `backboardd` →
external iOS client pipeline:
- **Run 1 (`thyme-slpi-hid.*`, `thermal_stop=60`)**: `backboardd` opened all
  four active virtual HID services (`HakiOS accelerometer`, `gyroscope`,
  `magnetometer`, `ambient_light`), dispatched live samples with `ok=1`
  (`g=(-0.031, -0.012, -0.998)`, `dps=(0.401, -0.057, -0.057)`,
  `uT=(-69.84, -24.96, 1.51)` with `norm=152.6 uT` bias zeroing active,
  `als lux=2..7`, `barometer=989.56 hPa`), and `backboardd [OrientationDevice]`
  bound to the virtual accelerometer (`setInterruptEventThresholds:1.9`,
  replacing the earlier `missing accel HID service plugin` message).
- **Run 2 (`thyme-slpi-hid-v2.*`, 140 s, `cpufreq_startup=120`, `thermal_stop=70`)**:
  an independent external iOS client (`hid_sensor_probe`, PID 24) connected via
  `IOHIDEventSystemClientCreateWithType(3)` matching `PrimaryUsagePage = 0xff00`
  and received live HID events routed through `backboardd` over a 25 s window:
  **470** accelerometer, **469** gyroscope, **989** compass/magnetometer, and
  **67** ALS events (`other=0`). Peak sampled temperature stayed nominal
  (`44.9 °C` at 1 min, `51.9 °C` at 2 min, 0 throttle steps), the kernel exited
  cleanly on timer (`result: returned 1441823 0`) with TrustZone SLPI shutdown,
  and ADB confirmed Android recovery (`thyme`, `sys.boot_completed=1`).
  Note: after `OrientationDevice` applied `setInterruptEventThresholds:1.9`
  while stationary, `compass` and `als` continued streaming while `accel`/`gyro`
  paused on the desk (matching the missing `ReportInterval` property on those
  two services and/or stationary interrupt thresholding — worth testing with
  physical tilt/rotation and `ReportInterval` on accel/gyro next).

## Native USB peripheral & `usbmux` (2026-12-09)

`hakios.thyme_usb.c` and `hakios.thyme_usbmux.c` (imported from
`printlndarling/hakios-thyme` `a5d4cc7b`) take over SM8250's DWC_usb31
peripheral controller (`0x0a60c000`, `QSCRATCH_HS_PHY_CTRL` at `0x0a6f8810`)
using an explicit UEFI handoff contract:
1. Host sends `fastboot oem run-no-usb` after staging the payload.
2. `loader.efi` checks timed secondary-core preconditions, writes
   `/chosen/hakios-usb-handoff = 1`, runs `usb_stop_for_handoff()` (frees USB
   transfer buffers, calls `USB->stop()`, sets `USB = NULL`), and boots XNU.
3. XNU `hakios.thyme_usb.c` drives `QSCRATCH_HS_PHY_CTRL` VBUS session state
   from real PM8150B telemetry exported via `hakios_battery_guard_state()` in
   `hakios.battery.c` (`pmic_fg=1`), exposes MS OS 1.0 WinUSB descriptors
   (`VID 0x1209 / PID 0x0001`, `DeviceInterfaceGUID={A4083620-32F7-5F01-8504-C2BEFA7DF2A7}`),
   and runs USB 2.0 High-Speed bulk loopback (`usb_gadget=1`) or `usbmux`
   protocol v2 + `/dev/hakios-lockdown` (`usb_gadget=2`).
4. On return, `loader_return()` calls `hakios_thyme_usb_quiesce()` to stop
   endpoints, clear `DCTL_RUN`, wait for `DSTS_HALTED`, mask events, and
   restore `QSCRATCH_HS_PHY_CTRL`; `loader.efi` writes `logdump` and
   automatically cold-reboots back to Android (`usb_handoff && USB == NULL`).

Two isolated RAM runs (`out/thyme/usb-gadget.path`, `efi/loader.efi`
`5bd9db95...`, `kernel.usb-gadget` `7cbff10f...`, full `system.apfs`,
`pmic_fg=1`, `cpufreq_startup=120`, `thermal_stop=70`) passed on the first try
using Windows inbox WinUSB (`tools/test-usb-bulk.ps1`) with zero third-party
drivers:
- **`usb_gadget=1` (90 s, `thyme-usb-gadget-loopback.*`)**: Windows enumerated
  `HakiOS thyme USB test` (`USB\VID_1209&PID_0001`, `Status=OK`) in <1 s and
  completed **3 rounds × 256 bidirectional High-Speed (512 B) bulk transfers**
  (**329,886 bytes each direction**, 0 byte errors, SHA-256 verified); 1-minute
  peak temperature `41.8 °C`; clean return (`1,441,823` bytes in `logdump`)
  and automatic cold-reboot back to Android (`thyme`, `sys.boot_completed=1`).
- **`usb_gadget=2` (75 s, `thyme-usb-gadget-usbmux.*`)**: Windows `test-usb-bulk.ps1 -UsbMux`
  passed **3/3 rounds** (`usbmux=1.0 fragmented=pass combined=pass malformed_recovery=pass unserved_port=closed`);
  1-minute peak temperature `44.6 °C`; clean return (`1,219,757` bytes in
  `logdump`) and automatic cold-reboot back to Android (`thyme`,
  `sys.boot_completed=1`).

Next step on this stack is compiling and staging the userspace `lockdown-usb`
daemon (`/dev/hakios-lockdown`) with `tools/usbmux-winusb.py` for full
Lockdown pairing, syslog, screenshot, and AFC over USB.

### Userspace `lockdown-usb`, Mutual-TLS 1.2, Diagnostics & AFC (2026-12-09)

Imported `lockdown-usb.c`, `lockdown-pairing.c/.h`, `lockdown-tls.c/.h`,
`afc-ram.c/.h`, `installation-inventory.m/.h`, `screenshot-link.c/.h`,
`syslog-kmsg.c/.h`, `hdb_network.h`, and `hakios.kmsg.h` into `tools/` and
cross-compiled arm64 `lockdown-usb` (`4f21cf8f...`, 110 KB) against iPhoneOS
16.5 SDK + OpenSSL 3 (`libssl.3.dylib`/`libcrypto.3.dylib` from `/var/jb/usr/lib`).
Packaged into isolated `out/thyme/usb-gadget-SezhUh/root-usb-lockdown.apfs`
(`4d5933ad...`, paired with `D:\hakios\staging\system-hdb-20F66.apfs` and an
ephemeral per-run RAM approval plist in `/private/var/tmp/hakios-lockdown-approval.plist`).

Real-hardware 115 s RAM run (`thyme-usb-lockdown-e2e-v3.*`, `usb_gadget=2`,
host bridge `tools/usbmux-winusb.py` → Windows WinUSB `VID_1209&PID_0001`):
- **usbmuxd `ListDevices`**: `DeviceID=1532000470`, `Serial=thyme-usb-5b5078d6be63929c69d1` (**PASS**).
- **Lockdown plaintext**: `QueryType` → `com.apple.mobile.lockdown`; `GetValue` →
  `Product=HakiOS`, `Model=thyme`, `SoC=SM8250-AC`, `Version=16.5 (20F66)`,
  `DeviceName=Xiaomi Mi 10S`; `DevicePublicKey` → on-device 2048-bit RSA key
  generated in RAM (**PASS**).
- **Mutual-TLS 1.2 pairing**: `Pair` + `ValidatePair` + `StartSession` upgraded
  the live USB socket to `TLSv1.2` (`ECDHE-RSA-AES256-GCM-SHA384`) with mutual
  certificate verification and returned encrypted `ProductVersion=16.5` (**PASS**).
- **`com.apple.mobile.diagnostics_relay` (port 62080, TLS 1.2)**: `Status=Success`,
  `USB={'InvalidMuxFrames': 0, 'Stage': 2, 'Configuration': 1, 'BusResets': 1, 'Reconnects': 0}` (**PASS**).
- **`com.apple.afc` (port 62081, TLS 1.2)**: `DeviceInfo` (`Model=Xiaomi Mi 10S`,
  `FSBlockSize=16384`, `FSTotalBytes=33554432`, `FSFreeBytes=33554432`), `ReadDir /`,
  and a 45-byte file write + read-back + remove round-trip verified byte-for-byte (**PASS**).
- **Pending items**: `StartService("com.apple.mobile.installation_proxy")` opened
  port 62082 over TLS 1.2, but `LSApplicationWorkspace` lookup exited `lockdown-usb`
  (likely missing entitlement/signing); `syslog_relay` and `screenshotr` await kernel
  `kern.hakios_hdb_kmsg` and `kern.hakios.hdb_framebuffer` sysctls.
- **Recovery**: clean return (`1,441,823` bytes in `logdump`), automatic cold-reboot
  to stock Android confirmed via ADB (`thyme`, `sys.boot_completed=1`).

### USB `syslog_relay` & `screenshotr` (2026-12-09)

Added the two root-only debug sysctls gated by explicit boot arguments (and
whitelisted in `loader.c`):
- `kern.hakios.hdb_framebuffer` (`hdb_screen=1`, `MiniIOMobileFramebuffer.cpp`):
  snapshots the composited panel framebuffer (`fComposeBase`/`fBase`) with an
  `HKFB` header outside `fLock`.
- `kern.hakios_hdb_kmsg` (`hdb_usb_log=1`, `bsd/kern/subr_log.c` + `bsd/sys/hakios.kmsg.h`):
  exposes a non-destructive cursor over XNU's `msgbufp` ring buffer.

Isolated build `out/thyme/usb-debug.path` (`efi/loader.efi` `57665f5f...`,
`kernel.usb-debug` `2a9568de...`, `xnu-device.patch` reverse-check passed)
verified on real hardware in a 135 s RAM run (`gpu=1 usb_gadget=2 hdb_screen=1
hdb_usb_log=1`, `thyme-usb-debug-services.*`):
- **`com.apple.syslog_relay` (port 62084, TLS 1.2)**: streamed **3,224 bytes /
  30 live kernel log lines** directly over USB (**PASS**).
- **`com.apple.mobile.screenshotr` (port 62083, TLS 1.2, DeviceLink 300)**:
  returned a valid **1080×2400 8-bit RGB PNG** (`40,611` bytes, crisp Apple boot
  logo verified by visual inspection, saved to `logs/thyme-20261209/thyme-usb-screenshot.png`)
  (**PASS**).
- **Recovery**: clean return (`1,441,823` bytes in `logdump`), automatic cold-reboot
  back to stock Android confirmed via ADB (`thyme`, `sys.boot_completed=1`).
  (`installation_proxy` remains open for post-SpringBoard warm-up / entitlement testing.)

### Battery thermal glitch filtering & 7-core expansion (2026-12-09 / 12-10)

Ported the battery temperature glitch filter and debounced battery thermal stop
from upstream `8551993e`:
- `bsd/dev/hakios.thermal.c`: filters implausible battery temperature readings
  `>= 80.0 °C` (e.g., `125.0 °C` open-circuit glitches) to `-2730` with capped
  logging (up to 8 entries), and adds `thermal_battery_stop=<35..65>` with
  `THERMAL_RETURN_TICKS` (2000 ms) debounce calling `loader_request_thermal_stop()`.
- `loader/loader.c`: whitelists `thermal_battery_stop=35..65` (requiring thermal
  monitoring).

Isolated build `out/thyme/thermal-7core.path` (`efi/loader.efi` `064cb3be...`,
`kernel.thermal-7core` `a137177d...`, 7-thread `root-epss-7core.apfs`
`81bff106...`) verified across **two consecutive 210 s RAM-only runs** on
**all 7 non-UEFI cores** (`bootcpu=7 cpus=7`, physical cores **1–3 Silver**,
**4–6 Gold**, **7 Prime**, core 0 reserved for UEFI, `cpufreq_startup=120`,
`cpufreq_startup_khz=905000`, `thermal_stop=68`, `thermal_battery_stop=50`,
`XL_FOLLOW` unset, `logs/thyme-20261209/thyme-thermal-7core*.log`):
- **Topology & scheduler**: `hw.ncpu=7`, all 3 EPSS domains active (`group 0`: 3
  Silver, `group 1`: 3 Gold, `group 2`: 1 Prime); XNU `small_cores_apart` pairs
  Silver cores 3/2/1 as secondaries of Gold 4/5/6 while leaving Prime 7 standalone
  (`hw.activecpu=4`), offloading background iOS daemons onto Silver during 4-thread
  compute loads.
- **Battery thermal guard**: kernel armed `thermal: battery orderly return armed
  at 50 C (debounced 2000 ms)`; `kern.hakios.thermal` reported live PM8150B battery
  temperature cleanly across all 6 phase snapshots (`26.0 °C` boot → `27.0 °C`
  through 7-core full load and cooldown) with zero implausible readings and zero
  false stops.
- **Throughput & EPSS accuracy (v1 & v2)**:
  - 1-thread (10 s): `274,930` blocks (`27.5k blk/s`, v1) / `263,098` (`26.3k blk/s`, v2).
  - 4-thread (10 s): **`1,819,330` blocks (`181.9k blk/s`, v1, peak 57.0 °C, 0 soft
    stop)** / `1,759,656` (`176.0k blk/s`, v2, peak 59.7 °C) — **+40.2% vs 4-core**
    (`129.8k`) and **+16.8% vs 5-core** (`155.7k`).
  - **7-thread full-core saturation (v2 Phase 5)**: all 7 cores hit **100.0% busy
    simultaneously** (Silver 1–3 at `1804.8 MHz`, Gold 4–6 at `2419.2 MHz`, steady-state
    EPSS error **`-0.2..+0.2 ppm`**; Prime 7 requested `3187.2 MHz`, hardware LMh
    clamped at `2841.6 MHz`, `-10.84%`, 0 software throttles), completing **`1,479,060`
    blocks in 6.25 s (`236.7k blk/s`, +34.5% over 4-thread)** before hitting the
    `60.0 °C` test soft stop (`60.1 °C`), then cooling to `41.5 °C` in 8 s at idle OPPs.
- **Recovery**: both runs ended with clean timer return (`result: returned 1441823 0`),
  `./xl reboot`, and ADB-verified return to stock Android (`thyme`, `sys.boot_completed=1`).

### Unified default artifacts & 7-core + SLPI HID composite regression (2026-12-10)

Verified `prepare.py verify` and zero overlay drift against `out/thyme/xnu`, then
rebuilt the default artifacts cleanly via `build-loader.sh` and `build-kernel.sh`
(including QCA6390 Bluetooth & Wi-Fi firmware tables, SLPI DSP, native USB/usbmux
+ debug sysctls, `6f7bcfcc` DVFS tuning, and `8551993e` battery thermal guard):
- Default `out/thyme/loader.efi`: `ee415b0bd7c6cb424df30a2cce19518177a6d083bd4e995d233fb209d3613a63`
- Default `mach.development.bcm2837`: `a137177dec0467a095755411080c64ed39ae3b7c020c372fa924d9e7c3b61b63`

Verified on real Mi 10S hardware in a 150 s **composite 7-core + SLPI HID + GPU
desktop** RAM-only session (`bootcpu=7 cpus=7 fb_scan=1 umi_touch=1 gpu=1
fb_filter=0 umi_keys=1 pmic_fg=1 cpufreq=1 cpufreq_dvfs=1 cpufreq_startup=120
cpufreq_startup_khz=905000 thermal_stop=70 thermal_battery_stop=50 slpi=1`,
`out/thyme/unified-7core-slpi.path`, `logs/thyme-20261210/thyme-unified-7core-slpi.*`):
- **All 7 non-UEFI cores** (`3 Silver + 3 Gold + 1 Prime`) online with startup
  ceiling releasing cleanly at 120 s; 1-minute peak temperatures stayed at
  **`43.0 °C` and `41.1 °C`** (`slowed 0 times`, `thermal_battery_stop=50` armed
  with 2000 ms debounce).
- **SLPI DSP + `backboardd` HID bridge**: SLPI brought up cleanly (`node 9, 8
  services`), `backboardd [OrientationDevice]` attached to `SpringBoard`
  (`setInterruptEventThresholds:1.9`), and external `hid_sensor_probe` received
  **346 accel / 346 gyro / 1,025 compass / 7 ALS** live HID events over 25 s.
- **Clean teardown & recovery**: Adreno 650 entered GMU `slumber` and released
  TrustZone zap shader, TrustZone shut down SLPI cleanly, timer returned
  (`result: returned 1441823 0`), and `./xl reboot` + ADB confirmed stock Android
  (`thyme`, `sys.boot_completed=1`).

### Full 7/7 USB Lockdown E2E on unified 7-core build (2026-12-10)

Verified all 7 native USB services in a single 210 s RAM-only session on the
unified default artifacts (`out/thyme/loader.efi` `ee415b0b...`, default XNU
kernel `a137177d...`, `root-usb-lockdown.apfs` `4d5933ad...`,
`system-hdb-20F66.apfs`) with 7 cores (`bootcpu=7 cpus=7 gpu=1
thermal_battery_stop=50 usb_gadget=2 hdb_screen=1 hdb_usb_log=1`,
`out/thyme/usb-7of7.path`, `logs/thyme-20261210/thyme-usb-7of7.*`):
- **Early boot (`t = +0.8..+9.8 s`)**: `usbmuxd ListDevices`
  (`thyme-usb-5b5078d6be63929c69d1`), Lockdown `Pair` + `ValidatePair` +
  mutual-TLS 1.2 (`ECDHE-RSA-AES256-GCM-SHA384`), `diagnostics_relay` (62080,
  `InvalidMuxFrames=0`), RAM `AFC` (62081, `Model=Xiaomi Mi 10S`, 45 B R/W/remove
  round-trip), and `syslog_relay` (62084, 3,725 B / 32 live kernel lines) all
  passed.
- **Post-SpringBoard / `lsd` (`t = +102.5..+103.8 s`)**:
  - **`com.apple.mobile.screenshotr` (62083)**: captured a crisp full-color
    **1080×2400 iOS 16.5 SpringBoard Home Screen PNG** (`2,358,887` bytes,
    showing `1:00`, `THURSDAY 10`, PM8150B `100%` charging indicator, widgets,
    and dock; archived at `logs/thyme-20261210/thyme-usb-homescreen.png`).
  - **`com.apple.mobile.installation_proxy` (62082)**: passed on first attempt
    after `lsd` registration — `Install` mutation rejected with
    `Error=PermissionDenied`, `Lookup` matched `com.apple.Preferences`
    (`/Applications/Preferences.app`, excluding missing IDs), and `Browse`
    (`ApplicationType=Any`) returned **`Total=172`** registered iOS apps with
    `Status=Complete`.
- **Recovery**: clean return (`1,441,823` bytes in `logdump`), automatic
  cold-reboot back to stock Android verified via ADB (`thyme`,
  `sys.boot_completed=1`).

### Camera subsystem (`S5KHMX` rear + `S5K3T2` front + `PM8150L` torch) (2026-12-10)

Integrated the Mi 10S (`thyme`) camera and PM8150L flash/torch stack from
`printlndarling/hakios-thyme`:
- Kernel overlays: `bsd/dev/hakios.camera.c`, `bsd/dev/hakios.thyme_umi_camera.c`,
  `bsd/dev/hakios.thyme_camera_dma.c`, `bsd/dev/hakios.torch.c`, and
  `bsd/dev/umi_rpmh.c` (`umi_rpmh_camera_vreg()` with `hakios_rsc_lock`).
- `xnu-device.patch` (`PATCH_REVERSE_CHECK_OK`, `prepare.py verify` passed):
  registers `hakios.thyme_umi_camera.c` and `hakios.thyme_camera_dma.c`, adds
  `-mgeneral-regs-only` in `bsd/conf/Makefile.arm64`, and exports
  `umi_camera_iomap_free()` from `osfmk/arm/io_map.c`.
- `loader/loader.c`: whitelists `torch=0..3`, `cam=0..7`, `cam_mode=0..6`,
  `cam_sensor=rear|wide|front`, `cam_ois_probe=0|1`, and timing/exposure args.
- Imported `tools/umi-camsensor-v2.py` to export local `RWCTAB02` sensor tables
  (`camera-s5khmx-v3.tab`, `camera-s5khmx-v19.tab`, `camera-s5k3t2.tab`, kept
  out of Git) from this phone's `/vendor/lib64/camera/com.qti.sensormodule.*`.

Isolated build `out/thyme/cam-bringup.path` (`efi/loader.efi` `e509b275...`,
`kernel.cam` `3ff9dcce...`, `root-cam.apfs` `0331f1de...`; subsequently synced
to default `out/thyme/loader.efi` `c10432ed...` and default XNU kernel) verified
on real Mi 10S hardware across two 7-core (`cpus=7`) RAM-only sessions:
- **Test 1 — Rear main `S5KHMX` + `PM8150L` `torch=1`** (`torch=1 cam=7
  cam_mode=3 cam_after=15 cam_ois_probe=1`, 90 s,
  `logs/thyme-20261210/thyme-cam-rear-s5khmx.*`):
  - `torch=1`: identified PM8150L flash LED module (`channel 97`, `type 0x18`,
    `subtype 0x4`, `rev 0`) and PMIC temperature alarm (`channel 75`, `stage 0`)
    read-only.
  - `cam=7`: captured a full **3008×2256 MIPI RAW10** frame (`stride 3760`,
    Bayer GRBG, 17 MB `camera.raw` decoded via `tools/camraw.py` to
    `thyme-cam-rear-s5khmx-0.png`); center 40,000-pixel sample confirmed live
    sensor data (`min=0, max=1013, mean=115.45, std=178.51`, 181 unique 10-bit
    levels).
- **Test 2 — Front `S5K3T2`** (`cam=7 cam_sensor=front cam_mode=2 cam_after=60`,
  95 s, `logs/thyme-20261210/thyme-cam-front-s5k3t2.*`):
  - Identified **`S5K3T2 ID 0x3142`** on front CCI, programmed mode 2
    (`1280×720`, 281+66 writes verified by readback), brought up Kona ISP
    (`IFE=0x10000001`, `bus=0x20000000`, `CSID=0x20000001`), locked `camcc PLL0`
    at `1200 MHz`, configured 4-lane D-PHY on `CSIPHY 4` + `SMMU CB6` (`SID 0x800`),
    and captured **1,152,000 exact DMA bytes** (`909` CSID packets, **`ecc=0`,
    `crc=0`, `SMMU=0/0`, `guards=1`, `fault=0`**).
  - Decoded via `./xl camera` (`thyme-cam-front-s5k3t2-0.png`, visually showing
    ceiling light fixtures in the room); all 4 front power rails released with
    `error=0` (`capture finished error=0`).
- **Recovery**: both runs returned cleanly (`result: returned 1441823 0`),
  rebooted via `./xl reboot`, and ADB confirmed stock Android (`thyme`,
  `sys.boot_completed=1`).

### iOS userspace camera streaming (`cam=5 cam_real=1`) & `AVFlashlight` (`torch=3`) (2026-12-11)

Verified the full iOS userspace camera and flashlight pipeline on the unified
default 7-core build (`out/thyme/loader.efi` `c10432ed...`, default XNU kernel
`3ff9dcce...`, isolated companion `out/thyme/cam5-torch3.path`
`root-cam5-torch3.apfs` `2ea113f9...`, 150 s RAM-only session,
`logs/thyme-20261211/thyme-cam5-torch3.*`):
- **`torch=3` (`AVFlashlight` → `mediaserverd` → `/dev/hakios-torch` → `PM8150L`)**:
  armed with `torch_max_s=5` (125 mA/ch cap); `torch_test` drove the LED on at
  25% (`250/1000`, battery `25 °C`) for 2.02 s (`182.048→184.065 s`) and turned
  it cleanly off (`enable 0000, channels 0000, target 0000 (dark)`).
- **`AVFoundation` / `mediaserverd` (`libhakios.media.dylib`)**: created the
  dual-stream virtual camera device (`Back Camera` + `Front Camera`) over
  `/dev/hakios-camera`.
- **Rear `S5KHMX` 27 MP + `AK7377` VCM (`camera_test raw 30 sensor 1`)**:
  initialized `AK7377` lens motor at CCI `0x18` (`control 0, position 0x4800`
  read back), identified `S5KHMX ID 0x1ad0` (`rev 0xa000`), streamed `6016×4512`
  (`33.9 MB/frame`) with live AE (**73 frames done, 34 given**), demosaiced a
  `3008×2256 NV12` picture (`10.18 MB` in `1297.7 ms`), and released all 3 rear
  supplies (`error=0`).
- **Live Rear → Front Switch (`camera_test raw 30 sensor 2`, `S5K3T2`)**:
  identified `S5K3T2 ID 0x3142`, streamed `1280×720` (**30/30 frames, 0 skipped,
  2.6 s**; 32 done, 31 given; `1.15 MB` frame copied in `270 us`), converged
  live AE/AWB (`11.70 ms/3.0x → 22.47 ms/16.0x`, `wb 1.19/1.53`), exported
  `640×360 NV12` via `./xl camera` (`thyme-cam5-torch3.png`, 401 KB), and
  released all 4 front rails (`error=0`).
- **Thermal & recovery**: peak 1-min temp `44.9 °C` (`slowed 0 times`), clean
  timer return (`result: returned 1441823 0`), `./xl reboot`, and ADB-verified
  recovery to stock Android (`thyme`, `sys.boot_completed=1`).

### 90 Hz OLED TE refresh, 12-bit DCS brightness, 65 s lock/wake standby & Wi-Fi survival (2026-12-13)

Integrated Mi 10S OLED display control from `printlndarling/hakios-thyme`:
- `bsd/dev/hakios.display.c`: 12-bit DCS `0x51` brightness (`kern.hakios.brightness`),
  OLED lock blanking (`kern.hakios.backlight_factor`), and 60/90 Hz TE-synced
  panel timing (`fb_hz=60|90`, `panel_seq=0|1`, `fb_te_sync=0|1`) with
  `hakios_display_scan_start()` / `hakios_display_wait_lines()` shims for
  `MiniIOMobileFramebuffer.cpp` (zero `xnu-device.patch` changes needed).
- `bsd/dev/umi_touch.c`: invokes `hakios_brightness_init()` alongside touch bring-up.
- `loader/loader.c`: whitelists `fb_hz=60|90`, `fb_te_sync=0|1`, and `panel_seq=0|1`.
- `overlays/userland/src/inject.c`: adds `thyme_brightness_fixes()` hooking
  `BKDisplayBrightnessController` and `BrightnessSystemInternal`
  (`DisplayBrightness`, `DisplayBrightnessFactorWithFade`, `DisplayBrightnessFactor`)
  to drive `kern.hakios.brightness` and `kern.hakios.backlight_factor` in `backboardd`.

Isolated build `out/thyme/lockwake-90hz.path` (`efi/loader.efi` `57a4245d...`,
`kernel.lockwake` `1b1d564d...`, `libhakios.dylib` `1e68a77b...`,
`root-lockwake.apfs` `8ab57f12...`) verified in a 175 s 7-core (`cpus=7`)
RAM-only session (`fb_scan=1 fb_hz=90 wifi=1 thermal_battery_stop=50`,
`logs/thyme-20261213/thyme-lockwake-90hz.*`):
- **Native 90 Hz TE refresh**: initial boot TE measured `60.633 Hz`; auto-probed
  Panel 0A (`seq=0`) → fell back to **Panel 0B (`seq=1`, `2f 0x2`)** and locked
  real hardware `INTF_1` TE at **`90.850 Hz`** (`1,553` phase lines, DMA idle
  after `1,198`, framebuffer rate `90 Hz`, staged copy `1,491 us`).
- **12-bit DCS `0x51` brightness & `backboardd` hooks**: `THYME brightness hooks
  installed`; brightness ready at `600 permille -> level 2489 (ok)` and slider
  writes (`500 permille -> level 2088 (ok)`) landed cleanly.
- **65 s locked OLED blanking & wake**: `rwtouch button lock` triggered
  `BrightnessSystemInternal` `factor=0.000 -> DCS 0x51 level 0 (ok)` (OLED
  pitch-black blanked) and held `factor=0` across 65 s standby; PM8150B battery
  current dropped from `535–727 mA` (screen lit) to **`121–278 mA`** (locked
  OLED off), SoC `37.2–44.6 °C`, battery `21.0–22.0 °C`, `throttles=0`. Pressing
  lock again immediately restored `factor=1000 -> DCS 0x51 level 2489 (ok)`.
- **Wi-Fi survival & recovery**: QCA6390 `en0` (`e6:8b:9b:22:8a:84`) remained
  `up running` before lock, throughout 65 s standby, and after wake, with clean
  SMMU context 6 release on return (`result: returned 1441823 0`), `./xl reboot`,
  and ADB-verified recovery to stock Android (`thyme`, `sys.boot_completed=1`).

## QCA6390 Bluetooth

Add `umi_bt=1` to boot iOS with the QCA6390 Bluetooth transport. The
kernel starts the controller with the phone's `htbtfw20.tlv` and `htnv20.bin`
and makes its H4 endpoint available to `bluetoothd`. The small APFS image
from `build-userland.sh` includes the BlueTool bridge.

For a radio-only RAM check use `umi_bt_probe=5` with the small image. The
probe loads the firmware, listens for LE reports, performs classic inquiry,
and returns to the loader after stopping the UART. On this Mi 10S it received
8 LE reports and 1 classic inquiry report. The probe and UART shutdown both
returned 0. The live iOS run also recorded successful BlueTool boot and init
requests and a connection from `bluetoothd` to the H4 endpoint. The live
session returned to Android.

For A2DP follow the [same-device audio test](https://github.com/printlndarling/hakios-thyme/blob/main/devices/thyme/docs/HISTORY-LOG.md#bluetooth-audio-route-2026-11-03).
It uses the stock `BTAudioHALPlugin.driver` from the matching iOS IPSW and the
`BTServer.le`, `.avrcp`, `.map`, `.pbap` and `bluetoothuserd` jobs. The stock bundle is kept local. Set `BT_AUDIO_HAL` to the extracted
`BTAudioHALPlugin.driver` directory and build the pair of RAM images with
`BT_BAUDRATE=3000000 ./build-userland.sh`. Pass
`umi_bt=1 bt_baud=3000000` to that image pair. For a small-image transport
test, use `umi_bt_probe=5 bt_baud=3000000`. The Mi 10S probe verified a
48 MHz UART root, controller firmware bring-up, LE reports and clean UART
shutdown at the higher speed. Builds without a requested speed use 115200
baud.

The A2DP RAM candidate reached SpringBoard with `bluetoothd` connected over
3 Mbaud H4. The playback probe found the HAL at its system path and waited
for `BluetoothA2DPOutput`. The recorded snapshots contained no headset route
or playback result. A later ADB check confirmed Android had booted.

On the follow-up RAM test the operator heard audio in the Bluetooth headset.
The operator then reported that the iOS Home Screen froze. The host stopped
receiving live Fastboot logs and later reported `no link`. The captured logs
verify the 3 Mbaud H4 connection and HAL path. The AudioQueue frame count
and headset route were outside the captured window. The phone recovered
to Android after the operator rebooted it.

A 180-second control used the same kernel, system image, 3 Mbaud transport
and HAL, with the automatic playback probe omitted from the small image.
It reached SpringBoard, returned on the loader timer and booted Android.
The control covered idle behavior. Stability during playback remains open.


A 2026-12-05 RAM test added the read-only `a2dp_trace` sampler to the
small image used by the playback probe. The large image matched the
previous A2DP build byte for byte. The sampler produced 34 sets of Mach
VM counters and selected process metrics over 264 seconds. SpringBoard,
backboardd, bluetoothd and mediaserverd kept their PIDs and accumulated
CPU time throughout the capture. BlueTool boot and init each returned 0.
The playback probe reached its 175-second route timeout, so the run
covered Bluetooth idle operation and left playback stability open. The
loader timer returned and ADB confirmed that Android finished booting.

The isolated companion and sampler source are in the directory named by
`out/thyme/a2dp-trace.path` in the build tree. Device and sampler logs are
`logs/thyme-20261205/thyme-a2dp-trace.*` under the local HakiOS workspace.


The longer same-day retest kept the same staged system image and increased
the headset route wait to 260 seconds. It selected `BluetoothA2DPOutput`,
started AudioQueue successfully and handed over all 144,000 frames of the
three-second tone. The route remained selected after playback. The user
confirmed that the interface still responded. The USB capture contains
28 heartbeat samples after frame submission, spanning 217 seconds between
the first and last of those samples. The loader returned at its timer and
ADB confirmed Android finished booting. The short test completed with the interface responsive. Longer playback
remains to verify.

The longer-window companion is in the directory named by
`out/thyme/a2dp-playback.path`. Logs are under
`logs/thyme-20261205/thyme-a2dp-playback.*`.

## LAN development access

The private RAM development scene uses the
[same-device HDB launcher and SSH configuration](https://github.com/printlndarling/hakios-thyme/blob/c5617f8bea9593f166619119e7020206c627ae61/devices/thyme/docs/debug.md#L3-L41).
The candidate contains the signed Procursus 1800 ARM64 OpenSSH bootstrap in
the system image, and the authorized key and pinned host key in its private
companion image. The boot arguments enable Wi-Fi and the launcher binds port
2222 to the phone's private `en0` address. It restricts client authentication
to the selected host and its separate Ed25519 key.

The first 2026-12-05 RAM test obtained IPv4 and reported `Server listening`
on TCP 2222. WSL reported no route, and native Windows timed out with an
incomplete ARP entry. The phone returned to Android on schedule. A stock
Android control on the same Wi-Fi reached the Windows host at layer 2 and
replied to its ping.

A second RAM test reused the system image and SSH identities. Its private
companion waited for an `en0` address, started HDB, and used the existing
`net_test wait 5 tcp` command against the configured Windows peer. The
`en0` BPF capture recorded the phone's broadcast ARP request and the
Windows host's unicast reply. Native Windows then marked the neighbor
`Reachable` and connected to TCP 2222. Pinned Ed25519 host verification
and key authentication succeeded, the shell returned `Darwin` and UID 0,
and an SFTP upload and download matched byte for byte.
The loader timer returned on schedule and ADB confirmed that Android finished
booting.

Use the phone-initiated probe when reproducing this private development
scene on the tested WLAN. A second cold start from stock Android
reproduced the ARP exchange, pinned SSH authentication and byte-for-byte
SFTP round trip. The cause of the first incomplete ARP entry remains open. The diagnostic companion is recorded in
`out/thyme/hdb-arp.path` in the kernel build tree. The loader and device
logs are under `logs/thyme-20261205/thyme-hdb-arp.*` in the local HakiOS
workspace.

### Home Screen idle baseline

The cold-start repeat kept the same kernel, private HDB companion and
system image. The scene booted with Wi-Fi enabled and no Bluetooth
playback probe. Two SSH windows recorded nine samples using `vm_stat`
and `ps`. SpringBoard stayed at PID 9 and backboardd at PID 15, with
both accumulating CPU time. The reported free pages fell from 7,122 to
1,423 in the first 26 seconds and recovered to 6,496 at the start of the
follow-up. Pageouts and swapouts stayed at zero across the samples. Keep
these values as a comparison for a reproduction, alongside any jetsam
reports or watchdog evidence. The loader returned at its timer and ADB
confirmed Android completed booting.

The local `stages/hdb-idle-sample.sh` script can be sent on stdin to the
authenticated `/var/jb/bin/sh -s`. The two sample files are
`thyme-hdb-baseline.ssh-baseline.log` and
`thyme-hdb-baseline.ssh-memory-follow.log` under `logs/thyme-20261205`.


## RPMh rails (Wi-Fi supplies)

`umi_rpmh.c` refuses to continue when a rail it asks for is missing from the command
database (`UMI RPMH: <rail> lookup matches=0; refusing`) — that is what stopped the Mi 10
Ultra's Wi-Fi. For the Mi 10S the rails in that table match the device tree exactly:

| Supply | Rail | Regulator |
|---|---|---|
| WLAN IO | `smpa4` | pm8150_s4 |
| WLAN AON | `smpa6` | pm8150_s6 |
| WLAN digital | `smpf2` | pm8009_s2 |
| WLAN RFA1 | `smpa5` | pm8150_s5 |
| WLAN RFA2 | `smpc8` | pm8150a_s8 |
| PCIe 1.8 V | `ldoa9` | pm8150_l9 |
| PCIe 0.9 V | `ldoa5` | pm8150_l5 |

Seven of seven, `smpf2` included. If a firmware update ever changes the database, the
command to run is [tools/rpmh-rails.c](tools/rpmh-rails.c): it prints the database's VRM
entries so the table can be corrected against evidence instead of guesswork.

## Traps (all reproduced on hardware)

- The command line must not carry `rd=` — the loader adds `rd=md0` itself.
- `fw-gpu/` goes next to the tree root, not under `userland/`.
- The cctools `ld64` has no TAPI support: link with the `lld` wrapper (`lld-clang-wrapper`,
  and strip CRLF if it came from a Windows checkout).
- The USB cable must be in a USB 3.0 port; a 2.0 port makes the loader fail to enumerate.

## Provenance

The device tree and the verified command line come from the `thyme-port` archive
(`dtb/thyme.dtb`, `docs/thyme-移植总结.md`, 2026-10-25, M1–M6 verified on hardware). The
driver code comes from the Mi 10 port. `docs/thyme-port-plan.md` and
`docs/thyme-port-summary.md` keep that archive's notes.
