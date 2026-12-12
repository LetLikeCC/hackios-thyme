# HackiOS on Xiaomi Mi 10S（`thyme`）

[English](README.md) | **简体中文**

本项目是面向 **小米 10S**（`thyme`，M2102J2SC，骁龙 870 / SM8250-AC，Adreno 650）的 HackiOS 设备适配包，用于在 HackiOS XNU 代码树上通过 USB 以 **纯 RAM 模式（不刷写闪存）** 引导苹果开源 XNU 内核（`xnu-8796.121.2`，对应 iOS 16.5）并运行原版 iOS 16.5（20F66）用户空间。

> **分支说明**：默认分支 `thyme-local` 持续记录小米 10S 本机点亮与真机实测提交；`main` 分支原样保留上游 `azzlantern/hackios-thyme` 基线（`be4e3ed`）。

## 当前状态

本项目属于实验性研究工程，已在一台小米 10S 真机上通过 **纯 RAM** USB 会话（`fastboot boot` + `xl ramdisk`，零闪存写入）完成验证，并支持安全返回原厂 Android。它**不是**可刷机 ROM，也**不可作为主力机日常系统使用**。

| 子系统 | 小米 10S（`thyme`）真机已验证状态 |
|---|---|
| RAM 启动与回收 | UEFI + `xnuloader` → XNU（Darwin 22.5.0）**4 核、5 核与 7 核**（`cpus=7`，全部 7 颗非 UEFI 物理核 1–7）进入 iOS 16.5 SpringBoard；支持定时返回与温控有序退出，ADB 复核安全恢复原厂 Android |
| 显示、触控与 GPU | 1080×2340 OLED 屏幕（`0x9c000000`，Panel 0B `seq=1`）、**原生 90 Hz TE 同步刷新（`90.850 Hz`，`fb_hz=90`）**、**12-bit DCS `0x51` 亮度与锁屏 OLED 真息屏**（`kern.hakios.brightness` / `backlight_factor`，65 秒息屏待机电流降至 `121–278 mA`、亮屏 `535–727 mA`，唤醒秒亮）、ST FTS 多点触控、Adreno 650 硬件渲染（`Mesa 25.0.7; FD650`，zap 窗口 `0x8c41a000`） |
| 按键、电量计与温控 | PM8150 电源/音量键；PM8150B FG Gen4 电池遥测；**25/25** 路 TSENS 芯片温度通道有效；电池温度毛刺过滤（`>= 80 °C`）与 2000 ms 防抖 `thermal_battery_stop=`、受控被动热降频闭环（`thermal_passive=52/55`）及有序热退出均已实测通过 |
| CPU 调频与 EPSS 周期校准 | **4/5/7 核**全三频域 EPSS 硬件周期校准（`614.4–2841.6 MHz`，稳态误差 ≤ ±0.8 ppm，7 线程满载 `236.7k blk/s`，较 4 线程 +34.5%）与 DVFS 升档阈值调优；已实测确认 Silver `row 0` 硬件地板（`403.2 MHz`）及多核满载下 Prime 硬件 LMh 钳制（`2841.6 MHz`） |
| Wi-Fi 与局域网调试 | QCA6390 PCIe/ath11k 扫描、WPA2-PSK 入网、IPv4、HTTPS 200、**跨 65 秒锁屏/唤醒 `en0` 在线保持**与干净停机；局域网公钥 SSH / SFTP 调试畅通 |
| 蓝牙 | QCA6390 3 Mbaud H4 通道、BlueTool 初始化与 A2DP 短音播放通过（播放后界面保持响应） |
| SLPI 传感器与 HID 桥接 | Hexagon SLPI DSP（`pil_slpi_region@88c00000`，TrustZone PIL 启动与干净下电）、GLINK/QRTR/FastRPC、73 次 SNS QMI 响应 0 错误；加速度计、陀螺仪、磁力计、前后光感与气压计全部出真值；`backboardd` 虚拟 HID 服务（`overlays/userland/src/inject.c`）已完成端到端实测，独立外部 iOS `IOHIDEventSystemClient` 客户端实收 ACCEL / GYRO / COMPASS / ALS 实时事件 |
| 原生 USB、`usbmux` 与 Lockdown | UEFI → XNU 显式 DWC_usb31 交接（`fastboot oem run-no-usb`、`hakios.thyme_usb.c` + `hakios.thyme_usbmux.c`），Windows 系统自带 WinUSB 免驱识别（`VID 0x1209 / PID 0x0001`），实测通过 USB 2.0 高速 512B 双向 Bulk 环回（`usb_gadget=1`，768 次传输 / 329 KB 零错误）、`usbmux` v2 协议握手（`usb_gadget=2`），以及 7 核下经 `tools/usbmux-winusb.py` 的用户态 `lockdown-usb` **全 7/7 服务**：`QueryType`/`GetValue`、设备端 2048-bit RSA 密钥、`Pair`/`ValidatePair` 与双向 TLS 1.2（`ECDHE-RSA-AES256-GCM-SHA384`）、`diagnostics_relay`（零错包）、RAM `AFC` 文件读写回环、`syslog_relay` 实时内核日志流（`hdb_usb_log=1`）、`screenshotr` 1080×2400 SpringBoard 主屏 PNG 截图（`hdb_screen=1`）与 `installation_proxy`（`Browse` 172 个已注册应用、`Lookup` 与 `Install` 拒绝安全边界）；退出时干净停机并自动重启恢复 Android |
| 相机与闪光灯 | Kona CamCC + CSIPHY + CSID480 + IFE-lite48x + SMMU DMA（`hakios.camera.c`、`hakios.thyme_umi_camera.c`、`hakios.thyme_camera_dma.c`、`hakios.torch.c`、`umi_rpmh.c`）；7 核真机已实测：`PM8150L` 闪光灯经 **`AVFlashlight` / `/dev/hakios-torch`** 亮灭闭环（`torch=3`）、**`AVFoundation` / `mediaserverd`** 双摄注册（`cam=5 cam_real=1`）、后置 **`S5KHMX`**（`ID 0x1ad0` + `AK7377` 马达 `0x18`）27 MP 连续流（73 帧）与 3008×2256 RAW10/NV12、以及实时切前置 **`S5K3T2`**（`ID 0x3142`）1280×720 连续流（**30/30 零跳帧**、实时 AE/AWB、`ecc=0/crc=0/SMMU=0/0`，`xl camera` 导出 NV12 成片） |

### 尚未完成 / 待验证项

- **充电控制**：PM8150B FG Gen4 电池电量与温度遥测已打通，主动充放电策略仍由既有固件接管。
- **`Camera.app` 前台拍照录像落盘、蜂窝网络、GNSS 定位与长待机功耗**：后置 `S5KHMX` + `AK7377` 马达、前置 `S5K3T2` 实时流与切换（`/dev/hakios-camera` + `AVFoundation`）及 `AVFlashlight`（`torch=3`）均已验收；前台拍照保存、蜂窝、GNSS 与长待机功耗待逐项验收。
- **GPU 状态残留说明**：部分 GPU 运行结束后，TrustZone/GPU 状态可能需要重启一次后再进行下一轮 GPU 测试。

## 致谢

- **OOSEX GANG** — HackiOS 上游核心工程：XNU 补丁、EFI 引导器、UEFI 移植与 Wi-Fi 兼容层（[upstream](https://github.com/oosexgang/hackios-xnu-kernel)）。
- **JopangJovan** — `hackios-xnu-kernel-umi` / `hackios-xnu-userland-umi`，本仓库驱动覆盖层源自的小米 10（`umi`）设备包（ST FTS 触控、Adreno 650、RPMh、显示等）。
- **azzlantern** — `azzlantern/hackios-thyme`，本仓库的小米 10S 设备包上游基线（`be4e3ed`）。
- **printlndarling** — `printlndarling/hakios-thyme`，为本机 SLPI 传感器驱动（`hakios.thyme_slpi.c`）、`backboardd` 虚拟 HID 传感器桥接与 DVFS 阈值调优提供了重要参考。
- **DBC1349** — 小米 10 至尊纪念版（`cas`）移植作者，率先在 SM8250 平台上打通触控、GPU 与 Wi-Fi。
- **chenbiwei520-alt** — 2026-10-25 小米 10S 早期点亮（M1–M6）贡献者，提供了设备树、zap 窗口修正与早期引导参数归档（见 `docs/thyme-port-*.md`）。
- **Project Silicium** — 提供引导镜像所基于的 Mu-Silicium EDK2 UEFI 移植。

## 目录结构

| 路径 | 说明 |
|---|---|
| `devices/thyme/` | 设备适配包核心：内核/用户态/Wi-Fi 覆盖层（`overlays/`）、EFI 引导器源码（`loader/`）、构建与运行脚本，以及完整真机验证记录 [devices/thyme/THYME.md](devices/thyme/THYME.md) |
| `docs/thyme-port-plan.md` | 小米 10S 早期移植方案与硬件调研笔记 |
| `docs/thyme-port-summary.md` | 早期 M1–M6 真机点亮里程碑总结 |
| `legacy/` | 2026-10-24 初版试验归档（已由 `devices/thyme/` 替代，保留实测数据与 SM8250 UEFI 预编译件） |
| `AGENTS.md` | 贡献者与编程代理协作约定 |

本仓库是**独立设备适配包，而非完整的 XNU 内核源码树**：使用时需通过 `THYME_ROOT` 叠加到 HackiOS XNU 工作区（`hackios-xnu-kernel-umi`）上进行构建。

## 构建与运行（纯 RAM 模式）

将 `THYME_ROOT` 指向你的 HackiOS XNU 工作区目录：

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

注意事项：
- 请将本机提取的小米 10S `device-tree.dtb` 放置于 `devices/thyme/prebuilt/device-tree.dtb`（该文件不纳入 Git 跟踪）。
- 启用 Wi-Fi（`wifi=1`）时，需传入原厂 Android/HyperOS 的 MAC 地址参数 `wifi_mac=<address>`（来自 `/sys/class/net/wlan0/address`）。
- 启用 SLPI 传感器（`slpi=1`）时，需从本机提取原厂签名固件 `slpi.mdt` / `slpi.b00..b20` 及传感器配置文件打包至伴随 APFS 镜像的 `fw/slpi.*` 与 `fw/sensors/*`。
- 完整引导参数说明、真机数据与踩坑记录见 [devices/thyme/THYME.md](devices/thyme/THYME.md)。

## 安全提示

全部适配与测试均严格运行在 **RAM** 中（`fastboot boot` + `xl ramdisk`），每次重启后通过 USB 重新加载系统镜像，不会改写手机闪存分区。在未建立完整分区备份与救砖方案前，请始终保持纯 RAM 启动模式。

## 许可与声明

- **本仓库不包含任何 Apple / iOS 系统文件或厂商专有固件二进制。** 父仓库中的 `ios165/fetch.sh` 直接从 Apple CDN 获取 iOS 16.5 IPSW；设备相关专有固件（`a650_*`、QCA6390、SLPI 与传感器配置等）均需用户自行从本机提取。
- XNU 修改部分属于 XNU 的衍生作品，遵循 **APSL 2.0** 协议发布（见 [LICENSE](LICENSE)）；本仓库新增的脚本与文档除另有说明外均适用同一协议。
- `legacy/prebuilt/uefi_sm8250/` 保留了上游声明与校验哈希，再分发前请查阅该目录下的 `README.md`。
- HackiOS 为独立研究项目，与 Apple Inc. 无任何关联，亦未获得 Apple Inc. 授权或背书。iOS、iPhone 与 Apple 均为 Apple Inc. 的注册商标。
