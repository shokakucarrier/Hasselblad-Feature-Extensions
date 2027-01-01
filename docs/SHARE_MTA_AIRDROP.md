# X2D 100C 机内无线分享（互传联盟 MTA + Apple AirDrop）研究与实现现状

本文档记录 **Hasselblad X2D 100C（固件 4.2.0）** 原生回放「分享」功能的底层逆向研究、统一架构设计、实机性能基准与当前交付现状（对应 `main` 分支提交 `1452f94` → `66d4d7c`）。

---

## 1. 当前成品现状总览

| 模块 | 当前状态 | 核心能力与实机验证情况 |
| --- | --- | --- |
| **原生回放分享页（`ShareAttachment`）** | ✅ 已整合实机验证 | 接入回放顶栏分享入口；内置「互传联盟」「AirDrop」「QuickShare（占位）」「传输RAW」；严格手风琴互斥展开；共享手机/平板/电脑 SVG 图标与哈苏橙/绿/红进度条；支持最多 **12 台**设备横向滑动选择与 2 行省略防重叠。 |
| **互传联盟（MTA）** | ✅ 已整合实机验证 | 支持跨品牌 Android/PC 互传联盟 BLE 发现、品牌与设备类型解析、`CHAR_P2P` GATT 握手、自动切换 5 GHz `DIRECT-X2-Hasselblad` WFA P2P GO 热点，以及流式 ZIP + TLS 传输 JPG/HIF/3FR。 |
| **Apple AirDrop（Route B）** | ✅ 已整合实机验证 | 全自研零内核模块改造方案：直连 BSA UIPC 发送 Apple Continuity `0x05` BLE 自动唤醒信标 + BCM43752A2 Route 2 固件热加载硬件 A-MPDU（`ADDBA win=64`、`VHT80 2SS MCS5`）+ 用户态 AWDL / IPv6 / TLS / DVZip 协议栈；零弹窗 `/Discover` 真实设备名解析并自动过滤“仅限联系人”设备；实机纯 `/Upload` 速率 **4.5–5.7 MB/s**。 |
| **统一无线/蓝牙守护进程（`x2d-mta`）** | ✅ 已整合实机验证 | 单进程单工作线程串行管理 `RADIO_STOCK ↔ RADIO_MTA ↔ RADIO_AWDL` 状态切换、BLE 所有权（与 `bt_bsa_app` 协调）、照片路径解析（SSD / CFexpress、JPG/HIF/3FR）及 `127.0.0.1:48443` UDP IPC。 |
| **QuickShare** | ⏳ UI 占位预留 | 已在分享页预留行位，暂未实现协议栈。 |

---

## 2. 总体系统架构

```text
+-------------------------------------------------------------------+
|  camera-gui  (LD_PRELOAD: /system/lib64/libx2d_native_menu.so)    |
|  - ShareAttachment (share_attachment.{hpp,cpp})                   |
|    * 互斥展开: 互传联盟 <-> AirDrop                               |
|    * 设备栏: 12 槽位 / 4 格视口 / 触摸横向滑动 / 2行裁剪省略       |
|    * 电源协调: FactoryField::WifiPower 自动启停与延迟回收          |
|  - UDP IPC Client (mta_share_client.{h,c})                        |
+----------------------------------+--------------------------------+
                                   | Loopback UDP 127.0.0.1:48443
                                   | Magic "MTA3" (x2d_mta_ipc.h, max 12 peers)
+----------------------------------v--------------------------------+
|  /system/bin/x2d-mta  (init service, u:r:shell:s0)                |
|  - 统一状态机 (x2d_mta_main.c): RADIO_STOCK <-> MTA <-> AWDL      |
|  - 照片解析器: SSD & CFexpress 多卷扫描 + JPG/HIF/3FR 切换         |
|  +------------------------------+-------------------------------+ |
|  | MTA 引擎                     | AirDrop 引擎 (BSS 静态实例)    | |
|  | - x2d_bsa_ble.h (扫描/GATT)  | - x2d_airdrop_engine.h        | |
|  | - x2d_mta_proto.h            | - x2d_airdrop_ble.h (0x05唤醒) | |
|  | - x2d_mta_server.h (TLS WS)  | - x2d_airdrop_awdl.h / net6.h | |
|  | - x2d_zip_stream.h           | - x2d_airdrop_tls6.h / dvzip  | |
|  +--------------+---------------+---------------+---------------+ |
+-----------------|-------------------------------|-----------------+
                  |                               |
     +------------v------------+     +------------v------------+
     | bsa_server UIPC Socket  |     | BCM43752A2 (bcmdhd)     |
     | /data/misc/bsa/         |     | wlan0 + hostapd / wl    |
     | bt-daemon-socket        |     | Route 2 FW 热加载常驻    |
     +-------------------------+     +-------------------------+
```

---

## 3. 互传联盟（MTA）研究与实现

1. **BLE 发现与去重（[x2d_bsa_ble.h](../x2d/src/mta_share/x2d_bsa_ble.h)、[x2d_mta_proto.h](../x2d/src/mta_share/x2d_mta_proto.h)）**
   - 直接通过 Broadcom BSA UIPC 协议（4 字节帧头）与相机内置 `bsa_server` 通信，在分享会话期间暂停原厂 `bt_bsa_app` 并在退出时恢复。
   - 解析互传联盟厂商广播包（品牌 ID、5 GHz 支持位、`sender_id`、设备名与设备类型），并针对手机 BLE RPA 随机地址轮换做按 `(brand_id, sender_id)` / 设备名去重。
2. **GATT 握手与 5 GHz P2P GO 通道（[x2d_mta_main.c](../x2d/src/mta_share/x2d_mta_main.c)）**
   - 自动备份原厂 `/data/misc/wifi/hostapd.conf` 至 `/tmp/x2d_hostapd_orig.conf`，切换至 `DIRECT-X2-Hasselblad` SSID 并注入 WFA P2P GO `vendor_elements` IE，满足 Android `WifiP2pConfig` 快速接入要求；退出时完整还原原厂配置。
   - 通过 BLE GATT 写入 `CHAR_P2P` JSON 凭证（SSID、PSK、MAC、端口 8443、5 GHz 频点）。
3. **流式传输服务（[x2d_mta_server.h](../x2d/src/mta_share/x2d_mta_server.h)、[x2d_zip_stream.h](../x2d/src/mta_share/x2d_zip_stream.h)）**
   - 内置轻量 TLS HTTP/WebSocket 服务端与零落地流式 ZIP 打包器，直接从 SSD / CFexpress 读取原始文件并通过实时进度回调更新 UI 进度条。

---

## 4. Apple AirDrop 底层研究与 Route B 硬件加速实现

由于 X2D 4.2.0 内核与 `bcmdhd.ko` 不原生支持 macOS/iOS 私有 AWDL 协议，我们采用**纯用户态协议栈 + BCM43752A2 Wi-Fi 固件最小化热补丁**的路线，不修改内核、不修改原厂 `bcmdhd.ko`、不触碰原厂 `/vendor/firmware` 与备用槽 Slot 1。

### 4.1 BLE 自动唤醒（Apple Continuity Type `0x05`）
- 实现文件：[x2d_airdrop_ble.h](../x2d/src/airdrop_share/x2d_airdrop_ble.h)
- Apple 设备在休眠或未主动打开 AirDrop 面板时默认关闭 AWDL 监听；通过直连 `bsa_server` UIPC 发送 Apple Manufacturer Specific Data（Company ID `0x004C`，Continuity Type `0x05`）广播，并在扫描期间每 12 秒自动刷新一次，可在零额外后台进程的情况下唤醒附近亮屏的 iPhone / iPad / Mac 进入 AWDL 社会信道（Ch 149/80）。

### 4.2 BCM43752A2 Route 2 固件热补丁与 Route B 硬件 A-MPDU
- 补丁生成脚本：[patch_bcm43752_awdl.py](../x2d/src/airdrop_share/patch_bcm43752_awdl.py)
- **安全热加载机制**：补丁固件存放在 `/data/misc/wifi/fw_bcm43752a2_ag.bin`（717,241 B），首次进入分享功能时由 `x2d-mta` 写入 `/sys/module/bcmdhd/parameters/firmware_path` 并热加载一次，随后常驻直至相机重启（重启即自动恢复原厂固件，实测对相机其他功能无副作用）。
- **Route A → Route B 演进**：
  - **Route A（单帧软件注入）**：每帧独立经 `0x88B6` 发送，受限于空口帧间隔与确认开销，吞吐存在上限。
  - **Route B（硬件 A-MPDU 聚合）**：在固件中为目标 peer 分配临时 SCB（`X2D_AD2X_AMPDU_SETUP`），通过 `ADDBA-Req/Resp` 协商 `win=64` 聚合窗口，利用 `0x88B6` 的 `FLAG_MORE` / `FLAG_AMPDU` 标记在用户态按批（`batch_max=32`）送入固件硬件聚合队列，并在重传前发送 20 字节 BlockAckReq（BAR）刷新接收窗口；传输结束后安全回收 SCB。
- **自适应速率阶梯（`X2D_AD_ENG_RATE_LADDER`）**：默认锁定 **VHT80 2SS MCS5（468 Mbps，`0x02030025`）**，仅在持续高重传或硬停顿时逐级回落，避免瞬时抖动误降到 65 Mbps。

### 4.3 用户态 AWDL / IPv6 / TLS / AirDrop 完整协议栈
- **AWDL 同步与帧编解码（[x2d_airdrop_awdl.h](../x2d/src/airdrop_share/x2d_airdrop_awdl.h)）**：实现 PSF / MIF Action 帧解析与构建、EAW 时隙计算、多设备 MAC 隔离、`decap_ipv6_next` A-MSDU 解包及上传期间 `m_int=200ms` 同步保活。
- **轻量 IPv6 + TCP 栈（[x2d_airdrop_net6.h](../x2d/src/airdrop_share/x2d_airdrop_net6.h)）**：实现 Link-Local 地址映射、ICMPv6 NDP 应答、RFC 6675 SACK 与防回绕快速重传冷却，支持 512 KB TX / 64 KB RX 环形缓冲。
- **TLS 1.2/1.3 与 AirDrop HTTPS 流程（[x2d_airdrop_tls6.h](../x2d/src/airdrop_share/x2d_airdrop_tls6.h)、[x2d_airdrop_client.h](../x2d/src/airdrop_share/x2d_airdrop_client.h)、[x2d_airdrop_dvzip.h](../x2d/src/airdrop_share/x2d_airdrop_dvzip.h)）**：
  - 动态 `dlopen` 相机系统 OpenSSL，提供内存 BIO 桥接。
  - **设备发现与“仅限联系人”过滤**：通过 mDNS `_airdrop._tcp.local` 发现后，自动发起零弹窗 `/Discover` 获取真实 `ReceiverComputerName` 与 `ReceiverModelName`（自动分类为 iPhone / iPad / Mac 图标）；仅将真正返回 `ReceiverComputerName` 的设备标记为 `name_resolved` 并上报给 UI，从而彻底排除“仅限联系人”模式下仅暴露 `Apple (xxxx)` 占位的不可投送设备。
  - **投送流水线**：`/Discover` → `/Ask`（支持发送前瞬态通道休眠自动重试 1 次）→ 流式 CPIO+gzip `application/x-dvzip` `/Upload`（实时进度回调 + 取消支持）。

---

## 5. 统一无线/蓝牙状态机与实机排坑总结

在将 MTA 与 AirDrop 深度整合到同一页面后，实机验证暴露了 4 个关键底层硬件约束，均已在统一状态机中根治：

1. **与 `camera-system` 的 `WifiPower` 上电竞态（曾触发 `bcmdhd` 内核重启）**
   - **实证**：系统设置 Wi-Fi 关闭时，`/sys/class/net/wlan0/address` 依然存在（占位 MAC 为 `00:90:4c:11:22:33`、`flags` 为 `DOWN`）。若在 `camera-system` 正在执行 `WL_REG_ON` 上电与 `hostapd` 初始化期间并发调用 `wl` / `ip link` ioctl，会直接触发 Broadcom SPRD `bcmdhd` 驱动异常重启。
   - **解决**：`wlan0_iface_ready_up()` 通过纯 `sysfs` 被动等待 `IFF_UP` 且非占位 MAC，并在初始由关闭拉起时额外等待 `hostapd` 启动稳定后再接管 `wlan0`；初始化期绝不高频轮询 `wl`。退出分享页时将关闭 Wi-Fi 延迟至 `1.2s`，确保 AWDL 清理完全结束后再由系统断电。
2. **`hostapd` 退出后 `cfg80211` 残留污染导致 `wl bss` 卡死 `down`**
   - **实证**：只要 `hostapd` 在 `wlan0` 上运行过，仅 `kill hostapd` 后直接执行 `wl up` / `wl bss up` 时驱动仍处于 `bss down`，导致 `AirDrop → 互传联盟 → AirDrop` 或关闭重开后无法收包。
   - **解决**：抽象单一边界原语 `x2d_ad_eng_reset_wlan0_clean(ifname, set_ap_ip)`：所有 `hostapd ↔ AWDL` 切换边界统一同步等待 `hostapd` 进程退出 → `ip link set wlan0 down` →（首次热加载 Route 2 固件）→ `ip link set wlan0 up` → `1.0s` 被动稳定，保证每次进入 AWDL 或 `hostapd` 都处于 100% 干净的驱动初始态。
3. **Android Bionic 1 MB 线程栈溢出（`SIGSEGV`）**
   - `x2d_ad_engine_t` 含 512 KB TX + 64 KB RX 缓冲（约 620 KB），将其移出栈区改为 BSS 静态实例 `static x2d_ad_engine_t g_ad_eng;`，同时将 `daemon_worker_fn` 栈设为 2 MB。
4. **互传联盟 GATT 传输后切回 AirDrop 扫描失效**
   - 修正 `x2d_ad_engine_scan_step()` 误用可能被上次 MTA 传输置位的全局 `g_srv_stop`（改用本次扫描局部 `scan_abort`），并在 `RADIO_MTA → RADIO_AWDL` 切换时向 `bsa_server` 重新下发 `X2D_BSA_OP_BLE_ENABLE`。

---

## 6. 原生回放分享 UI（`ShareAttachment`）设计

实现文件：[share_attachment.hpp](../x2d/src/installer_hardening/native_ui/share_attachment.hpp)、[share_attachment.cpp](../x2d/src/installer_hardening/native_ui/share_attachment.cpp)、[mta_share_client.c](../x2d/src/installer_hardening/native_ui/mta_share_client.c)

- **严格手风琴互斥**：展开「互传联盟」自动折叠「AirDrop」，反之亦然；传输进行中锁定协议切换与「传输RAW」开关，防止并发冲突。切换协议期间立即清零缓存 `active_proto`，准确显示「切换模式中…」。
- **长设备名防重叠**：修正 Qt `Text.ElideRight` 枚举值为 `1`（旧版误用 `3 = ElideNone`），采用顶部对齐、`wrapMode = 3`（最多 2 行）+ 左右内边距 + 卡片与文本双重 `clip = true`，彻底消除如 `Sakuragawa's Mac Studio SE` 等长名称重叠。
- **多端横向滑动交互**：IPC 与 UI 设备槽位扩展至 `12` 台；单屏固定展示 4 个宽敞设备位，超过 4 台时第 5 台在右侧露边提示并在底部显示滚动指示条；由统一 `shelfMouse_` 覆盖层处理按压/滑动/抬起，滑动阈值 `14 * sx` 严格区分滑动浏览与点击投送，切协议或关闭页面自动归零滚动位置。

---

## 7. 实机性能基准与测试验证

### 7.1 X2D 100C 实机 AirDrop 传输基准（Route B 硬件 A-MPDU）

| 测试场景 | 目标设备 | 测试照片与大小 | 纯 `/Upload` 耗时 | 实测速率 | 硬件重传率 / 协商档位 |
| --- | --- | --- | --- | --- | --- |
| 基线 CLI (`1452f94`) | iPad | `B0003875.JPG` (35.71 MiB) | ~6.6 s | **5.66 MB/s** | 2.10% / VHT80 2SS MCS5 |
| 基线 CLI (`1452f94`) | iPhone X | `B0003875.JPG` (35.71 MiB) | ~8.6 s | **4.35 MB/s** | 2.00% / VHT80 2SS MCS5 |
| 基线 CLI (`1452f94`) | Mac Studio | `B0003875.JPG` (35.71 MiB) | ~8.7 s | **4.30 MB/s** | 2.17% / VHT80 2SS MCS5 |
| 整合分享页 (`x2d-mta`) | iPhone | `B0003875.JPG` (35.71 MiB) | 7.78 s | **4.81 MB/s (4.59 MiB/s)** | 3.07% / `ridx=1` 锁定 |
| 整合分享页 (`x2d-mta`) | Mac Studio | `B0003875.JPG` (35.71 MiB) | 7.13 s | **5.25 MB/s (5.01 MiB/s)** | 2.85% / `ridx=1` 锁定 |
| 整合分享页 (`66d4d7c`, MTA→AirDrop 切换后) | Mac Studio | `B0003871.JPG` (53.19 MiB / 55.8 MB) | 12.34 s | **4.52 MB/s (4.31 MiB/s)** | 3.84% / `ridx=1` 锁定、`err=0` |

### 7.2 主机端单元测试（全部 PASS）
- [tests/test_airdrop_share.c](../x2d/src/airdrop_share/tests/test_airdrop_share.c)：BLE 唤醒载荷、bplist 往返、DVZip CPIO 流、mDNS 解析、本地回环 `/Discover → /Ask → /Upload` 全流程。
- [tests/test_airdrop_awdl.c](../x2d/src/airdrop_share/tests/test_airdrop_awdl.c)：AWDL Action 帧、EAW 时隙调度、802.11/mDNS 数据帧、ICMPv6 NDP + TCP 3 次握手、iPadOS 27 兼容、Route B A-MPDU / ADDBA / `0x88B6`。
- [test_mta_share.c](../x2d/src/mta_share/test_mta_share.c)：流式 ZIP、MTA BLE 广播与 JSON 编解码、RFC 6455 WebSocket、BSA UIPC 帧编解码。

---

## 8. 源码清单、构建产物与安全边界

### 8.1 核心源码清单
- **AirDrop 核心协议与固件补丁**：
  - [x2d_airdrop_engine.h](../x2d/src/airdrop_share/x2d_airdrop_engine.h)（整合引擎与统一 `wlan0` 复位原语）
  - [x2d_airdrop_awdl.h](../x2d/src/airdrop_share/x2d_airdrop_awdl.h)、[x2d_airdrop_net6.h](../x2d/src/airdrop_share/x2d_airdrop_net6.h)、[x2d_airdrop_tls6.h](../x2d/src/airdrop_share/x2d_airdrop_tls6.h)、[x2d_airdrop_ble.h](../x2d/src/airdrop_share/x2d_airdrop_ble.h)
  - [x2d_airdrop_client.h](../x2d/src/airdrop_share/x2d_airdrop_client.h)、[x2d_airdrop_mdns.h](../x2d/src/airdrop_share/x2d_airdrop_mdns.h)、[x2d_airdrop_bplist.h](../x2d/src/airdrop_share/x2d_airdrop_bplist.h)、[x2d_airdrop_dvzip.h](../x2d/src/airdrop_share/x2d_airdrop_dvzip.h)
  - [patch_bcm43752_awdl.py](../x2d/src/airdrop_share/patch_bcm43752_awdl.py)（Route 2 Wi-Fi 固件补丁器）、[x2d_awdl_ctl.c](../x2d/src/airdrop_share/x2d_awdl_ctl.c)（独立命令行调试/压测工具）
- **统一守护进程与 MTA**：
  - [x2d_mta_main.c](../x2d/src/mta_share/x2d_mta_main.c)、[x2d_mta_ipc.h](../x2d/src/mta_share/x2d_mta_ipc.h)、[x2d_bsa_ble.h](../x2d/src/mta_share/x2d_bsa_ble.h)、[x2d_mta_proto.h](../x2d/src/mta_share/x2d_mta_proto.h)、[x2d_mta_server.h](../x2d/src/mta_share/x2d_mta_server.h)、[x2d_zip_stream.h](../x2d/src/mta_share/x2d_zip_stream.h)
- **原生分享 UI 与构建脚本**：
  - [share_attachment.hpp](../x2d/src/installer_hardening/native_ui/share_attachment.hpp)、[share_attachment.cpp](../x2d/src/installer_hardening/native_ui/share_attachment.cpp)、[mta_share_client.h](../x2d/src/installer_hardening/native_ui/mta_share_client.h)、[mta_share_client.c](../x2d/src/installer_hardening/native_ui/mta_share_client.c)
  - [build_x2d_payload.py](../scripts/build_x2d_payload.py)（已补充 OpenSSL 4 `libcrypto.so.4` 兼容）

### 8.2 当前机内与本地同步产物（commit `66d4d7c`）
- `/system/bin/x2d-mta` ↔ `outputs/deploy/x2d-mta`（`sha256: a5271ac3769530d61f5b7ebf5fabf972fbf0aaccd70ba4aab85184e525c74fa7`）
- `/system/lib64/libx2d_native_menu.so` ↔ `outputs/deploy/libx2d_native_menu.so`（`sha256: ee3b4d37ae283f9bede56f52e6ce47e10af7814f48899d9a3385b6a85427ffdc`）
- `/data/misc/wifi/fw_bcm43752a2_ag.bin`（Route 2 热加载补丁固件，717,241 B）

### 8.3 安全与可逆边界
- **零原厂破坏**：不修改备用槽 Slot 1、不修改原厂 `bcmdhd.ko` 与 `/vendor/firmware/fw_bcm43752a2_ag.bin`、不修改用户 DCIM 照片。
- **分区保护**：所有部署操作完成后立即执行 `sync && mount -o remount,ro /system`，保持 `/system` 只读挂载。
- **固件可逆**：Route 2 固件仅在运行期热加载，相机重启即恢复原厂 Wi-Fi 固件。

---

## 9. 后续规划

- **安装包集成**：将 Route 2 Wi-Fi 固件补丁生成与新版 `x2d-mta`、`libx2d_native_menu.so` 纳入 `build_x2d_payload.py` 与 `install.sh` 一键发布包清单。
- **QuickShare 协议支持**：利用已预留的分享页行位与统一 `x2d-mta` 状态机接入 Android / Windows Nearby QuickShare。
- **多选批量分享**：在回放多选模式下支持一次向 MTA 或 AirDrop 投送多张照片（底层 `x2d_airdrop_client.h` 与 `x2d_zip_stream.h` 已原生支持多文件流式打包）。
