# Hasselblad X2D 100C Feature Extensions (Rev 28 · ADB Edition)

**简体中文** | [English](README.en.md)

> **风险警告**：修改相机 `/system` 分区存在变砖或功能异常风险。本工具仅适配第一代 **Hasselblad X2D 100C（固件 4.2.0）**，安装前会强制核验固件版本与原厂 `/system` 全盘基线，绝不修改任何原厂核心二进制。

面向第一代 **Hasselblad X2D 100C（固件 4.2.0）** 的开源功能扩展套件：包含 **Rev 28 连续伺服对焦（AF-C）/ 60Hz 3D 追踪 / 机内 YOLO11n 主体识别**、**回放页原生无线快传（互传联盟 MTA v1 + Apple AirDrop）**、**神牛尼康口无线 TTL**、**400MP/1600MP MultiShot** 与跨平台单文件 ADB 安装工具链（零 Phocus 依赖，支持 Linux / macOS / Windows）。

## 文档导航

1. **[安装、构建与使用指南](docs/INSTALL.md)**：默认 TUI 交互入口（`install.sh` / `install.bat`）、自动安装本地 `adb`、`--dry-run` / `--simulate-stock` 预演与源码编译。
2. **[卸载模式与 4.2.0 原厂文件校验参考](docs/UNINSTALL_AND_VERIFY.md)**：一键恢复纯净原厂 4.2.0（含全部遥测、模型与偏好清理）以及 1,069 项 `/system` 基线与 5/5 核心哈希校验机制。
3. **[AF-C Rev 28 技术架构、演进记录与三档调参参考](docs/AFC_TUNING.md)**：Rev 16→28 完整演进记录、零延迟总线直连 PDAF ROI、Kalman Z 轴预测与 CDAF 粗扫防火墙、三档「快速 / 中等 / 稳健」参数对照与闭环虚拟对焦模拟器。
4. **[无线快传技术文档（MTA v1 + AirDrop）](docs/SHARE_MTA_AIRDROP.md)**：互传联盟与原生 AWDL AirDrop 协议栈、BCM43752 固件补丁与统一守护进程设计。

---

## 核心功能（Rev 28）

| 功能 | 说明 | 源码入口 |
| --- | --- | --- |
| **AF-C 连续伺服引擎（Rev 28）** | 基于 `libaaa.so` GOT 钩子的 PDAF 主导连续追焦：零延迟共享内存总线直连 PDAF ROI（主体内核限幅 `0.11×0.13`）、连续飞行中伺服改道、60Hz Kalman Z 轴速度预测与智能 Lock-On 遮挡滑行、`alg_set_peak_range` CDAF 粗扫防火墙、DFD 离焦深度盲区辅助与在线 $\kappa^2$ 自标定、1944×1248 被动锐度门控、EV 中性取景快门下限与 2 秒逐帧黑匣子（`/tmp/x2d-afc-trace.csv`）；配套主机端闭环虚拟对焦模拟器；**AF-S 保持 100% 原厂未改动**。 | [afc_observer](x2d/src/afc_observer/) · [sim](x2d/src/afc_observer/sim/) |
| **AF-C 3D 追踪对焦（60Hz · 三档联动）** | 类尼康 3D-Tracking 实时目标追踪（`libx2d_afc_track.so`，默认开启）：全速 60Hz NV12 + YCbCr 颜色融合、1D 投影全局摇拍预对齐、动态搜索窗与零延迟总线写入；机内 **快速 / 中等 / 稳健** 三档直接差异化控制搜索半径、平滑阻尼、杂物防跳与遮挡保持时长。 | [afc_track_backend.c](x2d/src/afc_observer/afc_track_backend.c) · [afc_tracker_core.h](x2d/src/afc_observer/afc_tracker_core.h) |
| **机内 YOLO11n 主体识别（宠物 / 车辆）** | 机内 NCNN FP16 YOLO11n 实时识别宠物/鸟类与车辆/飞机（`libx2d_subject_det.so`）：双尺度 SAHI-lite、NEON 双线性 letterbox + 单线程 `SCHED_IDLE` + 640×480 缓存取帧，确保 **LiveView 稳锁 60 FPS 零掉帧**；人脸/人眼开启时自动让权，MultiShot 时自动卸载释放内存；三档分级控制置信度与防跳框粘性。 | [subject_det](x2d/src/subject_det/) |
| **回放页原生无线快传（互传联盟 + AirDrop）** | 回放顶栏原生分享按钮与设置页风格分享界面，支持单图直传 **JPG / HEIF / 3FR RAW**（内置「传输 RAW」开关，单格式自动回退，进入自动启停蓝牙/Wi-Fi）。统一守护进程（`x2d-mta`）同时驱动跨品牌 **互传联盟 MTA v1**（小米 / OPPO / 一加 / 联想等，5GHz 离线高速直传 + `libx2d_bsa_clamp.so` 修复原厂 BLE 读截断）与原生 **Apple AirDrop**（BCM43752 AWDL 固件补丁 + `x2d_awdl_ctl` + BLE 唤醒 + mDNS/IPv6 TLS），并预留 QuickShare 入口。 | [mta_share](x2d/src/mta_share/) · [airdrop_share](x2d/src/airdrop_share/) · [share_attachment.cpp](x2d/src/installer_hardening/native_ui/share_attachment.cpp) |
| **人脸 / 人眼对焦增强与修复** | 针对 IMX461 稀疏相位像素优化双尺度单 ROI 紧凑扩展（≥ 8%×10%）并统一 PDAF 主导阈值；人脸锁定/半按时自动隐藏冗余 AF-C 框；保留选眼偏好并修复多次人脸/人眼对焦后触摸对焦点卡死。 | [face_lock_backend.c](x2d/src/installer_hardening/native_ui/face_backend_v2/face_lock_backend.c) · [face_edge_fix](x2d/src/face_edge_fix/) |
| **神牛尼康口无线 TTL 引闪** | 通过 `librcam.so` 2 路只读 GOT 钩子（`libx2d_godox_ttl.so`）实现标准尼康 CLS 无线预闪握手，保留 X2D 原生 500fps 预闪测光与镜间快门全速同步；适配 X2T-N / XPro-N / XProII-N / X3-N / X1T-N / V1-N TX，**原厂 Profoto 与机顶直插闪光灯 100% 原厂未改动**。 | [godox_ttl](x2d/src/godox_ttl/) |
| **400MP / 1600MP MultiShot & RAW 堆栈** | 6 帧 / 16 帧像素平移机内合成与分块显影；平均值 / 最大值 / 最小值 RAW 堆栈与 25MP 输出。 | [pixel_shift_rgb](x2d/src/pixel_shift_rgb/) · [raw_stack_continuous](x2d/src/raw_stack_continuous/) |
| **原生界面扩展 & 显示控制** | 原生 Qt/QML 设置项（连续对焦响应三档、3D 追踪开关、宠物/车辆识别开关、回放分享页、取景超时、驱动模式 SVG 图标）。 | [native_ui](x2d/src/installer_hardening/native_ui/) · [display_controls](x2d/src/display_controls/) |

---

## 仓库目录结构

```text
├── Makefile                       # 开发者统一构建 / 测试 / 校验入口（`make help`）
├── install.sh / install.bat       # 跨平台一键安装 / TUI 入口
├── docs/                          # 中文与英文（docs/en/）文档
├── scripts/                       # ADB 安装器 TUI、AArch64 构建脚本、4.2.0 基线与源码校验
└── x2d/
    ├── assets/ui/                 # 原生菜单与回放分享 SVG 图标
    ├── tools/                     # 固件 .cim 解包与只读分析工具
    └── src/
        ├── afc_observer/          # AF-C Rev 28 连续伺服、3D 追踪与闭环模拟器（sim/）
        ├── subject_det/           # 机内 NCNN YOLO11n 主体识别（宠物 / 车辆）
        ├── mta_share/             # 统一无线快传守护进程（互传联盟 MTA v1 + IPC + BSA clamp）
        ├── airdrop_share/         # 原生 Apple AirDrop / AWDL 引擎、BCM43752 补丁、tests/ 与 tools/
        ├── godox_ttl/             # 神牛尼康口无线 TTL 引闪适配
        ├── installer_hardening/   # 原生 Qt/QML UI 注入（native_ui/）与机内拍摄引擎（camera_native/）
        ├── pixel_shift_rgb/       # 400MP / 1600MP MultiShot 与 25MP 显影
        ├── raw_stack_continuous/  # RAW / ISO 堆栈合成
        └── display_controls/      # 取景超时与显示控制
```

---

## 快速开始

仅需 **Python 3.9+**；优先使用系统 `adb`，若未安装 `adb` 则自动下载 Google 官方 `platform-tools` 到本地 `.tools/`：

```bash
# Linux / macOS / WSL2（Windows 请直接双击或运行 install.bat）
./install.sh                   # 默认启动交互式 TUI（安装/更新、诊断、调参、安全卸载）
./install.sh --dry-run         # 连接相机执行只读预演（零写入，输出精确变更清单）
./install.sh --install         # 命令行一键安装（4.2.0 与 1069 项原厂全盘基线校验 + 确认写入）
./install.sh --uninstall       # 卸载全部扩展、模型与遥测文件并恢复纯净原厂 4.2.0（支持 --dry-run）
./install.sh --simulate-stock  # 离线模拟纯净 4.2.0 原厂相机完整安装，验证目标状态 100% 一致
```

### 从源码构建与仓库自检

```bash
make help                                              # 查看全部开发/构建/安装目标与变量
make build CIM=/path/to/X2D_100C_v4_2_0.cim            # 运行主机测试并交叉编译全部 AArch64 ELF
make test                                              # 运行离线清单校验、协议自检与主机单测
make simulate                                          # 运行离线纯净原厂 4.2.0 模拟安装验证
make manifest                                          # 修改源码后重新生成 source-files.json 摘要清单
```
