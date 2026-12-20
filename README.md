# Hasselblad X2D 100C 功能扩展（ADB 跨平台构建与安装版）

> **风险警告：私自修改相机固件或安装非原厂补丁存在变砖、无法正常使用的风险。请充分了解风险后再操作。**

本仓库面向第一代 **Hasselblad X2D 100C / 固件 4.2.0**，提供源码、主机回归测试、可移植 Android NDK 构建脚本（[scripts/build_x2d_payload.py](scripts/build_x2d_payload.py)）以及跨平台（Linux / Windows）ADB 终端安装与诊断工具（[scripts/x2d_adb_tui.py](scripts/x2d_adb_tui.py)）。
已移除原仓库遗留的 Windows / macOS Phocus 安装器，全面切换为**零 Phocus 依赖的跨平台 ADB + USB Interface 3 工具链**，任意同型号 X2D 100C（4.2.0）用户均可从源码完整构建并复刻相同功能。

---

## 功能列表

| 功能 | 说明 | 源码入口 |
| --- | --- | --- |
| AF-C 连续对焦优化（Rev 16 连续伺服 + PDAF 主导） | 7 路 `libaaa.so` GOT 钩子实现类尼康 Z7 II / 索尼 a7R III 连续追焦体验：`_goto_peak_stage_refine_peak` 飞行中实时改道（消除刹停重启空窗）、60Hz 滑动窗口 + $\alpha$-$\beta$ 连续 Z 轴速度预测与 Lock-On 短暂遮挡滑行、高置信度超界 PDAF 方向保障 80% 快跳、1944×1248 零镜组移动被动锐度门控（默认静默原厂 CDAF 仅作兜底）、EV 中性取景快门下限（不改静态成片曝光与 EVF 亮度）及动态模糊软降权；机内 `设置 -> 对焦 -> 自动对焦 -> 连续对焦响应` 提供 **快速 / 中等 / 稳健** 三档（11 国语言），支持 AF-C 下 `X` 键复位对焦点至中心；AF-S 保持 100% 原厂逻辑未改动。 | [AF-C 后端](x2d/CodeTests/afc_observer/afc_phase_control.c) · [策略引擎](x2d/CodeTests/afc_observer/afc_phase_policy.h) · [AE 快门下限](x2d/CodeTests/afc_observer/afc_ae_policy.h) · [ROI 被动锐度](x2d/CodeTests/afc_observer/afc_roi_sharpness.h) |
| AF-C 3D 追踪对焦（60Hz 摇拍补偿） | 类尼康 3D-Tracking 实时目标追踪（`libx2d_afc_track.so`，全速 60Hz NV12 + YCbCr 颜色融合 + 1D 投影全局摇拍预对齐 + 动态搜索窗 + 管线延迟 ROI 提前量 + 2.2× 提速粗搜）：初始对焦点固定、半按快门/AF-ON 锁定并跟随目标、全按曝光防黑屏冻结、松开复位；菜单提供 `3D 追踪对焦` 开关，并与 PDAF 连续伺服引擎实时联动。 | [3D 追踪后端](x2d/CodeTests/afc_observer/afc_track_backend.c) · [追踪核心](x2d/CodeTests/afc_observer/afc_tracker_core.h) · [追踪单元测试](x2d/CodeTests/afc_observer/test_afc_tracking.c) |
| 人脸、人眼与目标选择 | 目标锁定、选眼偏好、框显示及边缘处理；已修复人脸/人眼对焦多次后对焦点卡死无法触摸移动的问题。 | [人脸/人眼后端](x2d/CodeTests/installer_hardening/native_ui/face_backend_v2/face_lock_backend.c) · [主体选择](x2d/CodeTests/subject_tracking/) |
| 四亿 / 十六亿像素 MultiShot | 6 帧 / 16 帧像素平移合成与分块显影；已修复跨批次兼容性、异常退出恢复及侧键状态锁定问题。 | [像素合成与输出](x2d/CodeTests/pixel_shift_rgb/) · [机内流程控制](x2d/CodeTests/installer_hardening/camera_native/) |
| RAW 堆栈 / ISO 堆栈 | 平均值、最大值、最小值合成；按目标 ISO 规划累计帧数、后台累计与失败恢复。 | [堆栈实现](x2d/CodeTests/raw_stack_continuous/) |
| 25MP 输出与 RAW/JPEG 兼容 | 四分之一尺寸 RAW / JPEG 处理、元数据和手机端兼容性检查。 | [图像处理](x2d/CodeTests/pixel_shift_rgb/) |
| 原生相机界面扩展 | 拍摄模式、任务进度、对焦图标、参数弹窗、拍摄动画、声音策略，以及 `连续对焦响应` / `3D 追踪对焦` 原生设置项与 SVG 驱动模式图标。 | [原生界面组件](x2d/CodeTests/installer_hardening/native_ui/) · [UI 图标](x2d/assets/ui/) |
| 显示与省电策略 | 取景超时、参数页和息屏状态相关的显示控制与设置。 | [显示控制](x2d/CodeTests/display_controls/) |
| 电子快门引闪 / 取景预拍研究 | 闪光同步、取景环形预拍候选与离线测试。 | [曝光与同步](x2d/CodeTests/sensor_exposure_candidates/) · [预拍队列](x2d/CodeTests/liveview_precapture/) |
| 跨平台 ADB 构建与终端安装工具 | 兼容 **Linux / Windows** 的纯标准库工具链（无需 Phocus、无需第三方 pip 包）：一键从源码编译并校验全部 12 个 AArch64 产物，自动开启机内 USB ADB 并通过混合 ADB + USB Interface 3 特权通道完成原子安装、动态 init 配置、Rev 16 实时遥测诊断、清理与安全卸载。 | [构建脚本](scripts/build_x2d_payload.py) · [ADB TUI 工具](scripts/x2d_adb_tui.py) · [使用说明](docs/ADB_TUI_INSTALLER.md) |

---

## 快速复刻（从源码构建并安装到另一台 X2D 100C）

详细步骤、Windows/Linux 驱动说明与安全机制见 [跨平台 ADB 安装与诊断工具文档](docs/ADB_TUI_INSTALLER.md)。

```bash
# 1. 准备 Android NDK (r25–r30) 与目标机型原厂 4.2.0 sysroot，一键测试并构建全部 12 个 AArch64 产物到 outputs/deploy/
# 方式 A：使用官方原厂固件镜像 X2D_100C_v4_2_0.cim 自动提取只读 sysroot 并构建
python3 scripts/build_x2d_payload.py --cim /path/to/X2D_100C_v4_2_0.cim

# 方式 B：或直接从已连接并开启 ADB 的 X2D 100C (4.2.0) 拉取原厂只读库作为 sysroot 并构建
python3 scripts/x2d_adb_tui.py --enable-adb
python3 scripts/build_x2d_payload.py --pull-sysroot

# 2. 启动跨平台 ADB 终端工具安装 outputs/deploy/ 到相机（Linux / Windows 均支持）
./install_adb_tui.sh           # Linux（Windows 请双击或运行 install_adb_tui.bat）
# 或非交互式一键部署：
python3 scripts/x2d_adb_tui.py --install --payload outputs/deploy
```

---

## 仓库校验与离线测试

- `python3 scripts/check_sources.py`：核对 [source-files.json](source-files.json) 源码清单、UTF-8、Python 语法与本地文档链接。
- `python3 scripts/x2d_adb_tui.py --self-test`：离线自检跨平台 ADB TUI 协议帧、WinUSB 结构体、动态 `.rc` 生成、`<180B` USB 短指令限幅与 AArch64 ELF 拦截器。
- `python3 scripts/build_x2d_payload.py --sysroot <sysroot>`：运行 11 项主机 C/C++ 回归测试并编译校验全部 12 个 AArch64 二进制。
- [开发交付与检查入口](x2d/CodeTests/developer_delivery/README.md) · [21 组 UI 测试矩阵](x2d/CodeTests/developer_delivery/ui_matrix.json) · [离线场景测试](x2d/CodeTests/firmware_simulator/suite.py)

[源码与使用范围](PUBLIC_DISTRIBUTION_POLICY.md)

---

## English

### Hasselblad X2D 100C Feature Extensions (Cross-Platform ADB Build & Installer)

> **Warning: modifying camera firmware or installing unofficial patches can brick your camera or prevent normal operation. Understand the risks before making changes.**

This repository targets the **first-generation Hasselblad X2D 100C running firmware 4.2.0**. Legacy Windows/macOS Phocus installers have been removed in favor of a portable Android NDK build script ([scripts/build_x2d_payload.py](scripts/build_x2d_payload.py)) and a pure-stdlib cross-platform Linux/Windows ADB TUI installer ([scripts/x2d_adb_tui.py](scripts/x2d_adb_tui.py)) so any owner of the same model/firmware can reproduce the exact same feature set.

### Highlights

| Feature | Description | Source |
| --- | --- | --- |
| AF-C Rev 16 (Continuous In-Flight Servo PDAF) | 7-hook `libaaa.so` continuous AF-C engine: `_goto_peak_stage_refine_peak` in-flight motor retargeting (eliminating stop-and-go braking cycles), 60Hz sliding-window + alpha-beta Z-axis velocity pursuit with Lock-On coasting, out-of-range high-conf 80% fast-jump, zero-lens-motion 1944×1248 passive ROI sharpness (muting stock CDAF unless needed), EV-neutral LiveView shutter floor (still capture & exposure simulation 100% untouched), motion-blur soft-gating, native `AF-C Response` (`Fast` / `Medium` / `Steady`, 11 languages), and `X`-button center reset in AF-C. AF-S stays 100% stock. | [AF-C backend](x2d/CodeTests/afc_observer/afc_phase_control.c) / [Policy](x2d/CodeTests/afc_observer/afc_phase_policy.h) / [AE floor](x2d/CodeTests/afc_observer/afc_ae_policy.h) / [ROI sharpness](x2d/CodeTests/afc_observer/afc_roi_sharpness.h) |
| AF-C 3D-Tracking AF (60Hz Pan-Compensated) | Nikon 3D-Tracking-style real-time tracker (`libx2d_afc_track.so`, full 60Hz NV12 + YCbCr color fusion, 1D ego-motion pan pre-alignment, dynamic search radius, bounded predictive ROI lead, 2.2× faster stride-3 Stage 1 search): fixed idle point, half-press/AF-ON lock & follow, exposure blackout freeze, release reset, and native `3D Tracking AF` menu toggle. | [3D-Tracking backend](x2d/CodeTests/afc_observer/afc_track_backend.c) / [Core](x2d/CodeTests/afc_observer/afc_tracker_core.h) / [Tests](x2d/CodeTests/afc_observer/test_afc_tracking.c) |
| Face / Eye AF fixes | Fixes touch AF-point lockups after repeated Face/Eye AF locks while keeping eye preference and box rendering intact. | [Face/Eye backend](x2d/CodeTests/installer_hardening/native_ui/face_backend_v2/face_lock_backend.c) |
| 400 MP / 1,600 MP MultiShot | Six-frame and sixteen-frame pixel-shift composition with cross-batch compatibility fixes, safe abort recovery, and side-button state protection. | [Pixel shift](x2d/CodeTests/pixel_shift_rgb/) / [Native flow](x2d/CodeTests/installer_hardening/camera_native/) |
| RAW / ISO stacking & 25 MP | Average/max/min RAW stacking, ISO-guided frame planning, and 25 MP quarter-resolution output. | [RAW stacking](x2d/CodeTests/raw_stack_continuous/) / [Pixel shift](x2d/CodeTests/pixel_shift_rgb/) |
| Native UI & Display Controls | Native Qt/QML menu overlays (`libx2d_native_menu.so`), Drive Mode SVG icons, LiveView timeout, and shutter animation/audio hooks. | [Native UI](x2d/CodeTests/installer_hardening/native_ui/) / [Display controls](x2d/CodeTests/display_controls/) |
| Cross-platform ADB Build & TUI | Pure-stdlib **Linux / Windows** toolchain (no Phocus, no pip packages): builds & verifies all 12 AArch64 binaries into `outputs/deploy/`, enables USB ADB via Vendor Interface 3, dynamically configures `camera-service.rc` / `camera-gui.rc` / `camera-storage.rc`, deploys atomically with 5/5 stock SHA-256 guards, and supports diagnostics, cleanup, and stock restore. | [Builder](scripts/build_x2d_payload.py) / [ADB TUI](scripts/x2d_adb_tui.py) / [Guide](docs/ADB_TUI_INSTALLER.md) |

### Quick Build & Install

```bash
# 1. Run 11 host regression suites & build all 12 AArch64 binaries into outputs/deploy/
python3 scripts/build_x2d_payload.py --cim /path/to/X2D_100C_v4_2_0.cim
# Or pull the stock read-only 4.2.0 sysroot directly from a connected X2D:
python3 scripts/x2d_adb_tui.py --enable-adb
python3 scripts/build_x2d_payload.py --pull-sysroot

# 2. Deploy via cross-platform ADB TUI (Linux: ./install_adb_tui.sh, Windows: install_adb_tui.bat)
./install_adb_tui.sh
```

### Offline Verification

- `python3 scripts/check_sources.py` — verify `source-files.json`, UTF-8 cleanliness, Python syntax, and local markdown links.
- `python3 scripts/x2d_adb_tui.py --self-test` — run offline protocol, WinUSB struct, dynamic init `.rc`, command-length, and ELF guard self-tests.

[Source and usage scope](PUBLIC_DISTRIBUTION_POLICY.md)
