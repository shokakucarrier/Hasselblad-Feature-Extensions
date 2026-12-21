# Hasselblad X2D 100C Feature Extensions (Rev 16 · ADB Edition)

> **风险警告 / Warning**：修改相机 `/system` 分区存在变砖或功能异常风险。本工具仅适配第一代 **Hasselblad X2D 100C（固件 4.2.0）**，安装前会强制核验固件版本与原厂 `/system` 全盘基线，绝不修改任何原厂核心二进制。

面向第一代 **Hasselblad X2D 100C（固件 4.2.0）** 的开源功能扩展、Rev 16 连续对焦 / 3D 追踪引擎与跨平台单文件 ADB 安装工具链（零 Phocus 依赖，支持 Linux / macOS / Windows）。

## 文档导航

1. **[安装、构建与使用指南](docs/INSTALL.md)**：单文件一键安装（`install.sh` / `install.bat`）、自动安装本地 `adb`、4.2.0 原厂全盘基线校验、`--dry-run` / `--simulate-stock` 预演、源码编译与安全卸载。
2. **[AF-C Rev 16 技术架构与参考资料](docs/AFC_TUNING.md)**：7 路 `libaaa.so` 连续伺服钩子、60Hz 3D 追踪、零镜组移动被动锐度、EV 中性取景快门下限的设计思路与实证来源。

---

## 核心功能（Rev 16）

| 功能 | 说明 | 源码入口 |
| --- | --- | --- |
| **AF-C 连续伺服优化（Rev 16）** | 7 路 `libaaa.so` GOT 钩子实现类尼康 Z7 II / 索尼 a7R III 的 PDAF 主导连续追焦：`_goto_peak_stage_refine_peak` 飞行中实时改道、60Hz 滑动窗口 + $\alpha$-$\beta$ 连续 Z 轴预测与 Lock-On 遮挡滑行、高置信度超界 80% 快跳、1944×1248 零镜组移动被动锐度门控（默认静默原厂 CDAF 仅作兜底）、EV 中性取景快门下限（不改静态成片曝光与 EVF 亮度）及动态模糊软降权；机内菜单提供 **快速 / 中等 / 稳健** 三档，支持 AF-C 下 `X` 键复位对焦点；**AF-S 保持 100% 原厂未改动**。 | [afc_phase_control.c](x2d/CodeTests/afc_observer/afc_phase_control.c) · [afc_phase_policy.h](x2d/CodeTests/afc_observer/afc_phase_policy.h) · [afc_ae_policy.h](x2d/CodeTests/afc_observer/afc_ae_policy.h) · [afc_roi_sharpness.h](x2d/CodeTests/afc_observer/afc_roi_sharpness.h) |
| **AF-C 3D 追踪对焦（60Hz）** | 类尼康 3D-Tracking 实时目标追踪（`libx2d_afc_track.so`）：全速 60Hz NV12 + YCbCr 颜色融合、1D 投影全局摇拍预对齐、动态搜索窗、管线延迟 ROI 提前量；待机对焦点不动，半按/AF-ON 锁定跟随，曝光防黑屏冻结，松开自动复位。 | [afc_track_backend.c](x2d/CodeTests/afc_observer/afc_track_backend.c) · [afc_tracker_core.h](x2d/CodeTests/afc_observer/afc_tracker_core.h) |
| **人脸 / 人眼对焦修复** | 保留人脸/人眼锁定与选眼偏好，修复多次人脸/人眼对焦后触摸对焦点卡死的问题。 | [face_lock_backend.c](x2d/CodeTests/installer_hardening/native_ui/face_backend_v2/face_lock_backend.c) |
| **400MP / 1600MP MultiShot** | 6 帧 / 16 帧像素平移机内合成与分块显影；已修复跨批次兼容性、异常退出恢复及侧键锁定问题。 | [pixel_shift_rgb](x2d/CodeTests/pixel_shift_rgb/) · [camera_native](x2d/CodeTests/installer_hardening/camera_native/) |
| **RAW / ISO 堆栈 & 25MP 输出** | 平均值 / 最大值 / 最小值 RAW 堆栈，以及四分之一尺寸 25MP RAW / JPEG 输出。 | [raw_stack_continuous](x2d/CodeTests/raw_stack_continuous/) · [pixel_shift_rgb](x2d/CodeTests/pixel_shift_rgb/) |
| **原生界面扩展 & 显示控制** | 原生 Qt/QML 设置项（连续对焦响应、3D 追踪、取景超时、驱动模式 SVG 图标），已精简移除冗余快门声、快门动画与 X1D 代码。 | [native_ui](x2d/CodeTests/installer_hardening/native_ui/) · [display_controls](x2d/CodeTests/display_controls/) |

---

## 快速开始（Quick Start）

仅需 **Python 3.9+**；优先使用系统 `adb`，若未安装 `adb` 则自动下载 Google 官方 `platform-tools` 到本地 `.tools/`。

> **产物准备**：源码仓库默认不包含编译后的二进制（`outputs/deploy/`）。普通用户请从 Releases 下载预编译发布包（解压后直接运行，或用 `--payload <bundle.zip>` 指定）；开发者可先按下方命令从源码构建。

```bash
# Linux / macOS / WSL2（Windows 请直接双击 install.bat 或在终端运行 .\install.bat）
./install.sh                   # 一键安装（自动校验产物 -> 开 ADB -> 4.2.0 与 1069 项原厂基线校验 -> 确认写入）
./install.sh --dry-run         # 连接相机执行只读预演（零写入，输出精确变更清单）
./install.sh --simulate-stock  # 离线模拟纯净 4.2.0 原厂相机完整安装，验证目标状态 100% 一致
./install.sh --tui             # 打开交互式菜单（诊断、快捷调参、安全卸载）
```

### 从源码构建与仓库自检

```bash
python3 scripts/build_x2d_payload.py --cim /path/to/X2D_100C_v4_2_0.cim  # 运行 11 项主机测试并编译 12 个 AArch64 ELF
python3 scripts/check_sources.py                                         # 校验源码清单、UTF-8、语法与文档链接
./install.sh --self-test && ./install.sh --simulate-stock                # 离线协议、基线与原厂复刻自检
```

---

## English Summary

- **Target**: First-generation **Hasselblad X2D 100C (Firmware 4.2.0)** only. AF-S and still-photo exposure remain 100% stock untouched.
- **One-Click Single-File Installer**: Run `./install.sh` (Linux/macOS/WSL2) or double-click / run `install.bat` (Windows). Requires only **Python 3.9+**; uses system `adb` or auto-downloads official Android `platform-tools` into `.tools/`.
- **Strict Safety & Dry-Run**: Enforces firmware 4.2.0 identity, 5/5 immutable stock core binary SHA-256 guards, and full `/system` (1,069-file) stock baseline verification against [scripts/x2d_420_stock_manifest.json](scripts/x2d_420_stock_manifest.json). Use `--dry-run` (live read-only) or `--simulate-stock` (offline pure-stock simulation) to verify the exact target state before writing.
- **Docs**: See [docs/INSTALL.md](docs/INSTALL.md) for full build/install/uninstall instructions and [docs/AFC_TUNING.md](docs/AFC_TUNING.md) for Rev 16 AF-C & 3D-Tracking technical architecture.
