# Hasselblad X2D 100C Feature Extensions (Rev 21 · ADB Edition)

**简体中文** | [English](README.en.md)

> **风险警告**：修改相机 `/system` 分区存在变砖或功能异常风险。本工具仅适配第一代 **Hasselblad X2D 100C（固件 4.2.0）**，安装前会强制核验固件版本与原厂 `/system` 全盘基线，绝不修改任何原厂核心二进制。

面向第一代 **Hasselblad X2D 100C（固件 4.2.0）** 的开源功能扩展、Rev 21 连续伺服对焦 / 60Hz 3D 追踪 / 机内 YOLO11n 主体识别引擎与跨平台单文件 ADB 安装工具链（零 Phocus 依赖，支持 Linux / macOS / Windows）。

## 文档导航

1. **[安装、构建与使用指南](docs/INSTALL.md)**：默认 TUI 交互入口（`install.sh` / `install.bat`）、自动安装本地 `adb`、`--dry-run` / `--simulate-stock` 预演与源码编译。
2. **[卸载模式与 4.2.0 原厂文件校验参考](docs/UNINSTALL_AND_VERIFY.md)**：一键恢复纯净原厂 4.2.0（含全部遥测、模型与偏好清理）以及 1,069 项 `/system` 基线与 5/5 核心哈希校验机制。
3. **[AF-C Rev 21 技术架构、演进记录与三档调参参考](docs/AFC_TUNING.md)**：Rev 16→21 完整演进记录、三档「快速 / 中等 / 稳健」参数对照（统一对焦驱动 + 差异化 3D 追踪与 YOLO 置信度）、DFD 盲区辅助、防漂移守护与 60 FPS 主体识别架构。

---

## 核心功能（Rev 21）

| 功能 | 说明 | 源码入口 |
| --- | --- | --- |
| **AF-C 连续伺服引擎（Rev 21）** | 7 路 `libaaa.so` GOT 钩子实现类尼康 Z7 II / 索尼 a7R III 的 PDAF 主导连续追焦：`_goto_peak_stage_refine_peak` 飞行中实时改道、60Hz 滑动窗口 + $\alpha$-$\beta$ 连续 Z 轴预测与 Lock-On 遮挡滑行、DFD 离焦深度盲区辅助与在线 $\kappa^2$ 自标定、1944×1248 零镜组移动被动锐度门控、EV 中性取景快门下限（不改静态成片曝光与 EVF 亮度）、Rev 18/20 合焦防抽动与锚点累积漂移 / 冻结 PDAF 守护；Rev 21 将三档底层对焦驱动完全统一，消除旧版快速档乱飘；支持 AF-C 下 `X` 键复位对焦点；**AF-S 保持 100% 原厂未改动**。 | [afc_phase_control.c](x2d/CodeTests/afc_observer/afc_phase_control.c) · [afc_phase_policy.h](x2d/CodeTests/afc_observer/afc_phase_policy.h) · [afc_dfd.h](x2d/CodeTests/afc_observer/afc_dfd.h) · [afc_ae_policy.h](x2d/CodeTests/afc_observer/afc_ae_policy.h) · [afc_roi_sharpness.h](x2d/CodeTests/afc_observer/afc_roi_sharpness.h) |
| **AF-C 3D 追踪对焦（60Hz · 三档联动）** | 类尼康 3D-Tracking 实时目标追踪（`libx2d_afc_track.so`，默认开启）：全速 60Hz NV12 + YCbCr 颜色融合、1D 投影全局摇拍预对齐、动态搜索窗与管线延迟 ROI 提前量；待机对焦点不动，半按/AF-ON 锁定跟随，曝光防黑屏冻结，松开自动复位；机内 **快速 / 中等 / 稳健** 三档直接差异化控制搜索半径、平滑阻尼、杂物防跳与遮挡保持时长。 | [afc_track_backend.c](x2d/CodeTests/afc_observer/afc_track_backend.c) · [afc_tracker_core.h](x2d/CodeTests/afc_observer/afc_tracker_core.h) |
| **机内 YOLO11n 主体识别（宠物 / 车辆）** | 机内 NCNN FP16 YOLO11n 实时识别宠物/鸟类与车辆/飞机（`libx2d_subject_det.so` + `subject_tracker_core.h`）：双尺度 SAHI-lite（全图 + 动态长焦 ROI 裁切）提升远距小目标检出，NEON 双线性 letterbox + 单线程 `SCHED_IDLE` + 640×480 缓存取帧，确保 **LiveView 稳锁 60 FPS 零掉帧**；人脸/人眼开启时自动让权，MultiShot 400MP/1600MP 时自动卸载释放内存；Rev 21 按 **快速 / 中等 / 稳健** 分级控制推理底限（`0.34 / 0.44 / 0.56`）、接管对焦框门槛（`0.46 / 0.56 / 0.68`）、确认帧数（`2 / 3 / 4`）与切框粘性，杜绝低置信度误检抢框。 | [x2d_subject_det.cpp](x2d/CodeTests/subject_det/x2d_subject_det.cpp) · [subject_tracker_core.h](x2d/CodeTests/subject_det/subject_tracker_core.h) · [afc_track_backend.c](x2d/CodeTests/afc_observer/afc_track_backend.c) |
| **人脸 / 人眼对焦增强与修复（Rev 17）** | 针对 IMX461 稀疏相位像素优化双尺度单 ROI 紧凑扩展（≥ 8%×10%）并统一 PDAF 主导阈值；人脸锁定/半按时自动隐藏冗余 AF-C 框；保留选眼偏好并修复多次人脸/人眼对焦后触摸对焦点卡死的问题。 | [face_lock_backend.c](x2d/CodeTests/installer_hardening/native_ui/face_backend_v2/face_lock_backend.c) · [afc_phase_control.c](x2d/CodeTests/afc_observer/afc_phase_control.c) |
| **神牛尼康口无线 TTL 引闪** | 通过 `librcam.so` 2 路只读 GOT 钩子（`libx2d_godox_ttl.so`）实现标准尼康 CLS 无线预闪握手（`0xD9` 预闪武装 + `0xDA/DB/DC` 组预闪 + `0xD4` 多组功率下发），保留 X2D 原生 500fps 预闪测光与镜间快门全速同步；适配神牛尼康口无线引闪器（X2T-N 实机验证，兼容 XPro-N / XProII-N / X3-N / X1T-N / V1-N TX 主控），**原厂 Profoto 引闪器与机顶直插闪光灯（V1-N / V100-N / iT30Pro-N 等）保持 100% 原厂未改动**。 | [godox_ttl.c](x2d/CodeTests/godox_ttl/godox_ttl.c) · [godox_ttl_policy.h](x2d/CodeTests/godox_ttl/godox_ttl_policy.h) |
| **400MP / 1600MP MultiShot** | 6 帧 / 16 帧像素平移机内合成与分块显影；已修复跨批次兼容性、异常退出恢复及侧键锁定问题。 | [pixel_shift_rgb](x2d/CodeTests/pixel_shift_rgb/) · [camera_native](x2d/CodeTests/installer_hardening/camera_native/) |
| **RAW / ISO 堆栈 & 25MP 输出** | 平均值 / 最大值 / 最小值 RAW 堆栈，以及四分之一尺寸 25MP RAW / JPEG 输出。 | [raw_stack_continuous](x2d/CodeTests/raw_stack_continuous/) · [pixel_shift_rgb](x2d/CodeTests/pixel_shift_rgb/) |
| **原生界面扩展 & 显示控制** | 原生 Qt/QML 设置项（连续对焦响应三档、3D 追踪开关、宠物/车辆识别开关、取景超时、驱动模式 SVG 图标），已精简移除冗余快门声、快门动画与 X1D 代码。 | [native_ui](x2d/CodeTests/installer_hardening/native_ui/) · [display_controls](x2d/CodeTests/display_controls/) |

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
python3 scripts/build_x2d_payload.py --cim /path/to/X2D_100C_v4_2_0.cim  # 运行主机测试并交叉编译全部 AArch64 ELF
python3 scripts/check_sources.py                                         # 校验源码清单、UTF-8、语法与文档链接
./install.sh --self-test && ./install.sh --simulate-stock                # 离线协议、基线与原厂复刻自检
```
