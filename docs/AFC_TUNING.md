# AF-C Rev 16 技术架构与参考资料

本文档整理了 X2D 100C（4.2.0）AF-C Rev 16 连续伺服引擎与 60Hz 3D 追踪系统的底层实证来源、控制架构与算法参考。

---

## 1. 第一手实证：X2D 4.2.0 原厂固件与实机遥测

所有底层接口均通过对原厂二进制只读反汇编（Android NDK `llvm-objdump` / `llvm-readelf`，零修改原厂文件）及实机遥测验证获得：

- **`libaaa.so`**：厘清哈苏/大疆 3A 引擎状态机与 7 路 GOT 钩子入口，包括 `haf_machine_run`、`afc_process`、`is_ready_to_afc`、`_exec_pdaf_afs_process`、`_dir_stage_get_peak`、`_goto_peak_stage_refine_peak`（飞行中实时改道钩子）、`ae_alg_shu_iris_iso_ctrl`、`g_shu_lut` / `g_gain_lut` 及 IMU/GMV/取景快门只读接口。
- **`librcam.so`**：核实 IMX461BQR 传感器的实景取景硬件上限为 **60 fps**，`libaaa.so` AF 闭环运行在 **60.00 Hz**。
- **`camera-service` 与 `libdcam_frwk.so`**：核实 `X2DCameraStateMachine`、`CameraObjectImpl` 虚表、`dcam_dequeue` 的 NV12 帧内存布局与 USB Vendor Interface 3 协议。
- **实机遥测迭代**：结合每一版实拍回传的 `DUSS51` 日志与 `/tmp/x2d-afc-phase.json` / `/tmp/x2d-afc-track.json`，逐项定位并解决了 ±157 步回退、单帧跳变、`peak_pos` 超界回退 CDAF、30Hz 节流与室内高感噪声等问题。

---

## 2. 开源项目与社区基础

- **`Hasselblad-Feature-Extensions` 原仓库**：提供了初始 AF 速度倍率补丁、原生 Qt/QML UI 注入框架、MultiShot 400MP/1600MP、RAW/ISO 堆栈、人脸/人眼对焦后端及 USB 通信协议基础。
- **Nikon 社区逆向生态调研**：调研 `WonderLantern/z7-qemu`、`nikon-z7-extensions`、`nikon-fw-key-tool` 等项目，确认无反固件逆向与安全边界实践（严格版本校验、只读挂载保护、零原厂核心篡改）。

---

## 3. 无反相机 AF-C 架构思路

- **Nikon Z7 II / D5·D6 3D-Tracking 与连续伺服 AF**：
  - **3D-Tracking 交互范式**：待机对焦点不动 → 半按/AF-ON 锁定并跟随 → 全按曝光黑屏冻结 → 松开自动复位。
  - **连续伺服控制思路**：基于失焦量与失焦速度（Defocus Velocity）的预测驱动、马达飞行中实时改道（In-Flight Retargeting）、大失焦超界时的方向保障 80% 快跳（Big-Step Jump），以及类似尼康 Lock-On（a3/a12）的短暂遮挡/周期纹理惯性滑行。
- **Sony a7R III（IMX251）Fast Hybrid AF**：
  - 针对「高像素 + 少量片上相位点」传感器的混合策略：PDAF 一步直驱为主，CDAF 仅作清晰度打分与低置信度兜底，并结合高频采样与置信度加权平滑。

---

## 4. 自研 C11 核心算法落地

- **3D 视觉目标追踪（[afc_tracker_core.h](../x2d/CodeTests/afc_observer/afc_tracker_core.h)）**：
  - **Staple / DAT（Distractor-Aware Tracker）**：3D YCbCr 前景/背景颜色后验直方图 + 积分图 $O(1)$ 查表 + 基于色度分离度的自适应加权。
  - **结构模板匹配**：升余弦窗加权多通道（亮度 + Sobel 梯度）Wiener 正则化 ZNCC、初始锚点/自适应模板混合防漂移，以及 PSR（Peak-to-Sidelobe Ratio）置信度门控。
  - **运动补偿与提速**：$\alpha$-$\beta$ 速度预测、One-Euro Filter 风格自适应平滑、1D 行列投影归一化互相关的全局摇拍（Ego-Motion）预对齐，以及 stride-3 粗搜 + 颜色分支定界剪枝。
- **零镜组移动被动锐度与动态模糊检测（[afc_roi_sharpness.h](../x2d/CodeTests/afc_observer/afc_roi_sharpness.h)）**：
  - 曝光不变的高频/低频梯度能量比（HF/LF）与亮度归一化 SML（Sum-Modified-Laplacian）。
  - 水平/垂直方向各向异性 + 稀疏帧间 MAD + IMU/GMV + 取景快门时长的动态模糊软降权估计。
- **曝光守恒与 Z 轴连续伺服（[afc_ae_policy.h](../x2d/CodeTests/afc_observer/afc_ae_policy.h)、[afc_phase_policy.h](../x2d/CodeTests/afc_observer/afc_phase_policy.h)）**：
  - APEX 曝光守恒（$B_v = A_v + T_v - S_v$）：取景快门提速与纯模拟增益精确等量反向补偿，并避开 50Hz/60Hz 交流电频闪，保证静态成片曝光与 EVF 亮度 100% 不变。
  - 6 帧滑动窗口净位移 + 经典 $\alpha$-$\beta$ 跟踪滤波器，用于 Z 轴连续预测追焦与抗单帧量化抖动，停稳 2 帧即解除防过冲。
