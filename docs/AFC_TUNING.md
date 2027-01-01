# AF-C Rev 28 技术架构、演进记录与三档调参参考

本文档整理了 **Hasselblad X2D 100C（固件 4.2.0）** 从 Rev 16 到 Rev 28 的 AF-C 连续伺服引擎、60Hz 3D 追踪系统、机内 YOLO11n 主体识别以及「快速 / 中等 / 稳健」三档响应设计的实证来源、控制架构与参数对照。

---

## 1. 第一手实证：X2D 4.2.0 原厂固件与实机遥测

所有底层接口均通过对原厂二进制只读反汇编（Android NDK `llvm-objdump` / `llvm-readelf`，零修改原厂文件）及实机遥测验证获得：

- **`libaaa.so`**：厘清哈苏/大疆 3A 引擎状态机与 7 路 GOT 钩子入口，包括 `haf_machine_run`、`afc_process`、`is_ready_to_afc`、`_exec_pdaf_afs_process`、`_dir_stage_get_peak`、`_goto_peak_stage_refine_peak`（飞行中实时改道钩子）、`ae_alg_shu_iris_iso_ctrl`、`g_shu_lut` / `g_gain_lut` 及 IMU/GMV/取景快门只读接口。
- **`libaaa.so` PDAF Type-3 单 ROI 固件约束（Rev 20 实证）**：反汇编 `calculate_pdaf_stat:818` 与实机 `/blackbox/camera/log/cam.log.1` 日志证实，4.2.0 原厂 `pdaf_type3` 仅支持 **1 个 ROI**；若向硬件追加多区 ROI（`pdaf_type3_append_roi`），驱动会持续报 `[PDAF_TYPE3 error]Currently, support is only implemented for 1 roi area`，导致 PDAF 统计冻结在最后一帧非零失焦值上并触发合焦后持续微步漂移。
- **`librcam.so`**：核实 IMX461BQR 传感器的实景取景硬件上限为 **60 fps**，`libaaa.so` AF 闭环运行在 **60.00 Hz**。
- **`camera-service` 与 `libdcam_frwk.so`**：核实 `X2DCameraStateMachine`、`CameraObjectImpl` 虚表、`dcam_dequeue` 的 NV12 帧内存布局与 USB Vendor Interface 3 协议。

---

## 2. Rev 16 → Rev 28 架构演进记录

| 修订 | 核心升级与问题修复 |
| --- | --- |
| **Rev 16** | 落地 7 路 `libaaa.so` 连续伺服钩子：`_goto_peak_stage_refine_peak` 飞行中实时改道、60Hz 滑动窗口 + $\alpha$-$\beta$ Z 轴速度预测与 Lock-On 遮挡滑行、高置信度超界 80% 快跳、1944×1248 零镜组移动被动锐度门控、APEX EV 中性取景快门下限与动态模糊软降权；60Hz 3D 追踪新增 1D 全局摇拍预对齐与 ROI 提前量。 |
| **Rev 17** | 针对 IMX461 稀疏片上相位点，引入人脸/人眼双尺度单 ROI 紧凑扩展（≥ 8%×10%）并统一 PDAF 主导阈值；人脸锁定/半按时自动隐藏冗余 AF-C 框；3D 追踪改为默认开启。 |
| **YOLO11n 主体识别** | 新增机内 NCNN FP16 YOLO11n（`libx2d_subject_det.so` + `subject_tracker_core.h`）支持宠物/鸟类与车辆/飞机识别；引入双尺度 SAHI-lite（全图 + 动态长焦 ROI 裁切）、NEON 双线性 letterbox、单线程 `SCHED_IDLE` + 640×480 缓存取帧，彻底消除未缓存大图拷贝掉帧，实现 **LiveView 稳锁 60 FPS（0 掉帧）**，并在 MultiShot 400MP/1600MP 时自动卸载模型释放内存。 |
| **Rev 18** | ① 落地机内 **DFD（Depth-from-Defocus）离焦深度盲区辅助引擎**（[afc_dfd.h](../x2d/src/afc_observer/afc_dfd.h)），支持按镜头 `steps_per_fdelta` 自适应先验、在线 $\kappa^2$ 自标定与换镜头自动重置；② 修复合焦后微抽动：引入反向静默死区、静态合焦严格遵守 `post_lock_ms`、着陆前 `≤ 1.5 F-delta` 抑制微改道，并结合全传感器 ISP `cur_fv` 防误判。 |
| **Rev 19 / 20** | 定位并彻底修复合焦后单向微步漂移失焦：① 禁用触发原厂单 ROI 报错的 5 区 `pdaf_type3_append_roi`，恢复单 ROI + 人眼/人脸紧凑扩展；② 在 `afc_phase_policy.h` 新增**锚点累积漂移守护**（跨多次微步追踪距合焦锚点累计偏移与锐度衰减）、**冻结 PDAF 检测器**（镜组移动后连续 ≥6 帧相同非零失焦自动判定失真并触发 1-shot CDAF 兜底）、收紧 `hot_tracking` 续期条件及 `isp_fv_sharp` 否决门槛（LiveView HF/LF 实跌 ≥22% 时不再被滞后 ISP FV 掩盖）。 |
| **Rev 21** | **重构「快速 / 中等 / 稳健」三档 AF-C 响应**：① 彻底统一三档底层对焦驱动、稳定等待帧数与取景快门策略，消除旧版快速档乱飘；② 将三档差异点精准收束到 **AF-C 3D 物体跟踪** 与 **YOLO 主体识别置信度 / 防跳框粘性**，大幅抬高 YOLO 低置信度底限并新增 AF 接管置信度门限与目标切换粘性。 |
| **Rev 22–27** | 落地零延迟共享内存总线（`afc_bus.h`）直连硬件 PDAF ROI（绕过 2–3 帧 IPC 延迟）、连续飞行中伺服改道（放宽重瞄次数与间隔）、区分真实纵深运动与背景突变的智能 Lock-On，以及 2 秒逐帧黑匣子（`afc_trace.h` → `/tmp/x2d-afc-trace.csv`）。 |
| **Rev 28** | 有机硬件耦合重构：引入 60Hz Kalman Z 轴跟踪（`afc_kalman_z.h`）、`alg_set_peak_range` CDAF 粗扫防火墙（`afc_servo_gate.h`）、主体内核 ROI 限幅（`afc_spatial_roi.h`，移除旧版 `libx2d_afc_roi.so`），并配套主机端闭环虚拟对焦模拟器（`x2d/src/afc_observer/sim/`）。 |

---

## 3. Rev 21「快速 / 中等 / 稳健」三档响应设计

配置文件路径：`/blackbox/x2d-afc-response.txt`（`0` = 快速，`1` = 中等[默认]，`2` = 稳健），机内菜单与 `./install.sh --set-afc-response <0|1|2>` 均可实时切换，无需重启。

### 3.1 统一的核心对焦驱动（三档完全一致）
为了避免快速档对焦乱飘、稳健档反应迟钝，Rev 21 将以下核心对焦驱动参数在三档之间完全统一（`afc_phase_policy.h`、`afc_settle_policy.h`、`afc_ae_policy.h`）：
- **PDAF 死区 / 锐度保持死区 / 反向静默门槛**：`1.15 F-delta` / `2.00 F-delta` / `2.40 F-delta`
- **连续确认与锁焦保持**：常规 `2 帧`、锐度保持 `3 帧`、静态锁焦保持 `240 ms`、热追踪闭环 `36 ms`、稳定等待 `5 帧`（~83 ms @ 60fps）
- **PDAF 置信度门限**：直驱最低 `raw_conf >= 15`，紧急快车道 `raw_conf >= 42`（需 2 帧一致，消除单帧噪点冷启动）
- **Z 轴预测与飞行改道**：一阶速度前馈 `65 ms`（上限 `4.0 F-delta`），单次飞行最多 `3` 次改道（间隔 ≥ `42 ms`，最小改道 `2.2 F-delta`）

### 3.2 AF-C 3D 物体跟踪三档差异化（[afc_tracker_core.h](../x2d/src/afc_observer/afc_tracker_core.h)）

| 参数 | 快速 (Fast, 0) | 中等 (Medium, 1) | 稳健 (Steady, 2) | 作用说明 |
| --- | --- | --- | --- | --- |
| 基础搜索半径 `base_radius` | 28 px (动态 +12) | 24 px (动态 +10) | 20 px (动态 +8) | 快速更能跟住大位移/甩拍，稳健收缩搜索域防背景干扰 |
| 运动先验约束 `locked_beta` | 0.08 (低纹理 0.11) | 0.11 (低纹理 0.15) | 0.16 (低纹理 0.21) | 稳健更强锚定在预测位置附近，防止跳到背景边缘 |
| 高置信锁定门限 `score / PSR` | 0.48 / 3.0 | 0.52 / 3.3 | 0.56 / 3.6 | 稳健要求更干净的目标匹配，宁可滑行也不乱锁 |
| 中置信维持门限 `score / PSR` | 0.35 / 1.9 | 0.38 / 2.2 | 0.43 / 2.5 | 防止低分杂物误触发锁定 |
| 杂物防跳最大步长 `max_jump` | 12 px (摇拍 16 px) | 9 px (摇拍 13 px) | 6.5 px (摇拍 10 px) | 中置信时禁止突然大跳到背景物体 |
| 输出平滑 `smooth_min / max` | 0.36 ~ 0.96 | 0.26 ~ 0.92 | 0.18 ~ 0.82 | 稳健显著抑制微抖与跟踪框乱飘 |
| 外观模板适应率 `struct / color` | 0.055 / 0.075 | 0.040 / 0.055 | 0.025 / 0.035 | 稳健更忠实于初始锚定目标，避免遮挡物污染模板 |
| 遮挡惯性滑行 `coast_max_frames` | 6 帧 (~200 ms) | 10 帧 (~330 ms) | 16 帧 (~530 ms) | 稳健遇前景遮挡时更久保持原轨迹 |
| 输出防抖死区 `deadband_norm` | 0.28% | 0.38% | 0.52% | 稳健滤除细微漂移，合焦框更稳 |
| 运动超前量 `lead_gain` | 0.80 | 0.65 | 0.40 | 快速预判更积极，稳健减少折返超调 |
| YOLO 纠偏拉回（硬重锚 / 软拉回） | >3.2% / 50% | >3.8% / 38% | >4.6% / 25% | 快速紧跟 YOLO，稳健柔和纠偏防突跳 |

### 3.3 YOLO 主体识别置信度与防跳框三档差异化（[subject_tracker_core.h](../x2d/src/subject_det/subject_tracker_core.h)）

| 参数 | 快速 (Fast, 0) | 中等 (Medium, 1) | 稳健 (Steady, 2) | 作用说明 |
| --- | --- | --- | --- | --- |
| 推理底限 / 小目标入轨 `det_conf_milli` | 0.34 | 0.44 | 0.56 | 直接传给 YOLO11n 解码层，砍掉低置信度误检（旧版为 0.22） |
| 常规尺寸目标最低入轨 `std_min_conf` | 0.42 | 0.52 | 0.64 | 常规大小宠物/车辆要求更高置信度，避免背景误框 |
| 单帧即确认门槛 `instant_conf` | 0.58 | 0.68 | 0.78 | 仅极高置信度允许第 1 帧直接确认（旧版为 0.34） |
| 多帧时序确认帧数 `confirm_frames` | 2 帧 | 3 帧 | 4 帧 | 低于单帧门槛时必须连续稳定出现 N 帧才确认 |
| **AF 接管对焦框门槛 `af_acquire_conf`** | **0.46** | **0.56** | **0.68** | 滑动平均置信度（EMA）未达标绝不抢占/跳转 AF 对焦框 |
| 丢帧宽容 `miss_grace` | 2 帧 | 4 帧 | 6 帧 | 稳健档在目标短暂遮挡/转身时更久保留原主目标 ID |
| 框平滑 `ema_still / move` | 65% / 85% | 50% / 72% | 35% / 58% | 稳健档主体框更稳，不易抖动 |
| 主目标切换粘性 `switch_hyst_pct` | 15% | 35% | 60% | 未手动锁定时，新物体必须明显更近才允许切框 |

---

## 4. 核心自研 C11 / C++ 算法模块

- **3D 视觉目标追踪（[afc_tracker_core.h](../x2d/src/afc_observer/afc_tracker_core.h)）**：Staple / DAT 3D YCbCr 前景/背景颜色后验直方图 + 积分图 $O(1)$ 查表 + 色度分离度自适应加权；升余弦窗加权多通道（亮度 + Sobel 梯度）Wiener 正则化 ZNCC 与初始锚点/自适应模板混合；$\alpha$-$\beta$ 速度预测、One-Euro 风格自适应平滑、1D 投影全局摇拍（Ego-Motion）预对齐与 stride-3 分支定界剪枝。
- **机内 YOLO11n 主体识别（[x2d_subject_det.cpp](../x2d/src/subject_det/x2d_subject_det.cpp)、[subject_tracker_core.h](../x2d/src/subject_det/subject_tracker_core.h)）**：NCNN FP16 单线程 `SCHED_IDLE` + `nice +19` 后台推理，NEON 双线性 letterbox，待机 288px / 追焦 256px 自适应分辨率，双尺度 SAHI-lite 远距放大，与 60Hz 3D 追踪融合纠偏；人脸/人眼模式开启时零开销让权，MultiShot 拍摄期间自动卸载释放 RAM。
- **DFD 离焦深度辅助（[afc_dfd.h](../x2d/src/afc_observer/afc_dfd.h)）**：在 PDAF 盲区利用连续两帧微步的清晰度变化与镜头 `steps_per_fdelta` 自适应先验估算合焦方向与步长，在线自标定 $\kappa^2$ 并在换镜头时自动清零。
- **零镜组移动被动锐度与防漂移守护（[afc_roi_sharpness.h](../x2d/src/afc_observer/afc_roi_sharpness.h)、[afc_phase_policy.h](../x2d/src/afc_observer/afc_phase_policy.h)）**：曝光不变 HF/LF 梯度比 + 亮度归一化 SML + 动态模糊软降权；配合锚点累积漂移与冻结 PDAF 检测器，确保单 ROI 模式下锁焦稳固、绝不持续跑焦。
- **APEX 曝光守恒取景快门下限（[afc_ae_policy.h](../x2d/src/afc_observer/afc_ae_policy.h)）**：依据 $B_v = A_v + T_v - S_v$ 等量反向调节取景快门与纯模拟增益，并严格对齐 50Hz/60Hz 抗频闪谐波，静态成片曝光与 EVF 亮度 100% 不变。

---

## 5. 实时遥测文件参考

运行 `./install.sh --diagnose` 或通过特权通道读取以下 JSON 可实时核对机内运行状态：

- `/tmp/x2d-afc-phase.json`：`ready`、`reason`、`mode`、`gateRevision`（当前 `28`）、`cdafRangeFirewall`、`cdafRangeBlocks`、`kalmanZ`、`kalmanVelFdCenti`、`dfdActive`、`pdafDirectPromotions`、`suppressedContrastHold`、`suppressedPdafBias`、`mzActive`（`false`，已禁用原厂不支持的多 ROI）。
- `/tmp/x2d-afc-settle.json`：`ready`、`reason`、`mode`、`settleFrames`（静止锁焦态 `5`，追焦态 `1`）。
- `/tmp/x2d-afc-track.json`：`ready`、`reason`、`enabled`、`busLinked`、`responseMode`（Rev 21 新增，与 `/blackbox/x2d-afc-response.txt` 同步）、`state`、`scoreMilli`、`psrCenti`、`panEvents`、`subjMask`、`subjReady`、`subjCount`、`subjInferMs`、`subjAfId`。

---

## 6. Rev 28 有机硬件耦合架构与闭环虚拟对焦模拟器

基于实机 191 次 AF-C HAF 运行日志（`cam.log`）与原厂 `libaaa.so` 反汇编取证，Rev 28 定位并修复了 5 项根因：

1. **原厂多深度前景和偏移 bug + `orig_conf >= 100` 旁路（`TRACE A`）**：`libaaa.so` 的 `pdaf_type3_run`（`0x8dba0`）在除以计数前减去 `frame_start_pos`，导致高置信度（`conf=161`）下仍输出毛刺 `peak_pos`。Rev 28 取消高置信度早退，所有 PDAF 峰值均经一致性钳位并记录命令时间戳。
2. **27 次误触发 CDAF 粗扫（`TRACE B`，占 14.1%）**：拦截 `alg_set_peak_range`（GOT `0x1dda00`），在非真实 CDAF 救援期间硬性返回 `range_conf = 0`，消除无关 `+148` 步粗扫。
3. **手持微抖 `bg_jump_risk` 永久死锁（`TRACE C`）**：`pan_recent` 收紧为 `imu_level >= 2 || gmv_level >= 2 || xy_pan_active || frame_motion >= 95`，并将确认计数迁移至不受 `haf_idle` 清零影响的 60 Hz `kz.cand_streak`。
4. **旧版 `libx2d_afc_roi.so` 4 倍背景膨胀**：从 `camera-service.rc` 预加载链移除 `libx2d_afc_roi.so`，统一由 `afc_spatial_roi.h` 执行零延迟总线直连与主体内核尺寸上限（`0.11 × 0.13`，面积缩减 `77.1%`）。
5. **0.22 帧马达偏斜与 ISP 流水线滞后**：模块化引入零 `libm` 的 [afc_spatial_roi.h](../x2d/src/afc_observer/afc_spatial_roi.h)、[afc_kalman_z.h](../x2d/src/afc_observer/afc_kalman_z.h)（2 状态运动学卡尔曼 + 偏斜去滞后 + 60 Hz 连续候选计数）、[afc_servo_gate.h](../x2d/src/afc_observer/afc_servo_gate.h)（粗扫防火墙），配合 28 ms ISP 滞后预测过零触发与作用域收紧的 CDAF 偏置记录，消除追焦启停滞后与过冲后的误锁死。

**闭环虚拟对焦模拟器（[run_afc_benchmark.py](../x2d/src/afc_observer/sim/run_afc_benchmark.py)）**：标定 XCD STM 物理参数（`spf = 6.3168`、`36 ms` 启动死区、2 帧曝光延迟、`0.22` 帧偏斜），在 8 组场景下自动回归验证（`AFC_SIM_BENCHMARK_PASS`，全场景 `cdaf=0`），并已集成进 `scripts/build_x2d_payload.py` 主机构建测试阶段。

---

## 7. 参考项目与无反 AF-C 设计启发

- **Nikon Z7 II / D5·D6 3D-Tracking 与连续伺服 AF**：待机不动 → 半按/AF-ON 锁定跟随 → 曝光黑屏冻结 → 松开复位的交互范式，以及预测驱动、飞行中改道、超界快跳与 Lock-On 遮挡滑行思路。
- **Sony a7R III（IMX251）Fast Hybrid AF**：高像素稀疏片上相位点传感器的混合对焦策略（PDAF 一步直驱为主，对比度/锐度用于打分与兜底）。
- **Nikon 社区逆向安全实践**：参考 `WonderLantern/z7-qemu`、`nikon-z7-extensions`、`nikon-fw-key-tool` 的版本强校验、只读挂载保护与零原厂核心篡改边界。
