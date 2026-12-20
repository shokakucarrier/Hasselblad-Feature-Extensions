1. 第一手实证：X2D 4.2.0 原厂固件与实机遥测（最核心）

原厂二进制只读反汇编（使用 Android NDK llvm-objdump / llvm-readelf，全程零修改原厂文件）：

libaaa.so：摸清了哈苏/大疆 3A 引擎的完整状态机与符号，包括 haf_machine_run、afc_process、is_ready_to_afc、_exec_pdaf_afs_process、_dir_stage_get_peak、_goto_peak_stage_refine_peak（飞行中实时改道钩子）、ae_alg_shu_iris_iso_ctrl、g_shu_lut/g_gain_lut 以及 IMU/GMV/取景快门只读接口。

librcam.so：核实了 IMX461BQR 传感器的实景取景拓扑表（最高 60fps 硬件上限）。

camera-service 与 libdcam_frwk.so：核实了 X2DCameraStateMachine、CameraObjectImpl 虚表、dcam_dequeue 的 NV12 帧内存布局，以及 USB Vendor Interface 3 协议。

实机 logcat 与逐版遥测：每一版都用你实拍回传的 DUSS51 日志和 /tmp/x2d-afc-*.json 定位真问题（例如 ±157 步回退、单帧跳变、peak_pos=-1147/-2720 超界、30Hz 节流、室内增益上限等）。

2. 开源项目基础

Hasselblad-Feature-Extensions 原仓库：提供了最初的 AF 速度倍率补丁、原生 Qt/QML UI 注入框架、MultiShot 400MP/1600MP、RAW/ISO 堆栈、人脸/人眼对焦后端及 USB 通信协议基础。

Nikon 社区逆向生态调研：调研了 WonderLantern/z7-qemu、nikon-z7-extensions、nikon-fw-key-tool 等项目，确认了社区对 EXPEED 6 固件逆向的边界与安全实践（如严格校验、只读挂载保护等）。

3. 尼康 / 索尼无反 AF-C 架构与专利思路

Nikon Z7 II / D5·D6 3D-Tracking 与连续伺服 AF：

3D-Tracking 交互范式：待机对焦点不动 → 半按/AF-ON 锁定并跟随 → 全按曝光黑屏冻结 → 松开自动复位。

连续伺服控制思路：基于失焦量与失焦速度（Defocus Velocity）的预测驱动、马达飞行中实时改道（In-Flight Retargeting）、大失焦超界时的方向保障快跳（Big-Step Jump），以及类似尼康 Lock-On（a3/a12） 的短暂遮挡/周期纹理惯性滑行。

Sony a7R III（IMX251）Fast Hybrid AF：

针对「高像素 + 少量片上相位点」传感器的混合策略：PDAF 一步直驱为主，CDAF 仅作清晰度打分与低置信度兜底，并结合高频采样与置信度加权平滑。

4. 计算机视觉、光学曝光与经典控制算法（纯 C11 自研落地）

3D 视觉目标追踪（afc_tracker_core.h）：

Staple / DAT（Distractor-Aware Tracker）：3D YCbCr 前景/背景颜色后验直方图 + 积分图 𝑂(1) 查表 + 基于色度分离度的自适应加权。

结构模板匹配：升余弦窗加权的多通道（亮度 + Sobel 梯度）Wiener 正则化 ZNCC、初始锚点/自适应模板混合防漂移，以及 PSR（Peak-to-Sidelobe Ratio） 置信度门控。

运动与平滑：𝛼-𝛽 速度预测、One-Euro Filter 风格自适应输出平滑、以及 1D 行列投影归一化互相关的全局摇拍（Ego-Motion）预对齐。

零镜组移动被动锐度与动态模糊检测（afc_roi_sharpness.h）：

曝光不变的高频/低频梯度能量比（HF/LF）与亮度归一化 SML（Sum-Modified-Laplacian）。

水平/垂直方向各向异性（Directional Anisotropy）+ 稀疏帧间 MAD + IMU/GMV + 取景快门时长的动态模糊概率估计。

曝光与伺服控制（afc_ae_policy.h、afc_phase_policy.h）：

APEX 曝光守恒（𝐵𝑉=𝐴𝑣+𝑇𝑣−𝑆𝑣，取景快门与纯模拟增益精确等量反向补偿，保证成片曝光与 EVF 亮度 100% 不变）及 50Hz/60Hz 交流电谐波防频闪。

经典 𝛼-𝛽 跟踪滤波器（一阶定常增益 Kalman 滤波）+ 滑动窗口净位移，用于 Z 轴连续追焦与抗单帧量化抖动。