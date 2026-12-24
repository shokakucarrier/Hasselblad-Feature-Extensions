# 卸载模式与 4.2.0 原厂文件校验参考

本文档说明如何将已安装扩展的 Hasselblad X2D 100C（4.2.0）**完整卸载并恢复至 100% 纯净原厂 4.2.0 状态**，以及安装/卸载共用的原厂文件校验机制。

---

## 一、卸载模式（恢复纯净原厂 4.2.0）

### 1. 运行方式

- **交互式 TUI**：运行 `./install.sh`（Windows 双击 `install.bat`），在主菜单选择 **5. 安全卸载扩展 / 恢复原厂**。
- **命令行预演（只读，不修改相机）**：
  ```bash
  ./install.sh --uninstall --dry-run
  ```
- **命令行执行卸载**：
  ```bash
  ./install.sh --uninstall
  ```

### 2. 卸载清理清单

卸载过程会先停止 `camera-gui`、`camera-service`、`camera-storage`、`x2d-esflash`、`x2d-shutter-audio`，挂载 `/system` 为读写后执行以下全部清理与还原：

| 类别 | 清理 / 还原路径 |
| --- | --- |
| **扩展动态库** | `/system/lib64/libx2d_*.so` |
| **扩展可执行程序** | `/system/bin/x2d-native-flow`、`x2d-native-setup`、`x2d-esflash`、`x2d-quarter-native-check` |
| **扩展子目录** | `/system/bin/x2d-pixel-overclock/`、`x2d-native-disk400/`、`x2d-multi-resolution/`、`x2d-raw-stack/`、`x2d-memory-manual-r17/` |
| **配置、模型与资源** | `/system/etc/x2d-feature-mask`、`x2d-ciallo.wav`、`X2dShutterAnimation*.qml`、`/system/etc/x2d-models/`（YOLO11n 模型）、`/system/etc/x2d-pixel-overclock/`、`x2d-multi-resolution/`、`x2d-raw-stack/` |
| **扩展 init 服务** | `/system/etc/init/x2d-esflash.rc`、`x2d-shutter-audio.rc` |
| **原厂 init 还原** | 使用 4.2.0 原厂基线原子覆写还原 `/system/etc/init/camera-service.rc`、`camera-gui.rc`、`camera-storage.rc` |
| **遥测、偏好与临时文件** | `/tmp/x2d-*`（含全部 AF-C / 3D 追踪 / 主体识别 / 人脸 / UI JSON 与 `/tmp/x2d-pixel-overclock/`）、`/blackbox/x2d-*`（AF-C 响应、3D 追踪开关、宠物/车辆识别开关、取景超时等偏好）、`/data/local/tmp/x2d_*` |

> **绝不触碰** `/mnt/media_rw/ssd/DCIM/` 内的任何照片或用户数据。

### 3. 卸载后自动核验与防砖保护

1. 强制 `sync` 并重新挂载 `/system` 为只读（`ro`）；即使中途异常，`finally` 保护块也会确保重挂 `ro` 并拉起原厂服务，避免卡在 H 标。
2. 逐一比对 3 份原厂 `.rc` 文件的 SHA-256 与 4.2.0 原厂哈希一致。
3. 重新执行 `/system` 全盘基线扫描与遥测残留检查，确认设备回到 **`PURE_STOCK_420`**（1,069/1,069 原厂文件完好，扩展/遥测残留 0 项，5/5 原厂核心二进制完好）。
4. 重启 `camera-storage`、`camera-service`、`camera-gui`（建议拔线后顺手重启相机一次使 `init` 彻底刷新）。

---

## 二、4.2.0 原厂文件校验机制

基线清单 [scripts/x2d_420_stock_manifest.json](../scripts/x2d_420_stock_manifest.json) 直接从官方原厂固件 `X2D_100C_v4_2_0.cim` 的 `system.img` 提取，包含四层校验：

### 1. 固件版本身份硬校验（不可跳过）
| 属性 | 4.2.0 原厂期望值 |
| --- | --- |
| `ro.build.fingerprint` | `eagle2/eagle2_ec1706_native/eagle2_ec1706_native:9/PD1A.180720.031/24849:userdebug/test-keys` |
| `ro.build.version.incremental` | `24849` |
| `ro.product.device` | `eagle2_ec1706_native` |
| `ro.build.date.utc` | `1761888504` |

### 2. 5/5 原厂核心二进制 SHA-256 守护（不可跳过）
安装与卸载全程绝不修改以下 5 个原厂核心文件，并在操作前后逐一核对 SHA-256：
- `/system/bin/camera-gui`：`16391452abdc69de9e0807e065c0f4ab3f1ccb5fc288f6fc4e6f5cb3bdca12e0`
- `/system/bin/camera-service`：`fbcf828f73bca13f0c8b95e7dd0b95ac483ae36954ec06179098c8a1a65f9f82`
- `/system/bin/camera-storage`：`8c086e9c2a340c2a388e92ae3de39d6d0e5ce19ac3d582626112a24fd3b97aef`
- `/system/lib64/libaaa.so`：`feef8a8dc3a27395e47232c2b25a5da7a7ab335922fbb527e637c439e35bcec7`
- `/system/lib64/librcam.so`：`72ebc8deebce4a29047c475e77ab4edbf2860abb1f572fea45260fe17ad0bda5`

### 3. 全盘 `/system` 文件名基线分类（1,069 项）
通过特权通道扫描 `find /system -xdev \( -type f -o -type l \)` 并与 1,069 项原厂清单比对（自动排除运行时受 SELinux 策略与挂载点屏蔽的 8 个系统路径：7 个 `/system/etc/selinux/*` 与 `/system/vendor`）：

- **`PURE_STOCK_420`**：0 项多余文件、0 项原厂缺失 → 纯净原厂状态，可直接安装或作为卸载验收标准。
- **`KNOWN_PATCHED_420`**：原厂文件完整，所有额外文件均属于已知扩展集合 → 可直接增量升级或卸载。
- **`NON_STOCK_OR_UNKNOWN`**：发现缺失原厂文件或未知第三方文件 → 安装自动中止（仅在用户明确确认安全时可通过 `--allow-unknown-files` 放行；固件版本与 5/5 核心守护永远不可跳过）。
