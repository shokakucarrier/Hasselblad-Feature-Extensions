# 跨平台 ADB 构建、安装与诊断指南（Linux / Windows）

本工具链由两部分组成，面向第一代 **Hasselblad X2D 100C（固件 4.2.0）**，完全替代原仓库的 Windows/macOS Phocus 安装器：

1. **[scripts/build_x2d_payload.py](../scripts/build_x2d_payload.py)**：运行 11 项主机 C/C++ 回归测试，使用 Android NDK LLVM 交叉编译并 ELF 校验全部 12 个机内 AArch64 扩展产物，输出到 `outputs/deploy/`（附带可移植 `deploy_manifest.json` 与 UI SVG 图标）。
2. **[scripts/x2d_adb_tui.py](../scripts/x2d_adb_tui.py)**（根目录快捷入口 `install_adb_tui.sh` / `install_adb_tui.bat`）：零第三方 Python 依赖的跨平台 TUI/CLI 工具：
   - **无需 Phocus**：经 USB Vendor Interface 3 自动开启机内 USB ADB（Linux/macOS 通过 `ctypes` 调用 `libusb-1.0`；Windows 直接调用系统内置 `setupapi.dll` + `kernel32.dll` + `winusb.dll`，自动回退 `libusb-1.0.dll`）。
   - **混合高速通道**：利用 `adb push` 高速推送大体积产物至 `/data/local/tmp`，并通过 USB Interface 3 特权通道（自动回退至 root ADB）执行原子替换、SELinux 标签修复、`/system` 只读重挂、`ui-ready` 验证与 Rev 16 深度遥测读取。
   - **完整复刻机内配置**：根据实机 `/system/lib64/libx2d_*.so` 自动生成准确顺序的 `camera-service.rc`（含 `libx2d_afc_track.so` 与 `X2D_AFC_TRACKING 1`），自动配置 `camera-gui.rc`（`libx2d_native_menu.so` + `X2D_NATIVE_UI_FEATURES 255`）、`camera-storage.rc`（若存在 `libx2d_quarter_native.so`）、`/system/etc/x2d-feature-mask` 及驱动模式 SVG 图标，兼容**全新原厂 4.2.0 机器首次安装**与**旧版扩展直接升级**。

---

## 一、环境准备

### Linux（Ubuntu / Debian / Arch / WSL2）

```bash
# Ubuntu / Debian
sudo apt update && sudo apt install -y python3 libusb-1.0-0 android-tools-adb gcc g++ e2fsprogs brotli
```

建议添加 udev 规则以便普通用户无需 `sudo` 访问 X2D USB 接口：

```bash
echo 'SUBSYSTEM=="usb", ATTR{idVendor}=="2756", ATTR{idProduct}=="0009", MODE="0666"' | sudo tee /etc/udev/rules.d/99-hasselblad-x2d.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
```

> **WSL2 提示**：在 Windows 端通过 `usbipd attach --wsl --busid <BUSID>` 挂载 X2D USB 设备；首次开启 ADB 会触发一次 USB 重枚举，若设备被 Windows 接管请再次 `usbipd attach`。工具会自动探测 `localabstract:adb-server`，也可通过 `--adb-socket` 指定。

### Windows 10 / 11

1. 安装 **Python 3.9+**（勾选 `Add python.exe to PATH`）与 **Android Platform-Tools**（将 `adb.exe` 加入 `PATH` 或放在仓库根目录 `platform-tools/` 下）。
2. 操作前**完全退出 Phocus**，用 USB 数据线直连相机并保持开机（建议先在相机内把息屏时间调长或设为永不）。
3. 首次开启机内 ADB 后，如设备管理器出现未知 Android 设备，安装官方 **Google USB Driver** 即可识别为 `Android Composite ADB Interface`。

---

## 二、从源码构建完整产物（`outputs/deploy/`）

构建需要 **Android NDK（r25–r30）** 与第一代 X2D 100C 固件 4.2.0 的原厂只读库（用于符号表与 ELF 导入校验），支持三种获取 sysroot 的方式：

```bash
# 方式 1：提供官方原厂固件 X2D_100C_v4_2_0.cim（内置纯 Python AES-CBC + Brotli + sdat2img + debugfs 自动提取）
python3 scripts/build_x2d_payload.py --cim /path/to/X2D_100C_v4_2_0.cim

# 方式 2：无 .cim 文件时，先连上 X2D 开启 ADB，直接只读拉取相机原厂库作为 sysroot
python3 scripts/x2d_adb_tui.py --enable-adb
python3 scripts/build_x2d_payload.py --pull-sysroot

# 方式 3：已有提取好的 4.2.0 sysroot 目录
python3 scripts/build_x2d_payload.py --sysroot /path/to/sysroot_420
```

可选参数：
- `--ndk <路径>`：显式指定 Android NDK 根目录或 LLVM `bin/` 目录（默认自动搜索 `ANDROID_NDK_HOME`、`ANDROID_NDK_ROOT` 与 `~/Android/Sdk/ndk/*`）。
- `--merge-base <目录>`：可选合并额外配套扩展库（例如 `libx2d_afc_roi.so`、`libx2d_face_continuity.so`、`libx2d_face_publication.so`、`libx2d_esflash_hotshoe.so`、`libx2d_quarter_native.so`）。
- `--skip-host-tests`：跳过主机端 gcc 回归测试（仅交叉编译）。

构建完成后，全部产物位于 `outputs/deploy/`（可整体拷贝到 Windows 或其他机器，直接交给 `install_adb_tui.bat` / `install_adb_tui.sh` 安装）：

| 产物 | 机内安装路径 | 功能 |
| --- | --- | --- |
| `libx2d_native_menu.so` | `/system/lib64/libx2d_native_menu.so` | 原生 Qt/QML 菜单扩展（连续对焦响应、3D 追踪、人脸/人眼、MultiShot、堆栈、显示超时等） |
| `libx2d_afc_phase.so` | `/system/lib64/libx2d_afc_phase.so` | **Rev 16** 连续伺服 PDAF 主导 AF-C 引擎（飞行中实时改道、60Hz 滑动窗口 Z 轴预测追焦 + Lock-On 遮挡滑行、超界快跳、零移动被动锐度门控、EV 中性取景快门下限、动态模糊软降权） |
| `libx2d_afc_track.so` | `/system/lib64/libx2d_afc_track.so` | 类尼康 3D-Tracking 全速 60Hz 实时目标追踪后端（NV12 + YCbCr 颜色融合 + 全局摇拍预对齐 + 预测 ROI 提前量 + 1944×1248 被动锐度计算） |
| `libx2d_afc_settle.so` | `/system/lib64/libx2d_afc_settle.so` | AF-C 33 ms 沉降控制 |
| `libx2d_af_base0.so` | `/system/lib64/libx2d_af_base0.so` | AF 速度倍率优化（1.6x / 2.0x / 2.8x，AF-C 2.4x）与探针基座 |
| `libx2d_af_probe.so` | `/system/lib64/libx2d_af_probe.so` | 快门桥接与显影路由 |
| `libx2d_face_lock.so` | `/system/lib64/libx2d_face_lock.so` | 人脸/人眼对焦锁定后端（已修复触摸对焦点卡死） |
| `x2d-native-flow` | `/system/bin/x2d-native-flow` | 机内 MultiShot / 堆栈 / 音频 / UI 就绪调度器 |
| `inputs_pixel` / `inputs_disk400` / `merge16` / `render16` | `/system/bin/x2d-*/...` | 400MP / 1600MP MultiShot 跨批次兼容合成与显影组件 |

---

## 三、部署、调参与诊断

### 交互式 TUI（推荐）

- **Linux**：`./install_adb_tui.sh`
- **Windows**：双击 `install_adb_tui.bat` 或在终端执行 `install_adb_tui.bat`

主菜单提供 6 项功能（支持 `↑`/`↓` + `Enter` 或直接按 `1`–`6`）：
1. **开启机内 USB ADB 并检测连接**：握手 X2D Interface 3，切换 `sys.usb.config` 为 `rndis,mass_storage,bulk,acm,adb` 并等待 ADB 上线。
2. **安装 / 更新扩展**：校验本地 AArch64 ELF 与机内原厂 4.2.0 固件哈希，备份原厂 `camera-{service,gui,storage}.rc` 到 `outputs/adb-backup-<timestamp>/`，原子写入全部文件与动态 `.rc` 配置，重挂 `/system` 为 `ro`，校验 SHA-256、SELinux 标签与 5/5 原厂核心守护，重启服务并验证 `x2d-native-flow ui-ready`。
3. **机内功能参数快捷设置**（也可在相机 `设置 -> 对焦 -> 自动对焦` 实时切换）：
   - `连续对焦响应`：快速 (`0`) / 中等 (`1`) / 稳健 (`2`) -> `/blackbox/x2d-afc-response.txt`
   - `3D 追踪对焦`：关闭 (`0`) / 开启 (`1`) -> `/blackbox/x2d-afc-tracking.txt`
   - `取景超时`：永不 (`0`) / `10` / `20` / `30` / `60` / `120` / `300` 秒 -> `/blackbox/x2d-liveview-timeout.txt`
4. **相机健康诊断与垃圾清理**：检查 `/system` 只读挂载、5/5 原厂核心守护、SELinux 标签、AF-C Rev 16 遥测（`gateRevision`、`pdafInflightRetargets`、`zPursuitTriggers`、`zLeadApplied`、`pdafOorFastJumps`、`pdafDirectPromotions`、`pdafFvPasses/Rejects`、`pdafTrust`、`lvShutterUs`、`lvAeBoosted`）与 3D 追踪遥测（`sessions`、`framesOk`、`framesDrop`、`panEvents`、`scoreMilli`、`lastUs`、`mapFail`），并可安全清理 `/data/local/tmp` 与旧 `odindb-send` 转储残留（绝不触碰 `/mnt/media_rw/ssd/DCIM`）。
5. **安全卸载扩展 / 恢复原厂**：移除所有 `libx2d_*.so`、`/system/bin/x2d-*`、`/system/etc/x2d-*` 与配套 `.rc`，并还原 `camera-service.rc`、`camera-gui.rc`、`camera-storage.rc`。
6. **查看帮助与环境信息**。

### 非交互式命令行（CLI）

```bash
# 仅开启机内 USB ADB
python3 scripts/x2d_adb_tui.py --enable-adb

# 一键通过 ADB + 特权通道安装 outputs/deploy/
python3 scripts/x2d_adb_tui.py --install --payload outputs/deploy

# 执行全面健康诊断（加 --cleanup 可同时清理调试残留）
python3 scripts/x2d_adb_tui.py --diagnose

# 快捷调整机内参数
python3 scripts/x2d_adb_tui.py --set-afc-response 0   # 0=快速 1=中等 2=稳健
python3 scripts/x2d_adb_tui.py --set-3d-tracking 1    # 0=关闭 1=开启
python3 scripts/x2d_adb_tui.py --set-liveview-timeout 0

# 安全卸载并恢复原厂
python3 scripts/x2d_adb_tui.py --uninstall

# 离线自检（不连接相机）
python3 scripts/x2d_adb_tui.py --self-test
```

---

## 四、安全保护机制

1. **5/5 原厂核心只读保护**：安装器内置 5 个原厂核心文件的 SHA-256 守护表（`camera-gui`、`camera-service`、`camera-storage`、`libaaa.so`、`librcam.so`），禁止覆盖并在安装前后强制核验。
2. **AArch64 ELF 与原厂符号预检**：构建期对照 4.2.0 原厂共享库校验全部未定义符号与 NX 栈；安装前再次拦截非 AArch64 ELF。
3. **短指令原子写入 + SELinux 显式标注**：全部 `/system` 文件采用 `.new -> chmod -> chown 0:0 -> chcon u:object_r:system_file:s0 -> mv` 原子替换，且每条指令严格小于 180 字节以兼容 USB Interface 3 的 231 字节协议帧上限。
4. **强制只读重挂与本地备份**：所有写操作均位于 `try ... finally` 保护内，无论成功或异常均执行 `sync` 并重新将 `/system` 挂载为只读 (`ro`)，同时在 `outputs/adb-backup-<timestamp>/` 留存原厂 `init/*.rc` 备份。

---

## English Quickstart

1. **Build all 12 verified AArch64 binaries into `outputs/deploy/`** (requires Android NDK r25–r30 + stock 4.2.0 sysroot):
   ```bash
   python3 scripts/build_x2d_payload.py --cim /path/to/X2D_100C_v4_2_0.cim
   # Or pull the stock read-only libraries directly from a connected X2D 100C (4.2.0):
   python3 scripts/x2d_adb_tui.py --enable-adb
   python3 scripts/build_x2d_payload.py --pull-sysroot
   ```
2. **Install / diagnose / uninstall via cross-platform ADB TUI** (pure Python 3.9+ stdlib, no Phocus required):
   - **Linux**: `./install_adb_tui.sh`
   - **Windows**: `install_adb_tui.bat` (uses native Windows `winusb.dll` / `setupapi.dll` with `libusb-1.0.dll` fallback)
   - **Offline self-test**: `python3 scripts/x2d_adb_tui.py --self-test`
