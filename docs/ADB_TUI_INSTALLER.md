# 跨平台 ADB 终端安装与诊断工具（Linux / Windows）

`scripts/x2d_adb_tui.py`（以及根目录启动脚本 `install_adb_tui.sh` / `install_adb_tui.bat`）为第一代 **Hasselblad X2D 100C（固件 4.2.0）** 提供跨平台终端界面（TUI）与非交互式命令行（CLI）管理能力：

- **无需 Phocus**：直接通过 USB Vendor Interface 3 握手并开启机内 USB ADB，随后全部读写、安装、调参、诊断与卸载均走标准 ADB 通道。
- **零第三方 Python 依赖**：仅使用 Python 3.9+ 标准库。
  - **Linux / macOS**：通过 `ctypes` 调用系统 `libusb-1.0`。
  - **Windows**：通过 `ctypes` 直接调用系统内置 `setupapi.dll` + `kernel32.dll` + `winusb.dll`（自动回退 `libusb-1.0.dll`），支持 Windows 10/11 原生 VT100 彩色 TUI 与方向键选择。

---

## 环境准备

### Linux（Ubuntu / Debian / Arch 等）

```bash
# Ubuntu / Debian
sudo apt update && sudo apt install -y python3 libusb-1.0-0 android-tools-adb
```

建议添加 udev 规则以便普通用户无需 `sudo` 访问 X2D USB 接口：

```bash
echo 'SUBSYSTEM=="usb", ATTR{idVendor}=="2756", ATTR{idProduct}=="0009", MODE="0666"' | sudo tee /etc/udev/rules.d/99-hasselblad-x2d.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
```

> **WSL2 提示**：需在 Windows 端通过 `usbipd` 挂载 X2D USB 设备；若使用 Windows 侧 ADB 服务转发，脚本会自动探测 `localabstract:adb-server`，也可通过 `--adb-socket` 手动指定。

### Windows 10 / 11

1. 安装 **Python 3.9+**（勾选 `Add python.exe to PATH`）和 **Android Platform-Tools**（确保 `adb.exe` 在 `PATH` 中，或放在仓库根目录 `platform-tools/` 下，或通过 `--adb` 指定）。
2. 操作前**完全退出 Phocus**，用 USB 数据线直连相机并保持开机。
3. 开启机内 ADB 后，如设备管理器中出现未知的 Android 设备，安装官方 **Google USB Driver** 即可识别为 `Android Composite ADB Interface`。

---

## 快速使用

### 交互式 TUI（推荐）

- **Linux**：
  ```bash
  ./install_adb_tui.sh
  ```
- **Windows**：双击根目录的 `install_adb_tui.bat`，或在终端运行：
  ```bat
  install_adb_tui.bat
  ```

主菜单提供 6 项核心功能（支持 `↑`/`↓` + `Enter` 或直接按数字键 `1`–`6`）：

1. **开启机内 USB ADB 并检测连接**：自动握手 X2D Interface 3、设置 `sys.usb.config` 为 `rndis,mass_storage,bulk,acm,adb` 并等待 ADB 上线。
2. **安装 / 更新扩展（ADB 通道）**：扫描产物目录（默认 `outputs/deploy`，支持 `deploy_manifest.json` 或直接放置编译好的 `libx2d_*.so` / `x2d-native-flow` 等 ELF），完成预校验后经 ADB 原子部署。
3. **机内功能参数快捷设置**：直接读写 `/blackbox/` 下的配置文件（也可在相机 `设置 -> 对焦 -> 自动对焦` 菜单中实时调整）：
   - `连续对焦响应`：快速 (`0`) / 中等 (`1`) / 稳健 (`2`) -> `/blackbox/x2d-afc-response.txt`
   - `3D 追踪对焦`：关闭 (`0`) / 开启 (`1`) -> `/blackbox/x2d-afc-tracking.txt`
   - `取景超时`：永不 (`0`) / `10` / `20` / `30` / `60` / `120` / `300` 秒 -> `/blackbox/x2d-liveview-timeout.txt`
4. **相机健康诊断与垃圾清理**：校验 `/system` 只读挂载、原厂核心文件 SHA-256、SELinux 标签、3D 追踪 / AF-C / 人脸对焦实时遥测，并可安全清理 `/data/local/tmp` 与旧 `odindb-send` 转储残留（绝不触碰 `/mnt/media_rw/ssd/DCIM`）。
5. **安全卸载扩展 / 恢复原厂**：移除 `/system` 下的 `x2d` 扩展文件并还原 `camera-service.rc` / `camera-gui.rc`。
6. **查看帮助与环境信息**。

### 非交互式命令行（CLI）

```bash
# 仅开启机内 USB ADB
python3 scripts/x2d_adb_tui.py --enable-adb

# 执行健康诊断（加 --cleanup 可自动清理调试残留）
python3 scripts/x2d_adb_tui.py --diagnose

# 通过 ADB 安装指定产物目录中的扩展
python3 scripts/x2d_adb_tui.py --install --payload /path/to/payload

# 快捷调整机内参数
python3 scripts/x2d_adb_tui.py --set-afc-response 2   # 0=快速 1=中等 2=稳健
python3 scripts/x2d_adb_tui.py --set-3d-tracking 1    # 0=关闭 1=开启
python3 scripts/x2d_adb_tui.py --set-liveview-timeout 0

# 安全卸载
python3 scripts/x2d_adb_tui.py --uninstall

# 离线自检（无需连接相机，校验协议帧/WinUSB结构/ELF拦截器）
python3 scripts/x2d_adb_tui.py --self-test
```

---

## 安全保护机制

1. **原厂核心只读保护**：安装器内置 5 个原厂核心文件的 SHA-256 守护列表（`camera-gui`、`camera-service`、`camera-storage`、`libaaa.so`、`librcam.so`），禁止覆盖并在安装前后自动校验。
2. **AArch64 ELF 预检**：推送前强制验证目标产物为 64 位小端 AArch64 ELF，防止误刷架构不匹配的文件。
3. **原子写入与自动备份**：先在本地 `outputs/backup_<timestamp>/` 备份机内 `/system/etc/init/camera-service.rc` 与 `camera-gui.rc`；机内写入全部采用 `.new -> mv` 原子替换并校验 `sha256sum` 与 SELinux `u:object_r:system_file:s0` 标签。
4. **强制只读重挂**：任何安装或卸载路径均通过 `try ... finally` 保证执行 `sync` 并重新将 `/system` 挂载为只读 (`ro`)。

---

## English Quickstart

`scripts/x2d_adb_tui.py` (launched via `./install_adb_tui.sh` on Linux or `install_adb_tui.bat` on Windows) enables USB ADB on first-generation **Hasselblad X2D 100C (Firmware 4.2.0)** over USB Vendor Interface 3 without Phocus or third-party Python packages, then manages extension deployment, diagnostics, AF-C / 3D-Tracking settings, cleanup, and safe uninstallation over standard ADB.

- **Linux**: install `python3`, `libusb-1.0-0`, and `android-tools-adb`, then run `./install_adb_tui.sh`.
- **Windows**: install Python 3.9+ and Android Platform-Tools (`adb.exe`), close Phocus, and run `install_adb_tui.bat` (uses built-in WinUSB DLLs with `libusb-1.0.dll` fallback).
- **Offline self-test**: `python3 scripts/x2d_adb_tui.py --self-test`.
