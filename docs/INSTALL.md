# 安装、构建与诊断指南（Linux / macOS / Windows）

面向第一代 **Hasselblad X2D 100C（固件 4.2.0）** 的单文件一键 ADB 安装与源码构建指南，完全不依赖 Phocus，且零第三方 Python 包依赖。

---

## 一、单文件一键安装（推荐）

### 1. 准备工作
- **必备依赖**：本机安装 **Python 3.9+**（Windows 安装时勾选 `Add python.exe to PATH`）。
- **产物包**：源码仓库默认不含预编译产物（`outputs/deploy/`）。普通用户请下载 Release 预编译包并解压（或直接通过 `--payload <bundle.zip>` 传入压缩包）；开发者可先按第三节从源码编译。
- **ADB 工具**：优先使用系统 `adb`；若本机未安装 `adb`，`install.sh` / `install.bat` 会自动从 Google 官方源下载对应平台的 `platform-tools` 到 `.tools/platform-tools/`（如遇网络超时可配置代理 `HTTPS_PROXY` 或手动解压到该目录）。
- **相机准备**：关闭 Phocus，确保相机电量充足，用 USB 数据线直连 X2D 100C 并保持开机（建议先将息屏时间设为永不）。
  - **Linux**：需安装 `libusb`（Ubuntu/Debian: `sudo apt install -y libusb-1.0-0`；Fedora: `sudo dnf install -y libusb1`；Arch: `sudo pacman -S libusb`）。推荐配置 udev 规则免 `sudo` 访问：
    ```bash
    echo 'SUBSYSTEM=="usb", ATTR{idVendor}=="2756", ATTR{idProduct}=="0009", MODE="0666"' | sudo tee /etc/udev/rules.d/51-hasselblad-x2d.rules && sudo udevadm control --reload-rules && sudo udevadm trigger
    ```
  - **WSL2**：在 Windows 端 `usbipd attach --wsl --busid <BUSID>`；首次开启 ADB 重枚举后如被 Windows 接管需再次 attach。
  - **Windows**：直接双击根目录 **`install.bat`**，或在终端（CMD / PowerShell）运行 `.\install.bat`。本工具直接通过系统内置 WinUSB 与相机通信；首次开启 ADB 若设备管理器出现带黄叹号的未知设备，需先安装 Google USB Driver，再在设备管理器右键该设备 ->「更新驱动程序」->「浏览我的电脑」->「让我从计算机上的可用驱动程序列表中选取」-> 选择 `Android Device` -> `Android Composite ADB Interface`。

### 2. 运行命令

```bash
# Linux / macOS / WSL2（Windows 请直接双击 install.bat 或在终端运行 .\install.bat）

# 1) 推荐先运行只读预演：不改任何文件，检查 4.2.0 基线并列出精确变更计划
./install.sh --dry-run

# 2) 一键安装全部 Rev 16 补丁（预检产物 -> 自动开 ADB -> 4.2.0 & 全盘基线校验 -> 确认写入 -> 校验重启）
./install.sh
# 也可直接指定预编译 zip 发布包：
./install.sh --payload /path/to/x2d-100c-4.2.0-rev16-adb-bundle.zip

# 3) 离线验证（无需连接相机）：在虚拟纯净原厂 4.2.0 上模拟安装，确认可完整复刻目标状态
./install.sh --simulate-stock

# 4) 交互式 TUI（健康诊断、AF-C / 3D 追踪 / 取景超时快捷设置、安全卸载）
./install.sh --tui
```

常用非交互式参数：
- `./install.sh --diagnose`（加 `--cleanup` 可安全清理 `/data/local/tmp` 与旧 coredump，绝不触碰 DCIM）
- `./install.sh --set-afc-response 0`（`0`=快速，`1`=中等，`2`=稳健）
- `./install.sh --set-3d-tracking 1`（`0`=关闭，`1`=开启）
- `./install.sh --set-liveview-timeout 0`（`0`=永不，或 `10/20/30/60/120/300` 秒）
- `./install.sh --uninstall`（移除所有扩展文件并还原原厂 `camera-service.rc` / `camera-gui.rc` / `camera-storage.rc`）

---

## 二、安全校验与防砖机制

1. **固件 4.2.0 硬性核验（不可跳过）**：比对 `ro.build.fingerprint`、`ro.build.version.incremental=24849`、`ro.product.device=eagle2_ec1706_native` 与 `ro.build.date.utc=1761888504`。
2. **5/5 原厂核心二进制守护（不可跳过）**：安装前后强制校验 `/system/bin/camera-gui`、`camera-service`、`camera-storage`、`/system/lib64/libaaa.so`、`librcam.so` 的 SHA-256，绝不修改原厂核心文件。
3. **全盘 `/system` 原厂文件名基线核验**：对照由官方 `X2D_100C_v4_2_0.cim` 提取的 [scripts/x2d_420_stock_manifest.json](../scripts/x2d_420_stock_manifest.json)（1,069 个原厂文件路径），自动识别 `PURE_STOCK_420`（纯净原厂）与 `KNOWN_PATCHED_420`（已装已知扩展），发现未知文件或原厂文件缺失立即中止（仅当确认安全时可用 `--allow-unknown-files` 放行）。
4. **增量原子写入与异常自动恢复**：仅推送有变更的文件，通过 `cp -> chmod -> chown -> mv` 原子替换；无论成功或异常，`finally` 保护块都会强制同步并重新挂载 `/system` 为只读（`ro`），若中途失败还会自动拉起 `camera-service` 与 `camera-gui` 防止卡在 H 标。
5. **配置备份**：每次写入前自动备份当前 `.rc` 文件到 `outputs/adb-backup-<timestamp>/`。

---

## 三、从源码构建（`outputs/deploy/`）

仅在需要修改 C/C++ 源码重新编译时运行（需要 Android NDK r25–r30 与 `gcc`）：

```bash
# 方式 A：提供官方固件 X2D_100C_v4_2_0.cim 自动提取只读 sysroot 并构建
python3 scripts/build_x2d_payload.py --cim /path/to/X2D_100C_v4_2_0.cim

# 方式 B：从已开启 ADB 的 X2D 100C (4.2.0) 直接只读拉取原厂库作为 sysroot
./install.sh --enable-adb
python3 scripts/build_x2d_payload.py --pull-sysroot
```

构建脚本会先跑完 11 项主机 C/C++ 回归测试，再交叉编译并 ELF 校验全部 12 个自研 AArch64 产物输出到 `outputs/deploy/`（独立发布包 `outputs/x2d-100c-4.2.0-rev16-adb-bundle.zip` 额外包含全部 33 个无损伴随组件与 UI SVG 图标，供全新原厂 4.2.0 机器一次性完整复刻）。
