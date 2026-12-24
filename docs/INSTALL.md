# 安装、构建与诊断指南（Linux / macOS / Windows）

面向第一代 **Hasselblad X2D 100C（固件 4.2.0）** 的单文件 ADB 安装与源码构建指南，完全不依赖 Phocus，且零第三方 Python 包依赖。

---

## 一、快速安装（默认 TUI 交互模式）

### 1. 准备工作
- **必备依赖**：本机安装 **Python 3.9+**（Windows 安装时勾选 `Add python.exe to PATH`）。
- **ADB 工具**：优先使用系统 `adb`；若本机未安装 `adb`，`install.sh` / `install.bat` 会自动从 Google 官方源下载对应平台的 `platform-tools` 到 `.tools/platform-tools/`。
- **相机准备**：关闭 Phocus，用 USB 数据线直连 X2D 100C 并保持开机（建议先将息屏时间设为永不）。
  - **Linux**：需安装 `libusb-1.0-0`（如 `sudo apt install -y libusb-1.0-0`），并用 `sudo -E` 运行或添加 udev 规则：
    `SUBSYSTEM=="usb", ATTR{idVendor}=="2756", ATTR{idProduct}=="0009", MODE="0666"`
  - **macOS**：运行 `brew install libusb`（支持 Apple Silicon 与 Intel），操作前退出 Phocus / 照片 / 图像捕捉即可，无需 `sudo`。
  - **WSL2**：在 Windows 端 `usbipd attach --wsl --busid <BUSID>`；首次开启 ADB 重枚举后如被 Windows 接管需再次 attach。
  - **Windows**：直接双击 `install.bat` 即可，内置 WinUSB 通信无需额外驱动；首次开启 ADB 若设备管理器出现未知设备，安装官方 Google USB Driver 即可。

### 2. 运行命令

```bash
# Linux / macOS / WSL2（Windows 将 ./install.sh 替换为 install.bat）

# 1) 默认启动交互式 TUI 菜单（包含：开启 ADB、安装/更新、快捷调参、健康诊断、安全卸载）
./install.sh

# 2) 推荐先运行只读预演：不改任何文件，检查 4.2.0 基线并列出精确变更计划
./install.sh --dry-run

# 3) 命令行一键安装全部 Rev 21 补丁
./install.sh --install

# 4) 离线验证（无需连接相机）：在虚拟纯净原厂 4.2.0 上模拟安装，确认可完整复刻目标状态
./install.sh --simulate-stock
```

常用非交互式参数：
- `./install.sh --diagnose`（加 `--cleanup` 可安全清理 `/data/local/tmp` 与旧 coredump，绝不触碰 DCIM）
- `./install.sh --set-afc-response 1`（`0`=快速，`1`=中等，`2`=稳健；Rev 21 起三档底层对焦驱动一致，主要区分 3D 追踪灵敏度/遮挡保持与 YOLO 识别置信度/防跳框粘性）
- `./install.sh --set-3d-tracking 1`（`0`=关闭，`1`=开启，Rev 17 起默认开启）
- `./install.sh --set-liveview-timeout 0`（`0`=永不，或 `10/20/30/60/120/300` 秒）
- `./install.sh --uninstall` / `./install.sh --uninstall --dry-run`（详见 [卸载模式与原厂文件校验参考](UNINSTALL_AND_VERIFY.md)）

---

## 二、从源码构建（`outputs/deploy/`）

仅在需要修改 C/C++ 源码重新编译时运行（需要 Android NDK r25–r30 与 `gcc`；若需重新编译 `libx2d_subject_det.so` 还需将 Tencent/ncnn Android `arm64-v8a` 静态库解压至 `.tools/ncnn-android/` 或设置 `X2D_NCNN_ARM64`）：

```bash
# 方式 A：提供官方固件 X2D_100C_v4_2_0.cim 自动提取只读 sysroot 并构建
python3 scripts/build_x2d_payload.py --cim /path/to/X2D_100C_v4_2_0.cim

# 方式 B：从已开启 ADB 的 X2D 100C (4.2.0) 直接只读拉取原厂库作为 sysroot
./install.sh --enable-adb
python3 scripts/build_x2d_payload.py --pull-sysroot

# 方式 C：仅单独运行 AF-C 连续伺服 / 3D 追踪 / YOLO 跟踪主机单元测试
cc -O2 -Wall -Wextra -Werror -Ix2d/CodeTests/afc_observer -Ix2d/CodeTests/subject_det \
   x2d/CodeTests/afc_observer/test_afc_tracking.c -lm -o /tmp/test_afc_tracking && /tmp/test_afc_tracking
```

构建脚本会先执行主机 C/C++ 回归测试，再交叉编译并 ELF 校验全部自研 AArch64 产物输出到 `outputs/deploy/`（独立发布包如 `outputs/Hasselblad-Feature-Extensions-v2.1.bundle.zip` 额外包含全部伴随组件、YOLO11n 模型文件与 UI SVG 图标，供全新原厂 4.2.0 机器一次性完整复刻）。
