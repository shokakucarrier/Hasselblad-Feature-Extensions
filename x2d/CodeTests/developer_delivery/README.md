# 当前 X2D 构建与验收入口

目标机型与固件为第一代 **Hasselblad X2D 100C / 固件 4.2.0**。
本仓库已移除历史 Windows/macOS Phocus 安装器，统一使用跨平台构建脚本与 ADB 终端安装工具：

- [scripts/build_x2d_payload.py](../../../scripts/build_x2d_payload.py)：运行 11 项主机回归测试，使用 Android NDK 交叉编译并 ELF 校验全部机内 AArch64 扩展产物，输出到 `outputs/deploy/` 并生成 `deploy_manifest.json`。
- [scripts/x2d_adb_tui.py](../../../scripts/x2d_adb_tui.py)（[使用说明](../../../docs/ADB_TUI_INSTALLER.md)）：跨平台（Linux / Windows）ADB 终端安装与诊断工具，自动开启机内 USB ADB 并以混合 ADB + USB Interface 3 特权通道完成原子部署、参数配置、健康诊断与安全卸载。
- `run_checks.py --list`：列出离线组件回归入口。
- `ui_matrix.json`：保留 21 组 UI 验收定义。
- `../../FunctionalTests/multishot_ui/`：前台菜单、快门、模式切换与异常恢复实机测试驱动。

## 快速构建与部署

```bash
# 1. 构建并运行全部主机回归测试（从已提取 sysroot、原厂 .cim 或已连接相机拉取 4.2.0 sysroot）
python3 scripts/build_x2d_payload.py --cim /path/to/X2D_100C_v4_2_0.cim
# 或直接从已开启 ADB 的 X2D 100C (4.2.0) 拉取原厂只读库作为 sysroot：
python3 scripts/build_x2d_payload.py --pull-sysroot

# 2. 启动跨平台 ADB TUI 安装工具部署 outputs/deploy/
./install_adb_tui.sh        # Linux
# 或 Windows 下运行 install_adb_tui.bat
```
