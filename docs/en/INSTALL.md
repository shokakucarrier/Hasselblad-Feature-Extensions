# Installation, Build & Diagnostics Guide (Linux / macOS / Windows)

Single-file ADB installation and source-build guide for the first-generation **Hasselblad X2D 100C (Firmware 4.2.0)**. Zero Phocus dependency and zero third-party Python packages required.

---

## 1. Quick Installation (Default Interactive TUI Mode)

### Prerequisites
- **Python 3.9+** (on Windows, check `Add python.exe to PATH` during installation).
- **ADB**: Uses system `adb` if present; otherwise `install.sh` / `install.bat` automatically downloads official Google `platform-tools` into `.tools/platform-tools/`.
- **Camera setup**: Quit Phocus completely, connect the X2D 100C directly via USB, and power it on (setting screen sleep timeout to Never is recommended).
  - **Linux**: Install `libusb-1.0-0` (e.g. `sudo apt install -y libusb-1.0-0`) and run with `sudo -E` or add a udev rule:
    `SUBSYSTEM=="usb", ATTR{idVendor}=="2756", ATTR{idProduct}=="0009", MODE="0666"`
  - **macOS**: Run `brew install libusb` (supports both Apple Silicon and Intel), quit Phocus / Photos / Image Capture; no `sudo` required.
  - **WSL2**: Attach the camera from Windows via `usbipd attach --wsl --busid <BUSID>`. If Windows reclaims the device after ADB re-enumeration, run `usbipd attach` again.
  - **Windows**: Double-click `install.bat`. Built-in WinUSB handles USB Interface 3; if Device Manager shows an unknown Android device after enabling ADB, install the official Google USB Driver.

### Commands

```bash
# Linux / macOS / WSL2 (replace ./install.sh with install.bat on Windows)

# 1) Default: launch interactive TUI menu (Enable ADB, Install/Update, Quick Settings, Diagnostics, Uninstall)
./install.sh

# 2) Recommended read-only dry-run: zero writes, checks 4.2.0 baseline and lists exact planned changes
./install.sh --dry-run

# 3) Direct CLI install of the full Rev 16 suite
./install.sh --install

# 4) Offline verification (no camera needed): simulates patching a pure stock 4.2.0 camera
./install.sh --simulate-stock
```

Useful CLI flags:
- `./install.sh --diagnose` (add `--cleanup` to remove `/data/local/tmp` and old coredumps; never touches DCIM)
- `./install.sh --set-afc-response 0` (`0`=Fast, `1`=Medium, `2`=Steady)
- `./install.sh --set-3d-tracking 1` (`0`=Off, `1`=On)
- `./install.sh --set-liveview-timeout 0` (`0`=Never, or `10/20/30/60/120/300` seconds)
- `./install.sh --uninstall` / `./install.sh --uninstall --dry-run` (see [Uninstall Mode & Stock 4.2.0 File Verification Reference](UNINSTALL_AND_VERIFY.md))

---

## 2. Building from Source (`outputs/deploy/`)

Only required if you modify C/C++ sources (requires Android NDK r25–r30 and `gcc`):

```bash
# Option A: Extract read-only 4.2.0 sysroot automatically from official X2D_100C_v4_2_0.cim
python3 scripts/build_x2d_payload.py --cim /path/to/X2D_100C_v4_2_0.cim

# Option B: Pull stock read-only libraries directly from a connected X2D 100C (4.2.0)
./install.sh --enable-adb
python3 scripts/build_x2d_payload.py --pull-sysroot
```

The build script runs all 12 host C/C++ regression suites, then cross-compiles and ELF-verifies all 13 custom AArch64 binaries into `outputs/deploy/` (the standalone release bundle `outputs/x2d-100c-4.2.0-rev16-adb-bundle.zip` also packages all 33 unmodified companion components and UI SVG icons so any stock 4.2.0 camera can be patched in one shot).
