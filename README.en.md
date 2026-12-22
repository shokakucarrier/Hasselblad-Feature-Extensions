# Hasselblad X2D 100C Feature Extensions (Rev 16 · ADB Edition)

[简体中文](README.md) | **English**

> **Warning**: Modifying the camera's `/system` partition carries a risk of bricking or malfunction. This project targets **first-generation Hasselblad X2D 100C (Firmware 4.2.0)** only. The installer strictly verifies firmware version and the full stock `/system` baseline before making any changes, and never modifies any stock core binary.

Open-source feature extensions, Rev 16 continuous AF-C / 3D-Tracking engine, and a cross-platform single-file ADB installer toolchain (zero Phocus dependency; supports Linux / macOS / Windows) for the first-generation **Hasselblad X2D 100C (Firmware 4.2.0)**.

## Documentation

1. **[Installation, Build & Diagnostics Guide](docs/en/INSTALL.md)**: Default interactive TUI launcher (`install.sh` / `install.bat`), automatic local `adb` setup, `--dry-run` / `--simulate-stock` preflight, and building from source.
2. **[Uninstall Mode & Stock 4.2.0 File Verification Reference](docs/en/UNINSTALL_AND_VERIFY.md)**: One-click restoration back to 100% pure stock 4.2.0 (including all telemetry & preference cleanup) and the 1,069-file `/system` baseline & 5/5 core SHA-256 verification rules.
3. **[AF-C Rev 16 Architecture & References](docs/en/AFC_TUNING.md)**: Design principles and empirical sources behind the 7-hook `libaaa.so` continuous servo engine, 60Hz 3D-Tracking, zero-lens-motion passive sharpness, and EV-neutral LiveView shutter floor.

---

## Core Features (Rev 16)

| Feature | Description | Source |
| --- | --- | --- |
| **AF-C Continuous Servo (Rev 16)** | 7 `libaaa.so` GOT hooks delivering Nikon Z7 II / Sony a7R III-class PDAF-primary continuous tracking: `_goto_peak_stage_refine_peak` in-flight motor retargeting, 60Hz sliding-window + $\alpha$-$\beta$ continuous Z-axis velocity prediction with Lock-On coasting, high-confidence out-of-range 80% fast-jump, 1944×1248 zero-lens-motion passive ROI sharpness gating (stock CDAF muted by default as fallback only), EV-neutral LiveView shutter floor (still capture exposure & EVF brightness 100% untouched), and motion-blur soft-gating. In-camera menu offers **Fast / Medium / Steady** modes and `X`-button center reset in AF-C. **AF-S remains 100% stock untouched.** | [afc_phase_control.c](x2d/CodeTests/afc_observer/afc_phase_control.c) · [afc_phase_policy.h](x2d/CodeTests/afc_observer/afc_phase_policy.h) · [afc_ae_policy.h](x2d/CodeTests/afc_observer/afc_ae_policy.h) · [afc_roi_sharpness.h](x2d/CodeTests/afc_observer/afc_roi_sharpness.h) |
| **AF-C 3D-Tracking AF (60Hz)** | Nikon 3D-Tracking-style real-time subject tracker (`libx2d_afc_track.so`): full 60Hz NV12 + YCbCr color fusion, 1D projection ego-motion pan pre-alignment, dynamic search radius, and pipeline-latency ROI lead. Fixed idle point, half-press/AF-ON lock & follow, exposure blackout freeze, and release reset. | [afc_track_backend.c](x2d/CodeTests/afc_observer/afc_track_backend.c) · [afc_tracker_core.h](x2d/CodeTests/afc_observer/afc_tracker_core.h) |
| **Godox Nikon Wireless TTL** | 2-hook `librcam.so` GOT adapter (`libx2d_godox_ttl.so`) implementing standard Nikon CLS wireless preflash choreography (`0xD9` session arm + `0xDA/DB/DC` group preflash + `0xD4` multi-group TTL power) while preserving X2D's native 500fps preflash metering and leaf-shutter sync. Hardware-verified on Godox X2T-N and compatible with Nikon CLS triggers (XPro-N / XProII-N / X3-N / X1T-N / V1-N TX Master). **Stock Profoto triggers and on-camera flashes (V1-N / V100-N / iT30Pro-N, etc.) remain 100% stock untouched.** | [godox_ttl.c](x2d/CodeTests/godox_ttl/godox_ttl.c) · [godox_ttl_policy.h](x2d/CodeTests/godox_ttl/godox_ttl_policy.h) |
| **Face / Eye AF Fixes** | Preserves face/eye lock and eye preference while fixing touch AF-point lockups after repeated Face/Eye AF locks. | [face_lock_backend.c](x2d/CodeTests/installer_hardening/native_ui/face_backend_v2/face_lock_backend.c) |
| **400MP / 1600MP MultiShot** | 6-frame / 16-frame pixel-shift in-camera synthesis and tiled rendering; includes cross-batch compatibility fixes, safe abort recovery, and side-button state protection. | [pixel_shift_rgb](x2d/CodeTests/pixel_shift_rgb/) · [camera_native](x2d/CodeTests/installer_hardening/camera_native/) |
| **RAW / ISO Stacking & 25MP Output** | Average / max / min RAW stacking and quarter-resolution 25MP RAW / JPEG output. | [raw_stack_continuous](x2d/CodeTests/raw_stack_continuous/) · [pixel_shift_rgb](x2d/CodeTests/pixel_shift_rgb/) |
| **Native UI & Display Controls** | Native Qt/QML menu items (AF-C Response, 3D-Tracking, LiveView timeout, Drive Mode SVG icons). Redundant shutter sound, shutter animation, and X1D code have been removed. | [native_ui](x2d/CodeTests/installer_hardening/native_ui/) · [display_controls](x2d/CodeTests/display_controls/) |

---

## Quick Start

Requires **Python 3.9+** only. Uses system `adb` if available; otherwise automatically downloads official Google Android `platform-tools` into `.tools/`:

```bash
# Linux / macOS / WSL2 (on Windows, double-click or run install.bat)
./install.sh                   # Default: interactive TUI (install/update, diagnose, settings, uninstall)
./install.sh --dry-run         # Read-only preflight against connected camera (zero writes)
./install.sh --install         # Non-interactive CLI install (4.2.0 & 1,069-file stock check + confirm)
./install.sh --uninstall       # Remove all extensions & telemetry and restore pure stock 4.2.0 (supports --dry-run)
./install.sh --simulate-stock  # Offline dry-run simulating a pure stock 4.2.0 camera
```

### Build from Source & Offline Checks

```bash
python3 scripts/build_x2d_payload.py --cim /path/to/X2D_100C_v4_2_0.cim  # Run 12 host tests & build 13 AArch64 ELFs
python3 scripts/check_sources.py                                         # Verify manifest, UTF-8, syntax & links
./install.sh --self-test && ./install.sh --simulate-stock                # Offline protocol, baseline & stock simulation
```
