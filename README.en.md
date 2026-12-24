# Hasselblad X2D 100C Feature Extensions (Rev 21 · ADB Edition)

[简体中文](README.md) | **English**

> **Warning**: Modifying the camera's `/system` partition carries a risk of bricking or malfunction. This project targets **first-generation Hasselblad X2D 100C (Firmware 4.2.0)** only. The installer strictly verifies firmware version and the full stock `/system` baseline before making any changes, and never modifies any stock core binary.

Open-source feature extensions, Rev 21 continuous AF-C / 60Hz 3D-Tracking / on-camera YOLO11n subject-detection engine, and a cross-platform single-file ADB installer toolchain (zero Phocus dependency; supports Linux / macOS / Windows) for the first-generation **Hasselblad X2D 100C (Firmware 4.2.0)**.

## Documentation

1. **[Installation, Build & Diagnostics Guide](docs/en/INSTALL.md)**: Default interactive TUI launcher (`install.sh` / `install.bat`), automatic local `adb` setup, `--dry-run` / `--simulate-stock` preflight, and building from source.
2. **[Uninstall Mode & Stock 4.2.0 File Verification Reference](docs/en/UNINSTALL_AND_VERIFY.md)**: One-click restoration back to 100% pure stock 4.2.0 (including all telemetry, model & preference cleanup) and the 1,069-file `/system` baseline & 5/5 core SHA-256 verification rules.
3. **[AF-C Rev 21 Architecture, Revision History & Tuning Reference](docs/en/AFC_TUNING.md)**: Complete Rev 16→21 evolution, the 3-mode **Fast / Medium / Steady** matrix (unified core AF drive + differentiated 3D-Tracking & YOLO confidence/stickiness), DFD blind-PDAF assist, anti-drift guards, and locked-60 FPS subject detection.

---

## Core Features (Rev 21)

| Feature | Description | Source |
| --- | --- | --- |
| **AF-C Continuous Servo (Rev 21)** | 7 `libaaa.so` GOT hooks delivering Nikon Z7 II / Sony a7R III-class PDAF-primary continuous tracking: `_goto_peak_stage_refine_peak` in-flight motor retargeting, 60Hz sliding-window + $\alpha$-$\beta$ continuous Z-axis velocity prediction with Lock-On coasting, on-camera DFD (Depth-from-Defocus) blind-PDAF assist with `spf`-adaptive prior & online $\kappa^2$ self-calibration, 1944×1248 zero-lens-motion passive ROI sharpness gating, EV-neutral LiveView shutter floor (still exposure & EVF brightness 100% untouched), and Rev 18/20 post-lock anti-twitch, anchor cumulative drift, and frozen-PDAF guards. Rev 21 unifies core AF focus drive across all 3 response modes (eliminating old Fast-mode wandering). Supports `X`-button AF reset in AF-C; **AF-S remains 100% stock untouched.** | [afc_phase_control.c](x2d/CodeTests/afc_observer/afc_phase_control.c) · [afc_phase_policy.h](x2d/CodeTests/afc_observer/afc_phase_policy.h) · [afc_dfd.h](x2d/CodeTests/afc_observer/afc_dfd.h) · [afc_ae_policy.h](x2d/CodeTests/afc_observer/afc_ae_policy.h) · [afc_roi_sharpness.h](x2d/CodeTests/afc_observer/afc_roi_sharpness.h) |
| **AF-C 3D-Tracking AF (60Hz · 3-Mode)** | Nikon 3D-Tracking-style real-time subject tracker (`libx2d_afc_track.so`, default ON): full 60Hz NV12 + YCbCr color fusion, 1D projection ego-motion pan pre-alignment, dynamic search radius, and pipeline-latency ROI lead. Fixed idle point, half-press/AF-ON lock & follow, exposure blackout freeze, and release reset. In-camera **Fast / Medium / Steady** modes directly differentiate search radius, smoothing, clutter-jump rejection, and occlusion hold. | [afc_track_backend.c](x2d/CodeTests/afc_observer/afc_track_backend.c) · [afc_tracker_core.h](x2d/CodeTests/afc_observer/afc_tracker_core.h) |
| **On-Camera YOLO11n Subject Detection (Pet / Vehicle)** | Real-time NCNN FP16 YOLO11n detection for pets/birds and vehicles/aircraft (`libx2d_subject_det.so` + `subject_tracker_core.h`): 2-scale SAHI-lite (Full-Frame + dynamic telephoto ROI crop) for distant small subjects, NEON bilinear letterbox + 1-thread `SCHED_IDLE` + cached 640×480 frame grab for **locked 60 FPS LiveView (0 dropped vsync)**, automatic yield to stock Face/Eye AF, and automatic RAM unload during MultiShot 400MP/1600MP. Rev 21 differentiates **Fast / Medium / Steady** on YOLO decode floor (`0.34 / 0.44 / 0.56`), AF-acquire confidence gate (`0.46 / 0.56 / 0.68`), confirmation frames (`2 / 3 / 4`), and target-switching stickiness to stop low-confidence box hijacking. | [x2d_subject_det.cpp](x2d/CodeTests/subject_det/x2d_subject_det.cpp) · [subject_tracker_core.h](x2d/CodeTests/subject_det/subject_tracker_core.h) · [afc_track_backend.c](x2d/CodeTests/afc_observer/afc_track_backend.c) |
| **Face / Eye AF Enhancements & Fixes (Rev 17)** | Two-scale compact single-ROI expansion (≥ 8%×10%) for sparse IMX461 phase pixels with unified PDAF-primary threshold, auto-hiding the redundant AF-C box on face lock/half-press, plus touch AF-point lockup fix and eye-selection lock. | [face_lock_backend.c](x2d/CodeTests/installer_hardening/native_ui/face_backend_v2/face_lock_backend.c) · [afc_phase_control.c](x2d/CodeTests/afc_observer/afc_phase_control.c) |
| **Godox Nikon Wireless TTL** | 2-hook `librcam.so` GOT adapter (`libx2d_godox_ttl.so`) implementing standard Nikon CLS wireless preflash choreography (`0xD9` session arm + `0xDA/DB/DC` group preflash + `0xD4` multi-group TTL power) while preserving X2D's native 500fps preflash metering and leaf-shutter sync. Hardware-verified on Godox X2T-N and compatible with Nikon CLS triggers (XPro-N / XProII-N / X3-N / X1T-N / V1-N TX Master). **Stock Profoto triggers and on-camera flashes (V1-N / V100-N / iT30Pro-N, etc.) remain 100% stock untouched.** | [godox_ttl.c](x2d/CodeTests/godox_ttl/godox_ttl.c) · [godox_ttl_policy.h](x2d/CodeTests/godox_ttl/godox_ttl_policy.h) |
| **400MP / 1600MP MultiShot** | 6-frame / 16-frame pixel-shift in-camera synthesis and tiled rendering; includes cross-batch compatibility fixes, safe abort recovery, and side-button state protection. | [pixel_shift_rgb](x2d/CodeTests/pixel_shift_rgb/) · [camera_native](x2d/CodeTests/installer_hardening/camera_native/) |
| **RAW / ISO Stacking & 25MP Output** | Average / max / min RAW stacking and quarter-resolution 25MP RAW / JPEG output. | [raw_stack_continuous](x2d/CodeTests/raw_stack_continuous/) · [pixel_shift_rgb](x2d/CodeTests/pixel_shift_rgb/) |
| **Native UI & Display Controls** | Native Qt/QML menu items (AF-C Response, 3D-Tracking, Pet/Vehicle subject detection toggles, LiveView timeout, Drive Mode SVG icons). Redundant shutter sound, shutter animation, and X1D code have been removed. | [native_ui](x2d/CodeTests/installer_hardening/native_ui/) · [display_controls](x2d/CodeTests/display_controls/) |

---

## Quick Start

Requires **Python 3.9+** only. Uses system `adb` if available; otherwise automatically downloads official Google Android `platform-tools` into `.tools/`:

```bash
# Linux / macOS / WSL2 (on Windows, double-click or run install.bat)
./install.sh                   # Default: interactive TUI (install/update, diagnose, settings, uninstall)
./install.sh --dry-run         # Read-only preflight against connected camera (zero writes)
./install.sh --install         # Non-interactive CLI install (4.2.0 & 1,069-file stock check + confirm)
./install.sh --uninstall       # Remove all extensions, models & telemetry and restore pure stock 4.2.0 (supports --dry-run)
./install.sh --simulate-stock  # Offline dry-run simulating a pure stock 4.2.0 camera
```

### Build from Source & Offline Checks

```bash
python3 scripts/build_x2d_payload.py --cim /path/to/X2D_100C_v4_2_0.cim  # Run host tests & build all AArch64 ELFs
python3 scripts/check_sources.py                                         # Verify manifest, UTF-8, syntax & links
./install.sh --self-test && ./install.sh --simulate-stock                # Offline protocol, baseline & stock simulation
```
