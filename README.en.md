# Hasselblad X2D 100C Feature Extensions (Rev 28 · ADB Edition)

[简体中文](README.md) | **English**

> **Warning**: Modifying the camera's `/system` partition carries a risk of bricking or malfunction. This project targets **first-generation Hasselblad X2D 100C (Firmware 4.2.0)** only. The installer strictly verifies firmware version and the full stock `/system` baseline before making any changes, and never modifies any stock core binary.

Open-source feature extensions for the first-generation **Hasselblad X2D 100C (Firmware 4.2.0)**: **Rev 28 continuous AF-C / 60Hz 3D-Tracking / on-camera YOLO11n subject detection**, **native Playback Wireless Share (MTA v1 + Apple AirDrop)**, **Godox Nikon Wireless TTL**, **400MP/1600MP MultiShot**, and a cross-platform single-file ADB installer toolchain (zero Phocus dependency; supports Linux / macOS / Windows).

## Documentation

1. **[Installation, Build & Diagnostics Guide](docs/en/INSTALL.md)**: Default interactive TUI launcher (`install.sh` / `install.bat`), automatic local `adb` setup, `--dry-run` / `--simulate-stock` preflight, and building from source.
2. **[Uninstall Mode & Stock 4.2.0 File Verification Reference](docs/en/UNINSTALL_AND_VERIFY.md)**: One-click restoration back to 100% pure stock 4.2.0 (including all telemetry, model & preference cleanup) and the 1,069-file `/system` baseline & 5/5 core SHA-256 verification rules.
3. **[AF-C Rev 28 Architecture, Revision History & Tuning Reference](docs/en/AFC_TUNING.md)**: Complete Rev 16→28 evolution, zero-lag bus-direct PDAF ROI, Kalman Z-axis tracker, CDAF coarse-scan firewall, 3-mode **Fast / Medium / Steady** matrix, and closed-loop virtual focus simulator.
4. **[Wireless Share Technical Guide (MTA v1 + AirDrop, ZH)](docs/SHARE_MTA_AIRDROP.md)**: Mutual Transmission Alliance & native AWDL AirDrop protocol stacks, BCM43752 firmware patch, and unified daemon architecture.

---

## Core Features (Rev 28)

| Feature | Description | Source |
| --- | --- | --- |
| **AF-C Continuous Servo (Rev 28)** | `libaaa.so` GOT-hooked PDAF-primary continuous tracking: zero-lag shared-memory bus-direct PDAF ROI (capped at `0.11×0.13`), continuous in-flight motor retargeting, 60Hz Kalman Z-axis velocity prediction with smart Lock-On coasting, `alg_set_peak_range` CDAF coarse-scan firewall, on-camera DFD blind-PDAF assist with online $\kappa^2$ self-calibration, 1944×1248 passive sharpness gating, EV-neutral LiveView shutter floor, and a 2s per-frame trace blackbox (`/tmp/x2d-afc-trace.csv`), paired with a host closed-loop focus simulator. **AF-S remains 100% stock untouched.** | [afc_observer](x2d/src/afc_observer/) · [sim](x2d/src/afc_observer/sim/) |
| **AF-C 3D-Tracking AF (60Hz · 3-Mode)** | Nikon 3D-Tracking-style real-time subject tracker (`libx2d_afc_track.so`, default ON): full 60Hz NV12 + YCbCr color fusion, 1D projection ego-motion pan pre-alignment, dynamic search radius, and zero-lag bus export. In-camera **Fast / Medium / Steady** modes directly differentiate search radius, smoothing, clutter-jump rejection, and occlusion hold. | [afc_track_backend.c](x2d/src/afc_observer/afc_track_backend.c) · [afc_tracker_core.h](x2d/src/afc_observer/afc_tracker_core.h) |
| **On-Camera YOLO11n Subject Detection (Pet / Vehicle)** | Real-time NCNN FP16 YOLO11n detection for pets/birds and vehicles/aircraft (`libx2d_subject_det.so`): 2-scale SAHI-lite, NEON bilinear letterbox + 1-thread `SCHED_IDLE` + cached 640×480 frame grab for **locked 60 FPS LiveView (0 dropped vsync)**, automatic yield to stock Face/Eye AF, automatic RAM unload during MultiShot, and 3-mode confidence/stickiness control. | [subject_det](x2d/src/subject_det/) |
| **Native Playback Wireless Share (MTA v1 + AirDrop)** | Native playback top-bar share icon & settings-style Share page supporting single-photo **JPG / HEIF / 3FR RAW** transfer (with a "Transfer RAW" toggle, automatic single-format fallback, and automatic BLE/Wi-Fi lifecycle). The unified daemon (`x2d-mta`) drives both cross-brand **Mutual Transmission Alliance (MTA v1)** (Xiaomi / OPPO / OnePlus / Lenovo, 5GHz offline transfer + `libx2d_bsa_clamp.so` fix for stock BLE read truncation) and native **Apple AirDrop** (BCM43752 AWDL firmware patch + `x2d_awdl_ctl` + BLE wake + mDNS/IPv6 TLS), with a reserved slot for QuickShare. | [mta_share](x2d/src/mta_share/) · [airdrop_share](x2d/src/airdrop_share/) · [share_attachment.cpp](x2d/src/installer_hardening/native_ui/share_attachment.cpp) |
| **Face / Eye AF Enhancements & Fixes** | Two-scale compact single-ROI expansion (≥ 8%×10%) for sparse IMX461 phase pixels with unified PDAF-primary threshold, auto-hiding the redundant AF-C box on face lock/half-press, plus touch AF-point lockup fix and eye-selection lock. | [face_lock_backend.c](x2d/src/installer_hardening/native_ui/face_backend_v2/face_lock_backend.c) · [face_edge_fix](x2d/src/face_edge_fix/) |
| **Godox Nikon Wireless TTL** | 2-hook `librcam.so` GOT adapter (`libx2d_godox_ttl.so`) implementing standard Nikon CLS wireless preflash choreography while preserving X2D's native 500fps preflash metering and leaf-shutter sync (X2T-N / XPro-N / XProII-N / X3-N / X1T-N / V1-N TX). **Stock Profoto triggers and on-camera flashes remain 100% stock untouched.** | [godox_ttl](x2d/src/godox_ttl/) |
| **400MP / 1600MP MultiShot & RAW Stacking** | 6-frame / 16-frame pixel-shift in-camera synthesis and tiled rendering; average / max / min RAW stacking and quarter-resolution 25MP output. | [pixel_shift_rgb](x2d/src/pixel_shift_rgb/) · [raw_stack_continuous](x2d/src/raw_stack_continuous/) |
| **Native UI & Display Controls** | Native Qt/QML menu items (AF-C Response, 3D-Tracking, Pet/Vehicle subject detection toggles, Playback Share page, LiveView timeout, Drive Mode SVG icons). | [native_ui](x2d/src/installer_hardening/native_ui/) · [display_controls](x2d/src/display_controls/) |

---

## Repository Layout

```text
├── Makefile                       # Unified developer build / test / check entry point (`make help`)
├── install.sh / install.bat       # Cross-platform one-click installer / TUI launcher
├── docs/                          # Chinese & English (docs/en/) documentation
├── scripts/                       # ADB installer TUI, AArch64 build script, 4.2.0 manifest & checks
└── x2d/
    ├── assets/ui/                 # Native menu & playback share SVG icons
    ├── tools/                     # Stock .cim firmware extractor & read-only analysis tools
    └── src/
        ├── afc_observer/          # AF-C Rev 28 continuous servo, 3D-Tracking & simulator (sim/)
        ├── subject_det/           # On-camera NCNN YOLO11n subject detection (Pet / Vehicle)
        ├── mta_share/             # Unified wireless share daemon (MTA v1 + IPC + BSA clamp)
        ├── airdrop_share/         # Native Apple AirDrop / AWDL engine, BCM43752 patcher, tests/ & tools/
        ├── godox_ttl/             # Godox Nikon wireless TTL trigger adapter
        ├── installer_hardening/   # Native Qt/QML UI injection (native_ui/) & capture engine (camera_native/)
        ├── pixel_shift_rgb/       # 400MP / 1600MP MultiShot & 25MP rendering
        ├── raw_stack_continuous/  # RAW / ISO stacking
        └── display_controls/      # LiveView timeout & display controls
```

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
make help                                              # List all developer, build & install targets
make build CIM=/path/to/X2D_100C_v4_2_0.cim            # Run host tests & cross-compile all AArch64 ELFs
make test                                              # Run manifest check, installer self-test & host unit tests
make simulate                                          # Run offline stock 4.2.0 install simulation
make manifest                                          # Regenerate source-files.json after editing sources
```
