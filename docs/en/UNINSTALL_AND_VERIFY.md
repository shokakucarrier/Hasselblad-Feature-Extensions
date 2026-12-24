# Uninstall Mode & Stock 4.2.0 File Verification Reference

This document explains how to completely uninstall all extensions from a Hasselblad X2D 100C (4.2.0) back to **100% pure stock 4.2.0**, and details the stock baseline verification system shared by install and uninstall.

---

## 1. Uninstall Mode (Restore Pure Stock 4.2.0)

### How to Run

- **Interactive TUI**: Run `./install.sh` (or double-click `install.bat` on Windows) and choose **5. Safe Uninstall / Restore Stock**.
- **CLI Read-Only Dry-Run (zero writes)**:
  ```bash
  ./install.sh --uninstall --dry-run
  ```
- **CLI Uninstall**:
  ```bash
  ./install.sh --uninstall
  ```

### Complete Cleanup Scope

Uninstall stops `camera-gui`, `camera-service`, `camera-storage`, `x2d-esflash`, and `x2d-shutter-audio`, remounts `/system` read-write, and performs the following cleanup and restoration:

| Category | Paths Removed / Restored |
| --- | --- |
| **Extension Shared Libraries** | `/system/lib64/libx2d_*.so` |
| **Extension Binaries** | `/system/bin/x2d-native-flow`, `x2d-native-setup`, `x2d-esflash`, `x2d-quarter-native-check` |
| **Extension Subdirectories** | `/system/bin/x2d-pixel-overclock/`, `x2d-native-disk400/`, `x2d-multi-resolution/`, `x2d-raw-stack/`, `x2d-memory-manual-r17/` |
| **Config, Models & Assets** | `/system/etc/x2d-feature-mask`, `x2d-ciallo.wav`, `X2dShutterAnimation*.qml`, `/system/etc/x2d-models/` (YOLO11n weights), `/system/etc/x2d-pixel-overclock/`, `x2d-multi-resolution/`, `x2d-raw-stack/` |
| **Extension Init Services** | `/system/etc/init/x2d-esflash.rc`, `x2d-shutter-audio.rc` |
| **Stock Init Restoration** | Atomically restores exact 4.2.0 stock `/system/etc/init/camera-service.rc`, `camera-gui.rc`, and `camera-storage.rc` from the 4.2.0 stock manifest |
| **Telemetry, Preferences & Temp** | `/tmp/x2d-*` (all AF-C / 3D-Tracking / Subject Det / Face / UI JSONs and `/tmp/x2d-pixel-overclock/`), `/blackbox/x2d-*` (AF-C response, 3D-Tracking toggle, Pet/Vehicle toggles, LiveView timeout, etc.), `/data/local/tmp/x2d_*` |

> **Never touches** `/mnt/media_rw/ssd/DCIM/` or any user photos.

### Post-Uninstall Verification & Safety Net

1. Forces `sync` and remounts `/system` read-only (`ro`). Even if an error occurs mid-uninstall, the `finally` safety net remounts `/system` `ro` and restarts stock services so the camera never stalls on the H logo.
2. Verifies SHA-256 of all 3 restored stock `.rc` files against the 4.2.0 stock hashes.
3. Re-runs the full `/system` baseline scan and telemetry check to confirm **`PURE_STOCK_420`** (1,069/1,069 stock files intact, 0 extension/telemetry remnants, 5/5 stock core binaries intact).
4. Restarts `camera-storage`, `camera-service`, and `camera-gui` (a normal camera reboot afterward is recommended to refresh `init`).

---

## 2. Stock 4.2.0 File Verification System

The authoritative baseline manifest [scripts/x2d_420_stock_manifest.json](../../scripts/x2d_420_stock_manifest.json) is extracted directly from the official `X2D_100C_v4_2_0.cim` (`system.img`) and enforces three verification layers:

### 1. Firmware Identity Check (Non-Bypassable)
| Property | Expected 4.2.0 Stock Value |
| --- | --- |
| `ro.build.fingerprint` | `eagle2/eagle2_ec1706_native/eagle2_ec1706_native:9/PD1A.180720.031/24849:userdebug/test-keys` |
| `ro.build.version.incremental` | `24849` |
| `ro.product.device` | `eagle2_ec1706_native` |
| `ro.build.date.utc` | `1761888504` |

### 2. 5/5 Stock Core Binary SHA-256 Guards (Non-Bypassable)
These 5 core stock binaries are never modified and are SHA-256 verified before and after every install/uninstall:
- `/system/bin/camera-gui`: `16391452abdc69de9e0807e065c0f4ab3f1ccb5fc288f6fc4e6f5cb3bdca12e0`
- `/system/bin/camera-service`: `fbcf828f73bca13f0c8b95e7dd0b95ac483ae36954ec06179098c8a1a65f9f82`
- `/system/bin/camera-storage`: `8c086e9c2a340c2a388e92ae3de39d6d0e5ce19ac3d582626112a24fd3b97aef`
- `/system/lib64/libaaa.so`: `feef8a8dc3a27395e47232c2b25a5da7a7ab335922fbb527e637c439e35bcec7`
- `/system/lib64/librcam.so`: `72ebc8deebce4a29047c475e77ab4edbf2860abb1f572fea45260fe17ad0bda5`

### 3. Full `/system` Filename Baseline Classification (1,069 Files)
Scans `find /system -xdev \( -type f -o -type l \)` over the privileged channel and compares against all 1,069 stock paths (automatically excluding 8 runtime SELinux/mountpoint-masked paths: 7 under `/system/etc/selinux/*` plus `/system/vendor`):

- **`PURE_STOCK_420`**: 0 extra files, 0 missing stock files → pure stock 4.2.0 state (ready for fresh install or verified post-uninstall).
- **`KNOWN_PATCHED_420`**: All stock files intact; all extra files belong strictly to the known extension set → ready for incremental update or clean uninstall.
- **`NON_STOCK_OR_UNKNOWN`**: Missing stock files or unknown third-party files detected → install aborts automatically (can only be bypassed with `--allow-unknown-files`; firmware identity and 5/5 stock binary guards can never be bypassed).
