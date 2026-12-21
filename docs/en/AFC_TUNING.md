# AF-C Rev 16 Architecture & Technical References

This document summarizes the empirical sources, control architecture, and computer-vision algorithms behind the X2D 100C (4.2.0) AF-C Rev 16 continuous servo engine and 60Hz 3D-Tracking system.

---

## 1. First-Hand Empirical Findings: X2D 4.2.0 Firmware & Live Telemetry

All low-level hooks were verified through read-only disassembly of stock 4.2.0 binaries (`llvm-objdump` / `llvm-readelf`, zero modification to stock files) and iterative on-camera telemetry:

- **`libaaa.so`**: Mapped the Hasselblad/DJI 3A state machine and 7 GOT hook entry points: `haf_machine_run`, `afc_process`, `is_ready_to_afc`, `_exec_pdaf_afs_process`, `_dir_stage_get_peak`, `_goto_peak_stage_refine_peak` (in-flight motor retargeting hook), `ae_alg_shu_iris_iso_ctrl`, `g_shu_lut` / `g_gain_lut`, and read-only IMU/GMV/LiveView shutter interfaces.
- **`librcam.so`**: Confirmed the IMX461BQR LiveView hardware ceiling is **60 fps**, with the `libaaa.so` AF control loop running at **60.00 Hz**.
- **`camera-service` & `libdcam_frwk.so`**: Confirmed `X2DCameraStateMachine`, `CameraObjectImpl` vtable, `dcam_dequeue` NV12 frame layout, and the USB Vendor Interface 3 protocol.
- **Iterative Live Telemetry**: Every revision was validated against live `DUSS51` logs and `/tmp/x2d-afc-phase.json` / `/tmp/x2d-afc-track.json`, eliminating ±157-step regressions, single-frame jumps, out-of-range `peak_pos` CDAF fallbacks, 30Hz throttling, and indoor high-ISO noise issues.

---

## 2. Open-Source & Community Foundations

- **Upstream `Hasselblad-Feature-Extensions`**: Provided the initial AF speed multiplier hooks, native Qt/QML UI injection framework, 400MP/1600MP MultiShot, RAW/ISO stacking, Face/Eye AF backend, and USB protocol foundation.
- **Nikon Community Reverse-Engineering Ecosystem**: Reviewed `WonderLantern/z7-qemu`, `nikon-z7-extensions`, and `nikon-fw-key-tool` for mirrorless firmware safety practices (strict version gating, read-only mount protection, zero stock binary mutation).

---

## 3. Mirrorless AF-C Control Concepts

- **Nikon Z7 II / D5·D6 3D-Tracking & Continuous Servo AF**:
  - **3D-Tracking UX**: Fixed idle focus point → half-press / AF-ON locks and follows → exposure blackout freeze → automatic reset on release.
  - **Continuous Servo Control**: Defocus-velocity predictive drive, in-flight motor retargeting without braking/cooldown cycles, direction-guaranteed 80% fast-jump on out-of-range defocus, and Lock-On (a3/a12)-style coasting across brief occlusions or periodic textures.
- **Sony a7R III (IMX251) Fast Hybrid AF**:
  - Hybrid strategy for high-megapixel sensors with sparse on-sensor PDAF points: one-step PDAF direct drive as primary, with contrast/sharpness used for optical scoring and low-confidence fallback.

---

## 4. Custom C11 Core Algorithms

- **3D Visual Subject Tracker ([afc_tracker_core.h](../../x2d/CodeTests/afc_observer/afc_tracker_core.h))**:
  - **Staple / DAT (Distractor-Aware Tracker)**: 3D YCbCr foreground/background color posterior histograms + $O(1)$ integral-image lookup + chroma-separability adaptive weighting.
  - **Structural Template Matching**: Hann-windowed multi-channel (luma + Sobel gradient) Wiener-regularized ZNCC, anchor/adaptive template blending to prevent drift, and PSR (Peak-to-Sidelobe Ratio) confidence gating.
  - **Motion Compensation & Speed**: $\alpha$-$\beta$ velocity prediction, One-Euro-style adaptive smoothing, 1D row/col projection NCC global camera-pan (ego-motion) pre-alignment, and stride-3 coarse search with branch-and-bound color pruning.
- **Zero-Lens-Motion Passive Sharpness & Motion-Blur Detection ([afc_roi_sharpness.h](../../x2d/CodeTests/afc_observer/afc_roi_sharpness.h))**:
  - Exposure-invariant HF/LF gradient energy ratio and luma-normalized SML (Sum-Modified-Laplacian).
  - Directional anisotropy + sparse inter-frame MAD + IMU/GMV + LiveView shutter duration for soft motion-blur gating.
- **Exposure-Conserving LiveView AE & Z-Axis Servo ([afc_ae_policy.h](../../x2d/CodeTests/afc_observer/afc_ae_policy.h), [afc_phase_policy.h](../../x2d/CodeTests/afc_observer/afc_phase_policy.h))**:
  - APEX exposure conservation ($B_v = A_v + T_v - S_v$): equal-and-opposite LiveView shutter speed increase and pure analog gain compensation with 50Hz/60Hz anti-flicker quantization, keeping still-photo exposure and EVF brightness 100% unchanged.
  - 6-frame sliding-window net displacement + classic $\alpha$-$\beta$ tracking filter for continuous Z-axis pursuit with 2-frame stall disarm (zero post-stop overshoot).
