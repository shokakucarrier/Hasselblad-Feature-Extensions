# AF-C Rev 28 Architecture, Revision History & Tuning Reference

This document details the empirical findings, revision history (Rev 16 → Rev 28), control architecture, and 3-mode **Fast / Medium / Steady** tuning matrix behind the **Hasselblad X2D 100C (Firmware 4.2.0)** AF-C continuous servo engine, 60Hz 3D-Tracking system, and on-camera YOLO11n subject detection.

---

## 1. First-Hand Empirical Findings: X2D 4.2.0 Firmware & Live Telemetry

All low-level hooks were verified through read-only disassembly of stock 4.2.0 binaries (`llvm-objdump` / `llvm-readelf`, zero modification to stock files) and iterative on-camera telemetry:

- **`libaaa.so`**: Mapped the Hasselblad/DJI 3A state machine and 7 GOT hook entry points: `haf_machine_run`, `afc_process`, `is_ready_to_afc`, `_exec_pdaf_afs_process`, `_dir_stage_get_peak`, `_goto_peak_stage_refine_peak` (in-flight motor retargeting hook), `ae_alg_shu_iris_iso_ctrl`, `g_shu_lut` / `g_gain_lut`, and read-only IMU/GMV/LiveView shutter interfaces.
- **`libaaa.so` Single-ROI PDAF Type-3 Firmware Limit (Rev 20 Discovery)**: Disassembly of `calculate_pdaf_stat:818` and live `/blackbox/camera/log/cam.log.1` logs proved that stock 4.2.0 `pdaf_type3` supports **only 1 ROI**. Appending auxiliary ROIs via `pdaf_type3_append_roi` causes `[PDAF_TYPE3 error]Currently, support is only implemented for 1 roi area`, freezing PDAF statistics at the last non-zero defocus value and inducing unidirectional post-lock drift.
- **`librcam.so`**: Confirmed the IMX461BQR LiveView hardware ceiling is **60 fps**, with the `libaaa.so` AF control loop running at **60.00 Hz**.
- **`camera-service` & `libdcam_frwk.so`**: Confirmed `X2DCameraStateMachine`, `CameraObjectImpl` vtable, `dcam_dequeue` NV12 frame layout, and the USB Vendor Interface 3 protocol.

---

## 2. Revision History (Rev 16 → Rev 28)

| Revision | Key Upgrades & Fixes |
| --- | --- |
| **Rev 16** | Landed 7-hook `libaaa.so` continuous servo: `_goto_peak_stage_refine_peak` in-flight motor retargeting, 60Hz sliding-window + $\alpha$-$\beta$ Z-axis velocity prediction with Lock-On coasting, high-confidence out-of-range 80% fast-jump, 1944×1248 zero-lens-motion passive ROI sharpness gating, APEX EV-neutral LiveView shutter floor, and motion-blur soft-gating; 60Hz 3D-Tracking gained 1D ego-motion pan pre-alignment and ROI lead. |
| **Rev 17** | Added two-scale compact single-ROI expansion (≥ 8%×10%) for sparse IMX461 phase pixels on Face/Eye AF with unified PDAF-primary thresholds, auto-hid the redundant AF-C box on face lock/half-press, and enabled 3D-Tracking by default. |
| **YOLO11n Subject Det** | Added on-camera NCNN FP16 YOLO11n (`libx2d_subject_det.so` + `subject_tracker_core.h`) for pets/birds and vehicles/aircraft: 2-scale SAHI-lite (Full-Frame + dynamic telephoto ROI crop), NEON bilinear letterbox, 1-thread `SCHED_IDLE` + cached 640×480 frame grab achieving **locked 60 FPS LiveView (0 dropped vsync)**, Face/Eye AF yield, and automatic RAM unload during MultiShot 400MP/1600MP. |
| **Rev 18** | (1) Landed production on-camera **DFD (Depth-from-Defocus) blind-PDAF assist** ([afc_dfd.h](../../x2d/src/afc_observer/afc_dfd.h)) with `steps_per_fdelta`-adaptive prior, online $\kappa^2$ self-calibration, and auto lens-change reset; (2) Eliminated post-lock micro-twitching via quiet reversal deadband, `post_lock_ms` enforcement on stationary final lock, near-landing retarget suppression (`≤ 1.5 F-delta`), and full-sensor ISP `cur_fv` trust. |
| **Rev 19 / 20** | Root-caused and eliminated post-lock unidirectional PDAF drift: (1) Disabled unsupported 5-zone `pdaf_type3_append_roi`, restoring clean single-ROI + sparse Eye/Face compact expansion; (2) Added **anchor-based cumulative drift guard**, **frozen-PDAF detector** (`>= 6` identical non-zero defocus frames after lens motion → 1-shot CDAF rescue), stricter `hot_tracking` renewal, and tightened `isp_fv_sharp` veto (real ≥22% LiveView HF/LF drops are no longer masked by lagging ISP FV). |
| **Rev 21** | **Redesigned 3-Mode AF-C Response (`Fast / Medium / Steady`)**: (1) Unified all core AF focus-drive parameters, settle frames, and LiveView shutter floor across all 3 modes (eliminating old Fast-mode wandering); (2) Differentiated Fast / Medium / Steady exclusively on **AF-C 3D-Tracking** and **YOLO Subject Detection confidence & anti-hijack hysteresis**, raising YOLO confidence floors and adding AF-acquire gating + primary-target stickiness. |
| **Rev 22–27** | Added zero-lag shared-memory bus (`afc_bus.h`) direct PDAF ROI override (eliminating 2–3 frame IPC lag), continuous in-flight servo retargeting, smart Lock-On separating monotonic depth motion from sudden background jumps, and a 2-second per-frame trace blackbox (`afc_trace.h` → `/tmp/x2d-afc-trace.csv`). |
| **Rev 28** | Organic hardware-coupled pipeline: 60Hz Kalman Z-axis tracker (`afc_kalman_z.h`), `alg_set_peak_range` CDAF coarse-scan firewall (`afc_servo_gate.h`), subject-core ROI clamping (`afc_spatial_roi.h`, removing legacy `libx2d_afc_roi.so`), and a host closed-loop virtual focus simulator (`x2d/src/afc_observer/sim/`). |

---

## 3. Rev 21 Three-Mode Design (`Fast / Medium / Steady`)

Stored in `/blackbox/x2d-afc-response.txt` (`0` = Fast, `1` = Medium [default], `2` = Steady); hot-reloaded in real time from the in-camera menu or `./install.sh --set-afc-response <0|1|2>`.

### 3.1 Unified Core AF Focus Drive (Identical Across All 3 Modes)
To eliminate Fast-mode post-lock wandering while preserving responsive PDAF-primary tracking across all modes, Rev 21 unifies `afc_phase_policy.h`, `afc_settle_policy.h`, and `afc_ae_policy.h`:
- **PDAF Deadband / Sharp-Hold / Quiet Reversal Floor**: `1.15 F-delta` / `2.00 F-delta` / `2.40 F-delta`
- **Confirmation & Lock Hold**: `2 frames` tracking, `3 frames` sharp-hold, `240 ms` stationary `post_lock_ms`, `36 ms` hot-state closed-loop hold, `5` settle frames (~83 ms @ 60fps)
- **PDAF Confidence Gates**: `raw_conf >= 15` direct drive, `raw_conf >= 42` urgent fast-lane (2-frame confirmation removes single-frame cold-start noise triggers)
- **Z-Axis Lead & In-Flight Servo**: `65 ms` 1st-order velocity feedforward (capped at `4.0 F-delta`), up to `3` in-flight retargets per run (`≥ 42 ms` gap, `≥ 2.2 F-delta` shift)

### 3.2 Differentiated AF-C 3D-Tracking ([afc_tracker_core.h](../../x2d/src/afc_observer/afc_tracker_core.h))

| Parameter | Fast (0) | Medium (1) | Steady (2) | Practical Effect |
| --- | --- | --- | --- | --- |
| Base search radius `base_radius` | 28 px (+12 vel) | 24 px (+10 vel) | 20 px (+8 vel) | Fast handles whip pans / large motion; Steady narrows search against clutter |
| Spatial prior `locked_beta` | 0.08 (0.11 low-tex) | 0.11 (0.15 low-tex) | 0.16 (0.21 low-tex) | Steady anchors tighter to predicted track to prevent background leaps |
| High-conf gate `score / PSR` | 0.48 / 3.0 | 0.52 / 3.3 | 0.56 / 3.6 | Steady prefers coasting over locking onto marginal distractors |
| Med-conf gate `score / PSR` | 0.35 / 1.9 | 0.38 / 2.2 | 0.43 / 2.5 | Rejects low-score background edges |
| Clutter jump cap `max_jump` | 12 px (16 px pan) | 9 px (13 px pan) | 6.5 px (10 px pan) | Blocks sudden marginal-confidence leaps |
| One-Euro smoothing `min ~ max` | 0.36 ~ 0.96 | 0.26 ~ 0.92 | 0.18 ~ 0.82 | Steady strongly damps micro-jitter and wandering |
| Template adapt rate `struct / color` | 0.055 / 0.075 | 0.040 / 0.055 | 0.025 / 0.035 | Steady preserves initial anchor longer against occluders |
| Occlusion coasting `coast_max_frames` | 6 frames (~200 ms) | 10 frames (~330 ms) | 16 frames (~530 ms) | Steady holds trajectory longer across brief foreground occlusions |
| Output deadband `deadband_norm` | 0.28% | 0.38% | 0.52% | Steady filters sub-percent box jitter |
| Kinematic lead `lead_gain` | 0.80 | 0.65 | 0.40 | Fast leads aggressively; Steady minimizes turnaround overshoot |
| YOLO re-anchor (hard / soft pull) | >3.2% / 50% | >3.8% / 38% | >4.6% / 25% | Fast snaps tightly to YOLO; Steady blends smoothly |

### 3.3 Differentiated YOLO Subject Detection Confidence & Anti-Hijack ([subject_tracker_core.h](../../x2d/src/subject_det/subject_tracker_core.h))

| Parameter | Fast (0) | Medium (1) | Steady (2) | Practical Effect |
| --- | --- | --- | --- | --- |
| Decode / small-target floor `det_conf_milli` | 0.34 | 0.44 | 0.56 | Passed directly to YOLO11n decoder (raised from 0.22) |
| Normal-sized target floor `std_min_conf` | 0.42 | 0.52 | 0.64 | Higher floor for nearby pets/vehicles to eliminate false triggers |
| Instant 1-frame confirm `instant_conf` | 0.58 | 0.68 | 0.78 | Only high-confidence targets confirm on frame 1 (raised from 0.34) |
| Multi-frame confirm `confirm_frames` | 2 frames | 3 frames | 4 frames | Below `instant_conf`, requires N consecutive frames |
| **AF-box acquire gate `af_acquire_conf`** | **0.46** | **0.56** | **0.68** | EMA confidence must clear this floor before hijacking/jumping AF |
| Miss grace `miss_grace` | 2 frames | 4 frames | 6 frames | Steady retains primary track ID across brief detection drops |
| Box EMA `ema_still / move` | 65% / 85% | 50% / 72% | 35% / 58% | Steady keeps bounding boxes calm |
| Target switch stickiness `switch_hyst_pct` | 15% | 35% | 60% | Favors current primary target so background objects don't steal AF |

---

## 4. Custom C11 / C++ Core Algorithms

- **3D Visual Subject Tracker ([afc_tracker_core.h](../../x2d/src/afc_observer/afc_tracker_core.h))**: Staple/DAT 3D YCbCr foreground/background color posterior histograms + $O(1)$ integral-image lookup + chroma-separability weighting; Hann-windowed multi-channel (luma + Sobel gradient) Wiener-regularized ZNCC with anchor/adaptive blending; $\alpha$-$\beta$ velocity prediction, One-Euro smoothing, 1D projection ego-motion pan pre-alignment, and stride-3 branch-and-bound pruning.
- **On-Camera YOLO11n Subject Detection ([x2d_subject_det.cpp](../../x2d/src/subject_det/x2d_subject_det.cpp), [subject_tracker_core.h](../../x2d/src/subject_det/subject_tracker_core.h))**: Single-threaded NCNN FP16 worker under Linux `SCHED_IDLE` + `nice +19`, NEON bilinear letterbox, adaptive 288px idle / 256px AF-C input, 2-scale SAHI-lite distant zoom, fused into the 60Hz 3D tracker; zero-overhead yield when Face/Eye AF is active and automatic RAM unload during MultiShot.
- **On-Camera DFD Assist ([afc_dfd.h](../../x2d/src/afc_observer/afc_dfd.h))**: Uses two-frame sharpness delta with `steps_per_fdelta`-adaptive prior and online $\kappa^2$ self-calibration to estimate focus direction/step in blind-PDAF regions, auto-resetting on lens swaps.
- **Zero-Lens-Motion Passive Sharpness & Anti-Drift Guards ([afc_roi_sharpness.h](../../x2d/src/afc_observer/afc_roi_sharpness.h), [afc_phase_policy.h](../../x2d/src/afc_observer/afc_phase_policy.h))**: Exposure-invariant HF/LF ratio + luma-normalized SML + motion-blur soft-gating, paired with anchor cumulative drift and frozen-PDAF detection.
- **APEX Exposure-Conserving LiveView Shutter Floor ([afc_ae_policy.h](../../x2d/src/afc_observer/afc_ae_policy.h))**: Equal-and-opposite LiveView shutter speed increase and pure analog gain compensation ($B_v = A_v + T_v - S_v$) quantized to 50Hz/60Hz anti-flicker harmonics; still capture exposure and EVF brightness remain 100% untouched.

---

## 5. Live Telemetry Reference

Inspect live runtime state via `./install.sh --diagnose` or the privileged channel:

- `/tmp/x2d-afc-phase.json`: `ready`, `reason`, `mode`, `gateRevision` (`28`), `cdafRangeFirewall`, `cdafRangeBlocks`, `kalmanZ`, `kalmanVelFdCenti`, `dfdActive`, `pdafDirectPromotions`, `suppressedContrastHold`, `suppressedPdafBias`, `mzActive` (`false`, unsupported multi-ROI disabled).
- `/tmp/x2d-afc-settle.json`: `ready`, `reason`, `mode`, `settleFrames` (`5` locked, `1` pursuit).
- `/tmp/x2d-afc-track.json`: `ready`, `reason`, `enabled`, `busLinked`, `responseMode` (added in Rev 21, synced with `/blackbox/x2d-afc-response.txt`), `state`, `scoreMilli`, `psrCenti`, `panEvents`, `subjMask`, `subjReady`, `subjCount`, `subjInferMs`, `subjAfId`.

---

## 6. Rev 28 Organic Hardware-Coupled Architecture & Virtual Focus Simulator

Informed by 191 real AF-C HAF runs in `cam.log` and `libaaa.so` disassembly, Rev 28 resolves five root causes:

1. **Stock Multi-Depth Sum Bug + `orig_conf >= 100` Bypass (`TRACE A`)**: `pdaf_type3_run` (`0x8dba0`) subtracts `frame_start_pos` before dividing by foreground count, emitting corrupted `peak_pos` spikes even at `conf=161`. Rev 28 removes the early return so every PDAF peak passes consistency clamping and stamps active command timestamps.
2. **27 Unwanted CDAF Coarse Scans (`TRACE B`, 14.1% of runs)**: Hooks `alg_set_peak_range` (GOT `0x1dda00`) to force `range_conf = 0` whenever genuine CDAF rescue is inactive, eliminating spurious `+148`-step coarse scans.
3. **Handheld `bg_jump_risk` Deadlock (`TRACE C`)**: Tightens `pan_recent` to `imu_level >= 2 || gmv_level >= 2 || xy_pan_active || frame_motion >= 95` and tracks candidate confirmation via continuous 60 Hz `kz.cand_streak` (never reset by `haf_idle`).
4. **Legacy `libx2d_afc_roi.so` 4x Background Inflation**: Removes `libx2d_afc_roi.so` from `camera-service.rc` preload; `afc_spatial_roi.h` drives zero-lag bus-direct PDAF ROIs capped at `0.11 x 0.13` (`77.1%` area reduction).
5. **0.22-Frame Slew Skew & ISP Pipeline Lag**: Modularizes freestanding zero-`libm` headers [afc_spatial_roi.h](../../x2d/src/afc_observer/afc_spatial_roi.h), [afc_kalman_z.h](../../x2d/src/afc_observer/afc_kalman_z.h), and [afc_servo_gate.h](../../x2d/src/afc_observer/afc_servo_gate.h), paired with bounded 28 ms ISP-lag predictive zero-crossing triggers and CDAF-scoped bias recording.

**Closed-Loop Virtual Focus Simulator ([run_afc_benchmark.py](../../x2d/src/afc_observer/sim/run_afc_benchmark.py))**: Calibrated to XCD STM physics (`spf = 6.3168`, `36 ms` deadtime, 2-frame exposure lag, `0.22`-frame slew skew) and runs 8 automated scenarios (`AFC_SIM_BENCHMARK_PASS`, `cdaf=0` across all scenarios) during every `scripts/build_x2d_payload.py` build.

---

## 7. Mirrorless AF-C & Community References

- **Nikon Z7 II / D5·D6 3D-Tracking & Continuous Servo AF**: Fixed idle point → half-press/AF-ON lock & follow → blackout freeze → release reset, plus predictive drive, in-flight retargeting, out-of-range fast-jump, and Lock-On coasting.
- **Sony a7R III (IMX251) Fast Hybrid AF**: Hybrid strategy for high-megapixel sparse-PDAF sensors (one-step PDAF direct drive primary, contrast/sharpness for optical scoring and fallback).
- **Nikon Community Reverse-Engineering Safety Practices**: Informed by `WonderLantern/z7-qemu`, `nikon-z7-extensions`, and `nikon-fw-key-tool` (strict firmware gating, read-only mount protection, zero stock binary mutation).
