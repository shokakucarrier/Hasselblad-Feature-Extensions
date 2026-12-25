/* X2D 4.2.0: AF-C Continuous In-Flight Servo + Sliding-Window Z-Pursuit + Zero-Motion Passive
 * Contrast Gate + EV-Neutral LiveView Shutter Floor + Motion-Blur Soft-Gating (Rev 16).
 *
 * Key Rev 11 Upgrades:
 *   1. Eliminate +/-157-step safe_range_start_pos Backtrack: always overwrite dir_stage_lens_cmd
 *      (policy_ctx+0x34) to {CMD_ABS, peak, 0} when PDAF wins _dir_stage_get_peak, eliminating
 *      stock _exec_pdaf_afs_process's CDAF backtrack whip on every PDAF direct jump.
 *   2. Dual-Source Zero-Lens-Movement Passive Contrast Gate: fuses full-res hardware ISP FV
 *      (cdaf_comm+0x08) with native 1944x1248 NV12 ROI exposure-invariant HF/LF sharpness ratio
 *      and luma-normalized SML (from libx2d_afc_track.so, <0.12 ms/frame, 0 motor motion):
 *        - While stationary & optically sharp: stock CDAF (alg==0) is completely muted (even under
 *          handheld IMU micro-shake), and sub-DoF PDAF jitter (< sharp_hold_fdelta) is silently
 *          absorbed with ZERO lens movement.
 *        - When passive contrast genuinely drops: PDAF fast-lane (+12) rescues in 1 step FIRST;
 *          stock CDAF (alg==0) is unmuted strictly as 1-shot fallback when PDAF cannot rescue
 *          (rlt<2, low-conf, periodic texture, out-of-bounds, or PDAF jump softened the image).
 *   3. 900 ms Anti-Oscillation & Sharp-Hold Bias Lock + Bounded 1st-Order Velocity Feedforward
 *      + Hot-State Continuous Tracking + Rev 9 ABS Command Sanitizer & Physical Bounds Guard.
 *
 * Pure C11 logic for host unit tests and on-device camera-service execution. */
#ifndef X2D_AFC_PHASE_POLICY_H
#define X2D_AFC_PHASE_POLICY_H

#include <stdint.h>
#include "afc_roi_sharpness.h"
#include "afc_bus.h"

struct AfcPhaseTuning {
    float deadband_fdelta;            /* Tracking/defocused PDAF deadband (f-deltas) */
    float sharp_hold_fdelta;          /* Stationary sharp passive-contrast hold deadband (f-deltas) */
    float urgent_fdelta;              /* Large high-conf defocus triggers fast-lane (+12) */
    unsigned confirm_frames;          /* Consecutive same-sign PDAF frames when tracking/soft */
    unsigned sharp_confirm_frames;    /* Consecutive same-sign PDAF frames while contrast is sharp */
    unsigned post_lock_ms;            /* Minimum hold time after AF lock completes */
    unsigned pdaf_followup_ms;        /* Hot-state closed-loop hold after a verified PDAF move */
    unsigned pdaf_direct_frames;      /* Consistent clean PDAF frames needed for direct drive */
    int32_t pdaf_min_raw_conf;        /* Minimum raw PDAF confidence (pdaf_hdl+0x0c) for direct drive */
    int32_t pdaf_urgent_raw_conf;     /* Minimum raw PDAF confidence for fast-lane trigger */
    int32_t multi_depth_margin;       /* Extra raw_conf margin when is_multi_depth==1 */
    float ff_lead_s;                  /* 1st-order velocity feedforward lead time (seconds, 0=off) */
    float ff_max_ratio;               /* Max feedforward as fraction of abs(defocus) */
    float ff_max_fdelta;              /* Max feedforward in f-deltas */
};

static inline struct AfcPhaseTuning afc_phase_tuning(int mode) {
    /* Rev 21: Unified AF-C focus-drive tuning across all 3 response modes (Fast/Medium/Steady).
     * Mode differentiation now lives exclusively in 3D-Tracking & YOLO Subject Detection.
     * Uses the proven, drift-free balanced PDAF-primary profile across every mode. */
    (void)mode;
    struct AfcPhaseTuning t;
    t.deadband_fdelta = 1.15f;
    t.sharp_hold_fdelta = 2.00f;
    t.urgent_fdelta = 2.75f;
    t.confirm_frames = 2;
    t.sharp_confirm_frames = 3;
    t.post_lock_ms = 240;
    t.pdaf_followup_ms = 36;
    t.pdaf_direct_frames = 2;
    t.pdaf_min_raw_conf = 15;
    t.pdaf_urgent_raw_conf = 42;
    t.multi_depth_margin = 5;
    t.ff_lead_s = 0.065f;
    t.ff_max_ratio = 0.50f;
    t.ff_max_fdelta = 4.0f;
    return t;
}

struct AfcPhaseState {
    uint64_t last_pdaf_us;
    int32_t last_defocus;
    int32_t last_raw_conf;
    int32_t last_periodic;
    int32_t last_multi_depth;
    int32_t last_lens_pos;
    int32_t last_inf_pos;
    int32_t last_near_pos;
    uint32_t last_conf_level;
    float last_fdelta;
    int last_sign;
    int last_imu_moving;
    unsigned same_sign_streak;
    unsigned urgent_streak;
    unsigned pdaf_ready_streak;       /* Continuous clean PDAF frames */

    /* Dual-Source Zero-Movement Passive Contrast: Hardware ISP FV + Native 1944x1248 ROI HF/LF */
    uint64_t last_fv;
    uint64_t locked_fv;
    uint64_t pre_run_fv;
    uint64_t last_roi_us;
    uint32_t last_roi_hflf;
    uint32_t last_roi_hflf_best;
    uint32_t last_roi_aniso;
    uint32_t last_frame_motion;
    uint32_t last_roi_sml;
    uint32_t last_roi_luma;
    int last_roi_valid;
    int last_roi_hires;
    uint32_t locked_roi_hflf;
    uint32_t locked_roi_hflf_best;
    uint32_t locked_roi_sml;
    uint32_t locked_roi_luma;
    uint32_t pre_run_roi_hflf;
    uint32_t pre_run_roi_hflf_best;
    uint32_t pre_run_roi_sml;
    uint32_t pre_run_roi_luma;

    /* Rev 14: Motion-blur estimator (0..100) for contrast-vote soft-downweighting */
    int32_t last_imu_level;
    int32_t last_gmv_level;
    uint32_t last_lv_shutter_us;
    uint32_t motion_blur_score;       /* 0..100 smoothed motion-blur probability */
    unsigned blur_contrast_streak;    /* Consecutive contrast-drop frames while blurred */

    int32_t pre_run_lens_pos;
    int32_t locked_lens_pos;
    int locked_lens_pos_valid;
    unsigned frozen_pdaf_moves;
    unsigned idle_frames_since_run;
    int pdaf_trust_initialized;
    int32_t pdaf_trust;               /* 0..100 passive-contrast-graded PDAF accuracy score (starts at 60) */
    int cdaf_verify_needed;           /* 1 after a PDAF jump softened THIS scene -> 1-shot CDAF rescue */
    uint64_t cdaf_verify_set_us;      /* Timestamp when cdaf_verify_needed was armed (auto-expires) */
    int run_had_track_move;           /* 1 if 3D-Tracking ROI moved during the active AF-C run */
    unsigned soft_direct_streak;      /* Consecutive slightly-softer PDAF jumps -> anti-boil-frog guard */
    unsigned pdaf_consec_direct;      /* Consecutive PDAF-only runs since last CDAF audit */
    int pdaf_bias_sign;               /* Detected static PDAF bias sign at sharp optical peak */
    float pdaf_bias_fdelta;           /* Magnitude of static PDAF bias at sharp optical peak */
    uint64_t pdaf_bias_until_us;

    /* PDAF direct-peak consistency, velocity feedforward & anti-oscillation guard */
    uint64_t last_peak_us;
    int32_t last_peak_pos;
    unsigned peak_streak;
    uint64_t last_direct_promo_us;
    int last_direct_sign;
    unsigned pdaf_osc_count;
    int last_run_promoted_pdaf;
    int prev_haf_idle;
    int had_active_run;
    /* 1st-order velocity tracker across consecutive PDAF jumps */
    uint64_t vel_prev_us;
    int32_t vel_prev_peak;
    int32_t vel_prev_defocus;
    int vel_prev_sign;

    /* Rev 16: Sliding-window + alpha-beta continuous Z-axis predictive pursuit tracker.
     * Tracks world-space subject plane Z(t) = cur_lens_pos(t) + defocus(t) on EVERY 60Hz PDAF frame:
     *   - Uses a 5-frame ring buffer net displacement + alpha-beta velocity so single-frame PDAF
     *     quantization jitter NEVER wipes pursuit, while 2 consecutive stalled/reversed frames
     *     disarm immediately (zero post-stop overshoot).
     *   - Stationary target (even with constant static bias!) has net_dz == 0 -> z_pursuit == 0!
     *   - Brief 1-2 frame occlusion/periodic-texture coasting (Nikon Lock-On style). */
    int z_trk_init;
    uint64_t z_trk_us;
    double z_est_pos;
    double z_prev_meas;
    double z_vel_sps;
    double z_eff_vel_sps;
    double last_spf;
    double z_hist_pos[6];
    uint64_t z_hist_us[6];
    unsigned z_hist_len;
    unsigned z_hist_idx;
    unsigned z_stall_frames;
    unsigned z_adv_frames;
    unsigned z_coast_frames;
    int z_vel_sign;
    unsigned z_vel_streak;

    /* Rev 16: Continuous in-flight goto_peak servo retargeting state */
    unsigned retarget_count_in_run;
    uint64_t last_retarget_us;

    /* Telemetry counters */
    uint32_t suppressed_low_info;
    uint32_t suppressed_deadband;
    uint32_t suppressed_static_cdaf;
    uint32_t suppressed_contrast_hold;
    uint32_t suppressed_cooldown;
    uint32_t suppressed_pdaf_bias;
    uint32_t pdaf_direct_promotions;
    uint32_t pdaf_fallback_low_conf;
    uint32_t pdaf_fallback_osc;
    uint32_t pdaf_scan_cmd_sanitized;
    uint32_t pdaf_backtrack_eliminated;
    uint32_t pdaf_spike_clamped;
    uint32_t pdaf_large_damped;
    uint32_t pdaf_oor_fast_jumps;
    uint32_t pdaf_inflight_retargets;
    uint32_t pdaf_silent_holds;
    uint32_t pdaf_bg_jump_suppressed;
    uint32_t contrast_blur_downweighted;
    uint32_t pdaf_indep_triggers;
    uint32_t pdaf_feedforward_applied;
    uint32_t z_pursuit_triggers;
    uint32_t z_lead_applied;
    uint32_t pdaf_fv_passes;
    uint32_t pdaf_fv_rejects;
    uint8_t last_dir_peak_thr;
    unsigned same_dir_jumps_since_osc;

    /* Rev 23+26: Unified 5-state machine, Adaptive Single-ROI Breathing, XY->Z bus, pan-tail & STM lag guard */
    uint32_t af_state;
    unsigned low_conf_streak;
    unsigned good_conf_streak;
    int roi_breathing_expanded;
    uint64_t last_target_switch_us;
    uint64_t last_pan_us;
    int32_t last_cmd_target_pos;
    uint64_t last_cmd_ts_us;
    int32_t last_xy_scale_rate_milli;
    int last_xy_pan_active;
    uint32_t roi_breathing_events;
    uint32_t inflight_lag_guarded;
    uint32_t target_switch_resets;
    /* Rev 27: Smart Lock-On bypass counter & continuous servo stats */
    uint32_t true_z_motion_bypasses;
    uint32_t last_peak_event; /* enum X2dAfcTraceEvent for blackbox annotation */
};

static inline float afc_phase_clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

/* Rev 27: Zero-latency bus-direct PDAF ROI center override with bounded 1-frame velocity lead
 * and Adaptive Single-ROI Breathing. Bypasses 50-67ms (3-4 frame) Qt/IPC/ISP lag so hardware
 * PDAF samples the subject's current position without changing the UI box.
 * Returns 1 if bus XY override was applied, 0 if stock ROI center was preserved. */
static inline int afc_phase_compute_direct_pdaf_roi(
    float in_x, float in_y, float in_w, float in_h,
    const struct X2dAfXyState *xy, uint64_t now_us,
    int breathe, int face_active,
    float *out_x, float *out_y, float *out_w, float *out_h,
    int *lead_applied_out) {
    float cx = afc_phase_clampf(in_x + in_w * 0.5f, 0.04f, 0.96f);
    float cy = afc_phase_clampf(in_y + in_h * 0.5f, 0.05f, 0.95f);
    int used_bus = 0;
    int used_lead = 0;

    if (!face_active && xy && xy->roi_valid && xy->ts_us != 0 &&
        now_us >= xy->ts_us && (now_us - xy->ts_us) <= 80000ULL &&
        (xy->track_state == 1u || xy->track_state == 2u) &&
        xy->roi_norm_x >= 0 && xy->roi_norm_x <= 10000 &&
        xy->roi_norm_y >= 0 && xy->roi_norm_y <= 10000) {
        float bus_cx = (float)xy->roi_norm_x * 0.0001f;
        float bus_cy = (float)xy->roi_norm_y * 0.0001f;
        /* Bounded 1-frame (~16.7ms + bus age) velocity feedforward ONLY while LOCKED */
        if (xy->track_state == 1u) {
            float vx = (float)xy->track_vel_x_milli * 0.001f; /* px per 33.33ms on 160-wide */
            float vy = (float)xy->track_vel_y_milli * 0.001f; /* px per 33.33ms on 120-high */
            float avx = vx < 0.0f ? -vx : vx;
            float avy = vy < 0.0f ? -vy : vy;
            if (avx >= 1.2f || avy >= 1.2f) {
                uint64_t age_us = now_us - xy->ts_us;
                if (age_us > 25000ULL) age_us = 25000ULL;
                float lead_33ms = 0.50f + (float)age_us * (1.0f / 33333.0f);
                if (lead_33ms > 1.0f) lead_33ms = 1.0f;
                bus_cx += afc_phase_clampf((vx * lead_33ms) / 160.0f, -0.045f, 0.045f);
                bus_cy += afc_phase_clampf((vy * lead_33ms) / 120.0f, -0.045f, 0.045f);
                used_lead = 1;
            }
        }
        cx = afc_phase_clampf(bus_cx, 0.04f, 0.96f);
        cy = afc_phase_clampf(bus_cy, 0.05f, 0.95f);
        used_bus = 1;
    }

    float min_w = breathe ? 0.14f : 0.08f;
    float min_h = breathe ? 0.16f : 0.10f;
    float cw = in_w < min_w ? min_w : in_w;
    float ch_h = in_h < min_h ? min_h : in_h;
    if (cw > 0.92f) cw = 0.92f;
    if (ch_h > 0.92f) ch_h = 0.92f;
    if (out_w) *out_w = cw;
    if (out_h) *out_h = ch_h;
    if (out_x) *out_x = afc_phase_clampf(cx - cw * 0.5f, 0.01f, 0.99f - cw);
    if (out_y) *out_y = afc_phase_clampf(cy - ch_h * 0.5f, 0.01f, 0.99f - ch_h);
    if (lead_applied_out) *lead_applied_out = used_lead;
    return used_bus;
}

/* Rev 27: Distinguish genuine monotonic Z-depth motion (z_pursuit or agreeing YOLO box_scale_rate)
 * from a sudden 1-frame background cliff (>15 F-delta or multi-depth without scale/Z-pursuit).
 * Returns 1 when depth change is confirmed continuous subject motion -> zero-delay direct push! */
static inline int afc_phase_true_depth_motion(const struct AfcPhaseState *s,
                                              int sign, float fdelta,
                                              int is_multi_depth, uint64_t now_us) {
    if (!s || sign == 0 || is_multi_depth != 0) return 0;
    if (fdelta > 15.0f) return 0; /* >15 F-delta single-frame cliff ALWAYS uses Lock-On protection */
    int z_same = (s->z_trk_init && s->z_vel_streak >= 2u && s->z_stall_frames < 2u &&
                  s->z_coast_frames <= 2u && s->z_vel_sign == sign &&
                  s->z_trk_us != 0 && now_us >= s->z_trk_us &&
                  (now_us - s->z_trk_us) <= 140000ULL && s->pdaf_osc_count == 0);
    int scale_same = ((sign > 0 && s->last_xy_scale_rate_milli >= 150) ||
                      (sign < 0 && s->last_xy_scale_rate_milli <= -150));
    return (z_same || scale_same) ? 1 : 0;
}

static inline int afc_phase_fresh(const struct AfcPhaseState *s, uint64_t now_us) {
    return s && s->last_pdaf_us != 0 && now_us >= s->last_pdaf_us &&
           (now_us - s->last_pdaf_us) <= 120000ULL;
}

static inline int afc_phase_pan_recent(const struct AfcPhaseState *s, uint64_t now_us) {
    if (!s) return 0;
    if (s->last_xy_pan_active) return 1;
    return (s->last_pan_us != 0 && now_us >= s->last_pan_us &&
            (now_us - s->last_pan_us) <= 280000ULL);
}

static inline int afc_phase_roi_fresh(const struct AfcPhaseState *s, uint64_t now_us) {
    return s && s->last_roi_valid && s->last_roi_us != 0 && now_us >= s->last_roi_us &&
           (now_us - s->last_roi_us) <= 180000ULL;
}

static inline int afc_phase_luma_shifted(const struct AfcPhaseState *s, uint64_t now_us) {
    if (!afc_phase_roi_fresh(s, now_us) || s->locked_roi_luma < 16u) return 0;
    uint32_t diff = s->last_roi_luma >= s->locked_roi_luma
        ? (s->last_roi_luma - s->locked_roi_luma)
        : (s->locked_roi_luma - s->last_roi_luma);
    return (diff * 100u >= s->locked_roi_luma * 14u);
}

static inline uint32_t afc_phase_blur_relax_pct(const struct AfcPhaseState *s) {
    if (!s || s->motion_blur_score < 35u) return 0u;
    uint32_t r = ((s->motion_blur_score - 30u) * 22u) / 70u;
    return r > 22u ? 22u : r;
}

/* Rev 14: Real-time motion-blur probability estimator (0..100).
 * Combines hardware IMU & GMV motion levels, 3D-Tracking lateral motion, sparse NV12
 * inter-frame motion, directional gradient anisotropy, and LiveView shutter exposure time.
 * Fast attack when motion starts; fast 2-frame decay (~33 ms) when motion settles so final
 * pre-shutter contrast verification immediately returns to 100% full weight. */
static inline void afc_phase_update_motion_blur(struct AfcPhaseState *s,
                                                int imu_level, int gmv_level,
                                                uint32_t lv_shutter_us, int track_moving,
                                                const struct X2dRoiSharpness *roi_sharp) {
    if (!s) return;
    if (imu_level < 0) imu_level = 0;
    if (gmv_level < 0) gmv_level = 0;
    s->last_imu_level = imu_level;
    s->last_gmv_level = gmv_level;
    s->last_lv_shutter_us = lv_shutter_us;

    uint32_t frame_mot = (roi_sharp && roi_sharp->valid) ? roi_sharp->frame_motion_milli : 0u;
    uint32_t aniso     = (roi_sharp && roi_sharp->valid && roi_sharp->anisotropy_milli >= 1000u)
                         ? roi_sharp->anisotropy_milli : 1000u;
    s->last_frame_motion = frame_mot;
    s->last_roi_aniso    = aniso;

    int m = 0;
    if (imu_level >= 1) m += 18 * (imu_level > 4 ? 4 : imu_level);
    if (gmv_level >= 1) m += 15 * (gmv_level > 4 ? 4 : gmv_level);
    if (track_moving)   m += 28;
    if (frame_mot >= 60u) {
        int fm = (int)((frame_mot - 40u) / 3u);
        if (fm > 40) fm = 40;
        m += fm;
    }
    /* Only count directional anisotropy when real motion is also present (stationary vertical
     * lines or blinds must NEVER trigger motion blur). */
    if (m >= 15 && aniso >= 1450u) {
        int am = (int)((aniso - 1400u) / 20u);
        if (am > 25) am = 25;
        m += am;
    }
    if (m > 100) m = 100;

    /* Scale by LiveView exposure duration (physical blur = velocity * exposure_time) */
    uint32_t scale_pct = 100u;
    if (lv_shutter_us > 0u) {
        if (lv_shutter_us <= 2500u)       scale_pct = 35u;  /* >= 1/400s: nearly frozen */
        else if (lv_shutter_us <= 5200u)  scale_pct = 65u;  /* ~1/200-1/250s: mild residual blur */
        else if (lv_shutter_us <= 10500u) scale_pct = 100u; /* ~1/100-1/125s: moderate blur */
        else                              scale_pct = 130u; /* < 1/95s: strong blur risk */
    }
    uint32_t inst = ((uint32_t)m * scale_pct) / 100u;
    if (inst > 100u) inst = 100u;

    if (inst >= s->motion_blur_score) {
        s->motion_blur_score = inst;
    } else {
        s->motion_blur_score = (s->motion_blur_score * 45u + inst * 55u) / 100u;
    }
}

static inline int afc_phase_contrast_collapsed_severe(const struct AfcPhaseState *s, uint64_t now_us) {
    if (!s) return 0;
    int roi_ok = afc_phase_roi_fresh(s, now_us);
    int roi_hires_ref = roi_ok && s->last_roi_hires && s->locked_roi_hflf >= 30u;
    if (roi_hires_ref) {
        int iso_bad = (s->last_roi_hflf * 100u < s->locked_roi_hflf * 50u);
        int best_bad = (s->locked_roi_hflf_best < 30u) ||
                       (s->last_roi_hflf_best * 100u < s->locked_roi_hflf_best * 54u);
        return iso_bad && best_bad;
    }
    return (s->locked_fv >= 20ULL && s->last_fv > 0ULL &&
            s->last_fv * 100ULL < s->locked_fv * 48ULL);
}

static inline int afc_phase_contrast_drop_mild(const struct AfcPhaseState *s, uint64_t now_us) {
    if (!s) return 0;
    uint32_t relax = afc_phase_blur_relax_pct(s);
    uint32_t thr_hires = 86u - relax;
    uint32_t thr_sml   = 80u - relax;
    uint32_t thr_low   = 80u - relax;
    uint32_t thr_fv    = 86u - relax;

    int roi_ok = afc_phase_roi_fresh(s, now_us);
    int roi_hires_ref = roi_ok && s->last_roi_hires && s->locked_roi_hflf >= 30u;
    int roi_drop = 0;
    if (roi_hires_ref) {
        if (s->last_roi_hflf * 100u < s->locked_roi_hflf * thr_hires) roi_drop = 1;
        else if (s->locked_roi_sml >= 20u && s->last_roi_sml * 100u < s->locked_roi_sml * thr_sml) roi_drop = 1;
        /* Rev 14 directional motion blur check: if one axis stays sharp (>=82%) while the
         * orthogonal axis smears under motion (aniso >= 1450), it's linear motion blur, not defocus. */
        if (roi_drop && s->motion_blur_score >= 35u && s->last_roi_aniso >= 1450u &&
            s->locked_roi_hflf_best >= 30u &&
            s->last_roi_hflf_best * 100u >= s->locked_roi_hflf_best * 82u) {
            roi_drop = 0;
        }
    } else if (roi_ok && s->locked_roi_hflf >= 30u) {
        if (s->last_roi_hflf * 100u < s->locked_roi_hflf * thr_low) roi_drop = 1;
    }

    int fv_drop = (s->locked_fv >= 20ULL && s->last_fv > 0ULL &&
                   s->last_fv * 100ULL < s->locked_fv * (uint64_t)thr_fv);
    /* Rev 18 Final-Lock ISP Trust: 1944x1248 LiveView is 6x downsampled from the 100MP sensor.
     * When full-sensor ISP hardware cur_fv stays >= 92% sharp (and 1944x1248 hasn't collapsed <60%),
     * trust full-sensor ISP cur_fv over minor 1944x1248 HF/LF noise at final focus lock! */
    int isp_fv_sharp = (s->locked_fv >= 20ULL && s->last_fv > 0ULL &&
                        s->last_fv * 100ULL >= s->locked_fv * 92ULL);
    if (roi_drop && isp_fv_sharp &&
        (!roi_hires_ref || s->last_roi_hflf * 100u >= s->locked_roi_hflf * 78u)) {
        roi_drop = 0;
    }
    /* Rev 13 ROI-Primary Invariance: raw ISP cur_fv is an unnormalized sum that drops 30-50%
     * whenever handheld sway or 3D-Tracking shifts edge density inside the AF box, OR AE shifts.
     * When native 1944x1248 exposure-&-density-invariant HF/LF stays >= 90% sharp (or orthogonal
     * axis stays >= 84% under directional motion blur), VETO false cur_fv drops! */
    int roi_veto = roi_hires_ref &&
                   ((s->last_roi_hflf * 100u >= s->locked_roi_hflf * 90u) ||
                    (s->motion_blur_score >= 35u && s->last_roi_aniso >= 1450u &&
                     s->locked_roi_hflf_best >= 30u &&
                     s->last_roi_hflf_best * 100u >= s->locked_roi_hflf_best * 84u));
    if (fv_drop && roi_veto && s->last_fv * 100ULL >= s->locked_fv * 45ULL) {
        fv_drop = 0;
    }
    return roi_drop || fv_drop;
}

static inline int afc_phase_contrast_drop_strong(const struct AfcPhaseState *s, uint64_t now_us) {
    if (!s) return 0;
    uint32_t relax = afc_phase_blur_relax_pct(s);
    uint32_t thr_hires = 76u - relax;
    uint32_t thr_sml   = 68u - relax;
    uint32_t thr_low   = 70u - relax;
    uint32_t thr_fv    = 76u - relax;

    int roi_ok = afc_phase_roi_fresh(s, now_us);
    int roi_hires_ref = roi_ok && s->last_roi_hires && s->locked_roi_hflf >= 30u;
    int roi_drop = 0;
    if (roi_hires_ref) {
        if (s->last_roi_hflf * 100u < s->locked_roi_hflf * thr_hires) roi_drop = 1;
        else if (s->locked_roi_sml >= 20u && s->last_roi_sml * 100u < s->locked_roi_sml * thr_sml) roi_drop = 1;
        if (roi_drop && s->motion_blur_score >= 35u && s->last_roi_aniso >= 1450u &&
            s->locked_roi_hflf_best >= 30u &&
            s->last_roi_hflf_best * 100u >= s->locked_roi_hflf_best * 74u) {
            roi_drop = 0;
        }
    } else if (roi_ok && s->locked_roi_hflf >= 30u) {
        if (s->last_roi_hflf * 100u < s->locked_roi_hflf * thr_low) roi_drop = 1;
    }

    int fv_drop = (s->locked_fv >= 20ULL && s->last_fv > 0ULL &&
                   s->last_fv * 100ULL < s->locked_fv * (uint64_t)thr_fv);
    int isp_fv_sharp = (s->locked_fv >= 20ULL && s->last_fv > 0ULL &&
                        s->last_fv * 100ULL >= s->locked_fv * 92ULL);
    if (roi_drop && isp_fv_sharp &&
        (!roi_hires_ref || s->last_roi_hflf * 100u >= s->locked_roi_hflf * 72u)) {
        roi_drop = 0;
    }
    int roi_veto = roi_hires_ref &&
                   ((s->last_roi_hflf * 100u >= s->locked_roi_hflf * 88u) ||
                    (s->motion_blur_score >= 35u && s->last_roi_aniso >= 1450u &&
                     s->locked_roi_hflf_best >= 30u &&
                     s->last_roi_hflf_best * 100u >= s->locked_roi_hflf_best * 78u));
    if (fv_drop && roi_veto && s->last_fv * 100ULL >= s->locked_fv * 40ULL) {
        fv_drop = 0;
    }
    return roi_drop || fv_drop;
}

static inline int afc_phase_contrast_sharp(const struct AfcPhaseState *s, uint64_t now_us) {
    if (!s) return 0;
    int has_ref = (s->locked_fv >= 20ULL && s->last_fv > 0ULL) ||
                  (afc_phase_roi_fresh(s, now_us) && s->locked_roi_hflf >= 30u);
    return has_ref && !afc_phase_contrast_drop_mild(s, now_us);
}

static inline int afc_phase_bias_active(const struct AfcPhaseState *s, uint64_t now_us) {
    return s && s->pdaf_bias_sign != 0 && s->pdaf_bias_until_us != 0 &&
           now_us <= s->pdaf_bias_until_us && !afc_phase_contrast_drop_mild(s, now_us);
}

static inline int afc_phase_cdaf_verify_active(const struct AfcPhaseState *s, uint64_t now_us) {
    if (!s || !s->cdaf_verify_needed) return 0;
    if (s->cdaf_verify_set_us != 0 && now_us >= s->cdaf_verify_set_us &&
        (now_us - s->cdaf_verify_set_us) > 380000ULL) {
        return 0;
    }
    return 1;
}

static inline int afc_phase_z_pursuit(const struct AfcPhaseState *s, uint64_t now_us) {
    return s && s->z_trk_init && s->z_vel_streak >= 2u &&
           s->z_stall_frames < 2u && s->z_coast_frames <= 2u &&
           s->z_vel_sign != 0 && s->last_sign == s->z_vel_sign &&
           s->z_trk_us != 0 && now_us >= s->z_trk_us &&
           (now_us - s->z_trk_us) <= 140000ULL &&
           s->pdaf_osc_count == 0;
}

static inline int afc_phase_hot_tracking(const struct AfcPhaseState *s, uint64_t now_us) {
    uint64_t win_us = afc_phase_z_pursuit(s, now_us) ? 450000ULL : 350000ULL;
    return s && s->last_run_promoted_pdaf &&
           s->last_direct_promo_us != 0 && now_us >= s->last_direct_promo_us &&
           (now_us - s->last_direct_promo_us) <= win_us &&
           s->last_direct_sign != 0 && s->last_sign == s->last_direct_sign;
}

static inline void afc_phase_reset_session_scene(struct AfcPhaseState *s) {
    s->locked_fv = 0;
    s->pre_run_fv = 0;
    s->locked_roi_hflf = 0;
    s->locked_roi_hflf_best = 0;
    s->locked_roi_sml = 0;
    s->locked_roi_luma = 0;
    s->pre_run_roi_hflf = 0;
    s->pre_run_roi_hflf_best = 0;
    s->pre_run_roi_sml = 0;
    s->pre_run_roi_luma = 0;
    s->locked_lens_pos = 0;
    s->locked_lens_pos_valid = 0;
    s->frozen_pdaf_moves = 0;
    s->motion_blur_score = 0;
    s->blur_contrast_streak = 0;
    s->idle_frames_since_run = 0;
    s->pdaf_trust = 60;
    s->cdaf_verify_needed = 0;
    s->cdaf_verify_set_us = 0;
    s->run_had_track_move = 0;
    s->soft_direct_streak = 0;
    s->pdaf_consec_direct = 0;
    s->pdaf_bias_sign = 0;
    s->pdaf_bias_fdelta = 0.0f;
    s->pdaf_bias_until_us = 0;
    s->pdaf_osc_count = 0;
    s->same_dir_jumps_since_osc = 0;
    s->last_direct_sign = 0;
    s->last_run_promoted_pdaf = 0;
    s->had_active_run = 0;
    s->peak_streak = 0;
    s->vel_prev_us = 0;
    s->vel_prev_peak = 0;
    s->vel_prev_defocus = 0;
    s->vel_prev_sign = 0;
    s->z_trk_init = 0;
    s->z_trk_us = 0;
    s->z_est_pos = 0.0;
    s->z_prev_meas = 0.0;
    s->z_vel_sps = 0.0;
    s->z_eff_vel_sps = 0.0;
    s->z_hist_len = 0;
    s->z_hist_idx = 0;
    s->z_stall_frames = 0;
    s->z_adv_frames = 0;
    s->z_coast_frames = 0;
    s->z_vel_sign = 0;
    s->z_vel_streak = 0;
    s->retarget_count_in_run = 0;
    s->last_retarget_us = 0;
    s->last_pan_us = 0;
}

static inline void afc_phase_on_pdaf(struct AfcPhaseState *s, int mode, uint64_t now_us,
                                     int32_t defocus, uint32_t conf_level, int32_t raw_conf,
                                     int32_t periodic_flag, int32_t is_multi_depth,
                                     float fdelta, int imu_moving, int haf_idle,
                                     uint64_t cur_fv, int32_t cur_lens_pos,
                                     int32_t inf_pos, int32_t near_pos, int track_moving,
                                     const struct X2dRoiSharpness *roi_sharp) {
    if (!s) return;
    if (!s->pdaf_trust_initialized) {
        s->pdaf_trust = 60;
        s->pdaf_trust_initialized = 1;
        s->prev_haf_idle = 1;
    }

    /* Fresh AF-C half-press session (>450 ms since previous AF-C PDAF tick):
     * clear stale cross-scene baselines, bias memory, and re-arm pdaf_trust! */
    if (s->last_pdaf_us != 0 && now_us >= s->last_pdaf_us &&
        (now_us - s->last_pdaf_us) > 450000ULL) {
        afc_phase_reset_session_scene(s);
    }

    /* Auto-expire unused cdaf_verify_needed (>380 ms) so a stale rescue flag
     * never sabotages a brand-new high-SNR PDAF jump on a later target! */
    if (s->cdaf_verify_needed && s->cdaf_verify_set_us != 0 &&
        now_us >= s->cdaf_verify_set_us &&
        (now_us - s->cdaf_verify_set_us) > 380000ULL) {
        s->cdaf_verify_needed = 0;
        s->cdaf_verify_set_us = 0;
    }

    struct AfcPhaseTuning t = afc_phase_tuning(mode);
    if (fdelta < 0.0f) fdelta = -fdelta;
    int sign = defocus > 0 ? 1 : (defocus < 0 ? -1 : 0);
    int continuous = s->last_pdaf_us != 0 && now_us >= s->last_pdaf_us &&
                     (now_us - s->last_pdaf_us) <= 120000ULL;
    /* Rev 22: Clear stale per-session baselines after a >350 ms inter-session gap
     * so a fresh AF-C half-press never inherits the previous scene's locked_fv/bias. */
    if (s->last_pdaf_us != 0 && now_us >= s->last_pdaf_us &&
        (now_us - s->last_pdaf_us) > 350000ULL) {
        s->cdaf_verify_needed = 0;
        s->cdaf_verify_set_us = 0;
        s->pdaf_bias_sign = 0;
        s->pdaf_bias_until_us = 0;
        s->pdaf_osc_count = 0;
        s->last_direct_sign = 0;
        s->last_direct_promo_us = 0;
        s->locked_fv = 0ULL;
        s->locked_roi_hflf = 0u;
        s->locked_roi_hflf_best = 0u;
        s->locked_roi_sml = 0u;
        s->locked_roi_luma = 0u;
        s->locked_lens_pos_valid = 0;
        s->had_active_run = 0;
        s->soft_direct_streak = 0;
        s->pdaf_consec_direct = 0;
        s->frozen_pdaf_moves = 0;
        if (s->pdaf_trust < 55) s->pdaf_trust = 55;
    }

    int32_t prev_lens_pos = s->last_lens_pos;
    int32_t lens_step_diff = cur_lens_pos - prev_lens_pos;
    if (lens_step_diff < 0) lens_step_diff = -lens_step_diff;
    if (continuous && lens_step_diff >= 3 && defocus != 0 &&
        defocus == s->last_defocus && raw_conf == s->last_raw_conf) {
        if (s->frozen_pdaf_moves < 100u) ++s->frozen_pdaf_moves;
    } else if (defocus != s->last_defocus || raw_conf != s->last_raw_conf || !continuous) {
        s->frozen_pdaf_moves = 0u;
    }
    s->last_fv = cur_fv;
    s->last_lens_pos = cur_lens_pos;
    s->last_inf_pos = inf_pos;
    s->last_near_pos = near_pos;
    if (roi_sharp && roi_sharp->valid) {
        s->last_roi_us = roi_sharp->timestamp_us;
        s->last_roi_hflf = roi_sharp->hf_lf_milli;
        s->last_roi_hflf_best = roi_sharp->hflf_best_milli > 0u
            ? roi_sharp->hflf_best_milli : roi_sharp->hf_lf_milli;
        s->last_roi_aniso = roi_sharp->anisotropy_milli >= 1000u
            ? roi_sharp->anisotropy_milli : 1000u;
        s->last_frame_motion = roi_sharp->frame_motion_milli;
        s->last_roi_sml = roi_sharp->norm_sml_milli;
        s->last_roi_luma = roi_sharp->mean_luma;
        s->last_roi_valid = 1;
        s->last_roi_hires = roi_sharp->high_res ? 1 : 0;
    } else if (roi_sharp && !roi_sharp->valid) {
        s->last_roi_valid = 0;
    }

    if (s->motion_blur_score >= 40u &&
        (afc_phase_contrast_drop_strong(s, now_us) || afc_phase_contrast_drop_mild(s, now_us))) {
        if (s->blur_contrast_streak < 1000u) ++s->blur_contrast_streak;
    } else {
        s->blur_contrast_streak = 0u;
    }

    /* Clear static PDAF bias memory immediately if passive contrast drops (subject moved!)
     * or 3D-Tracking shifted the AF box onto a new region, OR auto-refresh while the same
     * stationary scene remains optically sharp so holding half-press >2s never drifts. */
    if (afc_phase_contrast_drop_strong(s, now_us) || track_moving) {
        s->pdaf_bias_sign = 0;
        s->pdaf_bias_until_us = 0;
    } else if (s->pdaf_bias_sign != 0 && s->pdaf_bias_until_us != 0 &&
               now_us <= s->pdaf_bias_until_us && !afc_phase_contrast_drop_mild(s, now_us)) {
        s->pdaf_bias_until_us = now_us + 2000000ULL;
    }

    if (imu_moving || s->last_imu_level >= 1 || s->last_gmv_level >= 1 ||
        s->last_xy_pan_active) {
        s->last_pan_us = now_us;
    }
    int pan_recent = afc_phase_pan_recent(s, now_us);

    int32_t req_conf = t.pdaf_min_raw_conf + (is_multi_depth ? t.multi_depth_margin : 0);
    int clean_pdaf = (conf_level >= 2 && periodic_flag == 0 && raw_conf >= req_conf);
    if (clean_pdaf) {
        if (continuous) {
            if (s->pdaf_ready_streak < 1000u) ++s->pdaf_ready_streak;
        } else {
            s->pdaf_ready_streak = 1u;
        }
        s->low_conf_streak = 0u;
        if (s->good_conf_streak < 1000u) ++s->good_conf_streak;
        if (s->good_conf_streak >= 2u && s->roi_breathing_expanded) {
            s->roi_breathing_expanded = 0;
            ++s->roi_breathing_events;
        }
    } else {
        s->pdaf_ready_streak = 0u;
        s->good_conf_streak = 0u;
        if (s->low_conf_streak < 1000u) ++s->low_conf_streak;
        /* Rev 26: Never expand ROI while panning a locked foreground subject or at a multi-depth
         * boundary (expanding 0.08x0.10 -> 0.14x0.16 leaks onto a distant background!). */
        if (pan_recent && s->locked_lens_pos_valid) {
            if (s->roi_breathing_expanded) {
                s->roi_breathing_expanded = 0;
                ++s->roi_breathing_events;
            }
        } else if (s->low_conf_streak >= 4u && !is_multi_depth && !s->roi_breathing_expanded) {
            s->roi_breathing_expanded = 1;
            ++s->roi_breathing_events;
        }
    }

    /* Rev 16: Sliding-window + alpha-beta continuous Z-axis tracker on Z_meas = cur_lens_pos + defocus.
     * Robust to 1-frame PDAF quantization jitter, 100% immune to stationary bias (net_dz == 0),
     * instant disarm on 2 consecutive stopped frames, and 2-frame Lock-On coasting on brief dips. */
    int32_t abs_def_cur = defocus < 0 ? -defocus : defocus;
    if (abs_def_cur >= 2 && fdelta >= 0.05f) {
        double est_spf = (double)abs_def_cur / (double)fdelta;
        if (est_spf >= 0.5 && est_spf <= 2000.0) s->last_spf = est_spf;
    }
    double spf_eff = (s->last_spf >= 0.5 && s->last_spf <= 2000.0) ? s->last_spf : 8.0;
    double z_meas = (double)cur_lens_pos + (double)defocus;
    int z_bounds_ok = (inf_pos >= near_pos) ||
                      (z_meas >= (double)inf_pos - 20.0 && z_meas <= (double)near_pos + 20.0);
    if (clean_pdaf && z_bounds_ok) {
        s->z_coast_frames = 0;
        if (!s->z_trk_init || !continuous || now_us <= s->z_trk_us || (now_us - s->z_trk_us) > 180000ULL) {
            s->z_est_pos = z_meas;
            s->z_prev_meas = z_meas;
            s->z_vel_sps = 0.0;
            s->z_eff_vel_sps = 0.0;
            s->z_hist_pos[0] = z_meas;
            s->z_hist_us[0] = now_us;
            s->z_hist_len = 1u;
            s->z_hist_idx = 0u;
            s->z_stall_frames = 0u;
            s->z_adv_frames = 0u;
            s->z_vel_sign = 0;
            s->z_vel_streak = 0u;
            s->z_trk_init = 1;
            s->z_trk_us = now_us;
        } else {
            double dt_s = (double)(now_us - s->z_trk_us) * 1e-6;
            if (dt_s >= 0.008 && dt_s <= 0.180) {
                double raw_dz = z_meas - s->z_prev_meas;
                double z_pred = s->z_est_pos + s->z_vel_sps * dt_s;
                double resid = z_meas - z_pred;
                double abs_resid = resid < 0.0 ? -resid : resid;
                if (abs_resid > spf_eff * 18.0) {
                    /* Sudden target switch to a totally different distance (>18 f-deltas in 1 frame): re-center cleanly */
                    s->z_est_pos = z_meas;
                    s->z_vel_sps = 0.0;
                    s->z_eff_vel_sps = 0.0;
                    s->z_hist_pos[0] = z_meas;
                    s->z_hist_us[0] = now_us;
                    s->z_hist_len = 1u;
                    s->z_hist_idx = 0u;
                    s->z_stall_frames = 0u;
                    s->z_adv_frames = 0u;
                    s->z_vel_sign = 0;
                    s->z_vel_streak = 0u;
                } else {
                    s->z_est_pos = z_pred + 0.48 * resid;
                    s->z_vel_sps = s->z_vel_sps + (0.24 / dt_s) * resid;
                    double max_v = spf_eff * 120.0;
                    if (s->z_vel_sps > max_v) s->z_vel_sps = max_v;
                    if (s->z_vel_sps < -max_v) s->z_vel_sps = -max_v;

                    s->z_hist_idx = (s->z_hist_idx + 1u) % 6u;
                    s->z_hist_pos[s->z_hist_idx] = z_meas;
                    s->z_hist_us[s->z_hist_idx] = now_us;
                    if (s->z_hist_len < 6u) ++s->z_hist_len;

                    /* Evaluate net displacement over sliding window of up to 4 frames (~67 ms) */
                    unsigned span = s->z_hist_len >= 5u ? 4u : (s->z_hist_len > 1u ? s->z_hist_len - 1u : 0u);
                    double win_vel_sps = 0.0;
                    double net_dz = 0.0;
                    double net_dt = 0.0;
                    if (span >= 3u) {
                        unsigned old_idx = (s->z_hist_idx + 6u - span) % 6u;
                        net_dz = z_meas - s->z_hist_pos[old_idx];
                        if (now_us > s->z_hist_us[old_idx]) {
                            net_dt = (double)(now_us - s->z_hist_us[old_idx]) * 1e-6;
                            if (net_dt >= 0.030) win_vel_sps = net_dz / net_dt;
                        }
                    }

                    double abs_net_dz = net_dz < 0.0 ? -net_dz : net_dz;
                    double abs_wv = win_vel_sps < 0.0 ? -win_vel_sps : win_vel_sps;
                    double abs_kv = s->z_vel_sps < 0.0 ? -s->z_vel_sps : s->z_vel_sps;
                    int ws = (win_vel_sps > 0.0) ? 1 : ((win_vel_sps < 0.0) ? -1 : 0);
                    int ks = (s->z_vel_sps > 0.0) ? 1 : ((s->z_vel_sps < 0.0) ? -1 : 0);

                    /* Track advancing vs stalled frames: require >= 2 advancing frames to rule out
                     * a 1-frame step jump; tolerate 1 flat quantization frame; disarm on 2 stopped frames! */
                    int advancing = (ks != 0) && ((ks > 0 && raw_dz >= 1.0) || (ks < 0 && raw_dz <= -1.0));
                    int sharp_rev = (ws != 0) && ((ws > 0 && raw_dz <= -spf_eff * 0.8) ||
                                                  (ws < 0 && raw_dz >= spf_eff * 0.8));
                    if (advancing) {
                        s->z_stall_frames = 0u;
                        if (s->z_adv_frames < 100u) ++s->z_adv_frames;
                    } else if (sharp_rev) {
                        s->z_stall_frames = 2u;
                        s->z_adv_frames = 0u;
                    } else {
                        if (s->z_stall_frames < 10u) ++s->z_stall_frames;
                        if (s->z_stall_frames >= 2u) s->z_adv_frames = 0u;
                    }

                    int xy_scale_agrees = ((ws > 0 && s->last_xy_scale_rate_milli >= 120) ||
                                           (ws < 0 && s->last_xy_scale_rate_milli <= -120));
                    double req_net_fd = xy_scale_agrees ? 1.1 : 1.4;
                    double req_wv_fd  = xy_scale_agrees ? 2.2 : 2.8;
                    if (span >= 3u && net_dt >= 0.030 && ws != 0 && ws == ks &&
                        s->z_adv_frames >= 2u &&
                        abs_net_dz >= spf_eff * req_net_fd && (abs_wv / spf_eff) >= req_wv_fd &&
                        (abs_kv / spf_eff) >= 2.0 && s->z_stall_frames < 2u) {
                        s->z_eff_vel_sps = 0.55 * s->z_vel_sps + 0.45 * win_vel_sps;
                        if (ws == s->z_vel_sign) {
                            if (s->z_vel_streak < 1000u) ++s->z_vel_streak;
                        } else {
                            s->z_vel_sign = ws;
                            s->z_vel_streak = 2u; /* Already validated across >= 3-frame window! */
                        }
                    } else if (s->z_stall_frames >= 2u || ws != ks || abs_net_dz < spf_eff * 1.0) {
                        s->z_vel_sps *= 0.50;
                        s->z_eff_vel_sps = 0.0;
                        s->z_vel_sign = 0;
                        s->z_vel_streak = 0u;
                    }
                }
                s->z_prev_meas = z_meas;
                s->z_trk_us = now_us;
            }
        }
    } else {
        /* Nikon Lock-On style brief coasting (up to 2 frames on periodic texture / conf dip) */
        if (s->z_coast_frames < 10u) ++s->z_coast_frames;
        s->z_vel_sps *= 0.82;
        s->z_eff_vel_sps *= 0.82;
        if (s->z_coast_frames > 2u) {
            s->z_vel_streak = 0u;
            s->z_vel_sign = 0;
            s->z_eff_vel_sps = 0.0;
        }
    }

    int biased_dir = afc_phase_bias_active(s, now_us) && sign != 0 &&
                     sign == s->pdaf_bias_sign && fdelta < (s->pdaf_bias_fdelta * 1.45f);
    int urgent_conf_ok = !biased_dir &&
                         ((conf_level >= 3) ||
                          (conf_level >= 2 && periodic_flag == 0 && raw_conf >= t.pdaf_urgent_raw_conf));

    if (conf_level < 2 || sign == 0 || fdelta < t.deadband_fdelta || biased_dir) {
        s->same_sign_streak = 0;
        s->urgent_streak = 0;
    } else if (continuous && sign == s->last_sign) {
        if (s->same_sign_streak < 1000u) ++s->same_sign_streak;
        if (urgent_conf_ok && fdelta >= t.urgent_fdelta) {
            if (s->urgent_streak < 1000u) ++s->urgent_streak;
        } else {
            s->urgent_streak = 0;
        }
    } else {
        s->same_sign_streak = 1;
        s->urgent_streak = (urgent_conf_ok && fdelta >= t.urgent_fdelta) ? 1u : 0u;
    }

    int roi_ok = afc_phase_roi_fresh(s, now_us);

    if (haf_idle) {
        s->peak_streak = 0;
        s->retarget_count_in_run = 0;
        /* Capture initial stationary sharp baseline only when PDAF confirms already in focus */
        if (!s->had_active_run && conf_level >= 2 && fdelta < t.deadband_fdelta) {
            if (s->locked_fv == 0ULL && cur_fv >= 20ULL) s->locked_fv = cur_fv;
            if (roi_ok && s->locked_roi_hflf == 0u && s->last_roi_hflf >= 30u && s->motion_blur_score < 45u) {
                s->locked_roi_hflf = s->last_roi_hflf;
                s->locked_roi_hflf_best = s->last_roi_hflf_best;
                s->locked_roi_sml = s->last_roi_sml;
                s->locked_roi_luma = s->last_roi_luma;
            }
            if (!s->locked_lens_pos_valid && (s->locked_fv >= 20ULL || s->locked_roi_hflf >= 30u)) {
                s->locked_lens_pos = cur_lens_pos;
                s->locked_lens_pos_valid = 1;
            }
        }
        if (s->had_active_run) {
            if (s->idle_frames_since_run < 1000u) ++s->idle_frames_since_run;
            if (track_moving && s->idle_frames_since_run <= 3u) {
                s->run_had_track_move = 1;
            }
            /* Rev 13+14: Grade focus outcome on 3rd settled idle frame (~50 ms after motor stop)
             * with motion-blur soft-downweighting so transient motion smear does not falsely
             * nuke pdaf_trust or launch a 217ms CDAF sweep during active pursuit! */
            if (s->idle_frames_since_run == 3u) {
                if (s->last_run_promoted_pdaf) {
                    int32_t moved_steps = cur_lens_pos - s->pre_run_lens_pos;
                    if (moved_steps < 0) moved_steps = -moved_steps;
                    int roi_eval = roi_ok && s->last_roi_hires && s->pre_run_roi_hflf >= 30u;
                    int roi_still_sharp = (roi_eval && s->last_roi_hflf * 100u >= s->pre_run_roi_hflf * 90u);
                    int blur_active = (s->motion_blur_score >= 30u);
                    int scene_moving = (pan_recent || s->run_had_track_move || track_moving || imu_moving ||
                                        s->last_imu_level >= 1 || s->last_gmv_level >= 1 ||
                                        s->last_frame_motion >= 35u);
                    int tracked_pan_ok = (s->run_had_track_move &&
                                          fdelta < (t.deadband_fdelta * 1.50f) &&
                                          conf_level >= 2 &&
                                          (s->pre_run_fv < 15ULL || cur_fv * 100ULL >= s->pre_run_fv * 55ULL));
                    /* Rev 22: During panning or subject motion, raw ISP FV can drop sharply when the
                     * AF box crosses onto a smoother texture even though focus is spot-on. When clean
                     * PDAF confirms focus is within 1.65x deadband during motion, treat as a valid
                     * pan/re-target and re-anchor locked baselines instead of firing a +/-157-step CDAF scan! */
                    int pan_or_motion_ok = (scene_moving && clean_pdaf &&
                                            fdelta < (t.deadband_fdelta * 1.65f));
                    /* Rev 16: During active monotonic Z-pursuit (approaching/receding), the subject
                     * moves across the 50ms settle window — don't falsely fire a 217ms CDAF sweep
                     * while clean PDAF pursuit is actively tracking in the same direction! */
                    int z_pursuit_ok = (s->z_trk_init && s->z_vel_streak >= 2u &&
                                        s->z_stall_frames < 2u &&
                                        s->z_vel_sign != 0 && sign == s->z_vel_sign &&
                                        clean_pdaf &&
                                        (s->pre_run_fv < 15ULL || cur_fv * 100ULL >= s->pre_run_fv * 55ULL));
                    int pursuit_ok = tracked_pan_ok || z_pursuit_ok || pan_or_motion_ok;
                    int pdaf_locked_sharp = (clean_pdaf && raw_conf >= 25 && fdelta < t.deadband_fdelta &&
                                             !(s->pre_run_fv >= 15ULL && cur_fv > 0ULL &&
                                               cur_fv * 100ULL < s->pre_run_fv * 60ULL));
                    int fv_dropped = (!pursuit_ok && !roi_still_sharp && !pdaf_locked_sharp && moved_steps >= 6 &&
                                      s->pre_run_fv >= 15ULL && cur_fv > 0ULL &&
                                      cur_fv * 100ULL < s->pre_run_fv * (moved_steps >= 10 ? 86ULL : 82ULL));
                    int roi_dropped = (!pursuit_ok && !pdaf_locked_sharp && roi_eval && moved_steps >= 6 &&
                                       s->last_roi_hflf * 100u < s->pre_run_roi_hflf * 84u);
                    int fv_cum_dropped = (!pursuit_ok && !roi_still_sharp && !pdaf_locked_sharp && s->locked_fv >= 20ULL &&
                                          moved_steps >= 6 && cur_fv > 0ULL && cur_fv < s->pre_run_fv &&
                                          cur_fv * 100ULL < s->locked_fv * 82ULL);
                    /* Rev 20+22: Anchor-based cumulative drift & frozen-PDAF guard.
                     * Strictly scoped to stationary scenes (!pursuit_ok && !scene_moving) so active
                     * tracking/panning/Z-pursuit never triggers a false CDAF backtrack sweep. */
                    int32_t cum_drift = s->locked_lens_pos_valid ? (cur_lens_pos - s->locked_lens_pos) : 0;
                    if (cum_drift < 0) cum_drift = -cum_drift;
                    int anchor_roi_soft = (roi_eval && s->locked_roi_hflf >= 30u &&
                                           s->last_roi_hflf * 100u < s->locked_roi_hflf * 84u);
                    int anchor_fv_soft  = (s->locked_fv >= 20ULL && cur_fv > 0ULL &&
                                           cur_fv * 100ULL < s->locked_fv * 84ULL);
                    int cum_drift_soft = (!pursuit_ok && !scene_moving && !roi_still_sharp && !blur_active &&
                                          s->locked_lens_pos_valid && cum_drift >= 6 &&
                                          (anchor_roi_soft || anchor_fv_soft));
                    int frozen_pdaf_walk = (s->frozen_pdaf_moves >= 2u && moved_steps >= 3);
                    /* Rev 26: Under active motion blur or panning (e.g. 1/100s low-light shake),
                     * do NOT falsely arm cdaf_verify_needed on a contrast drop unless clean PDAF
                     * itself confirms large residual defocus (>= 3.0 f-deltas). */
                    if ((blur_active || pan_recent) && (fv_dropped || roi_dropped || fv_cum_dropped)) {
                        int deep_roi_blur = roi_eval &&
                            (s->last_roi_hflf * 100u < s->pre_run_roi_hflf * 55u) &&
                            (s->pre_run_roi_hflf_best < 30u ||
                             s->last_roi_hflf_best * 100u < s->pre_run_roi_hflf_best * 58u);
                        int deep_fv_blur = (s->pre_run_fv >= 15ULL && cur_fv > 0ULL &&
                                            cur_fv * 100ULL < s->pre_run_fv * 50ULL);
                        int pdaf_still_far = (clean_pdaf && fdelta >= 3.0f);
                        if (!(deep_roi_blur && deep_fv_blur && !pan_recent) && !pdaf_still_far) {
                            fv_dropped = 0;
                            roi_dropped = 0;
                            fv_cum_dropped = 0;
                            ++s->contrast_blur_downweighted;
                        }
                    }
                    int fv_improved = (s->pre_run_fv >= 15ULL && cur_fv * 100ULL >= s->pre_run_fv * 102ULL) ||
                                      (roi_eval && s->last_roi_hflf * 100u >= s->pre_run_roi_hflf * 104u);
                    int fv_held_in_focus = (s->pre_run_fv >= 15ULL && cur_fv * 100ULL >= s->pre_run_fv * 95ULL &&
                                            fdelta < (t.deadband_fdelta * 1.40f));
                    if (fv_dropped || roi_dropped || fv_cum_dropped || cum_drift_soft || frozen_pdaf_walk) {
                        /* PDAF direct jump made THIS SAME SCENE noticeably softer (or drifted from anchor)!
                         * Request 1-shot CDAF rescue (with 380ms TTL) and disarm runaway pursuit. */
                        s->pdaf_trust -= 20;
                        if (s->pdaf_trust < 25) s->pdaf_trust = 25;
                        s->cdaf_verify_needed = 1;
                        s->cdaf_verify_set_us = now_us;
                        s->soft_direct_streak = 0;
                        s->pdaf_consec_direct = 0;
                        if (cum_drift_soft || frozen_pdaf_walk) {
                            s->z_vel_streak = 0u;
                            s->z_vel_sign = 0;
                            s->z_eff_vel_sps = 0.0;
                            s->last_direct_promo_us = 0;
                            if (sign != 0) {
                                s->pdaf_bias_sign = sign;
                                s->pdaf_bias_fdelta = (fdelta > 2.0f ? fdelta : 2.0f) + 0.5f;
                                s->pdaf_bias_until_us = now_us + 2000000ULL;
                            }
                        }
                        ++s->pdaf_fv_rejects;
                    } else if (fv_improved) {
                        /* Passive sharpness confirms PDAF 1-step jump nailed sharpness! */
                        s->pdaf_trust += 10;
                        if (s->pdaf_trust > 100) s->pdaf_trust = 100;
                        s->soft_direct_streak = 0;
                        if (!blur_active) {
                            if (cur_fv > 0ULL) s->locked_fv = cur_fv;
                            if (roi_ok && s->last_roi_hflf >= 30u) {
                                s->locked_roi_hflf = s->last_roi_hflf;
                                s->locked_roi_hflf_best = s->last_roi_hflf_best;
                                s->locked_roi_sml = s->last_roi_sml;
                                s->locked_roi_luma = s->last_roi_luma;
                            }
                            s->locked_lens_pos = cur_lens_pos;
                            s->locked_lens_pos_valid = 1;
                        }
                        ++s->pdaf_fv_passes;
                    } else if (fv_held_in_focus || tracked_pan_ok || pan_or_motion_ok) {
                        s->pdaf_trust += 10;
                        if (s->pdaf_trust > 100) s->pdaf_trust = 100;
                        s->soft_direct_streak = 0;
                        if (!blur_active) {
                            if (tracked_pan_ok || pan_or_motion_ok) {
                                if (cur_fv > 0ULL) s->locked_fv = cur_fv;
                                if (roi_ok && s->last_roi_hflf >= 30u) {
                                    s->locked_roi_hflf = s->last_roi_hflf;
                                    s->locked_roi_hflf_best = s->last_roi_hflf_best;
                                    s->locked_roi_sml = s->last_roi_sml;
                                    s->locked_roi_luma = s->last_roi_luma;
                                }
                                s->locked_lens_pos = cur_lens_pos;
                                s->locked_lens_pos_valid = 1;
                            } else {
                                if (cur_fv > s->locked_fv || s->locked_fv == 0ULL) {
                                    s->locked_fv = cur_fv;
                                    s->locked_lens_pos = cur_lens_pos;
                                    s->locked_lens_pos_valid = 1;
                                }
                                if (roi_ok && s->last_roi_hflf >= 30u &&
                                    (s->locked_roi_hflf == 0u || s->last_roi_hflf > s->locked_roi_hflf)) {
                                    s->locked_roi_hflf = s->last_roi_hflf;
                                    s->locked_roi_hflf_best = s->last_roi_hflf_best;
                                    s->locked_roi_sml = s->last_roi_sml;
                                    s->locked_roi_luma = s->last_roi_luma;
                                    s->locked_lens_pos = cur_lens_pos;
                                    s->locked_lens_pos_valid = 1;
                                }
                            }
                        }
                        ++s->pdaf_fv_passes;
                    } else {
                        /* Mediocre / mildly softer jump (84..95%): NEVER ratchet locked baselines down! */
                        if (!blur_active) {
                            if (s->locked_fv == 0ULL && cur_fv > 0ULL) s->locked_fv = cur_fv;
                            if (roi_ok && s->locked_roi_hflf == 0u && s->last_roi_hflf >= 30u) {
                                s->locked_roi_hflf = s->last_roi_hflf;
                                s->locked_roi_hflf_best = s->last_roi_hflf_best;
                                s->locked_roi_sml = s->last_roi_sml;
                                s->locked_roi_luma = s->last_roi_luma;
                            }
                            if (moved_steps >= 4 && s->pre_run_fv >= 15ULL && cur_fv > 0ULL &&
                                cur_fv * 100ULL < s->pre_run_fv * 95ULL) {
                                ++s->soft_direct_streak;
                                if (s->soft_direct_streak >= 2u) {
                                    s->soft_direct_streak = 0;
                                    s->cdaf_verify_needed = 1;
                                    s->cdaf_verify_set_us = now_us;
                                    s->pdaf_consec_direct = 0;
                                    ++s->pdaf_fv_rejects;
                                }
                            }
                        }
                    }
                } else {
                    /* CDAF fallback completed a verified sharp optical peak! */
                    if (cur_fv > 0ULL) s->locked_fv = cur_fv;
                    if (roi_ok && s->last_roi_hflf >= 30u) {
                        s->locked_roi_hflf = s->last_roi_hflf;
                        s->locked_roi_hflf_best = s->last_roi_hflf_best;
                        s->locked_roi_sml = s->last_roi_sml;
                        s->locked_roi_luma = s->last_roi_luma;
                    }
                    s->locked_lens_pos = cur_lens_pos;
                    s->locked_lens_pos_valid = 1;
                    s->cdaf_verify_needed = 0;
                    s->cdaf_verify_set_us = 0;
                    s->soft_direct_streak = 0;
                    s->pdaf_consec_direct = 0;
                    if (s->pdaf_trust < 55) s->pdaf_trust = 55;
                    /* Record static PDAF bias at sharp CDAF peak */
                    if (conf_level >= 2 && sign != 0 && fdelta >= (t.deadband_fdelta * 0.90f)) {
                        s->pdaf_bias_sign = sign;
                        s->pdaf_bias_fdelta = fdelta;
                        s->pdaf_bias_until_us = now_us + 2000000ULL;
                    } else {
                        s->pdaf_bias_sign = 0;
                        s->pdaf_bias_until_us = 0;
                    }
                }
            }
        }
        if (s->last_direct_promo_us != 0 && now_us >= s->last_direct_promo_us &&
            (now_us - s->last_direct_promo_us) > 950000ULL) {
            s->pdaf_osc_count = 0;
            s->last_run_promoted_pdaf = 0;
        }
    } else if (s->prev_haf_idle) {
        /* Fresh AF-C run just started */
        s->had_active_run = 1;
        s->idle_frames_since_run = 0;
        s->retarget_count_in_run = 0;
        s->pre_run_fv = cur_fv;
        s->pre_run_roi_hflf = roi_ok ? s->last_roi_hflf : 0u;
        s->pre_run_roi_hflf_best = roi_ok ? s->last_roi_hflf_best : 0u;
        s->pre_run_roi_sml  = roi_ok ? s->last_roi_sml  : 0u;
        s->pre_run_roi_luma = roi_ok ? s->last_roi_luma : 0u;
        s->pre_run_lens_pos = cur_lens_pos;
        s->run_had_track_move = track_moving ? 1 : 0;
        s->last_run_promoted_pdaf = 0;
    } else if (track_moving) {
        s->run_had_track_move = 1;
    }
    s->prev_haf_idle = haf_idle ? 1 : 0;

    s->last_pdaf_us = now_us;
    s->last_defocus = defocus;
    s->last_raw_conf = raw_conf;
    s->last_periodic = periodic_flag;
    s->last_multi_depth = is_multi_depth;
    s->last_conf_level = conf_level;
    s->last_fdelta = fdelta;
    s->last_sign = sign;
    s->last_imu_moving = imu_moving ? 1 : 0;

    /* Rev 23: Authoritative 5-state AF machine (ACQUIRE / LOCKED / PURSUIT / COAST / RESCUE) */
    int z_pursuit_active = (s->z_trk_init && s->z_vel_streak >= 2u &&
                            s->z_stall_frames < 2u && s->z_vel_sign != 0);
    int recent_switch = (s->last_target_switch_us != 0 && now_us >= s->last_target_switch_us &&
                         (now_us - s->last_target_switch_us) <= 300000ULL);
    int cdaf_rescue_now = (s->cdaf_verify_needed && s->cdaf_verify_set_us != 0 &&
                           now_us >= s->cdaf_verify_set_us &&
                           (now_us - s->cdaf_verify_set_us) <= 1500000ULL);
    if (cdaf_rescue_now || (!clean_pdaf && s->low_conf_streak >= 3u)) {
        s->af_state = X2D_AF_STATE_RESCUE;
    } else if (!clean_pdaf && s->z_coast_frames > 0u && s->z_coast_frames <= 2u &&
               (s->af_state == X2D_AF_STATE_PURSUIT || s->af_state == X2D_AF_STATE_COAST)) {
        s->af_state = X2D_AF_STATE_COAST;
    } else if (!s->had_active_run || recent_switch || (!haf_idle && fdelta >= t.urgent_fdelta)) {
        s->af_state = X2D_AF_STATE_ACQUIRE;
    } else if (z_pursuit_active || track_moving || s->last_xy_pan_active ||
               (s->last_xy_scale_rate_milli >= 120 || s->last_xy_scale_rate_milli <= -120)) {
        s->af_state = X2D_AF_STATE_PURSUIT;
    } else if (haf_idle && clean_pdaf && fdelta < t.deadband_fdelta) {
        s->af_state = X2D_AF_STATE_LOCKED;
    } else if (!haf_idle) {
        s->af_state = (s->af_state == X2D_AF_STATE_PURSUIT)
                          ? X2D_AF_STATE_PURSUIT
                          : X2D_AF_STATE_ACQUIRE;
    } else {
        s->af_state = X2D_AF_STATE_LOCKED;
    }
}

/* Rev 23: Ingest XY 3D-Tracking & YOLO state snapshot into Z-axis state machine */
static inline void afc_phase_on_xy_state(struct AfcPhaseState *s,
                                         const struct X2dAfXyState *xy,
                                         uint64_t now_us) {
    if (!s) return;
    if (!xy || xy->ts_us == 0 || (now_us > xy->ts_us && (now_us - xy->ts_us) > 250000ULL)) {
        s->last_xy_scale_rate_milli = 0;
        s->last_xy_pan_active = 0;
        return;
    }
    s->last_xy_scale_rate_milli = xy->box_scale_rate_milli;
    s->last_xy_pan_active = xy->pan_active ? 1 : 0;
    if (xy->pan_active) {
        s->last_pan_us = now_us;
    }
    if (xy->target_switch_us != 0 && xy->target_switch_us != s->last_target_switch_us) {
        s->last_target_switch_us = xy->target_switch_us;
        s->pdaf_bias_sign = 0;
        s->pdaf_bias_until_us = 0;
        s->cdaf_verify_needed = 0;
        s->cdaf_verify_set_us = 0;
        s->locked_fv = 0;
        s->locked_roi_hflf = 0;
        s->locked_roi_hflf_best = 0;
        s->locked_roi_sml = 0;
        s->locked_roi_luma = 0;
        s->locked_lens_pos_valid = 0;
        s->frozen_pdaf_moves = 0;
        s->soft_direct_streak = 0;
        s->z_trk_init = 0;
        s->z_vel_streak = 0;
        s->z_vel_sign = 0;
        s->z_eff_vel_sps = 0.0;
        s->z_vel_sps = 0.0;
        s->z_hist_len = 0;
        s->af_state = X2D_AF_STATE_ACQUIRE;
        ++s->target_switch_resets;
    }
}

/* Rev 23: Publish Z-axis state snapshot for 3D-Tracking (defocus freeze) & Settle (1-frame fast) */
static inline void afc_phase_build_z_state(const struct AfcPhaseState *s,
                                           uint32_t dfd_sigma2_milli,
                                           uint64_t now_us,
                                           int haf_idle,
                                           struct X2dAfZState *out) {
    if (!out) return;
    out->ts_us = now_us;
    out->cmd_ts_us = s ? s->last_cmd_ts_us : 0ULL;
    out->af_state = s ? s->af_state : (uint32_t)X2D_AF_STATE_IDLE;
    out->lens_pos = s ? s->last_lens_pos : 0;
    out->target_pos = s ? s->last_cmd_target_pos : 0;
    float fd = (s && s->last_fdelta > 0.0f) ? s->last_fdelta : 0.0f;
    out->defocus_milli_fd = (int32_t)(fd * 1000.0f + 0.5f);
    out->dfd_sigma2_milli = dfd_sigma2_milli;
    int recent_cmd = (s && s->last_cmd_ts_us != 0 && now_us >= s->last_cmd_ts_us &&
                      (now_us - s->last_cmd_ts_us) <= 55000ULL);
    int32_t rem = s ? (s->last_cmd_target_pos - s->last_lens_pos) : 0;
    if (rem < 0) rem = -rem;
    int large_move = (recent_cmd && rem >= 20);
    out->lens_moving = (uint8_t)((!haf_idle || (recent_cmd && rem >= 10)) ? 1u : 0u);
    int high_defocus = (s && s->last_conf_level >= 2u && fd >= 3.0f);
    int high_blur = (dfd_sigma2_milli >= 3000u);
    int cdaf_sweeping = (s && afc_phase_cdaf_verify_active(s, now_us));
    /* Rev 26: Freeze 3D-Track template ONLY during genuine large motor jumps, heavy defocus (>=3.0 fd),
     * high optical blur, or active CDAF rescue sweep — NOT on mere low-light low_conf_streak >= 3
     * while the lens is stationary at focus (fixes 81% over-freezing during low-light panning)! */
    out->defocus_freeze_tpl = (uint8_t)((large_move || high_defocus || high_blur || cdaf_sweeping) ? 1u : 0u);
    out->pdaf_healthy = (uint8_t)((s && s->last_conf_level >= 2u && s->last_periodic == 0 && s->last_raw_conf >= 15) ? 1u : 0u);
    out->settle_fast = (uint8_t)((s && (s->af_state == X2D_AF_STATE_ACQUIRE ||
                                        s->af_state == X2D_AF_STATE_PURSUIT ||
                                        s->af_state == X2D_AF_STATE_COAST)) ? 1u : 0u);
}

static inline int afc_phase_filter_score(struct AfcPhaseState *s, int mode, int alg,
                                         int original_score, uint64_t now_us,
                                         uint32_t elapsed_since_done_ms,
                                         int track_moving) {
    if (!s) return original_score;
    struct AfcPhaseTuning t = afc_phase_tuning(mode);
    int fresh = afc_phase_fresh(s, now_us);
    int contrast_mild = afc_phase_contrast_drop_mild(s, now_us);
    int contrast_strong = afc_phase_contrast_drop_strong(s, now_us);
    int contrast_sharp = afc_phase_contrast_sharp(s, now_us);
    int cdaf_rescue = afc_phase_cdaf_verify_active(s, now_us);
    int32_t req_conf = t.pdaf_min_raw_conf + (s->last_multi_depth ? t.multi_depth_margin : 0);
    int clean_snr = (fresh && s->last_conf_level >= 2 && s->last_periodic == 0 && s->last_raw_conf >= req_conf);
    int biased_dir = afc_phase_bias_active(s, now_us) && s->last_sign != 0 &&
                     s->last_sign == s->pdaf_bias_sign &&
                     s->last_fdelta < (s->pdaf_bias_fdelta * 1.45f);
    int at_endstop = 0;
    if (s->last_inf_pos < s->last_near_pos) {
        if ((s->last_sign < 0 && s->last_lens_pos <= s->last_inf_pos + 2) ||
            (s->last_sign > 0 && s->last_lens_pos >= s->last_near_pos - 2)) {
            at_endstop = 1;
        }
    }
    int pdaf_can_rescue = (clean_snr && !biased_dir && !at_endstop &&
                           s->last_fdelta >= t.deadband_fdelta);
    /* Rev 22: When clean PDAF confirms the subject is ALREADY in focus (< 1.5x deadband),
     * a raw FV drop during panning/tracking is a texture change, NOT defocus — never fire CDAF! */
    int pdaf_confirms_in_focus = (clean_snr && !biased_dir &&
                                  s->last_fdelta < (t.deadband_fdelta * 1.50f));

    /* Rev 11+22: Stock CDAF (alg == 0) is COMPLETELY MUTED by default!
     * It is ONLY unmuted as a 1-shot fallback when:
     *   (a) cdaf_rescue is active (a PDAF jump softened the image or oscillated while soft), OR
     *   (b) passive contrast genuinely dropped (strong drop, or mild drop with stock CDAF positive)
     *       AND PDAF neither can rescue nor confirms already in focus. */
    if (alg == 0) {
        if (cdaf_rescue) {
            return (original_score > 0 && original_score < 5) ? 5 : (original_score <= 0 ? 5 : original_score);
        }
        if ((contrast_strong || (contrast_mild && original_score > 0)) &&
            !pdaf_can_rescue && !pdaf_confirms_in_focus) {
            /* Rev 16 Lock-On coasting: during active Z-pursuit, tolerate 1-2 frames of brief
             * periodic texture / low-conf dip without launching a 250ms CDAF sweep (unless
             * optical sharpness catastrophically collapsed <50% on both axes). */
            if (s->z_trk_init && s->z_vel_streak >= 2u && s->z_coast_frames >= 1u &&
                s->z_coast_frames <= 2u && !afc_phase_contrast_collapsed_severe(s, now_us)) {
                return 0;
            }
            /* Rev 26: During active camera pan or motion blur (e.g. 1/100s low-light shake/pan),
             * mute stock CDAF sweeps unless BOTH axes suffer severe prolonged collapse (>=8 frames). */
            if ((s->last_xy_pan_active || s->motion_blur_score >= 30u) &&
                (!afc_phase_contrast_collapsed_severe(s, now_us) || s->blur_contrast_streak < 8u)) {
                ++s->contrast_blur_downweighted;
                return 0;
            }
            if (contrast_strong) return (original_score < 5) ? 5 : original_score;
            return original_score;
        }
        /* Image is sharp OR PDAF is healthy and ready to rescue in 1 step -> mute stock CDAF completely! */
        if (original_score > 0) ++s->suppressed_static_cdaf;
        return 0;
    }

    if (alg == 1) {
        /* During 1-shot CDAF rescue, don't fight CDAF */
        if (cdaf_rescue) return 0;

        if (!fresh || s->last_conf_level < 2) {
            if (original_score > 0) {
                ++s->suppressed_low_info;
                return 0;
            }
            return original_score;
        }
        if (biased_dir) {
            if (original_score > 0) ++s->suppressed_pdaf_bias;
            return 0;
        }
        if (at_endstop) {
            return 0;
        }

        int hot = afc_phase_hot_tracking(s, now_us);
        int z_pursuit = afc_phase_z_pursuit(s, now_us);
        int reversing = (s->last_direct_sign != 0 && s->last_sign == -s->last_direct_sign &&
                         s->last_direct_promo_us != 0 && now_us >= s->last_direct_promo_us &&
                         (now_us - s->last_direct_promo_us) <= 750000ULL);
        uint32_t fast_hold = t.pdaf_followup_ms < 22u ? 22u : t.pdaf_followup_ms;
        /* Require >= 90 ms settle before reversing direction so post-lock noise cannot ping-pong */
        if (reversing && fast_hold < 90u) fast_hold = 90u;
        int crisp_snr = (s->last_raw_conf >= t.pdaf_urgent_raw_conf);

        /* Rev 21 Unified Final-Lock Anti-Micro-Twitch Gate:
         * Once locked, tiny opposite-direction PDAF jitter (< 2.40 F-delta or < 10 steps)
         * within 750ms is suppressed completely (0 motor steps) unless full-sensor ISP contrast dropped! */
        if (reversing && !contrast_strong) {
            const float rev_floor = 2.40f;
            int32_t abs_rev_def = s->last_defocus < 0 ? -s->last_defocus : s->last_defocus;
            if (s->last_fdelta < rev_floor || abs_rev_def < 10) {
                ++s->suppressed_contrast_hold;
                return 0;
            }
        }

        /* Priority 1: Passive contrast strongly dropped & PDAF is healthy -> 1-step PDAF rescue FIRST!
         * Require 2-frame consistency unless SNR is crisp (>= pdaf_urgent_raw_conf) or Z-pursuit active. */
        if (contrast_strong && clean_snr && s->last_fdelta >= t.deadband_fdelta &&
            (crisp_snr || z_pursuit || s->same_sign_streak >= 2u)) {
            if (elapsed_since_done_ms >= fast_hold) {
                if (original_score < 12) ++s->pdaf_indep_triggers;
                return 12;
            }
            return 6;
        }

        /* Priority 2: Stationary & Passive Contrast Razor-Sharp Hold Gate + Quiet Micro-Step Floor!
         * Rev 15: Sustained Z-axis approach/recede (z_pursuit) immediately breaks sharp_hold even when
         * lateral 2D position doesn't move (walking straight forward/backward!). Stationary subjects
         * (even with static bias) have dZ/dt == 0 -> z_pursuit == 0 -> 100% silent lock preserved! */
        int32_t abs_last_def = s->last_defocus < 0 ? -s->last_defocus : s->last_defocus;
        int sharp_hold_active = (contrast_sharp && !hot && !z_pursuit);
        float eff_deadband = t.deadband_fdelta;
        if (sharp_hold_active) {
            eff_deadband = track_moving ? (t.sharp_hold_fdelta * 0.85f) : t.sharp_hold_fdelta;
        }
        int32_t min_motor_steps = sharp_hold_active ? 8 : 5;
        if (s->last_fdelta < eff_deadband || abs_last_def < min_motor_steps) {
            if (sharp_hold_active && s->last_fdelta >= t.deadband_fdelta) {
                ++s->suppressed_contrast_hold;
            } else if (original_score > 0) {
                ++s->suppressed_deadband;
            }
            return 0;
        }

        unsigned confirm = sharp_hold_active ? t.sharp_confirm_frames : t.confirm_frames;
        if (reversing && !contrast_strong) {
            if (confirm < 3u) confirm = 3u;
        } else if (hot || z_pursuit) {
            confirm = crisp_snr ? 1u : 2u;
        } else if (track_moving && !sharp_hold_active) {
            confirm = 2u;
        }

        /* Fast-lane (+12): urgent crisp defocus, hot-state continuous tracking, sustained Z-pursuit
         * (walking forward/backward!), or tracked lateral motion with real defocus.
         * Rev 26+27: During panning on a locked foreground subject, hold sudden background cliffs
         * (1-frame jump without matching z_pursuit/box_scale_rate) for 4 frames, while letting
         * verified continuous monotonic depth motion (true_z_motion) push with zero delay! */
        int pan_recent_p = afc_phase_pan_recent(s, now_us);
        int true_z_motion = afc_phase_true_depth_motion(s, s->last_sign, s->last_fdelta,
                                                        s->last_multi_depth, now_us);
        int bg_jump_hold = (!true_z_motion && pan_recent_p && s->locked_lens_pos_valid &&
                            (s->last_fdelta >= 8.0f || s->last_multi_depth != 0));
        const unsigned urgent_req = bg_jump_hold ? 4u : 2u;
        if (bg_jump_hold && confirm < 4u) confirm = 4u;
        int z_fast = ((z_pursuit || true_z_motion) && s->same_sign_streak >= confirm);
        if (clean_snr && elapsed_since_done_ms >= fast_hold &&
            ((s->urgent_streak >= urgent_req) ||
             (hot && s->same_sign_streak >= confirm) ||
             z_fast ||
             (track_moving && !sharp_hold_active && !bg_jump_hold &&
              s->same_sign_streak >= confirm && crisp_snr))) {
            if (z_fast) ++s->z_pursuit_triggers;
            if (original_score < 12) ++s->pdaf_indep_triggers;
            return 12;
        }

        if (s->same_sign_streak < confirm) {
            if (original_score > 0) {
                ++s->suppressed_deadband;
                return original_score > 1 ? 1 : original_score;
            }
            return original_score;
        }

        /* Confirmed clean PDAF defocus -> +6 */
        if (clean_snr) {
            const int indep_score = 6;
            if (original_score < indep_score) {
                ++s->pdaf_indep_triggers;
                return indep_score;
            }
            return original_score;
        }

        return original_score > 0 ? original_score : 0;
    }

    return original_score;
}

static inline int afc_phase_filter_ready(struct AfcPhaseState *s, int mode, int original_ready,
                                         uint64_t now_us, uint32_t elapsed_since_done_ms,
                                         int track_moving) {
    if (!s || original_ready != 1) return original_ready;
    struct AfcPhaseTuning t = afc_phase_tuning(mode);
    int fresh = afc_phase_fresh(s, now_us);

    /* Immediate bypass on passive contrast drop, PDAF-miss rescue, or urgent distance jump. */
    if (afc_phase_cdaf_verify_active(s, now_us) || afc_phase_contrast_drop_strong(s, now_us)) {
        return 1;
    }
    if (fresh && s->urgent_streak >= 2u && elapsed_since_done_ms >= 30u) {
        return 1;
    }
    uint32_t hold_ms = t.post_lock_ms;
    /* Rev 18/21: Honor post_lock_ms on stationary final lock.
     * Only shorten hold_ms when actively pursuing real motion (hot_tracking or z_pursuit) in same direction. */
    int rev_now = (s->last_direct_sign != 0 && s->last_sign == -s->last_direct_sign);
    if ((afc_phase_hot_tracking(s, now_us) || afc_phase_z_pursuit(s, now_us)) &&
        !rev_now && fresh && s->last_conf_level >= 2 &&
        s->last_fdelta >= t.deadband_fdelta && t.pdaf_followup_ms < hold_ms) {
        hold_ms = t.pdaf_followup_ms;
    }
    if (track_moving) {
        const uint32_t trk_hold = 55u;
        if (trk_hold < hold_ms) hold_ms = trk_hold;
    }
    if (elapsed_since_done_ms < hold_ms) {
        ++s->suppressed_cooldown;
        return 0;
    }
    return 1;
}

/* Rev 12: Active PDAF-Primary Direct Drive + Peak-vs-Defocus Spike Clamp + Damped Large-Jump
 * Direct Drive + Full-Range 900 ms Anti-Oscillation & Midpoint Reversal Damping. */
static inline uint8_t afc_phase_filter_peak_conf(struct AfcPhaseState *s, int mode,
                                                 int32_t *peak_pos_io, int32_t cur_lens_pos,
                                                 int32_t inf_pos, int32_t near_pos,
                                                 uint8_t orig_conf,
                                                 uint8_t dir_peak_thr, uint8_t direct_thr,
                                                 uint8_t peak_thr, uint8_t check_peak_min,
                                                 uint32_t pdaf_conf_level, int32_t raw_conf,
                                                 int32_t periodic_flag, int32_t is_multi_depth,
                                                 int32_t defocus, int face_active,
                                                 double steps_per_fdelta, uint64_t now_us) {
    if (!s || !peak_pos_io || orig_conf == 0) {
        return orig_conf;
    }
    s->last_peak_event = 0u;
    int32_t peak_pos = *peak_pos_io;
    if (!s->pdaf_trust_initialized) {
        s->pdaf_trust = 60;
        s->pdaf_trust_initialized = 1;
    }
    s->last_dir_peak_thr = dir_peak_thr;

    uint8_t target_thr = dir_peak_thr;
    if (peak_thr > target_thr) target_thr = peak_thr;
    if (direct_thr > target_thr) target_thr = direct_thr;
    if (check_peak_min > target_thr && check_peak_min <= 125u) target_thr = check_peak_min;
    if (target_thr < 100u) target_thr = 100u;
    if (target_thr > 125u) target_thr = 125u;

    if (orig_conf >= target_thr) {
        s->last_run_promoted_pdaf = 1;
        return orig_conf;
    }

    int32_t abs_def = defocus < 0 ? -defocus : defocus;
    int sign = defocus > 0 ? 1 : (defocus < 0 ? -1 : 0);

    /* Rev 12: Peak-vs-Defocus Consistency Guard!
     * Stops wild single-frame unblended PDAF spikes seen in cam.log (e.g. cur=739, blend=+172
     * vs peak=1146 [+407 overshoot!], OR cur=860, blend=-8 vs peak=1148 [opposite sign!]). */
    if (inf_pos < near_pos && cur_lens_pos >= inf_pos && cur_lens_pos <= near_pos) {
        int32_t peak_delta = peak_pos - cur_lens_pos;
        int32_t abs_pdelta = peak_delta < 0 ? -peak_delta : peak_delta;
        int32_t blend_peak = cur_lens_pos + defocus;
        if (blend_peak < inf_pos) blend_peak = inf_pos;
        if (blend_peak > near_pos) blend_peak = near_pos;
        int opp_sign = (sign > 0 && peak_delta < -12) || (sign < 0 && peak_delta > 12);
        if (opp_sign && abs_pdelta > abs_def + 25) {
            /* Stale/corrupted peak points opposite to current blended defocus! */
            if (abs_def < 15) {
                /* Rev 25: Already near-focus (abs_def < 15) — hold cur_lens_pos silently
                 * instead of returning orig_conf which launches a +/-157-step CDAF sweep! */
                s->peak_streak = 0;
                *peak_pos_io = cur_lens_pos;
                s->last_run_promoted_pdaf = 1;
                s->last_peak_event = 3u;
                ++s->pdaf_spike_clamped;
                ++s->pdaf_silent_holds;
                return target_thr;
            }
            peak_pos = blend_peak;
            *peak_pos_io = peak_pos;
            ++s->pdaf_spike_clamped;
        } else if (abs_def > 0 && abs_pdelta > (abs_def * 3) / 2 + 24) {
            /* Unblended spike overshoots blended defocus by >50%+24 steps -> clamp to blend_peak! */
            peak_pos = blend_peak;
            *peak_pos_io = peak_pos;
            ++s->pdaf_spike_clamped;
        }
    }

    int32_t eff_delta = peak_pos - cur_lens_pos;
    int32_t abs_eff = eff_delta < 0 ? -eff_delta : eff_delta;
    float fdelta = (steps_per_fdelta > 0.01 && steps_per_fdelta < 100000.0)
        ? (float)((double)(abs_def > 0 ? abs_def : abs_eff) / steps_per_fdelta) : 0.0f;

    /* Rev 16: High-Confidence Out-of-Range Direction-Guaranteed Fast Jump (Nikon/Sony style)!
     * Live logcat showed conf=40..47 linear PDAF extrapolations overshooting inf_pos (e.g.
     * lens=615, defocus=-3335 -> peak=-2720). Previously these fell back to 300ms CDAF scans!
     * Now: when conf >= 25, rlt >= 2, non-periodic, and lens is inside [inf_pos..near_pos]
     * with >= 12 steps travel to the limit, clamp safely into [inf_pos..near_pos] and fast-jump
     * 80% of the way in 1 PDAF step (~50ms) instead of falling back to CDAF! */
    int pan_recent = afc_phase_pan_recent(s, now_us);
    int cur_in_bounds_top = (inf_pos < near_pos && cur_lens_pos >= inf_pos && cur_lens_pos <= near_pos);
    int oor_peak = (inf_pos < near_pos && (peak_pos < inf_pos || peak_pos > near_pos));
    int oor_large = (fdelta > 160.0f);
    int oor_fast_jumped = 0;
    if (oor_peak || oor_large) {
        /* Rev 26: During panning on a locked foreground subject, an OOR/huge spike is almost
         * always a brief graze onto the distant background — Silent-Hold cur_lens_pos! */
        if (cur_in_bounds_top && pan_recent && s->locked_lens_pos_valid &&
            !afc_phase_cdaf_verify_active(s, now_us)) {
            s->peak_streak = 0;
            *peak_pos_io = cur_lens_pos;
            s->last_run_promoted_pdaf = 1;
            s->last_peak_event = 4u;
            ++s->pdaf_bg_jump_suppressed;
            ++s->pdaf_silent_holds;
            return target_thr;
        }
        if (cur_in_bounds_top && pdaf_conf_level >= 2 && periodic_flag == 0 && raw_conf >= 25 &&
            !afc_phase_cdaf_verify_active(s, now_us) && s->pdaf_trust >= 40) {
            int32_t clamped = peak_pos;
            if (clamped < inf_pos) clamped = inf_pos;
            if (clamped > near_pos) clamped = near_pos;
            int32_t dist = clamped - cur_lens_pos;
            int32_t abs_dist = dist < 0 ? -dist : dist;
            if (abs_dist >= 12) {
                int32_t jump_pos = (abs_dist >= 40)
                    ? (cur_lens_pos + (dist * 80) / 100)
                    : clamped;
                if (jump_pos < inf_pos) jump_pos = inf_pos;
                if (jump_pos > near_pos) jump_pos = near_pos;
                peak_pos = jump_pos;
                *peak_pos_io = peak_pos;
                eff_delta = peak_pos - cur_lens_pos;
                abs_eff = eff_delta < 0 ? -eff_delta : eff_delta;
                fdelta = (steps_per_fdelta > 0.01 && steps_per_fdelta < 100000.0)
                    ? (float)((double)abs_eff / steps_per_fdelta) : 0.0f;
                ++s->pdaf_oor_fast_jumps;
                oor_fast_jumped = 1;
            }
        }
        if (!oor_fast_jumped) {
            s->peak_streak = 0;
            if (cur_in_bounds_top && !afc_phase_cdaf_verify_active(s, now_us) &&
                (pan_recent || s->low_conf_streak < 6u || s->motion_blur_score >= 25u)) {
                *peak_pos_io = cur_lens_pos;
                s->last_run_promoted_pdaf = 1;
                s->last_peak_event = 3u;
                ++s->pdaf_silent_holds;
                return target_thr;
            }
            s->last_peak_event = 5u;
            ++s->pdaf_fallback_low_conf;
            return orig_conf;
        }
    }

    struct AfcPhaseTuning t = afc_phase_tuning(mode);
    int32_t min_conf = t.pdaf_min_raw_conf + (is_multi_depth ? t.multi_depth_margin : 0);
    if (fdelta <= 6.0f && !is_multi_depth && min_conf > 10) {
        /* Rev 22: Inside an active dir_stage, rejecting near-focus rlt>=2 PDAF (conf 10..14)
         * causes stock libaaa.so to slam +/-157 steps to safe_range_start_pos for a 250ms CDAF scan.
         * Accept non-periodic rlt>=2 conf>=10 for small/moderate moves (<= 6 F-deltas) directly! */
        min_conf = 10;
    } else if (fdelta > 30.0f && min_conf < 20) {
        /* Large jumps (>30 f-deltas) require solid SNR (conf >= 20) */
        min_conf = 20;
    }
    int32_t min_trust = 35;
    (void)face_active; /* Rev 17: Unify Face/Eye AF with the same Rev 16 PDAF-primary + 1944x1248
                        * passive-sharpness pipeline as normal AF-C box (removes the old conf>=24 /
                        * trust>=50 penalty that rejected sparse-PDAF IMX461 face/eye readings). */

    int biased_dir = afc_phase_bias_active(s, now_us) && sign != 0 && sign == s->pdaf_bias_sign;
    int cdaf_rescue = afc_phase_cdaf_verify_active(s, now_us);
    int periodic_audit = (s->pdaf_consec_direct >= 10u && afc_phase_contrast_drop_mild(s, now_us));
    int contrast_sharp_now = afc_phase_contrast_sharp(s, now_us);

    /* Rev 13 + Rev 18 Final-Lock Silent Hold inside active run:
     * If passive contrast is sharp (or this is a tiny post-lock reversal < 2.0 F-delta),
     * promote cur_lens_pos (0 motor steps!) with target_thr so haf_machine finishes silently
     * in 1 frame with ZERO micro-twitch and ZERO CDAF scan! */
    int rev_micro = (sign != 0 && s->last_direct_sign != 0 && sign == -s->last_direct_sign &&
                     s->last_direct_promo_us != 0 && now_us >= s->last_direct_promo_us &&
                     (now_us - s->last_direct_promo_us) <= 750000ULL &&
                     fdelta < 2.0f && !afc_phase_contrast_drop_strong(s, now_us));
    if (!cdaf_rescue &&
        inf_pos < near_pos && cur_lens_pos >= inf_pos && cur_lens_pos <= near_pos &&
        (rev_micro ||
         (contrast_sharp_now && (biased_dir || (abs_eff <= 6 && fdelta < t.sharp_hold_fdelta))))) {
        *peak_pos_io = cur_lens_pos;
        s->last_run_promoted_pdaf = 1;
        s->last_peak_event = 3u;
        ++s->pdaf_silent_holds;
        return target_thr;
    }

    if (pdaf_conf_level < 2 || periodic_flag != 0 || raw_conf < min_conf ||
        cdaf_rescue || s->pdaf_trust < min_trust || biased_dir || periodic_audit) {
        s->peak_streak = 0;
        /* Rev 25: Sparse-PDAF Handoff Silent-Hold Guard!
         * During panning or subject motion across sparse IMX461 PDAF pixels, brief 1-3 frame
         * low-conf/blind dips used to return orig_conf -> stock libaaa.so slammed +/-157 steps
         * into a CDAF sweep (defocus then refocus!). Hold cur_lens_pos (0 steps) unless
         * cdaf_rescue is armed or PDAF has been persistently blind (>=4 frames) on a soft image. */
        int brief_handoff_dip = (!cdaf_rescue && !periodic_audit && s->pdaf_trust >= min_trust &&
                                 (s->low_conf_streak < 6u || contrast_sharp_now ||
                                  pan_recent || s->motion_blur_score >= 25u));
        if (cur_in_bounds_top && brief_handoff_dip) {
            *peak_pos_io = cur_lens_pos;
            s->last_run_promoted_pdaf = 1;
            s->last_peak_event = 3u;
            ++s->pdaf_silent_holds;
            return target_thr;
        }
        s->last_peak_event = 5u;
        ++s->pdaf_fallback_low_conf;
        return orig_conf;
    }

    /* Update peak position consistency streak */
    int32_t tol = 28;
    if (steps_per_fdelta > 1.0 && steps_per_fdelta < 10000.0) {
        int32_t scaled = (int32_t)(steps_per_fdelta * 1.35);
        if (scaled < 20) scaled = 20;
        if (scaled > 160) scaled = 160;
        tol = scaled;
    }
    int32_t diff = peak_pos - s->last_peak_pos;
    if (diff < 0) diff = -diff;
    int continuous = s->last_peak_us != 0 && now_us >= s->last_peak_us &&
                     (now_us - s->last_peak_us) <= 80000ULL;
    if (continuous && s->peak_streak > 0 && diff <= tol) {
        if (s->peak_streak < 1000u) ++s->peak_streak;
    } else {
        s->peak_streak = 1;
    }
    s->last_peak_pos = peak_pos;
    s->last_peak_us = now_us;

    unsigned req_frames = t.pdaf_direct_frames;
    /* Rev 26+27: Smart Foreground Lock-On vs True Monotonic Depth Motion.
     * - Sudden 1-frame background cliffs (>15 fd, multi-depth, or >=8 fd far jump without matching
     *   z_pursuit or YOLO box_scale_rate) require 4-5 consistent frames (~67-83 ms) while holding
     *   cur_lens_pos silently.
     * - Verified continuous depth motion (z_pursuit or same-sign box_scale_rate with fdelta<=15)
     *   bypasses Lock-On with ZERO frame delay! */
    int true_z_motion = afc_phase_true_depth_motion(s, sign, fdelta, is_multi_depth, now_us);
    int bg_jump_risk = 0;
    if ((pan_recent || s->motion_blur_score >= 30u) && s->locked_lens_pos_valid && !cdaf_rescue) {
        int far_jump = (defocus < 0 && fdelta >= 8.0f);
        int multi_depth_jump = (is_multi_depth != 0 && fdelta >= 6.0f);
        int huge_jump = (fdelta >= 12.0f);
        if (far_jump || multi_depth_jump || huge_jump) {
            if (true_z_motion) {
                ++s->true_z_motion_bypasses;
            } else {
                bg_jump_risk = 1;
                req_frames = (far_jump || multi_depth_jump) ? 5u : 4u;
            }
        }
    }
    /* Rev 22+27: Crisp SNR (>= pdaf_urgent_raw_conf), near-focus clean PDAF (fdelta <= 6.0),
     * hot-state pursuit, sustained Z-pursuit, OR verified true_z_motion gets instant 1-frame drive! */
    int z_pursuit_now = (s->z_trk_init && s->z_vel_streak >= 2u && s->z_stall_frames < 2u &&
                         s->z_vel_sign != 0 && s->z_vel_sign == sign &&
                         s->z_trk_us != 0 && now_us >= s->z_trk_us &&
                         (now_us - s->z_trk_us) <= 140000ULL && s->pdaf_osc_count == 0);
    if (!bg_jump_risk &&
        (raw_conf >= t.pdaf_urgent_raw_conf ||
         (fdelta <= 6.0f && raw_conf >= min_conf) ||
         (afc_phase_hot_tracking(s, now_us) && raw_conf >= (min_conf + 6)) ||
         ((z_pursuit_now || true_z_motion) && raw_conf >= (min_conf + 4)))) {
        req_frames = 1u;
    }
    int ready_ok = bg_jump_risk
        ? (s->peak_streak >= req_frames)
        : ((s->peak_streak >= req_frames) || (s->pdaf_ready_streak >= req_frames));
    if (!ready_ok) {
        /* Rev 25+26: Hold cur_lens_pos silently while confirming new depth instead of CDAF sweep. */
        if (cur_in_bounds_top) {
            *peak_pos_io = cur_lens_pos;
            s->last_run_promoted_pdaf = 1;
            s->last_peak_event = bg_jump_risk ? 4u : 3u;
            if (bg_jump_risk) ++s->pdaf_bg_jump_suppressed;
            ++s->pdaf_silent_holds;
            return target_thr;
        }
        s->last_peak_event = 5u;
        return orig_conf;
    }

    /* Rev 12: Full-Range 900 ms Anti-Oscillation & Critically-Damped Reversal Guard!
     * Removes Rev 11's fdelta<3.5f blindfold (now guards up to 25 f-deltas!).
     *  - On 1st reversal within 450ms at moderate SNR (<45): damp move by 50% (lands on midpoint!).
     *  - On 2nd reversal within 900ms: lock bias (if sharp) or arm 1-shot CDAF rescue (if soft). */
    int is_new_jump = !continuous;
    int damped_this_jump = 0;
    if (is_new_jump && sign != 0 && s->last_direct_sign != 0 && sign == -s->last_direct_sign &&
        s->last_direct_promo_us != 0 && now_us >= s->last_direct_promo_us &&
        (now_us - s->last_direct_promo_us) <= 900000ULL && fdelta < 25.0f) {
        ++s->pdaf_osc_count;
        s->same_dir_jumps_since_osc = 0;
        if (s->pdaf_osc_count >= 2u) {
            s->pdaf_osc_count = 0;
            s->last_direct_sign = 0;
            s->vel_prev_sign = 0;
            if (contrast_sharp_now &&
                inf_pos < near_pos && cur_lens_pos >= inf_pos && cur_lens_pos <= near_pos) {
                /* Rev 13: Already optically sharp -> lock bias AND hold cur_lens_pos (0 steps!)
                 * with target_thr so haf_machine exits silently WITHOUT launching a 216ms CDAF scan! */
                s->pdaf_bias_sign = sign;
                s->pdaf_bias_fdelta = fdelta + 0.5f;
                s->pdaf_bias_until_us = now_us + 2000000ULL;
                *peak_pos_io = cur_lens_pos;
                s->last_run_promoted_pdaf = 1;
                ++s->pdaf_fallback_osc;
                ++s->pdaf_silent_holds;
                return target_thr;
            }
            s->cdaf_verify_needed = 1;
            s->cdaf_verify_set_us = now_us;
            ++s->pdaf_fallback_osc;
            return orig_conf;
        } else if ((now_us - s->last_direct_promo_us) <= 450000ULL && raw_conf < 45 &&
                   inf_pos < near_pos && cur_lens_pos >= inf_pos && cur_lens_pos <= near_pos) {
            /* Critically-damped 1st reversal: jump 55% of the way to avoid overshooting back and forth! */
            int32_t d = peak_pos - cur_lens_pos;
            int32_t damp = cur_lens_pos + (d * 55) / 100;
            if (damp < inf_pos) damp = inf_pos;
            if (damp > near_pos) damp = near_pos;
            *peak_pos_io = damp;
            damped_this_jump = 1;
        }
    } else if (is_new_jump && sign != 0 && sign == s->last_direct_sign) {
        ++s->same_dir_jumps_since_osc;
        if (s->same_dir_jumps_since_osc >= 2u) {
            s->pdaf_osc_count = 0;
        }
    }

    /* Rev 12: Damped 80% 1-Step Direct Drive for large transitions (> 24 f-deltas)!
     * Because PDAF optical slope softens slightly at very large defocus, stepping 80% of the way
     * in 1 fast ABS move (~50ms) avoids overshoot AND eliminates 300ms CDAF scans! */
    if (!damped_this_jump && !oor_fast_jumped && fdelta > 24.0f &&
        inf_pos < near_pos && cur_lens_pos >= inf_pos && cur_lens_pos <= near_pos) {
        int32_t d = peak_pos - cur_lens_pos;
        int32_t damp80 = cur_lens_pos + (d * 80) / 100;
        if (damp80 < inf_pos) damp80 = inf_pos;
        if (damp80 > near_pos) damp80 = near_pos;
        if (damp80 != peak_pos) {
            *peak_pos_io = damp80;
            ++s->pdaf_large_damped;
            damped_this_jump = 1;
        }
    }

    /* Rev 16: Continuous Per-Frame Z-Axis Latency-Compensated Predictive Lead (primary)
     * with jump-to-jump 1st-order feedforward fallback!
     * Uses blended z_eff_vel_sps (alpha-beta + 4-frame sliding window) and applies on BOTH
     * new jumps and active pursuit promotions so latency lead fires consistently (~70%+). */
    int applied_z_lead = 0;
    if (!damped_this_jump && !oor_fast_jumped && t.ff_lead_s > 0.0f && sign != 0 &&
        z_pursuit_now && s->pdaf_osc_count == 0 && s->pdaf_trust >= 50 &&
        raw_conf >= (min_conf + 4) && steps_per_fdelta > 0.5 && steps_per_fdelta < 10000.0) {
        double vel_use = (s->z_eff_vel_sps != 0.0) ? s->z_eff_vel_sps : s->z_vel_sps;
        int32_t lead = (int32_t)(vel_use * (double)t.ff_lead_s);
        int32_t max_fd = (int32_t)(steps_per_fdelta * (double)t.ff_max_fdelta);
        if (max_fd > 0) {
            if (lead > max_fd) lead = max_fd;
            if (lead < -max_fd) lead = -max_fd;
            int same_lead_sign = (sign > 0 && lead > 0) || (sign < 0 && lead < 0);
            if (same_lead_sign && lead != 0) {
                int32_t pred = peak_pos + lead;
                if (inf_pos < near_pos) {
                    if (pred < inf_pos) pred = inf_pos;
                    if (pred > near_pos) pred = near_pos;
                }
                if (pred != peak_pos) {
                    *peak_pos_io = pred;
                    if (is_new_jump) {
                        ++s->z_lead_applied;
                        ++s->pdaf_feedforward_applied;
                    }
                    applied_z_lead = 1;
                }
            }
        }
    }
    if (!applied_z_lead && !damped_this_jump && is_new_jump && t.ff_lead_s > 0.0f && sign != 0 &&
        s->vel_prev_sign == sign && s->vel_prev_us != 0 && now_us > s->vel_prev_us &&
        s->pdaf_osc_count == 0 && s->pdaf_trust >= 50 && raw_conf >= (min_conf + 6) &&
        steps_per_fdelta > 0.5 && steps_per_fdelta < 10000.0) {
        uint64_t dt_us = now_us - s->vel_prev_us;
        int32_t dpeak = peak_pos - s->vel_prev_peak;
        int32_t abs_prev_def = s->vel_prev_defocus < 0 ? -s->vel_prev_defocus : s->vel_prev_defocus;
        int32_t min_travel = (int32_t)(steps_per_fdelta * 1.5);
        if (min_travel < 6) min_travel = 6;
        int same_disp_sign = (sign > 0 && dpeak > 0) || (sign < 0 && dpeak < 0);
        if (dt_us >= 60000ULL && dt_us <= 450000ULL && same_disp_sign &&
            abs_def >= min_travel && abs_prev_def >= min_travel) {
            double vel_steps_per_s = (double)dpeak / ((double)dt_us * 1e-6);
            int32_t lead = (int32_t)(vel_steps_per_s * (double)t.ff_lead_s);
            int32_t max_ratio = (int32_t)((double)abs_def * (double)t.ff_max_ratio);
            int32_t max_fd = (int32_t)(steps_per_fdelta * (double)t.ff_max_fdelta);
            int32_t cap = max_ratio < max_fd ? max_ratio : max_fd;
            if (cap > 0) {
                if (lead > cap) lead = cap;
                if (lead < -cap) lead = -cap;
                if (lead != 0) {
                    int32_t pred = peak_pos + lead;
                    if (inf_pos < near_pos) {
                        if (pred < inf_pos) pred = inf_pos;
                        if (pred > near_pos) pred = near_pos;
                    }
                    if (pred != peak_pos) {
                        *peak_pos_io = pred;
                        ++s->pdaf_feedforward_applied;
                    }
                }
            }
        }
    }

    if (is_new_jump) {
        ++s->pdaf_consec_direct;
        s->vel_prev_us = now_us;
        s->vel_prev_peak = peak_pos; /* Record raw measured peak (not predicted!) */
        s->vel_prev_defocus = defocus;
        s->vel_prev_sign = sign;
    }
    if (sign != 0) s->last_direct_sign = sign;
    /* Rev 20: Only refresh hot-tracking timer on genuine jumps (>= 2.2 F-delta or verified Z-pursuit
     * >= 8 steps), preventing repeated sub-2.2 F-delta micro-steps from self-renewing hot_tracking! */
    if (fdelta >= 2.2f || (z_pursuit_now && abs_eff >= 8) || s->last_direct_promo_us == 0) {
        s->last_direct_promo_us = now_us;
    }
    s->last_cmd_target_pos = *peak_pos_io;
    s->last_cmd_ts_us = now_us;
    s->last_run_promoted_pdaf = 1;
    s->last_peak_event = oor_fast_jumped ? 7u : 1u;
    ++s->pdaf_direct_promotions;
    return target_thr;
}

/* Rev 9 + Rev 11: Sanitize _dir_stage_get_peak outputs when PDAF (alg==1) wins in AF-C.
 *   1. Rev 9: Convert any leaked CMD_SCAN (3) -> CMD_ABS (1) to stop 5-8s speed:255 near-creep.
 *   2. Rev 11: Stock _exec_pdaf_afs_process pushes CMD_ABS(safe_range_start_pos = peak +/- 157!)
 *      into dir_stage_lens_cmd (ctx+0x34) BEFORE _dir_stage_get_peak runs. haf_machine_run then
 *      executes dir_stage_lens_cmd immediately at 0x48c28, slamming the lens 157 steps backwards
 *      before goto_peak brings it back! Always overwrite BOTH dir_cmd & goto_cmd to {1, peak, 0}
 *      so Frame 1 drives STRAIGHT to peak with zero backtrack whip! */
static inline int afc_phase_sanitize_dir_peak_cmds(struct AfcPhaseState *s,
                                                   int32_t *peak_pos_io,
                                                   int32_t inf_pos, int32_t near_pos,
                                                   uint32_t *dir_cmd_type, int32_t *dir_cmd_pos,
                                                   uint32_t *dir_cmd_param,
                                                   uint32_t *goto_cmd_type, int32_t *goto_cmd_pos,
                                                   uint32_t *goto_cmd_param) {
    if (!peak_pos_io || !dir_cmd_type || !dir_cmd_pos || !dir_cmd_param ||
        !goto_cmd_type || !goto_cmd_pos || !goto_cmd_param) {
        return 0;
    }
    int32_t peak = *peak_pos_io;
    if (inf_pos < near_pos) {
        if (peak < inf_pos) peak = inf_pos;
        if (peak > near_pos) peak = near_pos;
        *peak_pos_io = peak;
    }
    int bad_type = (*goto_cmd_type != 1u || *dir_cmd_type != 1u);
    int bad_pos  = (*dir_cmd_pos != peak || *goto_cmd_pos != peak);
    if (bad_type || bad_pos) {
        *dir_cmd_type = 1u;
        *dir_cmd_pos = peak;
        *dir_cmd_param = 0u;
        *goto_cmd_type = 1u;
        *goto_cmd_pos = peak;
        *goto_cmd_param = 0u;
        if (s) {
            if (bad_type) ++s->pdaf_scan_cmd_sanitized;
            if (bad_pos)  ++s->pdaf_backtrack_eliminated;
        }
        return 1;
    }
    return 0;
}

/* Rev 16+27: Continuous In-Flight Servo Retargeting!
 * Called from _goto_peak_stage_refine_peak GOT hook on every 60Hz frame while the lens motor
 * is ALREADY in-flight inside haf_machine_run's goto_peak stage.
 * Rev 27: In PURSUIT state (or active Z-pursuit), transforms discrete start-stop-brake cycles
 * into true continuous motor glide:
 *   - Raises retarget cap 3 -> 14 (~400-500ms continuous pursuit without braking)
 *   - Shortens min interval 42ms -> 28ms (~1.7 frames @ 60Hz)
 *   - Lowers same-direction continuation threshold 2.2 -> 1.35 F-delta (>=6 steps) and lifts
 *     the near-landing 3.0 F-delta wall so the STM motor never brakes mid-pursuit!
 * Stationary/non-pursuit runs and reversals retain strict 2.2/3.0 F-delta + 48ms STM lag guard. */
static inline int afc_phase_in_flight_retarget(struct AfcPhaseState *s, int mode,
                                               uint8_t cur_alg, int32_t old_peak,
                                               int32_t cur_lens_pos, int32_t inf_pos, int32_t near_pos,
                                               int32_t defocus, uint32_t pdaf_conf_level,
                                               int32_t raw_conf, int32_t periodic_flag,
                                               int32_t is_multi_depth, double steps_per_fdelta,
                                               uint64_t now_us, int32_t *new_peak_out) {
    if (!s || !new_peak_out) return 0;
    s->last_peak_event = 0u;
    if (cur_alg != 1u) return 0;                    /* Never interrupt CDAF 1-shot rescue */
    if (inf_pos >= near_pos || cur_lens_pos < inf_pos || cur_lens_pos > near_pos) return 0;
    if (!(steps_per_fdelta > 0.5 && steps_per_fdelta < 10000.0)) return 0;

    int z_pursuit = afc_phase_z_pursuit(s, now_us);
    int pursuit_servo = (z_pursuit || s->af_state == X2D_AF_STATE_PURSUIT);
    const unsigned max_retargets = pursuit_servo ? 14u : 4u;
    const uint64_t min_gap_us = pursuit_servo ? 28000ULL : 42000ULL;
    if (s->retarget_count_in_run >= max_retargets) return 0;
    if (s->last_retarget_us != 0 && now_us >= s->last_retarget_us &&
        (now_us - s->last_retarget_us) < min_gap_us) return 0;
    if (s->pdaf_osc_count > 0u || s->pdaf_trust < 45 || afc_phase_cdaf_verify_active(s, now_us)) return 0;

    struct AfcPhaseTuning t = afc_phase_tuning(mode);
    int32_t conf_margin = pursuit_servo ? 3 : 6;
    int32_t req_conf = t.pdaf_min_raw_conf + (is_multi_depth ? t.multi_depth_margin : 0) + conf_margin;
    if (pdaf_conf_level < 2u || periodic_flag != 0 || raw_conf < req_conf) return 0;

    int sign = defocus > 0 ? 1 : (defocus < 0 ? -1 : 0);
    if (sign == 0) return 0;
    if (afc_phase_bias_active(s, now_us) && sign == s->pdaf_bias_sign) return 0;

    int32_t target = cur_lens_pos + defocus;
    if (target < inf_pos || target > near_pos) {
        if (raw_conf < 25) return 0;
        int32_t clamped = target < inf_pos ? inf_pos : near_pos;
        int32_t dist = clamped - cur_lens_pos;
        int32_t abs_dist = dist < 0 ? -dist : dist;
        if (abs_dist < 12) return 0;
        target = (abs_dist >= 40) ? (cur_lens_pos + (dist * 80) / 100) : clamped;
    } else {
        int32_t abs_def = defocus < 0 ? -defocus : defocus;
        double fd = (double)abs_def / steps_per_fdelta;
        if (fd > 24.0) {
            target = cur_lens_pos + (defocus * 80) / 100;
        } else if (t.ff_lead_s > 0.0f && z_pursuit && s->z_vel_sign == sign) {
            double vel_use = (s->z_eff_vel_sps != 0.0) ? s->z_eff_vel_sps : s->z_vel_sps;
            int32_t lead = (int32_t)(vel_use * (double)t.ff_lead_s);
            int32_t max_fd = (int32_t)(steps_per_fdelta * (double)t.ff_max_fdelta);
            if (lead > max_fd) lead = max_fd;
            if (lead < -max_fd) lead = -max_fd;
            if ((sign > 0 && lead > 0) || (sign < 0 && lead < 0)) {
                target += lead;
            }
        }
    }
    if (target < inf_pos) target = inf_pos;
    if (target > near_pos) target = near_pos;

    int32_t shift = target - old_peak;
    int32_t abs_shift = shift < 0 ? -shift : shift;
    double shift_fd = (double)abs_shift / steps_per_fdelta;
    int move_dir = (old_peak > cur_lens_pos) ? 1 : ((old_peak < cur_lens_pos) ? -1 : s->last_direct_sign);
    int shift_dir = (shift > 0) ? 1 : (shift < 0 ? -1 : 0);
    int same_dir_cont = (move_dir != 0 && shift_dir == move_dir);

    const double min_fd = (pursuit_servo && same_dir_cont) ? 1.35 : 2.2;
    const int32_t min_steps = (pursuit_servo && same_dir_cont) ? 6 : 10;
    if (abs_shift < min_steps || shift_fd < min_fd) return 0;

    /* Rev 18+27: Near landing (<= 1.5 F-delta from old_peak), suppress micro-retargets (< 3.0 fd)
     * for stationary/non-pursuit or reversals, while allowing continuous same-direction PURSUIT glide! */
    int32_t rem = old_peak - cur_lens_pos;
    if (rem < 0) rem = -rem;
    if ((!pursuit_servo || !same_dir_cont) &&
        (double)rem / steps_per_fdelta <= 1.5 && shift_fd < 3.0) {
        return 0;
    }

    /* Rev 26+27: Suppress sudden background cliff jumps during pan, while allowing continuous true_z_motion! */
    int true_z_motion = afc_phase_true_depth_motion(s, sign, (float)shift_fd, is_multi_depth, now_us);
    if (!true_z_motion && afc_phase_pan_recent(s, now_us) && s->locked_lens_pos_valid &&
        ((defocus < 0 && shift_fd >= 8.0) || (is_multi_depth != 0 && shift_fd >= 6.0))) {
        s->last_peak_event = 4u;
        ++s->pdaf_bg_jump_suppressed;
        return 0;
    }
    /* Rev 23: XCD STM 48ms in-flight lag guard — suppress premature short pull-back while motor
     * is still accelerating toward old_peak (stale pre-move PDAF frame), while allowing forward extension! */
    if (s->last_cmd_ts_us != 0 && now_us >= s->last_cmd_ts_us &&
        (now_us - s->last_cmd_ts_us) < 48000ULL && s->last_cmd_target_pos == old_peak &&
        move_dir != 0 && shift_dir != move_dir) {
        s->last_peak_event = 6u;
        ++s->inflight_lag_guarded;
        return 0;
    }
    if (move_dir != 0 && shift_dir != move_dir) {
        if (raw_conf < t.pdaf_urgent_raw_conf || shift_fd < 3.0) return 0;
    }

    *new_peak_out = target;
    ++s->retarget_count_in_run;
    ++s->pdaf_inflight_retargets;
    s->last_retarget_us = now_us;
    s->last_direct_promo_us = now_us;
    s->last_cmd_target_pos = target;
    s->last_cmd_ts_us = now_us;
    s->last_peak_event = 2u;
    if (shift_dir != 0) s->last_direct_sign = shift_dir;
    return 1;
}

#endif
