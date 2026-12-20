/* X2D 4.2.0: Plan A AF-C Stability + Active PDAF-Primary Continuous Tracking (Rev 10).
 *
 * Sony A7R III / Nikon Z7 inspired aggressive PDAF-primary AF-C architecture:
 *   1. Independent PDAF Trigger (Rev 10): when all safety gates pass (fresh rlt>=2,
 *      clean SNR, non-periodic, non-biased, outside deadband, same-sign confirmed),
 *      promotes PDAF AFC score to +6 (overriding CDAF's -1 in-focus veto) or +12
 *      (fast-lane bypass of stock is_ready_to_afc cooldown on urgent / hot-tracking
 *      motion) — eliminating stock libaaa.so's 200-300 ms CDAF-wait dead time and
 *      inter-frame jump rejector.
 *   2. Hot-State Continuous Tracking: consecutive same-direction PDAF moves drop
 *      followup hold to ~32 ms (Fast) / ~55 ms (Medium) and 1-frame confirm for
 *      ~10-12 Hz closed-loop tracking.
 *   3. Track-Aware CDAF-FV Grading & Rescue TTL: prevents 3D-Tracking ROI pans across
 *      different textures from falsely arming cdaf_verify_needed, and auto-expires
 *      unused cdaf_verify_needed after 380 ms so high-SNR PDAF jumps stay direct.
 *   4. Bounded 1st-Order Velocity Feedforward: adds conservative latency lead
 *      (42 ms Fast / 32 ms Medium, 0 ms Steady; double-clamped to <=45% defocus and
 *      <=3 f-deltas inside [inf_pos, near_pos]) on verified consecutive same-sign moves.
 *   5. Rev 9 ABS Command Sanitizer & Physical Bounds Guard retained 100% intact.
 *
 * Pure C11 logic for host unit tests and on-device camera-service execution. */
#ifndef X2D_AFC_PHASE_POLICY_H
#define X2D_AFC_PHASE_POLICY_H

#include <stdint.h>

struct AfcPhaseTuning {
    float deadband_fdelta;            /* PDAF abs(defocus)/fdelta below this suppresses retrigger */
    float static_cdaf_suppress_fdelta;/* When FV is sharp & PDAF <= this, suppress CDAF ghost retrigger */
    float urgent_fdelta;              /* Large high-conf defocus triggers fast-lane (+12) */
    unsigned confirm_frames;          /* Consecutive same-sign PDAF frames needed to trigger */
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
    struct AfcPhaseTuning t;
    if (mode == 0) {
        /* 快速 (Fast): A7R3/Z7-style aggressive PDAF-primary + hot-state + velocity lead */
        t.deadband_fdelta = 0.60f;
        t.static_cdaf_suppress_fdelta = 0.55f;
        t.urgent_fdelta = 1.80f;
        t.confirm_frames = 2;
        t.post_lock_ms = 55;
        t.pdaf_followup_ms = 32;
        t.pdaf_direct_frames = 1;
        t.pdaf_min_raw_conf = 10;
        t.pdaf_urgent_raw_conf = 14;
        t.multi_depth_margin = 4;
        t.ff_lead_s = 0.042f;
        t.ff_max_ratio = 0.45f;
        t.ff_max_fdelta = 3.0f;
    } else if (mode == 2) {
        /* 稳健 (Steady): rock-solid lock with high-SNR PDAF 1-step direct drive, zero overshoot */
        t.deadband_fdelta = 1.85f;
        t.static_cdaf_suppress_fdelta = 1.85f;
        t.urgent_fdelta = 4.20f;
        t.confirm_frames = 4;
        t.post_lock_ms = 360;
        t.pdaf_followup_ms = 130;
        t.pdaf_direct_frames = 2;
        t.pdaf_min_raw_conf = 20;
        t.pdaf_urgent_raw_conf = 24;
        t.multi_depth_margin = 6;
        t.ff_lead_s = 0.0f;
        t.ff_max_ratio = 0.0f;
        t.ff_max_fdelta = 0.0f;
    } else {
        /* 中等 (Medium, default): snappy PDAF-primary + conservative velocity lead */
        t.deadband_fdelta = 1.10f;
        t.static_cdaf_suppress_fdelta = 1.15f;
        t.urgent_fdelta = 2.60f;
        t.confirm_frames = 2;
        t.post_lock_ms = 140;
        t.pdaf_followup_ms = 55;
        t.pdaf_direct_frames = 2;
        t.pdaf_min_raw_conf = 14;
        t.pdaf_urgent_raw_conf = 18;
        t.multi_depth_margin = 5;
        t.ff_lead_s = 0.032f;
        t.ff_max_ratio = 0.40f;
        t.ff_max_fdelta = 2.5f;
    }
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

    /* Hardware CDAF Focus Value (FV) same-scene grading & PDAF bias detector */
    uint64_t last_fv;
    uint64_t locked_fv;
    uint64_t pre_run_fv;
    int32_t pre_run_lens_pos;
    unsigned idle_frames_since_run;
    int pdaf_trust_initialized;
    int32_t pdaf_trust;               /* 0..100 CDAF-graded PDAF accuracy score (starts at 60) */
    int cdaf_verify_needed;           /* 1 after a PDAF jump softened THIS scene -> 1-shot CDAF rescue */
    uint64_t cdaf_verify_set_us;      /* Timestamp when cdaf_verify_needed was armed (auto-expires) */
    int run_had_track_move;           /* 1 if 3D-Tracking ROI moved during the active AF-C run */
    unsigned soft_direct_streak;      /* Consecutive slightly-softer PDAF jumps -> anti-boil-frog guard */
    unsigned pdaf_consec_direct;      /* Consecutive PDAF-only runs since last CDAF audit */
    int pdaf_bias_sign;               /* Detected static PDAF bias sign at sharp CDAF peak */
    float pdaf_bias_fdelta;           /* Magnitude of static PDAF bias at sharp CDAF peak */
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

    /* Telemetry counters */
    uint32_t suppressed_low_info;
    uint32_t suppressed_deadband;
    uint32_t suppressed_static_cdaf;
    uint32_t suppressed_cooldown;
    uint32_t suppressed_pdaf_bias;
    uint32_t pdaf_direct_promotions;
    uint32_t pdaf_fallback_low_conf;
    uint32_t pdaf_fallback_osc;
    uint32_t pdaf_fv_passes;
    uint32_t pdaf_fv_rejects;
    uint32_t pdaf_scan_cmd_sanitized;
    uint32_t pdaf_indep_triggers;
    uint32_t pdaf_feedforward_applied;
    uint8_t last_dir_peak_thr;
};

static inline int afc_phase_fresh(const struct AfcPhaseState *s, uint64_t now_us) {
    return s && s->last_pdaf_us != 0 && now_us >= s->last_pdaf_us &&
           (now_us - s->last_pdaf_us) <= 120000ULL;
}

static inline int afc_phase_fv_drop_mild(const struct AfcPhaseState *s) {
    return s && s->locked_fv >= 20ULL && s->last_fv > 0ULL &&
           (s->last_fv * 100ULL < s->locked_fv * 88ULL);
}

static inline int afc_phase_fv_drop_strong(const struct AfcPhaseState *s) {
    return s && s->locked_fv >= 20ULL && s->last_fv > 0ULL &&
           (s->last_fv * 100ULL < s->locked_fv * 78ULL);
}

static inline int afc_phase_bias_active(const struct AfcPhaseState *s, uint64_t now_us) {
    return s && s->pdaf_bias_sign != 0 && s->pdaf_bias_until_us != 0 &&
           now_us <= s->pdaf_bias_until_us && !afc_phase_fv_drop_mild(s);
}

static inline int afc_phase_cdaf_verify_active(const struct AfcPhaseState *s, uint64_t now_us) {
    if (!s || !s->cdaf_verify_needed) return 0;
    if (s->cdaf_verify_set_us != 0 && now_us >= s->cdaf_verify_set_us &&
        (now_us - s->cdaf_verify_set_us) > 380000ULL) {
        return 0;
    }
    return 1;
}

static inline int afc_phase_hot_tracking(const struct AfcPhaseState *s, uint64_t now_us) {
    return s && s->last_run_promoted_pdaf &&
           s->last_direct_promo_us != 0 && now_us >= s->last_direct_promo_us &&
           (now_us - s->last_direct_promo_us) <= 350000ULL &&
           s->last_direct_sign != 0 && s->last_sign == s->last_direct_sign;
}

static inline void afc_phase_reset_session_scene(struct AfcPhaseState *s) {
    s->locked_fv = 0;
    s->pre_run_fv = 0;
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
    s->last_direct_sign = 0;
    s->last_run_promoted_pdaf = 0;
    s->had_active_run = 0;
    s->peak_streak = 0;
    s->vel_prev_us = 0;
    s->vel_prev_peak = 0;
    s->vel_prev_defocus = 0;
    s->vel_prev_sign = 0;
}

static inline void afc_phase_on_pdaf(struct AfcPhaseState *s, int mode, uint64_t now_us,
                                     int32_t defocus, uint32_t conf_level, int32_t raw_conf,
                                     int32_t periodic_flag, int32_t is_multi_depth,
                                     float fdelta, int imu_moving, int haf_idle,
                                     uint64_t cur_fv, int32_t cur_lens_pos,
                                     int32_t inf_pos, int32_t near_pos, int track_moving) {
    if (!s) return;
    if (!s->pdaf_trust_initialized) {
        s->pdaf_trust = 60;
        s->pdaf_trust_initialized = 1;
        s->prev_haf_idle = 1;
    }

    /* Fresh AF-C half-press session (>450 ms since previous AF-C PDAF tick):
     * clear stale cross-scene locked_fv, bias memory, and re-arm pdaf_trust! */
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

    s->last_fv = cur_fv;
    s->last_lens_pos = cur_lens_pos;
    s->last_inf_pos = inf_pos;
    s->last_near_pos = near_pos;

    /* Clear static PDAF bias memory immediately if optical contrast drops (subject moved!)
     * or 3D-Tracking shifted the AF box onto a new region, OR auto-refresh while the same
     * stationary scene remains optically sharp so holding half-press >2s never drifts. */
    if (afc_phase_fv_drop_strong(s) || track_moving) {
        s->pdaf_bias_sign = 0;
        s->pdaf_bias_until_us = 0;
    } else if (s->pdaf_bias_sign != 0 && s->pdaf_bias_until_us != 0 &&
               now_us <= s->pdaf_bias_until_us && !afc_phase_fv_drop_mild(s) && !imu_moving) {
        s->pdaf_bias_until_us = now_us + 2000000ULL;
    }

    int32_t req_conf = t.pdaf_min_raw_conf + (is_multi_depth ? t.multi_depth_margin : 0);
    int clean_pdaf = (conf_level >= 2 && periodic_flag == 0 && raw_conf >= req_conf);
    if (clean_pdaf) {
        if (continuous) {
            if (s->pdaf_ready_streak < 1000u) ++s->pdaf_ready_streak;
        } else {
            s->pdaf_ready_streak = 1u;
        }
    } else {
        s->pdaf_ready_streak = 0u;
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

    if (haf_idle) {
        s->peak_streak = 0;
        if (s->had_active_run) {
            if (s->idle_frames_since_run < 1000u) ++s->idle_frames_since_run;
            if (track_moving && s->idle_frames_since_run <= 3u) {
                s->run_had_track_move = 1;
            }
            /* Grade focus outcome on 3rd settled idle frame (~50 ms after motor stop)
             * using STRICTLY SAME-SCENE pre_run_fv vs post-jump cur_fv! */
            if (s->idle_frames_since_run == 3u) {
                if (s->last_run_promoted_pdaf) {
                    int32_t moved_steps = cur_lens_pos - s->pre_run_lens_pos;
                    if (moved_steps < 0) moved_steps = -moved_steps;
                    int tracked_pan_ok = (s->run_had_track_move &&
                                          fdelta < (t.deadband_fdelta * 1.50f) &&
                                          conf_level >= 2 &&
                                          (s->pre_run_fv < 15ULL || cur_fv * 100ULL >= s->pre_run_fv * 55ULL));
                    int fv_dropped = (!tracked_pan_ok && s->pre_run_fv >= 15ULL && cur_fv > 0ULL &&
                                      cur_fv * 100ULL < s->pre_run_fv * (moved_steps >= 8 ? 88ULL : 84ULL));
                    int fv_cum_dropped = (!tracked_pan_ok && s->locked_fv >= 20ULL && moved_steps >= 5 &&
                                          cur_fv > 0ULL && cur_fv < s->pre_run_fv &&
                                          cur_fv * 100ULL < s->locked_fv * 84ULL);
                    int fv_improved = (s->pre_run_fv >= 15ULL && cur_fv * 100ULL >= s->pre_run_fv * 102ULL);
                    int fv_held_in_focus = (s->pre_run_fv >= 15ULL && cur_fv * 100ULL >= s->pre_run_fv * 95ULL &&
                                            fdelta < (t.deadband_fdelta * 1.40f));
                    if (fv_dropped || fv_cum_dropped) {
                        /* PDAF direct jump made THIS SAME SCENE noticeably softer!
                         * Request 1-shot CDAF rescue (with 380ms TTL) without permanently banning PDAF. */
                        s->pdaf_trust -= 20;
                        if (s->pdaf_trust < 25) s->pdaf_trust = 25;
                        s->cdaf_verify_needed = 1;
                        s->cdaf_verify_set_us = now_us;
                        s->soft_direct_streak = 0;
                        s->pdaf_consec_direct = 0;
                        ++s->pdaf_fv_rejects;
                    } else if (fv_improved) {
                        /* CDAF FV confirms PDAF 1-step jump nailed sharpness! */
                        s->pdaf_trust += 10;
                        if (s->pdaf_trust > 100) s->pdaf_trust = 100;
                        s->soft_direct_streak = 0;
                        if (cur_fv > 0ULL) s->locked_fv = cur_fv;
                        ++s->pdaf_fv_passes;
                    } else if (fv_held_in_focus || tracked_pan_ok) {
                        s->pdaf_trust += 10;
                        if (s->pdaf_trust > 100) s->pdaf_trust = 100;
                        s->soft_direct_streak = 0;
                        if (tracked_pan_ok) {
                            /* 3D-Tracking ROI slid onto new texture -> adopt new sharp reference */
                            if (cur_fv > 0ULL) s->locked_fv = cur_fv;
                        } else if (cur_fv > s->locked_fv || s->locked_fv == 0ULL) {
                            s->locked_fv = cur_fv;
                        }
                        ++s->pdaf_fv_passes;
                    } else {
                        /* Mediocre / mildly softer jump (84..95%): NEVER ratchet locked_fv
                         * downward (prevents boiling-the-frog drift across small jumps!). */
                        if (s->locked_fv == 0ULL && cur_fv > 0ULL) {
                            s->locked_fv = cur_fv;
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
                } else {
                    /* CDAF completed a verified sharp optical peak! */
                    if (cur_fv > 0ULL) s->locked_fv = cur_fv;
                    s->cdaf_verify_needed = 0;
                    s->cdaf_verify_set_us = 0;
                    s->soft_direct_streak = 0;
                    s->pdaf_consec_direct = 0;
                    /* Re-arm pdaf_trust so future real distance changes still enjoy PDAF 1-step! */
                    if (s->pdaf_trust < 55) s->pdaf_trust = 55;
                    /* Live PDAF Bias Detector: if PDAF STILL claims defocus right at a
                     * brand-new CDAF sharp peak, suppress biased drift in THAT direction
                     * while FV remains sharp (without killing PDAF for future scenes!). */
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
            (now_us - s->last_direct_promo_us) > 400000ULL) {
            s->pdaf_osc_count = 0;
            s->last_run_promoted_pdaf = 0;
        }
    } else if (s->prev_haf_idle) {
        /* Fresh AF-C run just started */
        s->had_active_run = 1;
        s->idle_frames_since_run = 0;
        s->pre_run_fv = cur_fv;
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
}

static inline int afc_phase_filter_score(struct AfcPhaseState *s, int mode, int alg,
                                         int original_score, uint64_t now_us,
                                         uint32_t elapsed_since_done_ms,
                                         int track_moving) {
    if (!s) return original_score;
    struct AfcPhaseTuning t = afc_phase_tuning(mode);
    int fresh = afc_phase_fresh(s, now_us);
    int fv_mild = afc_phase_fv_drop_mild(s);
    int fv_strong = afc_phase_fv_drop_strong(s);
    int cdaf_rescue = afc_phase_cdaf_verify_active(s, now_us);

    /* Never block retriggering if CDAF FV proves the image went blurry or needs rescue! */
    if (cdaf_rescue || fv_strong) {
        if (alg == 0 && original_score > 0 && original_score < 5 && cdaf_rescue) {
            return 5;
        }
        return original_score;
    }

    if (alg == 1) {
        /* Rev 10: Active PDAF-Primary Independent Trigger!
         * Stock _exec_pdaf_afc_process caps rlt==2 at score=4 (vetoed by CDAF's -1!)
         * and drops real fast motion to score=0 via its inter-frame jump rejector.
         * We enforce all safety gates ourselves and promote verified defocus to:
         *   +6  (overrides CDAF's -1 veto -> total >= 5 -> triggers via is_ready)
         *   +12 (fast-lane >= 10 -> bypasses stock is_ready cooldown on urgent/hot motion). */
        if (!fresh || s->last_conf_level < 2) {
            if (original_score > 0) {
                ++s->suppressed_low_info;
                return 0;
            }
            return original_score;
        }
        /* Suppress known static PDAF near/far bias while optical CDAF FV remains sharp! */
        if (afc_phase_bias_active(s, now_us) && s->last_sign != 0 &&
            s->last_sign == s->pdaf_bias_sign &&
            s->last_fdelta < (s->pdaf_bias_fdelta * 1.45f)) {
            if (original_score > 0) ++s->suppressed_pdaf_bias;
            return original_score < 0 ? original_score : 0;
        }
        if (s->last_fdelta < t.deadband_fdelta) {
            if (original_score > 0) ++s->suppressed_deadband;
            return original_score < 0 ? original_score : 0;
        }
        /* Don't spam-trigger when already pegged at physical lens end-stop in that direction */
        if (s->last_inf_pos < s->last_near_pos) {
            if ((s->last_sign < 0 && s->last_lens_pos <= s->last_inf_pos + 2) ||
                (s->last_sign > 0 && s->last_lens_pos >= s->last_near_pos - 2)) {
                return original_score < 0 ? original_score : 0;
            }
        }

        int hot = afc_phase_hot_tracking(s, now_us);
        int32_t req_conf = t.pdaf_min_raw_conf + (s->last_multi_depth ? t.multi_depth_margin : 0);
        int clean_snr = (s->last_periodic == 0 && s->last_raw_conf >= req_conf);

        unsigned confirm = t.confirm_frames;
        if (hot || track_moving) {
            if (mode == 0) confirm = 1u;
            else if (mode == 1) confirm = hot ? 1u : 2u;
            else if (confirm > 3u) confirm = 3u;
        }

        /* Fast-lane (+12): urgent large defocus OR hot-state continuous tracking!
         * Enforce minimum settle time (>= pdaf_followup_ms, floor 30ms) so motor + sensor
         * always settle >= 2 frames before re-firing. */
        uint32_t fast_hold = t.pdaf_followup_ms < 30u ? 30u : t.pdaf_followup_ms;
        if (clean_snr && elapsed_since_done_ms >= fast_hold &&
            ((s->urgent_streak >= (mode == 0 ? 1u : 2u)) ||
             (hot && s->same_sign_streak >= confirm) ||
             (track_moving && mode != 2 && s->same_sign_streak >= confirm &&
              s->last_raw_conf >= t.pdaf_urgent_raw_conf))) {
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

        /* Confirmed clean PDAF defocus -> +6 (overrides CDAF's -1 in-focus veto!) */
        if (clean_snr) {
            int indep_score = (mode == 2) ? 5 : 6;
            if (original_score < indep_score) {
                ++s->pdaf_indep_triggers;
                return indep_score;
            }
            return original_score;
        }

        return original_score > 0 ? original_score : 0;
    }

    if (alg == 0 && original_score > 0) {
        /* CDAF AFC score filtering: ONLY suppress static CDAF contrast flicker when
         * hardware CDAF FV is STILL SHARP (>= 88% of locked_fv) AND fresh reliable PDAF
         * confirms subject is inside focus deadband. */
        if (!fv_mild && fresh && s->last_conf_level >= 2 && s->last_periodic == 0 &&
            s->last_raw_conf >= t.pdaf_min_raw_conf) {
            float cdaf_guard = track_moving
                ? (t.deadband_fdelta * 0.75f)
                : (!s->last_imu_moving ? t.static_cdaf_suppress_fdelta : 0.0f);
            if (cdaf_guard > 0.0f && s->last_fdelta < cdaf_guard) {
                ++s->suppressed_static_cdaf;
                return 0;
            }
        }
    }

    return original_score;
}

static inline int afc_phase_filter_ready(struct AfcPhaseState *s, int mode, int original_ready,
                                         uint64_t now_us, uint32_t elapsed_since_done_ms,
                                         int track_moving) {
    if (!s || original_ready != 1) return original_ready;
    struct AfcPhaseTuning t = afc_phase_tuning(mode);
    int fresh = afc_phase_fresh(s, now_us);

    /* Immediate bypass on CDAF sharpness drop, PDAF-miss rescue, or urgent distance jump. */
    if (afc_phase_cdaf_verify_active(s, now_us) || afc_phase_fv_drop_strong(s)) {
        return 1;
    }
    if (fresh && s->urgent_streak >= (mode == 0 ? 1u : 2u) && elapsed_since_done_ms >= 30u) {
        return 1;
    }
    uint32_t hold_ms = t.post_lock_ms;
    if ((afc_phase_hot_tracking(s, now_us) || s->last_run_promoted_pdaf) &&
        fresh && s->last_conf_level >= 2 &&
        s->last_fdelta >= t.deadband_fdelta && t.pdaf_followup_ms < hold_ms) {
        hold_ms = t.pdaf_followup_ms;
    }
    if (track_moving) {
        uint32_t trk_hold = (mode == 0) ? 45u : (mode == 1) ? 85u : 170u;
        if (trk_hold < hold_ms) hold_ms = trk_hold;
    }
    if (elapsed_since_done_ms < hold_ms) {
        ++s->suppressed_cooldown;
        return 0;
    }
    return 1;
}

/* Sony A7R III / Nikon Z7-style Active PDAF-Primary Direct Drive + Bounded 1st-Order Feedforward.
 * Promotes rlt==2 (80 -> 120) on Frame 1 whenever PDAF SNR, bounds & trust are healthy,
 * adds safe latency lead on consecutive same-direction motion (writing adjusted peak into *peak_pos_io),
 * protects Face/Eye AF, and immediately yields 1-shot CDAF rescue if same-scene FV drops. */
static inline uint8_t afc_phase_filter_peak_conf(struct AfcPhaseState *s, int mode,
                                                 int32_t *peak_pos_io, int32_t inf_pos, int32_t near_pos,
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
        /* Already natively high confidence (rlt == 3 -> 120) */
        s->last_run_promoted_pdaf = 1;
        return orig_conf;
    }

    /* Rev 9/10: Stock _exec_pdaf_afs_process does NOT clamp peak_pos on rlt==2!
     * Never promote an out-of-range peak (e.g. negative -327/-3328 beyond infinity)
     * or extreme far-out-of-focus defocus (>28 fdeltas) where PDAF slope saturates. */
    int32_t abs_def = defocus < 0 ? -defocus : defocus;
    float fdelta = (steps_per_fdelta > 0.01 && steps_per_fdelta < 100000.0)
        ? (float)((double)abs_def / steps_per_fdelta) : 0.0f;
    if ((inf_pos < near_pos && (peak_pos < inf_pos || peak_pos > near_pos)) ||
        fdelta > 28.0f) {
        s->peak_streak = 0;
        ++s->pdaf_fallback_low_conf;
        return orig_conf;
    }

    struct AfcPhaseTuning t = afc_phase_tuning(mode);
    int32_t min_conf = t.pdaf_min_raw_conf + (is_multi_depth ? t.multi_depth_margin : 0);
    int32_t min_trust = 35;
    if (face_active) {
        /* Small human eyes on sparse PDAF: require crisp SNR & trust, else CDAF fine-confirm */
        int32_t face_floor = (mode == 0) ? 20 : 24;
        if (min_conf < face_floor) min_conf = face_floor;
        min_trust = 50;
    }

    int sign = defocus > 0 ? 1 : (defocus < 0 ? -1 : 0);
    int biased_dir = afc_phase_bias_active(s, now_us) && sign != 0 && sign == s->pdaf_bias_sign;
    int cdaf_rescue = afc_phase_cdaf_verify_active(s, now_us);
    /* Only trigger a periodic CDAF audit after 10 direct runs if sharpness actually slipped */
    int periodic_audit = (s->pdaf_consec_direct >= 10u && afc_phase_fv_drop_mild(s));

    if (pdaf_conf_level < 2 || periodic_flag != 0 || raw_conf < min_conf ||
        cdaf_rescue || s->pdaf_trust < min_trust || biased_dir || periodic_audit) {
        s->peak_streak = 0;
        ++s->pdaf_fallback_low_conf;
        return orig_conf;
    }

    /* Update peak position consistency streak */
    int32_t tol = 28;
    if (steps_per_fdelta > 1.0 && steps_per_fdelta < 10000.0) {
        int32_t scaled = (int32_t)(steps_per_fdelta * 1.15);
        if (scaled < 18) scaled = 18;
        if (scaled > 140) scaled = 140;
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
    if (afc_phase_hot_tracking(s, now_us) && req_frames > 1u) {
        req_frames = 1u;
    }
    int ready_ok = (s->peak_streak >= req_frames) ||
                   (s->pdaf_ready_streak >= req_frames);
    if (!ready_ok) {
        return orig_conf;
    }

    /* Anti-oscillation guard */
    int is_new_jump = !continuous;
    if (is_new_jump && sign != 0 && s->last_direct_sign != 0 && sign == -s->last_direct_sign &&
        s->last_direct_promo_us != 0 && now_us >= s->last_direct_promo_us &&
        (now_us - s->last_direct_promo_us) <= 260000ULL && fdelta < 3.5f) {
        ++s->pdaf_osc_count;
        if (s->pdaf_osc_count >= 2u) {
            s->pdaf_osc_count = 0;
            s->last_direct_sign = 0;
            s->vel_prev_sign = 0;
            s->cdaf_verify_needed = 1;
            s->cdaf_verify_set_us = now_us;
            ++s->pdaf_fallback_osc;
            return orig_conf;
        }
    } else if (is_new_jump && sign != 0 && sign == s->last_direct_sign) {
        s->pdaf_osc_count = 0;
    }

    /* Rev 10: Bounded 1st-Order Velocity Feedforward for continuously approaching/receding subjects.
     * Only active when:
     *  - mode has ff_lead_s > 0 (Fast: 42ms, Medium: 32ms, Steady: 0)
     *  - fresh new jump in the EXACT same direction as previous PDAF jump within [60ms, 450ms]
     *  - both previous and current jumps are real depth travel (>= 1.5 f-deltas)
     *  - clean SNR, high trust (>= 50), zero oscillation, peak displacement matches defocus sign
     *  - double-clamped to <= ff_max_ratio * abs(defocus) AND <= ff_max_fdelta * spf, inside [inf, near]. */
    if (is_new_jump && t.ff_lead_s > 0.0f && sign != 0 &&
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
        s->vel_prev_peak = peak_pos; /* Record raw measured peak (not predicted!) so velocity never self-amplifies */
        s->vel_prev_defocus = defocus;
        s->vel_prev_sign = sign;
    }
    if (sign != 0) s->last_direct_sign = sign;
    s->last_direct_promo_us = now_us;
    s->last_run_promoted_pdaf = 1;
    ++s->pdaf_direct_promotions;
    return target_thr;
}

/* Rev 9: Sanitize _dir_stage_get_peak outputs when PDAF (alg==1) wins in AF-C.
 * Stock _exec_pdaf_afs_process pushes CMD_SCAN (3) on its rlt==2 branch whenever
 * continuous scan mode is active. If that CMD_SCAN leaks into policy_ctx+0x34
 * (dir_stage_lens_cmd) or policy_ctx+0x9c (goto_peak_cmd -> haf+0x114), stock
 * haf_machine_run overwrites pos=peak & byte[8]=0xff without resetting cmd_type=1,
 * causing lens_ctrl_set_focus_cmd to fire SetFocusScan(peak, speed=255) which
 * crawls continuously toward near (+4 steps/frame) for 5-8+ seconds! */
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
    if (*goto_cmd_type != 1u || *dir_cmd_type != 1u) {
        *dir_cmd_type = 1u;
        *dir_cmd_pos = peak;
        *dir_cmd_param = 0u;
        *goto_cmd_type = 1u;
        *goto_cmd_pos = peak;
        *goto_cmd_param = 0u;
        if (s) ++s->pdaf_scan_cmd_sanitized;
        return 1;
    }
    return 0;
}

#endif
