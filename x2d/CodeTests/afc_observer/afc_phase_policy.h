/* X2D 4.2.0: Plan A AF-C Stability (Deadband + Hysteresis + Low-Info Gate)
 * and PDAF-First Direct Drive policy. Pure C11 logic for host unit tests and
 * on-device camera-service execution. */
#ifndef X2D_AFC_PHASE_POLICY_H
#define X2D_AFC_PHASE_POLICY_H

#include <stdint.h>

struct AfcPhaseTuning {
    float deadband_fdelta;            /* PDAF abs(defocus)/fdelta below this suppresses retrigger */
    float static_cdaf_suppress_fdelta;/* When IMU still & PDAF <= this, suppress CDAF ghost retrigger */
    float urgent_fdelta;              /* Large high-conf defocus bypasses post-lock cooldown */
    unsigned confirm_frames;          /* Consecutive same-sign PDAF frames needed to trigger */
    unsigned post_lock_ms;            /* Minimum hold time after AF lock completes */
    unsigned pdaf_direct_frames;      /* Consistent conf>=2 peak frames needed for PDAF direct drive */
};

static inline struct AfcPhaseTuning afc_phase_tuning(int mode) {
    struct AfcPhaseTuning t;
    if (mode == 0) {
        /* 快速 (Fast) */
        t.deadband_fdelta = 0.75f;
        t.static_cdaf_suppress_fdelta = 0.50f;
        t.urgent_fdelta = 2.50f;
        t.confirm_frames = 2;
        t.post_lock_ms = 120;
        t.pdaf_direct_frames = 1;
    } else if (mode == 2) {
        /* 稳健 (Steady) */
        t.deadband_fdelta = 2.10f;
        t.static_cdaf_suppress_fdelta = 2.10f;
        t.urgent_fdelta = 5.50f;
        t.confirm_frames = 6;
        t.post_lock_ms = 520;
        t.pdaf_direct_frames = 2;
    } else {
        /* 中等 (Medium, default) */
        t.deadband_fdelta = 1.35f;
        t.static_cdaf_suppress_fdelta = 1.35f;
        t.urgent_fdelta = 4.00f;
        t.confirm_frames = 4;
        t.post_lock_ms = 280;
        t.pdaf_direct_frames = 2;
    }
    return t;
}

struct AfcPhaseState {
    uint64_t last_pdaf_us;
    int32_t last_defocus;
    uint32_t last_conf_level;
    float last_fdelta;
    int last_sign;
    int last_imu_moving;
    unsigned same_sign_streak;
    unsigned urgent_streak;
    /* PDAF direct-peak consistency inside an active AF-C run */
    uint64_t last_peak_us;
    int32_t last_peak_pos;
    unsigned peak_streak;
    /* Telemetry counters */
    uint32_t suppressed_low_info;
    uint32_t suppressed_deadband;
    uint32_t suppressed_static_cdaf;
    uint32_t suppressed_cooldown;
    uint32_t pdaf_direct_promotions;
};

static inline int afc_phase_fresh(const struct AfcPhaseState *s, uint64_t now_us) {
    return s && s->last_pdaf_us != 0 && now_us >= s->last_pdaf_us &&
           (now_us - s->last_pdaf_us) <= 120000ULL;
}

static inline void afc_phase_on_pdaf(struct AfcPhaseState *s, int mode, uint64_t now_us,
                                     int32_t defocus, uint32_t conf_level, float fdelta,
                                     int imu_moving, int haf_idle) {
    if (!s) return;
    struct AfcPhaseTuning t = afc_phase_tuning(mode);
    if (fdelta < 0.0f) fdelta = -fdelta;
    int sign = defocus > 0 ? 1 : (defocus < 0 ? -1 : 0);
    int continuous = s->last_pdaf_us != 0 && now_us >= s->last_pdaf_us &&
                     (now_us - s->last_pdaf_us) <= 120000ULL;

    if (conf_level < 2 || sign == 0 || fdelta < t.deadband_fdelta) {
        s->same_sign_streak = 0;
        s->urgent_streak = 0;
    } else if (continuous && sign == s->last_sign) {
        if (s->same_sign_streak < 1000u) ++s->same_sign_streak;
        if (conf_level >= 3 && fdelta >= t.urgent_fdelta) {
            if (s->urgent_streak < 1000u) ++s->urgent_streak;
        } else {
            s->urgent_streak = 0;
        }
    } else {
        s->same_sign_streak = 1;
        s->urgent_streak = (conf_level >= 3 && fdelta >= t.urgent_fdelta) ? 1u : 0u;
    }

    if (haf_idle) {
        s->peak_streak = 0;
    }

    s->last_pdaf_us = now_us;
    s->last_defocus = defocus;
    s->last_conf_level = conf_level;
    s->last_fdelta = fdelta;
    s->last_sign = sign;
    s->last_imu_moving = imu_moving ? 1 : 0;
}

static inline int afc_phase_filter_score(struct AfcPhaseState *s, int mode, int alg,
                                         int original_score, uint64_t now_us,
                                         int track_moving) {
    if (!s || original_score <= 0) return original_score;
    struct AfcPhaseTuning t = afc_phase_tuning(mode);
    int fresh = afc_phase_fresh(s, now_us);

    if (alg == 1) {
        /* PDAF AFC score filtering: NO 4->5 boosting, enforce low-info + deadband + streak */
        if (!fresh || s->last_conf_level < 2) {
            ++s->suppressed_low_info;
            return 0;
        }
        float deadband = track_moving ? (t.deadband_fdelta * 0.65f) : t.deadband_fdelta;
        if (s->last_fdelta < deadband) {
            ++s->suppressed_deadband;
            return 0;
        }
        if (s->urgent_streak >= 2) {
            return original_score;
        }
        unsigned confirm = track_moving ? (t.confirm_frames > 2 ? 2u : t.confirm_frames) : t.confirm_frames;
        if (s->same_sign_streak < confirm) {
            ++s->suppressed_deadband;
            return original_score > 1 ? 1 : original_score;
        }
        return original_score;
    }

    if (alg == 0) {
        /* CDAF AFC score filtering: suppress ghost contrast flicker when camera is still
         * and fresh high/med-confidence PDAF confirms subject is inside focus deadband. */
        if (fresh && !s->last_imu_moving && !track_moving && s->last_conf_level >= 2 &&
            s->last_fdelta < t.static_cdaf_suppress_fdelta) {
            ++s->suppressed_static_cdaf;
            return 0;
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

    /* Urgent real distance jump bypasses post-lock hold */
    if (fresh && s->urgent_streak >= 2) {
        return 1;
    }
    uint32_t hold_ms = track_moving ? (t.post_lock_ms < 80u ? t.post_lock_ms : 80u) : t.post_lock_ms;
    if (elapsed_since_done_ms < hold_ms) {
        ++s->suppressed_cooldown;
        return 0;
    }
    /* In Medium/Steady modes, reject triggering during a static zero-confidence PDAF blackout */
    if (mode >= 1 && fresh && !s->last_imu_moving && !track_moving && s->last_conf_level == 0) {
        ++s->suppressed_low_info;
        return 0;
    }
    return 1;
}

static inline uint8_t afc_phase_filter_peak_conf(struct AfcPhaseState *s, int mode,
                                                 int32_t peak_pos, uint8_t orig_conf,
                                                 uint8_t direct_en, uint8_t direct_thr,
                                                 uint32_t pdaf_conf_level, double steps_per_fdelta,
                                                 uint64_t now_us) {
    if (!s || !direct_en || direct_thr == 0 || orig_conf == 0 || orig_conf >= direct_thr) {
        return orig_conf;
    }
    if (pdaf_conf_level < 2) {
        s->peak_streak = 0;
        return orig_conf;
    }
    struct AfcPhaseTuning t = afc_phase_tuning(mode);
    int32_t tol = 24;
    if (steps_per_fdelta > 1.0 && steps_per_fdelta < 10000.0) {
        int32_t scaled = (int32_t)(steps_per_fdelta * 0.85);
        if (scaled < 16) scaled = 16;
        if (scaled > 120) scaled = 120;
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

    if (s->peak_streak >= t.pdaf_direct_frames) {
        ++s->pdaf_direct_promotions;
        return direct_thr;
    }
    return orig_conf;
}

#endif
