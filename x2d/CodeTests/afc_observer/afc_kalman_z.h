/* X2D 4.2.0: Rev 28 Motor-Slew-Aware 1D Z-Axis Kinematic Kalman Filter
 * & Continuous 60 Hz Candidate-Plane Confirmation Tracker.
 *
 * Solves three empirical failure modes measured in real X2D cam.log:
 *   1. MCU-to-ISP lens-position skew (~0.22 frames * v_lens) during fast STM slews
 *      previously differentiated into fake >200 F-delta/s Z-velocity and drove
 *      15 Hz mid-flight ping-pong reversals.
 *   2. Resetting peak_streak on haf_idle made bg_jump_risk (4-5 frames) deadlock
 *      permanently on handheld shooting because dir_stage runs were >80ms apart.
 *   3. Near-focus PSR confidence dips looked like AF failure instead of clean
 *      zero-crossings on sharp subjects.
 *
 * Pure freestanding C11 header (zero libm, zero heap). */
#ifndef X2D_AFC_KALMAN_Z_H
#define X2D_AFC_KALMAN_Z_H

#include <stdint.h>

static inline double afc_kz_absd(double v) { return v < 0.0 ? -v : v; }
static inline double afc_kz_clampd(double v, double lo, double hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

struct AfcKalmanZ {
    /* 2-state kinematic Kalman vector: [pos (steps), vel (steps/s)] */
    double   pos;
    double   vel;
    double   p00;
    double   p01;
    double   p11;
    int      initialized;
    uint64_t last_us;

    /* Motor slew estimator (steps per 16.667ms frame) */
    int32_t  prev_lens_pos;
    uint64_t prev_lens_us;
    double   lens_vel_spf;       /* Instantaneous signed motor speed (steps/frame) */
    int      has_prev_lens;

    /* Continuous 60 Hz candidate-plane confirmation (NEVER resets on haf_idle!) */
    int32_t  cand_pos;
    uint64_t cand_us;
    unsigned cand_streak;

    /* Skew-compensated latest measurement & monotonic pursuit window */
    double   last_z_corr;
    double   prev_meas;
    double   eff_vel_sps;
    double   hist_pos[6];
    uint64_t hist_us[6];
    unsigned hist_len;
    unsigned hist_idx;
    unsigned stall_frames;
    unsigned adv_frames;
    unsigned coast_frames;
    int      vel_sign;
    unsigned vel_streak;
};

static inline void afc_kalman_z_reset(struct AfcKalmanZ *kz) {
    if (!kz) return;
    kz->pos = 0.0;
    kz->vel = 0.0;
    kz->p00 = 0.0;
    kz->p01 = 0.0;
    kz->p11 = 0.0;
    kz->initialized = 0;
    kz->last_us = 0ULL;
    kz->prev_lens_pos = 0;
    kz->prev_lens_us = 0ULL;
    kz->lens_vel_spf = 0.0;
    kz->has_prev_lens = 0;
    kz->cand_pos = 0;
    kz->cand_us = 0ULL;
    kz->cand_streak = 0u;
    kz->last_z_corr = 0.0;
    kz->prev_meas = 0.0;
    kz->eff_vel_sps = 0.0;
    kz->hist_len = 0u;
    kz->hist_idx = 0u;
    kz->stall_frames = 0u;
    kz->adv_frames = 0u;
    kz->coast_frames = 0u;
    kz->vel_sign = 0;
    kz->vel_streak = 0u;
}

static inline void afc_kalman_z_soft_reset_track(struct AfcKalmanZ *kz, double z_snap, uint64_t now_us) {
    if (!kz) return;
    kz->pos = z_snap;
    kz->vel = 0.0;
    kz->p00 = 40.0;
    kz->p01 = 0.0;
    kz->p11 = 2000.0;
    kz->prev_meas = z_snap;
    kz->eff_vel_sps = 0.0;
    kz->hist_pos[0] = z_snap;
    kz->hist_us[0] = now_us;
    kz->hist_len = 1u;
    kz->hist_idx = 0u;
    kz->stall_frames = 0u;
    kz->adv_frames = 0u;
    kz->vel_sign = 0;
    kz->vel_streak = 0u;
    kz->initialized = 1;
    kz->last_us = now_us;
}

/* Compute skew-compensated target plane from raw (cur_lens_pos + defocus) and motor slew rate.
 * Eliminates the ~0.22-frame MCU-to-ISP lens-position lag during fast STM motion. */
static inline double afc_kalman_z_deskew(int32_t cur_lens_pos, int32_t defocus,
                                         double v_frame, int32_t inf_pos, int32_t near_pos) {
    double z = (double)cur_lens_pos + (double)defocus;
    double av = afc_kz_absd(v_frame);
    if (av > 12.0) {
        double sgn = v_frame > 0.0 ? 1.0 : -1.0;
        z -= 0.22 * sgn * (av - 12.0);
    }
    if (inf_pos < near_pos) {
        z = afc_kz_clampd(z, (double)inf_pos - 20.0, (double)near_pos + 20.0);
    }
    return z;
}

static inline void afc_kalman_z_update_lens_vel(struct AfcKalmanZ *kz,
                                                int32_t cur_lens_pos,
                                                uint64_t now_us) {
    if (!kz) return;
    if (kz->has_prev_lens && now_us > kz->prev_lens_us) {
        double dt_s = (double)(now_us - kz->prev_lens_us) * 1e-6;
        if (dt_s >= 0.004 && dt_s <= 0.120) {
            double v = (double)(cur_lens_pos - kz->prev_lens_pos) * (0.016667 / dt_s);
            kz->lens_vel_spf = afc_kz_clampd(v, -260.0, 260.0);
        } else if (dt_s > 0.120) {
            kz->lens_vel_spf = 0.0;
        }
    } else {
        kz->lens_vel_spf = 0.0;
    }
    kz->prev_lens_pos = cur_lens_pos;
    kz->prev_lens_us = now_us;
    kz->has_prev_lens = 1;
}

static inline void afc_kalman_z_update_candidate(struct AfcKalmanZ *kz,
                                                 double z_corr, double spf_eff,
                                                 uint64_t now_us) {
    if (!kz) return;
    int32_t zp = (int32_t)(z_corr >= 0.0 ? (z_corr + 0.5) : (z_corr - 0.5));
    int32_t tol = (int32_t)(spf_eff * 1.45);
    if (tol < 18) tol = 18;
    if (tol > 180) tol = 180;
    int32_t diff = zp - kz->cand_pos;
    if (diff < 0) diff = -diff;
    int cont = (kz->cand_streak > 0u && kz->cand_us != 0ULL &&
                now_us >= kz->cand_us && (now_us - kz->cand_us) <= 90000ULL);
    if (cont && diff <= tol) {
        if (kz->cand_streak < 1000u) ++kz->cand_streak;
    } else {
        kz->cand_streak = 1u;
    }
    kz->cand_pos = zp;
    kz->cand_us = now_us;
}

/* Main 60 Hz Kalman predict + update + monotonic pursuit validator.
 * Called from afc_phase_on_pdaf on every frame (idle or active!). */
static inline void afc_kalman_z_step(struct AfcKalmanZ *kz,
                                     int clean_pdaf,
                                     int32_t cur_lens_pos,
                                     int32_t defocus,
                                     int32_t raw_conf,
                                     int32_t is_multi_depth,
                                     float fdelta,
                                     int contrast_sharp,
                                     int32_t inf_pos,
                                     int32_t near_pos,
                                     double spf_eff,
                                     int32_t xy_scale_rate_milli,
                                     uint64_t last_cmd_ts_us,
                                     uint64_t now_us) {
    if (!kz) return;
    afc_kalman_z_update_lens_vel(kz, cur_lens_pos, now_us);

    double v_frame = kz->lens_vel_spf;
    double abs_vf = afc_kz_absd(v_frame);
    double z_corr = afc_kalman_z_deskew(cur_lens_pos, defocus, v_frame, inf_pos, near_pos);
    kz->last_z_corr = z_corr;

    int z_bounds_ok = (inf_pos >= near_pos) ||
                      (z_corr >= (double)inf_pos - 20.0 && z_corr <= (double)near_pos + 20.0);

    if (!clean_pdaf || !z_bounds_ok) {
        if (kz->coast_frames < 10u) ++kz->coast_frames;
        kz->vel *= 0.82;
        kz->eff_vel_sps *= 0.82;
        if (kz->coast_frames > 2u) {
            kz->vel_streak = 0u;
            kz->vel_sign = 0;
            kz->eff_vel_sps = 0.0;
        }
        return;
    }

    kz->coast_frames = 0u;
    afc_kalman_z_update_candidate(kz, z_corr, spf_eff, now_us);

    int cmd_recent = (last_cmd_ts_us != 0ULL && now_us >= last_cmd_ts_us &&
                      (now_us - last_cmd_ts_us) < 50000ULL);
    int slewing = (abs_vf >= 18.0) || cmd_recent;

    if (!kz->initialized || now_us <= kz->last_us || (now_us - kz->last_us) > 180000ULL) {
        afc_kalman_z_soft_reset_track(kz, z_corr, now_us);
        return;
    }

    double dt_s = (double)(now_us - kz->last_us) * 1e-6;
    if (dt_s < 0.008 || dt_s > 0.180) {
        return;
    }

    double raw_dz = z_corr - kz->prev_meas;

    /* Predict */
    double pos_pred = kz->pos + kz->vel * dt_s;
    double q_pos = (0.35 * spf_eff) * (0.35 * spf_eff) * dt_s;
    double q_vel = (28.0 * spf_eff) * (28.0 * spf_eff) * dt_s;
    double p00 = kz->p00 + dt_s * (2.0 * kz->p01 + dt_s * kz->p11) + q_pos;
    double p01 = kz->p01 + dt_s * kz->p11;
    double p11 = kz->p11 + q_vel;

    double resid = z_corr - pos_pred;
    double abs_resid = afc_kz_absd(resid);

    /* Step-change reset ONLY when motor is stationary & new plane confirmed (>=2 frames) */
    if (abs_vf < 8.0 && abs_resid > spf_eff * 16.0 && kz->cand_streak >= 2u) {
        afc_kalman_z_soft_reset_track(kz, z_corr, now_us);
        return;
    }
    /* Guard against single-frame wild outlier while stationary: disarm pursuit immediately
     * so a sudden target switch never triggers runaway velocity prediction. */
    if (abs_vf < 8.0 && abs_resid > spf_eff * 18.0) {
        kz->eff_vel_sps = 0.0;
        kz->vel_sign = 0;
        kz->vel_streak = 0u;
        kz->prev_meas = z_corr;
        kz->last_us = now_us;
        return;
    }

    /* Composite confidence with near-focus PSR dip compensation */
    double c_snr = afc_kz_clampd((double)raw_conf / 40.0, 0.20, 2.50);
    if (fdelta <= 2.2f && contrast_sharp && c_snr < 0.95) {
        c_snr = 0.95;
    }
    if (is_multi_depth) {
        c_snr *= 0.60;
    }

    /* Measurement variance R (includes slew-skew variance term) */
    double base_sig = 0.85 * spf_eff;
    double slew_sig = 0.38 * abs_vf;
    double R = (base_sig * base_sig) / c_snr + (slew_sig * slew_sig);
    double S = p00 + R;
    if (S < 1e-6) S = 1e-6;

    double k0 = p00 / S;
    double k1 = p01 / S;

    /* CRITICAL ANTI-PING-PONG INVARIANT:
     * Never let motor-slew transients corrupt Kalman velocity estimate! */
    if (slewing) {
        k1 = 0.0;
        if (k0 > 0.35) k0 = 0.35;
    }

    kz->pos = pos_pred + k0 * resid;
    kz->vel = kz->vel + k1 * resid;

    /* Gentle optical scale-rate velocity prior nudge when YOLO box scaling agrees */
    if (!slewing && (xy_scale_rate_milli >= 180 || xy_scale_rate_milli <= -180)) {
        int s_rate = xy_scale_rate_milli > 0 ? 1 : -1;
        if ((kz->vel > 0.0 && s_rate > 0) || (kz->vel < 0.0 && s_rate < 0)) {
            double prior_mag = afc_kz_clampd((double)(xy_scale_rate_milli > 0 ? xy_scale_rate_milli : -xy_scale_rate_milli) * 0.015 * spf_eff, 0.0, spf_eff * 60.0);
            kz->vel = 0.88 * kz->vel + 0.12 * (double)s_rate * prior_mag;
        }
    }

    double max_v = spf_eff * 120.0;
    kz->vel = afc_kz_clampd(kz->vel, -max_v, max_v);

    /* Joseph-like simplified covariance update (clamped positive) */
    kz->p00 = (1.0 - k0) * p00;
    kz->p01 = (1.0 - k0) * p01;
    kz->p11 = p11 - k1 * p01;
    if (kz->p00 < 0.5) kz->p00 = 0.5;
    if (kz->p00 > 20000.0) kz->p00 = 20000.0;
    if (kz->p11 < 50.0) kz->p11 = 50.0;
    if (kz->p11 > 500000.0) kz->p11 = 500000.0;

    /* Ring buffer on skew-compensated z_corr for monotonic pursuit validation */
    kz->hist_idx = (kz->hist_idx + 1u) % 6u;
    kz->hist_pos[kz->hist_idx] = z_corr;
    kz->hist_us[kz->hist_idx] = now_us;
    if (kz->hist_len < 6u) ++kz->hist_len;

    unsigned span = kz->hist_len >= 5u ? 4u : (kz->hist_len > 1u ? kz->hist_len - 1u : 0u);
    double win_vel_sps = 0.0;
    double net_dz = 0.0;
    double net_dt = 0.0;
    if (span >= 3u) {
        unsigned old_idx = (kz->hist_idx + 6u - span) % 6u;
        net_dz = z_corr - kz->hist_pos[old_idx];
        if (now_us > kz->hist_us[old_idx]) {
            net_dt = (double)(now_us - kz->hist_us[old_idx]) * 1e-6;
            if (net_dt >= 0.030) win_vel_sps = net_dz / net_dt;
        }
    }

    double abs_net_dz = afc_kz_absd(net_dz);
    double abs_wv = afc_kz_absd(win_vel_sps);
    double abs_kv = afc_kz_absd(kz->vel);
    int ws = (win_vel_sps > 0.0) ? 1 : ((win_vel_sps < 0.0) ? -1 : 0);
    int ks = (kz->vel > 0.0) ? 1 : ((kz->vel < 0.0) ? -1 : 0);

    if (slewing) {
        /* While slewing, preserve pre-move pursuit velocity without letting skew corrupt it */
        if (kz->vel_sign != 0 && kz->stall_frames < 2u) {
            kz->eff_vel_sps = 0.90 * kz->eff_vel_sps + 0.10 * kz->vel;
        }
        kz->prev_meas = z_corr;
        kz->last_us = now_us;
        return;
    }

    int advancing = (ks != 0) && ((ks > 0 && raw_dz >= 1.0) || (ks < 0 && raw_dz <= -1.0));
    int sharp_rev = (ws != 0) && ((ws > 0 && raw_dz <= -spf_eff * 0.8) ||
                                  (ws < 0 && raw_dz >= spf_eff * 0.8));
    if (advancing) {
        kz->stall_frames = 0u;
        if (kz->adv_frames < 100u) ++kz->adv_frames;
    } else if (sharp_rev) {
        kz->stall_frames = 2u;
        kz->adv_frames = 0u;
    } else {
        if (kz->stall_frames < 10u) ++kz->stall_frames;
        if (kz->stall_frames >= 2u) kz->adv_frames = 0u;
    }

    int xy_scale_agrees = ((ws > 0 && xy_scale_rate_milli >= 120) ||
                           (ws < 0 && xy_scale_rate_milli <= -120));
    double req_net_fd = xy_scale_agrees ? 1.1 : 1.4;
    double req_wv_fd  = xy_scale_agrees ? 2.2 : 2.8;
    if (span >= 3u && net_dt >= 0.030 && ws != 0 && ws == ks &&
        kz->adv_frames >= 2u &&
        abs_net_dz >= spf_eff * req_net_fd && (abs_wv / spf_eff) >= req_wv_fd &&
        (abs_kv / spf_eff) >= 2.0 && kz->stall_frames < 2u) {
        kz->eff_vel_sps = 0.55 * kz->vel + 0.45 * win_vel_sps;
        if (ws == kz->vel_sign) {
            if (kz->vel_streak < 1000u) ++kz->vel_streak;
        } else {
            kz->vel_sign = ws;
            kz->vel_streak = 2u;
        }
    } else if (kz->stall_frames >= 2u || ws != ks || abs_net_dz < spf_eff * 1.0) {
        kz->vel *= 0.25;
        kz->eff_vel_sps = 0.0;
        kz->vel_sign = 0;
        kz->vel_streak = 0u;
    }

    kz->prev_meas = z_corr;
    kz->last_us = now_us;
}

#endif
