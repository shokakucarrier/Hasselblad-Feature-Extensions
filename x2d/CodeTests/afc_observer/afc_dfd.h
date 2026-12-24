/* X2D 4.2.0: Production On-Camera Depth-from-Defocus (DFD) Blind-PDAF Assist Engine.
 *
 * 100% on-camera, real-time, freestanding C (zero libm / zero disk I/O during AF-C frames).
 *
 * Physics & 3-Lens Empirical Calibration (XCD 135/2.8, 75/3.4, 28/4 on 43.8x32.9mm IMX461):
 *   On X2D 4.2.0, libaaa.so's live `spf` (steps_per_fdelta) scales linearly with effective working
 *   F-number (spf / N ≈ 1.88 across 135/2.8=5.30, 75/3.4=6.32, 28/4.0=7.52).
 *   In F-delta coordinates z = motor_pos / spf:
 *       sigma_px^2(z) = sigma_0^2 + kappa_fd^2 * (z - z*)^2
 *   The analytical on-camera prior:
 *       kappa_fd_prior^2(spf) = 0.0135 * (5.30 / spf)^2.5   (clamped [0.0020 .. 0.035])
 *   predicts every XCD lens out of the box (F2.5 V-series ~0.018, 135/2.8 ~0.0135, 75/3.4 ~0.0087,
 *   28/4 ~0.0056, 35-75@F4.5 ~0.0041), and online EMA self-calibration against confident PDAF
 *   automatically adapts to any individual lens copy, focus breathing, or bokeh asymmetry.
 *   Hot-swap / zoom changes (|spf - last_spf| / last_spf > 12%) reset calibration automatically.
 *
 * Safety & AF Integration:
 *   - Strictly gated to PDAF-blind / low-confidence / periodic fallback in AF-C only.
 *   - Requires high-SNR medium/large defocus (max_sig >= 1.2 px^2, |dsig2| >= 0.40, |dz| >= 1.5 F-delta).
 *   - Issues a conservative 75%-damped single hop (max +/-25 F-delta) into the PDAF capture zone.
 *   - Zero static wobble, zero interference when PDAF is confident, AF-S 100% untouched.
 */
#ifndef X2D_AFC_DFD_H
#define X2D_AFC_DFD_H

#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include "afc_roi_sharpness.h"

#define X2D_DFD_RING_N 12

struct X2dDfdSample {
    uint64_t ts_us;
    uint64_t roi_ts_us;
    int32_t  lens_pos;
    double   spf;
    double   sigma2;
    int32_t  pdaf_defocus;
    uint32_t pdaf_conf;
    int32_t  pdaf_periodic;
};

struct X2dDfdState {
    struct X2dDfdSample ring[X2D_DFD_RING_N];
    int      ring_head;
    int      ring_count;
    uint64_t last_roi_ts_us;
    uint64_t last_eval_ts_us;
    int32_t  last_inf_pos;
    int32_t  last_near_pos;

    /* On-camera analytical prior + online self-calibrated kappa_fd^2 (px^2 / F-delta^2) */
    double   prior_kappa2;
    double   kappa2_ema;
    double   last_spf;
    uint32_t calib_samples;

    /* Out-of-sample accuracy telemetry */
    uint32_t pairs_total;
    uint32_t dir_ok;
    double   sum_abs_err_fd;
    uint32_t last_sigma2_milli;

    /* Live blind-PDAF assist handoff */
    uint64_t assist_ts_us;
    int32_t  assist_target_pos;
    int      assist_valid;
    uint32_t assist_jumps;
    uint32_t assist_inflight;
};

static inline double x2d_dfd_fabs(double x) {
    return x < 0.0 ? -x : x;
}

static inline int32_t x2d_dfd_round_i32(double x) {
    return (x >= 0.0) ? (int32_t)(x + 0.5) : (int32_t)(x - 0.5);
}

/* Freestanding Newton-Raphson sqrt (zero libm dependency for -nostdlib libx2d_afc_phase.so) */
static inline double x2d_dfd_sqrt(double x) {
    if (x <= 0.0) return 0.0;
    double g = x > 1.0 ? x * 0.5 : 1.0;
    for (int i = 0; i < 6; ++i) {
        g = 0.5 * (g + x / g);
    }
    return g;
}

/* Analytical on-camera kappa_fd^2 prior from live libaaa.so `spf` (steps per 1 F-delta).
 * Calibrated on 43.8x32.9mm IMX461 across XCD 135/2.8 (5.30), 75/3.4 (6.32), and 28/4.0 (7.52). */
static inline double x2d_dfd_prior_k2_from_spf(double spf) {
    if (!(spf > 0.5 && spf < 500.0)) return 0.010;
    double r = 5.30 / spf;
    double k2 = 0.0135 * r * r * x2d_dfd_sqrt(r);
    if (k2 < 0.0020) k2 = 0.0020;
    if (k2 > 0.0350) k2 = 0.0350;
    return k2;
}

static inline void afc_dfd_init(struct X2dDfdState *st) {
    if (!st) return;
    memset(st, 0, sizeof(*st));
    st->prior_kappa2 = 0.0135;
    st->kappa2_ema   = 0.0135;
}

/* Feed one 60Hz AF-C frame into the on-camera DFD engine.
 * Computes blind-PDAF assist target when medium/large blur is well-conditioned, and
 * self-calibrates kappa_fd^2 online whenever PDAF provides confident ground truth. */
static inline int afc_dfd_on_frame(struct X2dDfdState *st,
                                   uint64_t ts_us,
                                   int32_t cur_pos, int32_t inf_pos, int32_t near_pos,
                                   double spf,
                                   int32_t pdaf_defocus, uint32_t pdaf_conf,
                                   int32_t pdaf_periodic,
                                   const struct X2dRoiSharpness *roi) {
    if (!st || !roi || !roi->valid || !roi->high_res || !roi->dfd_valid) return 0;
    if (!(spf > 0.05 && spf < 50000.0)) return 0;
    if (inf_pos >= near_pos || cur_pos < inf_pos || cur_pos > near_pos) return 0;

    /* Detect lens mount / hot-swap / zoom aperture shift via [inf,near] OR >12% spf change */
    int spf_changed = (st->last_spf > 0.05 &&
                       x2d_dfd_fabs(spf - st->last_spf) > st->last_spf * 0.12);
    int bounds_changed = (st->last_near_pos > st->last_inf_pos &&
                          (inf_pos != st->last_inf_pos || near_pos != st->last_near_pos));
    if (st->last_spf <= 0.05 || spf_changed || bounds_changed) {
        double prior = x2d_dfd_prior_k2_from_spf(spf);
        st->ring_count = 0;
        st->ring_head = 0;
        st->prior_kappa2 = prior;
        st->kappa2_ema = prior;
        st->calib_samples = 0;
        st->assist_valid = 0;
    }
    st->last_inf_pos = inf_pos;
    st->last_near_pos = near_pos;
    st->last_spf = spf;
    st->last_sigma2_milli = roi->dfd_sigma2_milli;

    /* Require a fresh high-res ROI frame (< 45 ms old) and deduplicate same LiveView frame */
    if (roi->timestamp_us == 0 || roi->timestamp_us == st->last_roi_ts_us) return 0;
    if (ts_us > roi->timestamp_us && (ts_us - roi->timestamp_us) > 45000ULL) return 0;
    st->last_roi_ts_us = roi->timestamp_us;

    /* Gate out severe motion blur / camera shake (keep stationary 1D textures!) */
    if (roi->frame_motion_milli >= 90u ||
        (roi->frame_motion_milli >= 40u && roi->anisotropy_milli >= 1700u)) return 0;

    double sig2_now = (double)roi->dfd_sigma2_milli / 1000.0;

    /* Find best prior sample in ring buffer with clean motor baseline (1.0..60 F-delta, <=250ms) */
    int best_idx = -1;
    double best_dz_abs = 0.0;
    for (int k = 0; k < st->ring_count; ++k) {
        int idx = (st->ring_head - 1 - k + X2D_DFD_RING_N) % X2D_DFD_RING_N;
        const struct X2dDfdSample *prev = &st->ring[idx];
        if (ts_us <= prev->ts_us || (ts_us - prev->ts_us) > 250000ULL) continue;
        double dz_fd = (double)(cur_pos - prev->lens_pos) / spf;
        double dz_abs = x2d_dfd_fabs(dz_fd);
        if (dz_abs >= 1.0 && dz_abs <= 60.0) {
            if (best_idx < 0 || (dz_abs >= 2.0 && dz_abs <= 15.0 && (best_dz_abs < 2.0 || best_dz_abs > 15.0))) {
                best_idx = idx;
                best_dz_abs = dz_abs;
                if (dz_abs >= 2.0 && dz_abs <= 15.0) break;
            }
        }
    }

    int evaluated = 0;
    if (best_idx >= 0) {
        const struct X2dDfdSample *prev = &st->ring[best_idx];
        double dz_fd = (double)(cur_pos - prev->lens_pos) / spf;
        double dsig2 = sig2_now - prev->sigma2;
        double max_sig = sig2_now > prev->sigma2 ? sig2_now : prev->sigma2;
        double k2 = st->kappa2_ema;
        if (k2 < 0.0015) k2 = 0.0015;

        /* 1) Publish conservative 75%-damped assist target in high-SNR medium/large blur regime.
         * Consumer only triggers it when PDAF is genuinely blind/low-conf/periodic! */
        if (max_sig >= 1.2 && x2d_dfd_fabs(dsig2) >= 0.40 &&
            x2d_dfd_fabs(dz_fd) >= 1.5 && roi->frame_motion_milli < 70u) {
            double z1 = (double)prev->lens_pos / spf;
            double z2 = (double)cur_pos / spf;
            double z_pred = 0.5 * (z1 + z2) - dsig2 / (2.0 * k2 * dz_fd);
            double jump_fd = (z_pred - z2) * 0.75;
            if (jump_fd > 25.0) jump_fd = 25.0;
            if (jump_fd < -25.0) jump_fd = -25.0;
            if (x2d_dfd_fabs(jump_fd) >= 1.5) {
                int32_t target = x2d_dfd_round_i32((z2 + jump_fd) * spf);
                if (target < inf_pos) target = inf_pos;
                if (target > near_pos) target = near_pos;
                st->assist_target_pos = target;
                st->assist_ts_us = ts_us;
                st->assist_valid = 1;
            }
        }

        /* 2) Online self-calibration & out-of-sample accuracy tracking when PDAF is confident */
        if (st->last_eval_ts_us == 0 || ts_us < st->last_eval_ts_us ||
            (ts_us - st->last_eval_ts_us) >= 30000ULL) {
            int gt_ok = (pdaf_conf >= 40u && !pdaf_periodic &&
                         prev->pdaf_conf >= 30u && !prev->pdaf_periodic);
            int32_t true_p2 = cur_pos + pdaf_defocus;
            int32_t true_p1 = prev->lens_pos + prev->pdaf_defocus;
            if (gt_ok && true_p2 >= inf_pos && true_p2 <= near_pos) {
                double plane_drift_fd = x2d_dfd_fabs((double)(true_p2 - true_p1) / spf);
                if (plane_drift_fd <= 6.0) {
                    double z1 = (double)prev->lens_pos / spf;
                    double z2 = (double)cur_pos / spf;
                    double z_pred = 0.5 * (z1 + z2) - dsig2 / (2.0 * k2 * dz_fd);
                    int32_t pred_pos = x2d_dfd_round_i32(z_pred * spf);
                    if (pred_pos < inf_pos) pred_pos = inf_pos;
                    if (pred_pos > near_pos) pred_pos = near_pos;

                    double err_fd = x2d_dfd_fabs((double)(pred_pos - true_p2)) / spf;
                    double true_dist_fd = x2d_dfd_fabs((double)(true_p2 - cur_pos)) / spf;
                    int32_t pred_dir = pred_pos - cur_pos;
                    int32_t true_dir = true_p2 - cur_pos;
                    int dir_ok = (true_dist_fd < 1.0)
                                 ? (x2d_dfd_fabs((double)pred_dir) / spf <= 2.5 ? 1 : 0)
                                 : (((pred_dir > 0 && true_dir > 0) || (pred_dir < 0 && true_dir < 0)) ? 1 : 0);

                    st->pairs_total++;
                    if (dir_ok) st->dir_ok++;
                    st->sum_abs_err_fd += err_fd;
                    st->last_eval_ts_us = ts_us;
                    evaluated = 1;

                    /* Self-calibrate kappa_fd^2 within [0.25x .. 3.0x] of analytical prior (min 0.001) */
                    double z_true = (double)true_p2 / spf;
                    double d_sq = (z2 - z_true) * (z2 - z_true) - (z1 - z_true) * (z1 - z_true);
                    if (x2d_dfd_fabs(d_sq) >= 20.0 && x2d_dfd_fabs(dsig2) >= 0.15) {
                        double k2_obs = dsig2 / d_sq;
                        double k_lo = st->prior_kappa2 * 0.25;
                        double k_hi = st->prior_kappa2 * 3.0;
                        if (k_lo < 0.0010) k_lo = 0.0010;
                        if (k_hi > 0.1000) k_hi = 0.1000;
                        if (k2_obs >= k_lo && k2_obs <= k_hi) {
                            double alpha = st->calib_samples < 6 ? 0.25 : 0.12;
                            st->kappa2_ema = st->kappa2_ema * (1.0 - alpha) + k2_obs * alpha;
                            st->calib_samples++;
                        }
                    }
                }
            }
        }
    }

    /* Push current sample into ring buffer */
    struct X2dDfdSample *dst = &st->ring[st->ring_head];
    dst->ts_us = ts_us;
    dst->roi_ts_us = roi->timestamp_us;
    dst->lens_pos = cur_pos;
    dst->spf = spf;
    dst->sigma2 = sig2_now;
    dst->pdaf_defocus = pdaf_defocus;
    dst->pdaf_conf = pdaf_conf;
    dst->pdaf_periodic = pdaf_periodic;
    st->ring_head = (st->ring_head + 1) % X2D_DFD_RING_N;
    if (st->ring_count < X2D_DFD_RING_N) st->ring_count++;

    return evaluated;
}

/* Query fresh high-SNR DFD assist target ONLY when PDAF is blind/low-conf. */
static inline int afc_dfd_query_blind_pdaf_target(struct X2dDfdState *st,
                                                  uint64_t ts_us,
                                                  int32_t cur_pos, int32_t inf_pos, int32_t near_pos,
                                                  double spf,
                                                  int32_t *out_target) {
    if (!st || !out_target || !st->assist_valid) return 0;
    if (!(spf > 0.05 && spf < 50000.0) || inf_pos >= near_pos) return 0;
    if (ts_us < st->assist_ts_us || (ts_us - st->assist_ts_us) > 90000ULL) {
        st->assist_valid = 0;
        return 0;
    }
    int32_t target = st->assist_target_pos;
    if (target < inf_pos) target = inf_pos;
    if (target > near_pos) target = near_pos;
    if (x2d_dfd_fabs((double)(target - cur_pos) / spf) < 1.5) return 0;
    st->assist_valid = 0; /* Consume once */
    *out_target = target;
    return 1;
}

#endif
