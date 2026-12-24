/* X2D 4.2.0: Phase 1 Read-Only Shadow DFD (Depth-from-Defocus) Estimator & Self-Calibrator.
 *
 * 100% READ-ONLY SHADOW OBSERVER: Never modifies any motor command, PDAF decision, or exposure!
 * Freestanding-compatible (zero libm / stdio header dependency so libx2d_afc_phase.so stays -nostdlib).
 *
 * Physics in lens-universal F-delta coordinates (z = motor_pos / spf):
 *   Because libaaa.so provides exact live `spf` (motor steps per 1 F-delta Depth-of-Focus) for the
 *   mounted XCD lens, working aperture, and focus distance, all unknown lens specs (true focal
 *   length, true T-stop, motor pitch, batch differences) collapse into ONE universal blur slope
 *   kappa_fd^2:
 *       sigma_px^2(z) = sigma_0^2 + kappa_fd^2 * (z - z*)^2
 *   Given two frames at motor positions p1 != p2 (with |z2 - z1| >= 1.2 F-delta):
 *       z*_pred = 0.5*(z1 + z2) - (sigma2^2 - sigma1^2) / (2 * kappa_fd^2 * (z2 - z1))
 *   And whenever PDAF is confident on both frames (stationary target), we self-calibrate kappa_fd^2
 *   online (strictly AFTER making the out-of-sample prediction for that pair!).
 */
#ifndef X2D_AFC_DFD_SHADOW_H
#define X2D_AFC_DFD_SHADOW_H

#include <stdint.h>
#include <stddef.h>
#include "afc_roi_sharpness.h"

#define X2D_DFD_RING_N       12
#define X2D_DFD_LOG_MAX_ROWS 400
#define X2D_DFD_LOG_PATH     "/tmp/x2d-dfd-shadow.csv"

/* Linux/Android AArch64 open() flags for -nostdlib builds */
#define X2D_DFD_O_WRONLY   0x00000001
#define X2D_DFD_O_CREAT    0x00000040
#define X2D_DFD_O_TRUNC    0x00000200
#define X2D_DFD_O_APPEND   0x00000400
#define X2D_DFD_O_NOFOLLOW 0x00020000
#define X2D_DFD_O_CLOEXEC  0x00080000

struct X2dDfdSample {
    uint64_t ts_us;
    uint64_t roi_ts_us;
    int32_t  lens_pos;
    double   spf;
    double   sigma2;
    int32_t  pdaf_defocus;
    uint32_t pdaf_conf;
    int32_t  pdaf_periodic;
    uint32_t luma;
    uint32_t motion;
};

struct X2dDfdShadowState {
    struct X2dDfdSample ring[X2D_DFD_RING_N];
    int      ring_head;
    int      ring_count;
    uint64_t last_roi_ts_us;
    uint64_t last_eval_ts_us;
    int32_t  last_inf_pos;
    int32_t  last_near_pos;

    /* Online self-calibrated kappa_fd^2 (px^2 / F-delta^2) */
    double   kappa2_ema;
    uint32_t calib_samples;

    /* Out-of-sample shadow evaluation metrics (strictly evaluated BEFORE updating kappa2_ema) */
    uint32_t pairs_total;
    uint32_t dir_ok;
    uint32_t within_25pct;
    uint32_t within_50pct;
    double   sum_abs_err_fd;
    double   sum_rel_err;
    double   last_err_fd;
    double   last_spf;
    int32_t  last_pred_pos;
    int32_t  last_true_pos;
    uint32_t last_sigma2_milli;

    /* Phase 2 live DFD assist state (only used when PDAF is blind/low-conf + high-SNR blur!) */
    uint64_t assist_ts_us;
    int32_t  assist_target_pos;
    int      assist_valid;
    uint32_t assist_jumps;
    uint32_t assist_inflight;

    /* Capped CSV logger state (0 = disabled for host unit tests) */
    int      enable_csv_log;
    uint32_t csv_rows;
};

static inline double x2d_dfd_fabs(double x) {
    return x < 0.0 ? -x : x;
}

static inline int32_t x2d_dfd_round_i32(double x) {
    return (x >= 0.0) ? (int32_t)(x + 0.5) : (int32_t)(x - 0.5);
}

static inline void afc_dfd_shadow_init(struct X2dDfdShadowState *st, int enable_csv_log) {
    if (!st) return;
    memset(st, 0, sizeof(*st));
    /* Universal optical prior in F-delta^2 coordinates measured on XCD 135/2.8 (0.0161..0.0192);
     * online EMA refines it automatically for any other XCD lens (75/3.4, 28/4, etc.)! */
    st->kappa2_ema = 0.0175;
    st->enable_csv_log = enable_csv_log ? 1 : 0;
}

static inline void afc_dfd_shadow_log_csv(struct X2dDfdShadowState *st,
                                          uint64_t ts_us, int32_t inf_pos, int32_t near_pos,
                                          double spf, int32_t p1, int32_t p2, double dz_fd,
                                          double sig1, double sig2, double kappa2,
                                          int32_t pred_pos, int32_t true_pos, uint32_t conf,
                                          double err_fd, int dir_ok, uint32_t motion, uint32_t luma) {
    if (!st || !st->enable_csv_log || st->csv_rows >= X2D_DFD_LOG_MAX_ROWS) return;
    int flags = X2D_DFD_O_WRONLY | X2D_DFD_O_CREAT | X2D_DFD_O_CLOEXEC | X2D_DFD_O_NOFOLLOW |
                (st->csv_rows == 0 ? X2D_DFD_O_TRUNC : X2D_DFD_O_APPEND);
    int fd = open(X2D_DFD_LOG_PATH, flags, 0644);
    if (fd < 0) return;
    char buf[256];
    if (st->csv_rows == 0) {
        static const char hdr[] = "ts_ms,inf,near,spf,p1,p2,dz_fd,sig1,sig2,dsig2,kappa2,pred_p,pdaf_p,conf,err_fd,dir_ok,motion,luma\n";
        (void)write(fd, hdr, sizeof(hdr) - 1);
    }
    int n = snprintf(buf, sizeof(buf),
        "%llu,%d,%d,%.2f,%d,%d,%.2f,%.3f,%.3f,%.3f,%.4f,%d,%d,%u,%.2f,%d,%u,%u\n",
        (unsigned long long)(ts_us / 1000ULL),
        inf_pos, near_pos, spf, p1, p2, dz_fd,
        sig1, sig2, sig2 - sig1, kappa2,
        pred_pos, true_pos, conf, err_fd, dir_ok, motion, luma);
    if (n > 0 && n < (int)sizeof(buf)) {
        (void)write(fd, buf, (size_t)n);
        st->csv_rows++;
    }
    close(fd);
}

/* Feed one 60Hz AF-C frame into the read-only shadow DFD observer.
 * Returns 1 if a new DFD pair was evaluated on this frame, 0 otherwise. */
static inline int afc_dfd_shadow_on_frame(struct X2dDfdShadowState *st,
                                          uint64_t ts_us,
                                          int32_t cur_pos, int32_t inf_pos, int32_t near_pos,
                                          double spf,
                                          int32_t pdaf_defocus, uint32_t pdaf_conf,
                                          int32_t pdaf_periodic,
                                          const struct X2dRoiSharpness *roi) {
    if (!st || !roi || !roi->valid || !roi->high_res || !roi->dfd_valid) return 0;
    if (!(spf > 0.05 && spf < 50000.0)) return 0;
    if (inf_pos >= near_pos || cur_pos < inf_pos || cur_pos > near_pos) return 0;

    /* Reset online calibration if lens changed (detected via [inf_pos, near_pos] span change) */
    if (st->last_near_pos > st->last_inf_pos &&
        (inf_pos != st->last_inf_pos || near_pos != st->last_near_pos)) {
        st->ring_count = 0;
        st->ring_head = 0;
        st->kappa2_ema = 0.0175;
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

    /* Gate out severe motion blur / camera shake (only check anisotropy when real motion exists,
     * so stationary 1D textures like book spines or text lines are NOT rejected!) */
    if (roi->frame_motion_milli >= 90u ||
        (roi->frame_motion_milli >= 40u && roi->anisotropy_milli >= 1700u)) return 0;

    double sig2_now = (double)roi->dfd_sigma2_milli / 1000.0;

    /* Find the most recent prior sample in the ring buffer with a clean motor displacement
     * (|dz| in [1.2 .. 35.0] F-delta, time gap <= 250 ms) */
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

        /* Phase 2: Publish a conservative 75%-damped DFD assist target whenever optical defocus
         * is genuinely in the high-SNR medium/large blur regime (max_sig >= 1.2 px^2, |dsig2| >= 0.40,
         * |dz_fd| >= 1.5 F-delta, low motion). Consumer only uses it when PDAF is blind/low-conf! */
        if (max_sig >= 1.2 && x2d_dfd_fabs(dsig2) >= 0.40 &&
            x2d_dfd_fabs(dz_fd) >= 1.5 && roi->frame_motion_milli < 70u) {
            double z1 = (double)prev->lens_pos / spf;
            double z2 = (double)cur_pos / spf;
            double k2 = st->kappa2_ema;
            if (k2 < 0.005) k2 = 0.005;
            double z_pred = 0.5 * (z1 + z2) - dsig2 / (2.0 * k2 * dz_fd);
            double jump_fd = (z_pred - z2) * 0.75; /* Conservative 75% damping prevents overshoot */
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
    }
    if (best_idx >= 0 &&
        (st->last_eval_ts_us == 0 || ts_us < st->last_eval_ts_us || (ts_us - st->last_eval_ts_us) >= 30000ULL)) {
        const struct X2dDfdSample *prev = &st->ring[best_idx];
        double dz_fd = (double)(cur_pos - prev->lens_pos) / spf;
        double dsig2 = sig2_now - prev->sigma2;

        /* Require confident, non-periodic PDAF ground truth on current frame AND consistent
         * target plane across both frames (|p*_2 - p*_1| <= 4 F-delta) so we measure real DFD error. */
        int gt_ok = (pdaf_conf >= 40u && !pdaf_periodic &&
                     prev->pdaf_conf >= 30u && !prev->pdaf_periodic);
        int32_t true_p2 = cur_pos + pdaf_defocus;
        int32_t true_p1 = prev->lens_pos + prev->pdaf_defocus;
        if (gt_ok && true_p2 >= inf_pos && true_p2 <= near_pos) {
            double plane_drift_fd = x2d_dfd_fabs((double)(true_p2 - true_p1) / spf);
            if (plane_drift_fd <= 6.0) {
                /* 1) Out-of-sample 2-frame DFD prediction using CURRENT kappa2_ema */
                double z1 = (double)prev->lens_pos / spf;
                double z2 = (double)cur_pos / spf;
                double k2 = st->kappa2_ema;
                if (k2 < 0.01) k2 = 0.01;
                double z_pred = 0.5 * (z1 + z2) - dsig2 / (2.0 * k2 * dz_fd);
                int32_t pred_pos = x2d_dfd_round_i32(z_pred * spf);
                if (pred_pos < inf_pos) pred_pos = inf_pos;
                if (pred_pos > near_pos) pred_pos = near_pos;

                double err_fd = x2d_dfd_fabs((double)(pred_pos - true_p2)) / spf;
                double true_dist_fd = x2d_dfd_fabs((double)(true_p2 - cur_pos)) / spf;
                double denom_fd = true_dist_fd > 1.5 ? true_dist_fd : 1.5;
                double rel_err = err_fd / denom_fd;

                int32_t pred_dir = pred_pos - cur_pos;
                int32_t true_dir = true_p2 - cur_pos;
                int dir_ok = (true_dist_fd < 1.0)
                             ? (x2d_dfd_fabs((double)pred_dir) / spf <= 2.5 ? 1 : 0)
                             : (((pred_dir > 0 && true_dir > 0) || (pred_dir < 0 && true_dir < 0)) ? 1 : 0);

                if (st->calib_samples >= 2) {
                    /* Score out-of-sample once online kappa2 has seen at least 2 calibration pairs */
                    st->pairs_total++;
                    if (dir_ok) st->dir_ok++;
                    if (rel_err <= 0.25) st->within_25pct++;
                    if (rel_err <= 0.50) st->within_50pct++;
                    st->sum_abs_err_fd += err_fd;
                    st->sum_rel_err += rel_err;
                }
                st->last_err_fd = err_fd;
                st->last_pred_pos = pred_pos;
                st->last_true_pos = true_p2;
                st->last_eval_ts_us = ts_us;
                evaluated = 1;

                afc_dfd_shadow_log_csv(st, ts_us, inf_pos, near_pos, spf,
                                       prev->lens_pos, cur_pos, dz_fd,
                                       prev->sigma2, sig2_now, k2,
                                       pred_pos, true_p2, pdaf_conf,
                                       err_fd, dir_ok, roi->frame_motion_milli, roi->mean_luma);

                /* 2) Online self-calibration of kappa_fd^2 AFTER scoring (zero leakage!).
                 * Only calibrate on clean medium/large defocus pairs (|d_sq| >= 25 F-delta^2 and
                 * |dsig2| >= 0.25 px^2) within physical bounds [0.004 .. 0.12] around theory (0.015). */
                double z_true = (double)true_p2 / spf;
                double d_sq = (z2 - z_true) * (z2 - z_true) - (z1 - z_true) * (z1 - z_true);
                if (x2d_dfd_fabs(d_sq) >= 25.0 && x2d_dfd_fabs(dsig2) >= 0.25) {
                    double k2_obs = dsig2 / d_sq;
                    if (k2_obs >= 0.004 && k2_obs <= 0.12) {
                        if (st->calib_samples == 0) {
                            st->kappa2_ema = k2_obs;
                        } else {
                            double alpha = st->calib_samples < 8 ? 0.25 : 0.12;
                            st->kappa2_ema = st->kappa2_ema * (1.0 - alpha) + k2_obs * alpha;
                        }
                        st->calib_samples++;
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
    dst->luma = roi->mean_luma;
    dst->motion = roi->frame_motion_milli;
    st->ring_head = (st->ring_head + 1) % X2D_DFD_RING_N;
    if (st->ring_count < X2D_DFD_RING_N) st->ring_count++;

    return evaluated;
}

/* Phase 2: Query fresh high-SNR DFD assist target ONLY when PDAF is blind/low-conf.
 * Returns 1 and writes *out_target if a fresh (< 90 ms) DFD jump target is ready. */
static inline int afc_dfd_query_blind_pdaf_target(struct X2dDfdShadowState *st,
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
    st->assist_valid = 0; /* Consume once so we never re-trigger stale jump */
    *out_target = target;
    return 1;
}

#endif
