/* X2D 4.2.0: Zero-lens-movement passive ROI sharpness, directional motion-blur anisotropy,
 * and sparse frame-motion evaluator (Rev 14).
 *
 * Runs directly on the native-resolution liveview NV12 Y-plane (1944x1248 on X2D ->
 * ~22.5 um/px ≈ 1 f-delta/px!) strictly inside the active AF ROI (clamped to <=128x96 px,
 * < 0.15 ms on Cortex-A55, zero heap allocation).
 *
 * Metrics:
 *   - hf_lf_milli:      1000 * Sum-Modified-Laplacian(stride 1) / Coarse-Gradient(stride 4).
 *                       Invariant to AE exposure/gain shifts; drops monotonically with optical blur.
 *   - hflf_x_milli,
 *     hflf_y_milli:     Per-axis directional HF/LF ratios computed with zero extra memory reads.
 *   - hflf_best_milli:  Sharper orthogonal axis HF/LF when both axes carry real coarse structure;
 *                       remains high under linear directional motion blur while dropping under
 *                       isotropic optical defocus.
 *   - anisotropy_milli: 1000 * max(hflf_x, hflf_y) / max(min(hflf_x, hflf_y), 1), clamped [1000..4000].
 *                       1000 = isotropic; >= 1450 under motion = directional motion blur signature.
 *   - frame_motion_milli: Sparse 12x8 inter-frame Y-plane MAD (0..1000, < 0.02 ms) for subject/pan motion.
 *   - norm_sml_milli:   1000 * Sum-Modified-Laplacian(stride 1) / Mean-Luma.
 *   - mean_luma:        Mean ROI Y brightness (0..255).
 */
#ifndef X2D_AFC_ROI_SHARPNESS_H
#define X2D_AFC_ROI_SHARPNESS_H

#include <stdint.h>
#include <stddef.h>
#include <string.h>

#define X2D_MOTION_GRID_W 12
#define X2D_MOTION_GRID_H 8
#define X2D_MOTION_GRID_N (X2D_MOTION_GRID_W * X2D_MOTION_GRID_H)

struct X2dRoiSharpness {
    uint64_t timestamp_us;
    uint32_t hf_lf_milli;       /* Exposure-invariant multi-scale sharpness ratio (1000 * HF / LF) */
    uint32_t norm_sml_milli;    /* Luma-normalized Modified Laplacian (1000 * HF / Luma) */
    uint32_t mean_luma;         /* Average Y luma 0..255 */
    int32_t  src_w;             /* Native NV12 stream width (e.g. 1944) */
    int32_t  valid;             /* 1 if ROI has enough coarse structure to grade sharpness */
    int32_t  high_res;          /* 1 if src_w >= 1000 (~1 f-delta/px optical resolution) */
    /* Rev 14: Directional sharpness & motion-blur signals */
    uint32_t hflf_x_milli;      /* Horizontal HF/LF ratio (1000x) */
    uint32_t hflf_y_milli;      /* Vertical HF/LF ratio (1000x) */
    uint32_t hflf_best_milli;   /* Sharper axis HF/LF when both axes textured (else hf_lf_milli) */
    uint32_t anisotropy_milli;  /* 1000 * max(x,y)/min(x,y) when both axes textured [1000..4000] */
    uint32_t frame_motion_milli;/* Sparse inter-frame luma motion score [0..1000] */
    /* Phase 1 Shadow DFD: Multi-scale Gaussian-pyramid gradient energies & inverted blur sigma^2 */
    uint32_t dfd_e1;            /* Scale-1 (fine, s=1px) mean squared gradient energy */
    uint32_t dfd_e2;            /* Scale-2 (mid,  s=2px) mean squared gradient energy */
    uint32_t dfd_e3;            /* Scale-3 (coarse, s=4px) mean squared gradient energy */
    uint32_t dfd_sigma2_milli;  /* Inverted optical blur variance sigma_px^2 * 1000 [0..200000] */
    int32_t  dfd_valid;         /* 1 if multi-scale DFD blur variance is well-conditioned */
};

static inline int afc_roi_clampi(int v, int lo, int hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

/* Ultra-light (<0.02 ms) sparse 12x8 Y-plane inter-frame MAD normalized by mean luma.
 * Returns motion score 0..1000 (0=static, ~40-80=mild hand sway, >=120=clear subject/pan motion). */
static inline uint32_t afc_compute_frame_motion_milli(const uint8_t *y_plane, int y_stride,
                                                      int src_w, int src_h,
                                                      uint8_t prev_grid[X2D_MOTION_GRID_N],
                                                      int *prev_valid) {
    if (!y_plane || !prev_grid || !prev_valid || src_w < 64 || src_h < 48 || y_stride < src_w) {
        return 0u;
    }
    uint32_t sum_diff = 0u;
    uint32_t sum_luma = 0u;
    int idx = 0;
    for (int gy = 0; gy < X2D_MOTION_GRID_H; ++gy) {
        int py = ((gy * 2 + 1) * src_h) / (X2D_MOTION_GRID_H * 2);
        const uint8_t *row = y_plane + (size_t)py * (size_t)y_stride;
        for (int gx = 0; gx < X2D_MOTION_GRID_W; ++gx) {
            int px = ((gx * 2 + 1) * src_w) / (X2D_MOTION_GRID_W * 2);
            uint8_t v = row[px];
            if (*prev_valid) {
                int d = (int)v - (int)prev_grid[idx];
                if (d < 0) d = -d;
                /* Suppress 2-LSB sensor shot noise */
                if (d > 2) sum_diff += (uint32_t)(d - 2);
            }
            prev_grid[idx] = v;
            sum_luma += (uint32_t)v;
            ++idx;
        }
    }
    if (!*prev_valid) {
        *prev_valid = 1;
        return 0u;
    }
    /* Normalize by frame brightness (+ floor so dark noise doesn't inflate motion score) */
    uint32_t denom = sum_luma + (uint32_t)X2D_MOTION_GRID_N * 24u;
    uint32_t score = (uint32_t)(((uint64_t)sum_diff * 1000ULL) / (uint64_t)denom);
    return score > 1000u ? 1000u : score;
}

static inline int afc_compute_roi_sharpness(const uint8_t *y_plane, int y_stride,
                                            int src_w, int src_h,
                                            int32_t norm_x, int32_t norm_y,
                                            int32_t norm_w, int32_t norm_h,
                                            uint64_t timestamp_us,
                                            struct X2dRoiSharpness *out) {
    if (!y_plane || !out) return 0;
    out->timestamp_us = timestamp_us;
    out->hf_lf_milli = 0;
    out->norm_sml_milli = 0;
    out->mean_luma = 0;
    out->src_w = src_w;
    out->valid = 0;
    out->high_res = (src_w >= 1000) ? 1 : 0;
    out->hflf_x_milli = 0;
    out->hflf_y_milli = 0;
    out->hflf_best_milli = 0;
    out->anisotropy_milli = 1000u;
    out->frame_motion_milli = 0;
    out->dfd_e1 = 0;
    out->dfd_e2 = 0;
    out->dfd_e3 = 0;
    out->dfd_sigma2_milli = 0;
    out->dfd_valid = 0;

    if (src_w < 64 || src_h < 48 || y_stride < src_w) return 0;

    norm_x = afc_roi_clampi(norm_x, 0, 10000);
    norm_y = afc_roi_clampi(norm_y, 0, 10000);
    if (norm_w < 200 || norm_w > 5000) norm_w = 1000;
    if (norm_h < 200 || norm_h > 5000) norm_h = 1000;

    int cx = (int)(((int64_t)norm_x * src_w) / 10000);
    int cy = (int)(((int64_t)norm_y * src_h) / 10000);
    int rw = (int)(((int64_t)norm_w * src_w) / 10000);
    int rh = (int)(((int64_t)norm_h * src_h) / 10000);
    rw = afc_roi_clampi(rw, 32, 128);
    rh = afc_roi_clampi(rh, 24, 96);

    int max_x = src_w - 5;
    int max_y = src_h - 5;
    if (max_x <= 12 || max_y <= 12) return 0;

    int x0 = afc_roi_clampi(cx - (rw >> 1), 4, max_x - 8);
    int x1 = afc_roi_clampi(x0 + rw - 1, x0 + 8, max_x);
    int y0 = afc_roi_clampi(cy - (rh >> 1), 4, max_y - 8);
    int y1 = afc_roi_clampi(y0 + rh - 1, y0 + 8, max_y);

    uint64_t sum_hf   = 0;
    uint64_t sum_hf_x = 0;
    uint64_t sum_hf_y = 0;
    uint64_t sum_lf   = 0;
    uint64_t sum_lf_x = 0;
    uint64_t sum_lf_y = 0;
    uint64_t sum_y    = 0;
    uint64_t count    = 0;

    for (int py = y0; py <= y1; ++py) {
        const uint8_t *row_u4 = y_plane + (size_t)(py - 4) * (size_t)y_stride;
        const uint8_t *row_u1 = y_plane + (size_t)(py - 1) * (size_t)y_stride;
        const uint8_t *row_c  = y_plane + (size_t)py       * (size_t)y_stride;
        const uint8_t *row_d1 = y_plane + (size_t)(py + 1) * (size_t)y_stride;
        const uint8_t *row_d4 = y_plane + (size_t)(py + 4) * (size_t)y_stride;

        for (int px = x0; px <= x1; ++px) {
            int c  = (int)row_c[px];
            int lx = 2 * c - (int)row_c[px - 1] - (int)row_c[px + 1];
            int ly = 2 * c - (int)row_u1[px]    - (int)row_d1[px];
            if (lx < 0) lx = -lx;
            if (ly < 0) ly = -ly;
            int ml = lx + ly;
            /* Noise floor suppresses flat-region shot noise */
            if (ml > 3) sum_hf += (uint64_t)(ml - 3);
            if (lx > 2) sum_hf_x += (uint64_t)(lx - 2);
            if (ly > 2) sum_hf_y += (uint64_t)(ly - 2);

            int gx = (int)row_c[px + 4] - (int)row_c[px - 4];
            int gy = (int)row_d4[px]    - (int)row_u4[px];
            if (gx < 0) gx = -gx;
            if (gy < 0) gy = -gy;
            sum_lf_x += (uint64_t)gx;
            sum_lf_y += (uint64_t)gy;
            sum_lf += (uint64_t)(gx + gy);

            sum_y += (uint64_t)c;
            ++count;
        }
    }

    if (count < 64ULL) return 0;

    uint32_t mean_y = (uint32_t)(sum_y / count);
    out->mean_luma = mean_y;

    /* Require real coarse texture inside the ROI (avg coarse gradient >= 4 LSB) */
    if (sum_lf < count * 4ULL) {
        out->valid = 0;
        return 1;
    }

    /* Exposure-invariant HF/LF ratio (scaled x1000) & luma-normalized SML (scaled x1000) */
    uint32_t hflf = (uint32_t)((sum_hf * 1000ULL) / (sum_lf + count * 2ULL));
    uint32_t hflf_x = (uint32_t)((sum_hf_x * 1000ULL) / (sum_lf_x + count));
    uint32_t hflf_y = (uint32_t)((sum_hf_y * 1000ULL) / (sum_lf_y + count));
    out->hf_lf_milli = hflf;
    out->norm_sml_milli = (uint32_t)((sum_hf * 1000ULL) / (sum_y + count * 8ULL));
    out->hflf_x_milli = hflf_x;
    out->hflf_y_milli = hflf_y;

    /* Directional motion blur analysis requires real coarse structure along BOTH X and Y
     * so pure 1D textures (e.g. vertical window blinds) never report false anisotropy. */
    if (sum_lf_x >= count * 2ULL && sum_lf_y >= count * 2ULL) {
        uint32_t hi = hflf_x >= hflf_y ? hflf_x : hflf_y;
        uint32_t lo = hflf_x <  hflf_y ? hflf_x : hflf_y;
        out->hflf_best_milli = hi;
        if (lo >= 20u) {
            uint32_t aniso = (uint32_t)(((uint64_t)hi * 1000ULL) / (uint64_t)lo);
            if (aniso < 1000u) aniso = 1000u;
            if (aniso > 4000u) aniso = 4000u;
            out->anisotropy_milli = aniso;
        }
    } else {
        out->hflf_best_milli = hflf;
        out->anisotropy_milli = 1000u;
    }

    out->valid = 1;

    /* Phase 1 Shadow DFD: Fast cached 64x64 patch copy (NEON burst memcpy -> < 0.08 ms even on
     * uncached 1944x1248 DMA-BUF) + 3-scale binomial-pyramid gradient energy ratio -> sigma_px^2.
     * For a Gaussian-blurred 1D/2D edge of variance sigma^2, gradient energy at Gaussian scale s
     * follows E(s) ~ A / (sigma^2 + s^2)^p (p~1.0 for 2D texture, ~0.75 for edges), so the ratio
     * r = E_coarse / E_fine is invariant to exposure & contrast and monotonically encodes sigma^2! */
    if (src_w >= 80 && src_h >= 80) {
        enum { P_W = 64, P_H = 64, PAD = 4, BUF_W = P_W + 2 * PAD, BUF_H = P_H + 2 * PAD };
        int px0 = afc_roi_clampi(cx - (P_W >> 1), PAD, src_w - P_W - PAD);
        int py0 = afc_roi_clampi(cy - (P_H >> 1), PAD, src_h - P_H - PAD);
        uint8_t b0[BUF_W * BUF_H];
        uint8_t b1[BUF_W * BUF_H];
        uint8_t b2[BUF_W * BUF_H];

        /* Row-wise memcpy bursts from Y-plane into L1-cached stack buffer */
        for (int r = 0; r < BUF_H; ++r) {
            const uint8_t *src_row = y_plane + (size_t)(py0 - PAD + r) * (size_t)y_stride + (size_t)(px0 - PAD);
            memcpy(b0 + r * BUF_W, src_row, BUF_W);
        }

        /* Separable 3x3 binomial [1,2,1]/4 blur: b0 -> b1 (added sigma^2 = 0.5 px^2),
         * then two passes b1 -> b2 (added sigma^2 = 2.0 px^2 total from b0). */
        uint8_t tmp[BUF_W * BUF_H];
        /* Pass 1 (b0 -> b1) */
        for (int r = 0; r < BUF_H; ++r) {
            const uint8_t *sr = b0 + r * BUF_W;
            uint8_t *dr = tmp + r * BUF_W;
            dr[0] = sr[0];
            dr[BUF_W - 1] = sr[BUF_W - 1];
            for (int c = 1; c < BUF_W - 1; ++c) {
                dr[c] = (uint8_t)(((unsigned)sr[c - 1] + 2u * sr[c] + sr[c + 1] + 2u) >> 2);
            }
        }
        for (int r = 1; r < BUF_H - 1; ++r) {
            const uint8_t *ru = tmp + (r - 1) * BUF_W;
            const uint8_t *rc = tmp + r * BUF_W;
            const uint8_t *rd = tmp + (r + 1) * BUF_W;
            uint8_t *dr = b1 + r * BUF_W;
            for (int c = 0; c < BUF_W; ++c) {
                dr[c] = (uint8_t)(((unsigned)ru[c] + 2u * rc[c] + rd[c] + 2u) >> 2);
            }
        }
        memcpy(b1, tmp, BUF_W);
        memcpy(b1 + (BUF_H - 1) * BUF_W, tmp + (BUF_H - 1) * BUF_W, BUF_W);

        /* Pass 2 (b1 -> b2, stride-2 binomial [1,2,1]/4 for wider scale s3 ~ 3.5 px) */
        for (int r = 0; r < BUF_H; ++r) {
            const uint8_t *sr = b1 + r * BUF_W;
            uint8_t *dr = tmp + r * BUF_W;
            dr[0] = sr[0]; dr[1] = sr[1];
            dr[BUF_W - 2] = sr[BUF_W - 2]; dr[BUF_W - 1] = sr[BUF_W - 1];
            for (int c = 2; c < BUF_W - 2; ++c) {
                dr[c] = (uint8_t)(((unsigned)sr[c - 2] + 2u * sr[c] + sr[c + 2] + 2u) >> 2);
            }
        }
        for (int r = 2; r < BUF_H - 2; ++r) {
            const uint8_t *ru = tmp + (r - 2) * BUF_W;
            const uint8_t *rc = tmp + r * BUF_W;
            const uint8_t *rd = tmp + (r + 2) * BUF_W;
            uint8_t *dr = b2 + r * BUF_W;
            for (int c = 0; c < BUF_W; ++c) {
                dr[c] = (uint8_t)(((unsigned)ru[c] + 2u * rc[c] + rd[c] + 2u) >> 2);
            }
        }

        /* Compute noise-floored squared gradient energies on the 64x64 interior:
         *  E1: stride-1 gradient on b0 (effective scale s1^2 = 0.5 px^2)
         *  E2: stride-2 gradient on b1 (effective scale s2^2 = 2.0 px^2)
         *  E3: stride-4 gradient on b2 (effective scale s3^2 = 6.5 px^2)
         * Divide by stride^2 so all three estimate |grad I|^2 in consistent per-pixel^2 units! */
        uint64_t se1 = 0, se2 = 0, se3 = 0;
        const uint64_t n_px = (uint64_t)(P_W * P_H);
        for (int r = PAD; r < PAD + P_H; ++r) {
            const uint8_t *r0_u = b0 + (r - 1) * BUF_W;
            const uint8_t *r0_c = b0 + r * BUF_W;
            const uint8_t *r0_d = b0 + (r + 1) * BUF_W;

            const uint8_t *r1_u = b1 + (r - 2) * BUF_W;
            const uint8_t *r1_c = b1 + r * BUF_W;
            const uint8_t *r1_d = b1 + (r + 2) * BUF_W;

            const uint8_t *r2_u = b2 + (r - 4) * BUF_W;
            const uint8_t *r2_c = b2 + r * BUF_W;
            const uint8_t *r2_d = b2 + (r + 4) * BUF_W;

            for (int c = PAD; c < PAD + P_W; ++c) {
                int gx1 = (int)r0_c[c + 1] - (int)r0_c[c - 1];
                int gy1 = (int)r0_d[c]     - (int)r0_u[c];
                int e1  = gx1 * gx1 + gy1 * gy1;
                if (e1 > 20) se1 += (uint64_t)(e1 - 20); /* suppress ~2-LSB shot noise */

                int gx2 = (int)r1_c[c + 2] - (int)r1_c[c - 2];
                int gy2 = (int)r1_d[c]     - (int)r1_u[c];
                int e2  = gx2 * gx2 + gy2 * gy2;
                if (e2 > 12) se2 += (uint64_t)(e2 - 12);

                int gx3 = (int)r2_c[c + 4] - (int)r2_c[c - 4];
                int gy3 = (int)r2_d[c]     - (int)r2_u[c];
                int e3  = gx3 * gx3 + gy3 * gy3;
                if (e3 > 8)  se3 += (uint64_t)(e3 - 8);
            }
        }
        /* Normalize E1 (2*dx)^2=4, E2 (4*dx)^2=16, E3 (8*dx)^2=64 -> scale x16 for precision */
        uint32_t e1_norm = (uint32_t)((se1 * 4ULL) / n_px);  /* /4 * 16 */
        uint32_t e2_norm = (uint32_t)(se2 / n_px);           /* /16 * 16 */
        uint32_t e3_norm = (uint32_t)(se3 / (n_px * 4ULL));  /* /64 * 16 */
        out->dfd_e1 = e1_norm;
        out->dfd_e2 = e2_norm;
        out->dfd_e3 = e3_norm;

        /* Invert E_fine / E_coarse = ((sigma^2 + s_coarse^2) / (sigma^2 + s_fine^2))^1.0
         * => sigma^2 = (s_coarse^2 - R * s_fine^2) / (R - 1), with R = E_fine / E_coarse.
         * Use E1/E2 for sharp/medium blur, smoothly blending to E2/E3 when heavily defocused! */
        if (e2_norm >= 8u && e3_norm >= 4u) {
            double r12 = (e1_norm > 0u) ? ((double)e1_norm / (double)e2_norm) : 1.0;
            double r23 = (double)e2_norm / (double)e3_norm;
            /* Clamp ratios into physically valid inversion domain */
            double sig12 = 0.0;
            int ok12 = 0;
            if (r12 > 1.03 && r12 < 3.95) {
                /* s1^2 = 0.50, s2^2 = 2.00 */
                sig12 = (2.00 - r12 * 0.50) / (r12 - 1.0);
                if (sig12 < 0.0) sig12 = 0.0;
                if (sig12 > 80.0) sig12 = 80.0;
                ok12 = 1;
            } else if (r12 >= 3.95) {
                sig12 = 0.0;
                ok12 = 1;
            }
            double sig23 = 0.0;
            int ok23 = 0;
            if (r23 > 1.03 && r23 < 3.20) {
                /* s2^2 = 2.00, s3^2 = 6.50 */
                sig23 = (6.50 - r23 * 2.00) / (r23 - 1.0);
                if (sig23 < 0.0) sig23 = 0.0;
                if (sig23 > 200.0) sig23 = 200.0;
                ok23 = 1;
            } else if (r23 >= 3.20) {
                sig23 = 0.0;
                ok23 = 1;
            }
            if (ok12 || ok23) {
                double sig = 0.0;
                if (ok12 && ok23) {
                    /* Blend smoothly: sharp (sig12 < 2) trusts E1/E2; defocused (sig12 > 8) trusts E2/E3.
                     * Never override a sharp r12 >= 3.5 frame with noisy E2/E3 near the r23->1 pole! */
                    double w23 = (sig12 - 2.0) / 8.0;
                    if (w23 < 0.0) w23 = 0.0;
                    if (w23 > 1.0) w23 = 1.0;
                    sig = sig12 * (1.0 - w23) + sig23 * w23;
                } else if (ok12) {
                    sig = sig12;
                } else {
                    sig = sig23;
                }
                if (sig < 0.0) sig = 0.0;
                if (sig > 30.0) sig = 30.0;
                out->dfd_sigma2_milli = (uint32_t)(sig * 1000.0 + 0.5);
                out->dfd_valid = 1;
            }
        }
    }
    return 1;
}

#endif
