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
    return 1;
}

#endif
