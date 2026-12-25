/* X2D 4.2.0: Nikon 3D-Tracking style real-time visual object tracker.
 * Pure C11, zero heap allocation, bounded compute (< 2 ms/frame on Cortex-A55).
 *
 * Fuses:
 *   1. Raised-cosine weighted multi-channel structural ZNCC (Luma + Sobel Gradient)
 *      with 30% initial anchor template + 70% conservative adaptive template
 *      to resist lighting/pose change without slow background drift.
 *   2. 3D YCbCr 8x8x8 foreground-vs-background posterior color histogram
 *      (Staple / DAT style) with O(1) integral-image scoring and automatic
 *      foreground-background color distinctiveness weighting.
 *   3. Constant-velocity alpha-beta motion predictor + adaptive One-Euro output
 *      smoothing + PSR confidence gating with coasting & wide re-acquisition.
 */
#ifndef X2D_AFC_TRACKER_CORE_H
#define X2D_AFC_TRACKER_CORE_H

#include <math.h>
#include <stdint.h>
#include <string.h>

#define X2D_TRK_W 160
#define X2D_TRK_H 120
#define X2D_TRK_PIX (X2D_TRK_W * X2D_TRK_H)
#define X2D_TRK_MAX_TW 28
#define X2D_TRK_MAX_TH 24
#define X2D_TRK_MAX_PATCH (X2D_TRK_MAX_TW * X2D_TRK_MAX_TH)
#define X2D_TRK_BINS 256 /* 4 Y * 8 Cb * 8 Cr color bins */

enum X2dTrackState {
    X2D_TRK_IDLE     = 0,
    X2D_TRK_LOCKED   = 1,
    X2D_TRK_COASTING = 2,
    X2D_TRK_LOST     = 3
};

struct X2dTrackFrame {
    uint8_t y[X2D_TRK_PIX];
    uint8_t cb[X2D_TRK_PIX];
    uint8_t cr[X2D_TRK_PIX];
    uint64_t timestamp_us;
    int32_t src_w;
    int32_t src_h;
};

struct X2dTrackResult {
    int state;         /* enum X2dTrackState */
    int moved;         /* 1 if filtered output moved past deadband */
    int32_t norm_x;    /* 0..10000 (with bounded kinematic lead during fast motion) */
    int32_t norm_y;    /* 0..10000 */
    float score;       /* Peak fused score ~0..1 */
    float psr;         /* Peak-to-sidelobe ratio */
    float color_alpha; /* Adaptive color weight */
    float raw_x;       /* Working 160x120 coordinates */
    float raw_y;
    int pan_dx;        /* Rev 15: Detected global horizontal camera pan (px) */
    int pan_dy;        /* Rev 15: Detected global vertical camera pan (px) */
};

/* Rev 24: 3-mode AF-C 3D-Tracking tuning (Fast / Medium / Steady).
 * Decouples anti-drift stickiness (stay-put margin, ambiguity guard, spatial prior)
 * from real-motion/pan tracking sensitivity so Steady resists distractors WITHOUT freezing
 * on moving subjects or handheld pans! */
struct AfcTrackTuning {
    int base_radius;          /* Base locked search radius (px in 160x120) */
    int speed_radius_cap;     /* Max extra radius added from subject velocity */
    int coast_radius;         /* Search radius while coasting */
    int lost_radius;          /* Search radius while lost */
    float locked_beta_hi;     /* Spatial motion prior weight (textured target) */
    float locked_beta_lo_tex; /* Spatial motion prior weight (low-texture target) */
    float high_score;         /* High-confidence score floor (locked/coasting) */
    float high_psr;           /* High-confidence PSR floor (locked/coasting) */
    float lost_reacq_score;   /* Re-acquisition score floor from LOST */
    float lost_reacq_psr;     /* Re-acquisition PSR floor from LOST */
    float med_score;          /* Medium-confidence score floor */
    float med_psr;            /* Medium-confidence PSR floor */
    float max_jump_pan;       /* Max medium-conf jump during camera pan (px) */
    float max_jump_static;    /* Max medium-conf jump when camera static (px) */
    float max_jump_hi;        /* Universal high-conf anti-teleport cap when static (px) */
    float stay_floor;         /* Incumbent score floor that triggers stay-put hysteresis */
    float jump_margin;        /* Extra score margin a distant jump (>5px) must beat incumbent by */
    float ambiguity_margin;   /* Required margin over 2nd distant peak (>=8px) to allow jump */
    float vel_alpha_hi;       /* High-conf velocity filter alpha */
    float vel_alpha_hi_pan;   /* High-conf velocity filter alpha during pan */
    float vel_alpha_lo;       /* Med-conf velocity filter alpha */
    float vel_alpha_lo_pan;   /* Med-conf velocity filter alpha during pan */
    float smooth_min;         /* One-Euro min smoothing alpha when still */
    float smooth_slope;       /* One-Euro speed-to-alpha slope */
    float smooth_max_hi;      /* One-Euro max alpha on high-conf motion */
    float smooth_max_lo;      /* One-Euro max alpha on med-conf motion */
    float smooth_max_lo_pan;  /* One-Euro max alpha on med-conf pan */
    float adapt_min_score;    /* Min score to adapt appearance template */
    float adapt_min_psr;      /* Min PSR to adapt appearance template */
    float lr_struct;          /* Structural template adaptation rate */
    float lr_color;           /* Color histogram adaptation rate */
    unsigned coast_max_frames;/* Occlusion coasting frames before LOST */
    float lead_gain;          /* Kinematic velocity lead factor (after >=4 steady frames) */
    float lead_min_v;         /* Min speed (px/frame) to enable lead */
    int32_t deadband_norm;    /* Output anti-jitter deadband in 0..10000 units */
};

static inline struct AfcTrackTuning afc_tracker_tuning(int mode) {
    struct AfcTrackTuning p;
    if (mode == 0) {
        /* 快速 (Fast): agile motion/pan pickup with Rev 24 stay-put & anti-teleport guards */
        p.base_radius = 22;
        p.speed_radius_cap = 12;
        p.coast_radius = 32;
        p.lost_radius = 40;
        p.locked_beta_hi = 0.12f;
        p.locked_beta_lo_tex = 0.16f;
        p.high_score = 0.47f;
        p.high_psr = 2.20f;
        p.lost_reacq_score = 0.50f;
        p.lost_reacq_psr = 2.50f;
        p.med_score = 0.35f;
        p.med_psr = 1.55f;
        p.max_jump_pan = 16.0f;
        p.max_jump_static = 11.0f;
        p.max_jump_hi = 18.0f;
        p.stay_floor = 0.42f;
        p.jump_margin = 0.08f;
        p.ambiguity_margin = 0.04f;
        p.vel_alpha_hi = 0.52f;
        p.vel_alpha_hi_pan = 0.66f;
        p.vel_alpha_lo = 0.28f;
        p.vel_alpha_lo_pan = 0.44f;
        p.smooth_min = 0.30f;
        p.smooth_slope = 0.20f;
        p.smooth_max_hi = 0.94f;
        p.smooth_max_lo = 0.65f;
        p.smooth_max_lo_pan = 0.78f;
        p.adapt_min_score = 0.54f;
        p.adapt_min_psr = 2.40f;
        p.lr_struct = 0.045f;
        p.lr_color = 0.060f;
        p.coast_max_frames = 6u;
        p.lead_gain = 0.42f;
        p.lead_min_v = 2.0f;
        p.deadband_norm = 36;
    } else if (mode == 2) {
        /* 稳健 (Steady): rock-solid anti-distractor hysteresis, while staying responsive to real motion & pans */
        p.base_radius = 16;
        p.speed_radius_cap = 10;
        p.coast_radius = 28;
        p.lost_radius = 36;
        p.locked_beta_hi = 0.20f;
        p.locked_beta_lo_tex = 0.26f;
        p.high_score = 0.51f;
        p.high_psr = 2.50f;
        p.lost_reacq_score = 0.54f;
        p.lost_reacq_psr = 2.80f;
        p.med_score = 0.36f;
        p.med_psr = 1.75f;
        p.max_jump_pan = 14.0f;
        p.max_jump_static = 8.0f;
        p.max_jump_hi = 11.0f;
        p.stay_floor = 0.38f;
        p.jump_margin = 0.16f;
        p.ambiguity_margin = 0.09f;
        p.vel_alpha_hi = 0.40f;
        p.vel_alpha_hi_pan = 0.58f;
        p.vel_alpha_lo = 0.22f;
        p.vel_alpha_lo_pan = 0.38f;
        p.smooth_min = 0.16f;
        p.smooth_slope = 0.16f;
        p.smooth_max_hi = 0.86f;
        p.smooth_max_lo = 0.54f;
        p.smooth_max_lo_pan = 0.70f;
        p.adapt_min_score = 0.58f;
        p.adapt_min_psr = 2.80f;
        p.lr_struct = 0.022f;
        p.lr_color = 0.030f;
        p.coast_max_frames = 12u;
        p.lead_gain = 0.15f;
        p.lead_min_v = 2.6f;
        p.deadband_norm = 54;
    } else {
        /* 中等 (Medium, default): balanced stickiness, clutter rejection & smooth pan pickup */
        p.base_radius = 19;
        p.speed_radius_cap = 11;
        p.coast_radius = 30;
        p.lost_radius = 38;
        p.locked_beta_hi = 0.16f;
        p.locked_beta_lo_tex = 0.21f;
        p.high_score = 0.49f;
        p.high_psr = 2.35f;
        p.lost_reacq_score = 0.52f;
        p.lost_reacq_psr = 2.65f;
        p.med_score = 0.36f;
        p.med_psr = 1.65f;
        p.max_jump_pan = 15.0f;
        p.max_jump_static = 9.0f;
        p.max_jump_hi = 14.0f;
        p.stay_floor = 0.40f;
        p.jump_margin = 0.12f;
        p.ambiguity_margin = 0.06f;
        p.vel_alpha_hi = 0.46f;
        p.vel_alpha_hi_pan = 0.62f;
        p.vel_alpha_lo = 0.25f;
        p.vel_alpha_lo_pan = 0.40f;
        p.smooth_min = 0.22f;
        p.smooth_slope = 0.17f;
        p.smooth_max_hi = 0.90f;
        p.smooth_max_lo = 0.58f;
        p.smooth_max_lo_pan = 0.74f;
        p.adapt_min_score = 0.56f;
        p.adapt_min_psr = 2.60f;
        p.lr_struct = 0.032f;
        p.lr_color = 0.045f;
        p.coast_max_frames = 9u;
        p.lead_gain = 0.28f;
        p.lead_min_v = 2.2f;
        p.deadband_norm = 46;
    }
    return p;
}

struct X2dTracker {
    int state;
    int response_mode; /* 0=Fast, 1=Medium (default), 2=Steady */
    int defocus_freeze;/* Rev 23: 1 while Z-axis is in-flight/defocused -> freeze template */
    int tw, th;        /* Even template dimensions: [14..28] x [12..24] */
    int half_w, half_h;

    /* Kinematic state in 160x120 pixel space (vx/vy normalized to px per 33.3ms) */
    float cx, cy;
    float vx, vy;
    float filt_x, filt_y;
    int32_t last_out_nx, last_out_ny;

    /* Rev 15: Fast 1D integral projections for global camera pan (ego-motion) compensation */
    float prev_proj_x[X2D_TRK_W];
    float prev_proj_y[X2D_TRK_H];
    int prev_proj_valid;

    /* Initial anchor & adaptive structural templates (zero-mean unit-norm) */
    float win[X2D_TRK_MAX_PATCH];
    float anchor_y[X2D_TRK_MAX_PATCH];
    float anchor_g[X2D_TRK_MAX_PATCH];
    float adapt_y[X2D_TRK_MAX_PATCH];
    float adapt_g[X2D_TRK_MAX_PATCH];
    float blend_y[X2D_TRK_MAX_PATCH];
    float blend_g[X2D_TRK_MAX_PATCH];
    float grad_weight;
    float init_luma_energy;

    /* 3D YCbCr foreground/background color histograms (4 Y x 8 Cb x 8 Cr = 256 bins) */
    float hist_fg[X2D_TRK_BINS];
    float hist_bg[X2D_TRK_BINS];
    float anchor_prob[X2D_TRK_BINS];
    float color_prob[X2D_TRK_BINS];
    float color_alpha;

    /* Tracking health & timing */
    uint64_t last_ts_us;
    unsigned coast_frames;
    unsigned locked_frames;
    unsigned total_frames;
    unsigned steady_vel_frames;
    float last_score;
    float last_psr;

    /* Scratch buffers (no malloc, bounded static memory ~140 KB) */
    uint8_t grad[X2D_TRK_PIX];
    float pmap[(X2D_TRK_W + 1) * (X2D_TRK_H + 1)]; /* Integral color probability */
};

static inline int x2d_trk_clampi(int v, int lo, int hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline float x2d_trk_clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

/* Exposure-resilient YCbCr quantization: 4 coarse Y bins x 8 stretched Cb x 8 stretched Cr = 256 bins */
static inline unsigned x2d_trk_color_bin(uint8_t y, uint8_t cb, uint8_t cr) {
    unsigned by = (unsigned)(y >> 6); /* 0..3: coarse luma resists exposure shifts */
    int scb = ((int)cb - 128) * 2 + 128;
    int scr = ((int)cr - 128) * 2 + 128;
    if (scb < 0) scb = 0; else if (scb > 255) scb = 255;
    if (scr < 0) scr = 0; else if (scr > 255) scr = 255;
    unsigned bcb = (unsigned)(scb >> 5);
    unsigned bcr = (unsigned)(scr >> 5);
    return (by << 6) | (bcb << 3) | bcr;
}

/* Downsample arbitrary NV12 (Y plane + interleaved CbCr plane) to 160x120 Y,Cb,Cr
 * using 2x2 averaged sampling to prevent high-frequency aliasing. */
static inline int afc_downsample_nv12(const uint8_t *y_plane, int y_stride,
                                      const uint8_t *uv_plane, int uv_stride,
                                      int src_w, int src_h,
                                      struct X2dTrackFrame *dst) {
    if (!y_plane || !uv_plane || !dst) return 0;
    if (src_w < 64 || src_h < 48 || y_stride < src_w || uv_stride < src_w) return 0;
    dst->src_w = src_w;
    dst->src_h = src_h;

    const uint32_t step_x = ((uint32_t)src_w << 16) / (uint32_t)X2D_TRK_W;
    const uint32_t step_y = ((uint32_t)src_h << 16) / (uint32_t)X2D_TRK_H;
    const int max_x = src_w - 2;
    const int max_y = src_h - 2;
    const int max_uv_x = (src_w & ~1) - 2;
    const int max_uv_y = (src_h / 2) - 1;

    uint32_t fy = step_y >> 1;
    for (int dy = 0; dy < X2D_TRK_H; ++dy, fy += step_y) {
        int sy = (int)(fy >> 16);
        if (sy > max_y) sy = max_y;
        const uint8_t *ry0 = y_plane + (size_t)sy * (size_t)y_stride;
        const uint8_t *ry1 = ry0 + (size_t)y_stride;
        int uvy = sy >> 1;
        if (uvy > max_uv_y) uvy = max_uv_y;
        const uint8_t *ruv = uv_plane + (size_t)uvy * (size_t)uv_stride;

        uint8_t *out_y  = dst->y  + (size_t)dy * X2D_TRK_W;
        uint8_t *out_cb = dst->cb + (size_t)dy * X2D_TRK_W;
        uint8_t *out_cr = dst->cr + (size_t)dy * X2D_TRK_W;

        uint32_t fx = step_x >> 1;
        for (int dx = 0; dx < X2D_TRK_W; ++dx, fx += step_x) {
            int sx = (int)(fx >> 16);
            if (sx > max_x) sx = max_x;
            unsigned ysum = (unsigned)ry0[sx] + (unsigned)ry0[sx + 1] +
                            (unsigned)ry1[sx] + (unsigned)ry1[sx + 1] + 2u;
            out_y[dx] = (uint8_t)(ysum >> 2);

            int uvx = sx & ~1;
            if (uvx > max_uv_x) uvx = max_uv_x;
            out_cb[dx] = ruv[uvx];
            out_cr[dx] = ruv[uvx + 1];
        }
    }
    return 1;
}

/* Compute fast L1 gradient magnitude inside [x0..x1] x [y0..y1] */
static inline void x2d_trk_compute_grad_roi(const uint8_t *y, uint8_t *grad,
                                            int x0, int y0, int x1, int y1) {
    x0 = x2d_trk_clampi(x0, 1, X2D_TRK_W - 2);
    x1 = x2d_trk_clampi(x1, 1, X2D_TRK_W - 2);
    y0 = x2d_trk_clampi(y0, 1, X2D_TRK_H - 2);
    y1 = x2d_trk_clampi(y1, 1, X2D_TRK_H - 2);
    for (int py = y0; py <= y1; ++py) {
        const uint8_t *row_u = y + (py - 1) * X2D_TRK_W;
        const uint8_t *row_c = y + py * X2D_TRK_W;
        const uint8_t *row_d = y + (py + 1) * X2D_TRK_W;
        uint8_t *dst = grad + py * X2D_TRK_W;
        for (int px = x0; px <= x1; ++px) {
            int gx = (int)row_c[px + 1] - (int)row_c[px - 1];
            int gy = (int)row_d[px] - (int)row_u[px];
            if (gx < 0) gx = -gx;
            if (gy < 0) gy = -gy;
            int g = (gx + gy) >> 1;
            dst[px] = (uint8_t)(g > 255 ? 255 : g);
        }
    }
}

/* Extract zero-mean, window-weighted, unit-L2-norm patch centered at (cx, cy).
 * Returns raw standard deviation (energy) of the weighted patch. */
static inline float x2d_trk_extract_patch(const uint8_t *img, int cx, int cy,
                                          int tw, int th, const float *win,
                                          float *out) {
    const int hw = tw >> 1;
    const int hh = th >> 1;
    const int n = tw * th;
    float wsum = 0.0f, mean = 0.0f;

    int idx = 0;
    for (int dy = -hh; dy < hh; ++dy) {
        int py = x2d_trk_clampi(cy + dy, 0, X2D_TRK_H - 1);
        const uint8_t *row = img + py * X2D_TRK_W;
        for (int dx = -hw; dx < hw; ++dx, ++idx) {
            int px = x2d_trk_clampi(cx + dx, 0, X2D_TRK_W - 1);
            float v = (float)row[px];
            float w = win[idx];
            out[idx] = v;
            mean += v * w;
            wsum += w;
        }
    }
    if (wsum > 1e-6f) mean /= wsum;

    float norm2 = 0.0f;
    for (int i = 0; i < n; ++i) {
        float d = (out[i] - mean) * win[i];
        out[i] = d;
        norm2 += d * d;
    }
    float energy = sqrtf(norm2);
    if (energy > 1e-3f) {
        float inv = 1.0f / energy;
        for (int i = 0; i < n; ++i) out[i] *= inv;
    } else {
        for (int i = 0; i < n; ++i) out[i] = 0.0f;
    }
    return energy / sqrtf((float)n);
}

/* Rev 15: Zero-mean 1D row/column projections for <0.06 ms global camera-pan estimation */
static inline void x2d_trk_compute_projections(const uint8_t *y,
                                               float proj_x[X2D_TRK_W],
                                               float proj_y[X2D_TRK_H]) {
    memset(proj_x, 0, sizeof(float) * X2D_TRK_W);
    memset(proj_y, 0, sizeof(float) * X2D_TRK_H);
    for (int py = 0; py < X2D_TRK_H; py += 2) {
        const uint8_t *row = y + py * X2D_TRK_W;
        float rsum = 0.0f;
        for (int px = 0; px < X2D_TRK_W; ++px) {
            float v = (float)row[px];
            proj_x[px] += v;
            rsum += v;
        }
        float rmean = rsum * (1.0f / (float)X2D_TRK_W);
        proj_y[py] = rmean;
        if (py + 1 < X2D_TRK_H) proj_y[py + 1] = rmean;
    }
    const float inv_h2 = 2.0f / (float)X2D_TRK_H;
    float mx = 0.0f, my = 0.0f;
    for (int px = 0; px < X2D_TRK_W; ++px) {
        proj_x[px] *= inv_h2;
        mx += proj_x[px];
    }
    mx *= (1.0f / (float)X2D_TRK_W);
    for (int px = 0; px < X2D_TRK_W; ++px) proj_x[px] -= mx;

    for (int py = 0; py < X2D_TRK_H; ++py) my += proj_y[py];
    my *= (1.0f / (float)X2D_TRK_H);
    for (int py = 0; py < X2D_TRK_H; ++py) proj_y[py] -= my;
}

static inline int x2d_trk_est_shift_1d(const float *prev, const float *cur,
                                       int len, int max_shift, float *out_corr) {
    const int margin = max_shift + 2;
    const int n = len - 2 * margin;
    if (n < 24) {
        if (out_corr) *out_corr = 0.0f;
        return 0;
    }
    float best_corr = -1.0f;
    int best_d = 0;
    /* Precompute prev inner energy */
    float p_mean = 0.0f;
    for (int i = margin; i < len - margin; ++i) p_mean += prev[i];
    p_mean /= (float)n;
    float p_var = 0.0f;
    for (int i = margin; i < len - margin; ++i) {
        float dp = prev[i] - p_mean;
        p_var += dp * dp;
    }
    if (p_var < 25.0f) {
        if (out_corr) *out_corr = 0.0f;
        return 0;
    }

    for (int d = -max_shift; d <= max_shift; ++d) {
        float c_mean = 0.0f;
        for (int i = margin; i < len - margin; ++i) c_mean += cur[i + d];
        c_mean /= (float)n;
        float dot = 0.0f, c_var = 0.0f;
        for (int i = margin; i < len - margin; ++i) {
            float dp = prev[i] - p_mean;
            float dc = cur[i + d] - c_mean;
            dot += dp * dc;
            c_var += dc * dc;
        }
        if (c_var > 25.0f) {
            float corr = dot / sqrtf(p_var * c_var);
            if (corr > best_corr) {
                best_corr = corr;
                best_d = d;
            }
        }
    }
    if (out_corr) *out_corr = best_corr;
    return best_d;
}

static inline void x2d_trk_rebuild_blend(struct X2dTracker *t) {
    const int n = t->tw * t->th;
    float ny = 0.0f, ng = 0.0f;
    for (int i = 0; i < n; ++i) {
        float by = 0.34f * t->anchor_y[i] + 0.66f * t->adapt_y[i];
        float bg = 0.34f * t->anchor_g[i] + 0.66f * t->adapt_g[i];
        t->blend_y[i] = by;
        t->blend_g[i] = bg;
        ny += by * by;
        ng += bg * bg;
    }
    if (ny > 1e-6f) {
        float inv = 1.0f / sqrtf(ny);
        for (int i = 0; i < n; ++i) t->blend_y[i] *= inv;
    }
    if (ng > 1e-6f) {
        float inv = 1.0f / sqrtf(ng);
        for (int i = 0; i < n; ++i) t->blend_g[i] *= inv;
    }
}

static inline void x2d_trk_update_color_model(struct X2dTracker *t,
                                              const struct X2dTrackFrame *f,
                                              int cx, int cy, float lr, int is_init) {
    float fg_cur[X2D_TRK_BINS];
    float bg_cur[X2D_TRK_BINS];
    memset(fg_cur, 0, sizeof(fg_cur));
    memset(bg_cur, 0, sizeof(bg_cur));

    /* Inner foreground box (80% of target) and surrounding background ring */
    int fg_hw = x2d_trk_clampi((t->half_w * 4) / 5, 4, 14);
    int fg_hh = x2d_trk_clampi((t->half_h * 4) / 5, 4, 12);
    int bg_in_w = t->half_w + 3;
    int bg_in_h = t->half_h + 3;
    int bg_out_w = t->half_w * 2 + 8;
    int bg_out_h = t->half_h * 2 + 8;

    int x0 = x2d_trk_clampi(cx - bg_out_w, 0, X2D_TRK_W - 1);
    int x1 = x2d_trk_clampi(cx + bg_out_w, 0, X2D_TRK_W - 1);
    int y0 = x2d_trk_clampi(cy - bg_out_h, 0, X2D_TRK_H - 1);
    int y1 = x2d_trk_clampi(cy + bg_out_h, 0, X2D_TRK_H - 1);

    float fg_cnt = 0.0f, bg_cnt = 0.0f;
    for (int py = y0; py <= y1; ++py) {
        int dy = py - cy;
        if (dy < 0) dy = -dy;
        int row = py * X2D_TRK_W;
        for (int px = x0; px <= x1; ++px) {
            int dx = px - cx;
            if (dx < 0) dx = -dx;
            unsigned b = x2d_trk_color_bin(f->y[row + px], f->cb[row + px], f->cr[row + px]);
            if (dx <= fg_hw && dy <= fg_hh) {
                fg_cur[b] += 1.0f;
                fg_cnt += 1.0f;
            } else if (dx >= bg_in_w || dy >= bg_in_h) {
                bg_cur[b] += 1.0f;
                bg_cnt += 1.0f;
            }
        }
    }
    if (fg_cnt < 10.0f || bg_cnt < 10.0f) return;

    float inv_fg = 1.0f / fg_cnt;
    float inv_bg = 1.0f / bg_cnt;
    for (int b = 0; b < X2D_TRK_BINS; ++b) {
        float fn = fg_cur[b] * inv_fg;
        float bn = bg_cur[b] * inv_bg;
        if (is_init) {
            t->hist_fg[b] = fn;
            t->hist_bg[b] = bn;
        } else {
            t->hist_fg[b] = (1.0f - lr) * t->hist_fg[b] + lr * fn;
            t->hist_bg[b] = (1.0f - lr) * t->hist_bg[b] + lr * bn;
        }
    }

    const float laplace = 0.002f;
    float fg_c[64], bg_c[64];
    memset(fg_c, 0, sizeof(fg_c));
    memset(bg_c, 0, sizeof(bg_c));
    for (int b = 0; b < X2D_TRK_BINS; ++b) {
        float p = (t->hist_fg[b] + laplace) / (t->hist_fg[b] + t->hist_bg[b] + 2.0f * laplace);
        if (is_init) {
            t->anchor_prob[b] = p;
            t->color_prob[b] = p;
        } else {
            t->color_prob[b] = 0.42f * t->anchor_prob[b] + 0.58f * p;
        }
        fg_c[b & 63] += t->hist_fg[b];
        bg_c[b & 63] += t->hist_bg[b];
    }

    /* Compute color distinctiveness from CHROMA (Cb, Cr) separation so exposure/luma jumps
     * on monochrome targets never fool the tracker into over-weighting luma histograms! */
    float c_fg_prob = 0.0f, c_bg_prob = 0.0f;
    for (int c = 0; c < 64; ++c) {
        float cp = (fg_c[c] + 0.004f) / (fg_c[c] + bg_c[c] + 0.008f);
        c_fg_prob += fg_c[c] * cp;
        c_bg_prob += bg_c[c] * cp;
    }
    float sep = c_fg_prob - c_bg_prob;
    t->color_alpha = x2d_trk_clampf(sep * 0.78f, 0.05f, 0.48f);
}

/* Build 2D integral image of color foreground probability inside [rx0..rx1] x [ry0..ry1] */
static inline void x2d_trk_build_color_integral(struct X2dTracker *t,
                                                const struct X2dTrackFrame *f,
                                                int rx0, int ry0, int rx1, int ry1) {
    const int stride = X2D_TRK_W + 1;
    rx0 = x2d_trk_clampi(rx0, 0, X2D_TRK_W - 1);
    rx1 = x2d_trk_clampi(rx1, 0, X2D_TRK_W - 1);
    ry0 = x2d_trk_clampi(ry0, 0, X2D_TRK_H - 1);
    ry1 = x2d_trk_clampi(ry1, 0, X2D_TRK_H - 1);

    /* Clear top border row */
    for (int x = rx0; x <= rx1 + 1; ++x) t->pmap[ry0 * stride + x] = 0.0f;

    for (int py = ry0; py <= ry1; ++py) {
        float row_acc = 0.0f;
        int frow = py * X2D_TRK_W;
        float *prev = t->pmap + py * stride;
        float *cur  = t->pmap + (py + 1) * stride;
        cur[rx0] = 0.0f;
        for (int px = rx0; px <= rx1; ++px) {
            unsigned b = x2d_trk_color_bin(f->y[frow + px], f->cb[frow + px], f->cr[frow + px]);
            row_acc += t->color_prob[b];
            cur[px + 1] = prev[px + 1] + row_acc;
        }
    }
}

static inline float x2d_trk_eval_color_box(const struct X2dTracker *t,
                                           int cx, int cy, int hw, int hh) {
    const int stride = X2D_TRK_W + 1;
    int x0 = x2d_trk_clampi(cx - hw, 0, X2D_TRK_W - 1);
    int x1 = x2d_trk_clampi(cx + hw, 1, X2D_TRK_W);
    int y0 = x2d_trk_clampi(cy - hh, 0, X2D_TRK_H - 1);
    int y1 = x2d_trk_clampi(cy + hh, 1, X2D_TRK_H);
    int area = (x1 - x0) * (y1 - y0);
    if (area <= 0) return 0.5f;
    float s = t->pmap[y1 * stride + x1] - t->pmap[y0 * stride + x1] -
              t->pmap[y1 * stride + x0] + t->pmap[y0 * stride + x0];
    return s / (float)area;
}

/* Structural ZNCC score at candidate center (cx, cy).
 * stride_step = 2 for ultra-fast coarse search, 1 for exact fine refinement. */
static inline float x2d_trk_eval_struct(const struct X2dTracker *t,
                                        const struct X2dTrackFrame *f,
                                        int cx, int cy, int stride_step) {
    const int tw = t->tw;
    const int hw = t->half_w;
    const int hh = t->half_h;

    float sum_y = 0.0f, sum_y2 = 0.0f, sum_w2y = 0.0f, dot_y = 0.0f, tpl_y2 = 0.0f;
    float sum_g = 0.0f, sum_g2 = 0.0f, sum_w2g = 0.0f, dot_g = 0.0f, tpl_g2 = 0.0f;
    float wsum = 0.0f, w2sum = 0.0f;
    float sum_bw_y = 0.0f, sum_bw_g = 0.0f;

    for (int dy = -hh; dy < hh; dy += stride_step) {
        int py = x2d_trk_clampi(cy + dy, 0, X2D_TRK_H - 1);
        const uint8_t *ry = f->y + py * X2D_TRK_W;
        const uint8_t *rg = t->grad + py * X2D_TRK_W;
        int row_off = (dy + hh) * tw;
        for (int dx = -hw; dx < hw; dx += stride_step) {
            int px = x2d_trk_clampi(cx + dx, 0, X2D_TRK_W - 1);
            int idx = row_off + (dx + hw);
            float w = t->win[idx];
            float w2 = w * w;
            float iy = (float)ry[px];
            float ig = (float)rg[px];
            float ty = t->blend_y[idx];
            float tg = t->blend_g[idx];
            float wy = w * iy;
            float wg = w * ig;

            wsum += w;
            w2sum += w2;
            sum_y += wy;
            sum_y2 += wy * wy;
            sum_w2y += w2 * iy;
            dot_y += ty * wy;
            tpl_y2 += ty * ty;
            sum_bw_y += ty * w;

            sum_g += wg;
            sum_g2 += wg * wg;
            sum_w2g += w2 * ig;
            dot_g += tg * wg;
            tpl_g2 += tg * tg;
            sum_bw_g += tg * w;
        }
    }

    if (wsum < 1e-4f) return 0.0f;
    float inv_w = 1.0f / wsum;
    float mu_y = sum_y * inv_w;
    float mu_g = sum_g * inv_w;

    /* Exact single-pass identity: sum(w^2*(I - mu)^2) = sum(w^2*I^2) - 2*mu*sum(w^2*I) + mu^2*sum(w^2) */
    float var_y = sum_y2 - 2.0f * mu_y * sum_w2y + mu_y * mu_y * w2sum;
    float var_g = sum_g2 - 2.0f * mu_g * sum_w2g + mu_g * mu_g * w2sum;
    dot_y -= mu_y * sum_bw_y;
    dot_g -= mu_g * sum_bw_g;

    /* Wiener-regularized ZNCC suppresses false correlation on flat low-light noisy patches */
    float ny = 0.0f;
    if (var_y > 4.0f && tpl_y2 > 1e-4f) {
        ny = dot_y / sqrtf((var_y + 12.0f) * tpl_y2);
    }
    float ng = 0.0f;
    if (var_g > 4.0f && tpl_g2 > 1e-4f) {
        ng = dot_g / sqrtf((var_g + 16.0f) * tpl_g2);
    }

    /* Map ZNCC [-1, 1] -> [0, 1] with negative correlation clamped to 0 */
    if (ny < 0.0f) ny = 0.0f;
    if (ny > 1.0f) ny = 1.0f;
    if (ng < 0.0f) ng = 0.0f;
    if (ng > 1.0f) ng = 1.0f;
    return (1.0f - t->grad_weight) * ny + t->grad_weight * ng;
}

static inline void afc_tracker_reset(struct X2dTracker *t) {
    if (!t) return;
    memset(t, 0, sizeof(*t));
    t->state = X2D_TRK_IDLE;
    t->response_mode = 1;
}

static inline void afc_tracker_set_mode(struct X2dTracker *t, int mode) {
    if (!t) return;
    if (mode < 0 || mode > 2) mode = 1;
    t->response_mode = mode;
}

static inline void afc_tracker_set_defocus_freeze(struct X2dTracker *t, int freeze) {
    if (!t) return;
    t->defocus_freeze = freeze ? 1 : 0;
}

/* Initialize tracker on first frame of AF-C session at normalized box (nx, ny, nw, nh) in 0..10000 */
static inline int afc_tracker_init(struct X2dTracker *t, const struct X2dTrackFrame *f,
                                   int32_t norm_x, int32_t norm_y,
                                   int32_t norm_w, int32_t norm_h) {
    if (!t || !f) return 0;
    afc_tracker_reset(t);

    norm_x = x2d_trk_clampi(norm_x, 0, 10000);
    norm_y = x2d_trk_clampi(norm_y, 0, 10000);
    if (norm_w <= 0) norm_w = 1000;
    if (norm_h <= 0) norm_h = 1000;

    float fcx = (float)norm_x * ((float)X2D_TRK_W / 10000.0f);
    float fcy = (float)norm_y * ((float)X2D_TRK_H / 10000.0f);
    int tw = (int)((float)norm_w * ((float)X2D_TRK_W / 10000.0f) + 0.5f);
    int th = (int)((float)norm_h * ((float)X2D_TRK_H / 10000.0f) + 0.5f);
    tw = x2d_trk_clampi(tw, 16, X2D_TRK_MAX_TW) & ~1;
    th = x2d_trk_clampi(th, 14, X2D_TRK_MAX_TH) & ~1;

    t->tw = tw;
    t->th = th;
    t->half_w = tw >> 1;
    t->half_h = th >> 1;
    t->cx = x2d_trk_clampf(fcx, (float)t->half_w, (float)(X2D_TRK_W - t->half_w));
    t->cy = x2d_trk_clampf(fcy, (float)t->half_h, (float)(X2D_TRK_H - t->half_h));
    t->filt_x = t->cx;
    t->filt_y = t->cy;
    t->vx = 0.0f;
    t->vy = 0.0f;
    t->last_out_nx = norm_x;
    t->last_out_ny = norm_y;
    t->last_ts_us = f->timestamp_us;

    /* Raised-cosine center weight (0.25 at corners -> 1.0 at center) */
    const float pi = 3.14159265f;
    int idx = 0;
    for (int y = 0; y < th; ++y) {
        float wy = 0.5f - 0.5f * cosf(2.0f * pi * ((float)y + 0.5f) / (float)th);
        for (int x = 0; x < tw; ++x, ++idx) {
            float wx = 0.5f - 0.5f * cosf(2.0f * pi * ((float)x + 0.5f) / (float)tw);
            t->win[idx] = 0.25f + 0.75f * (wx * wy);
        }
    }

    int icx = (int)(t->cx + 0.5f);
    int icy = (int)(t->cy + 0.5f);
    x2d_trk_compute_grad_roi(f->y, t->grad,
                             icx - t->half_w - 2, icy - t->half_h - 2,
                             icx + t->half_w + 2, icy + t->half_h + 2);

    float ey = x2d_trk_extract_patch(f->y, icx, icy, tw, th, t->win, t->anchor_y);
    float eg = x2d_trk_extract_patch(t->grad, icx, icy, tw, th, t->win, t->anchor_g);
    t->init_luma_energy = ey;
    memcpy(t->adapt_y, t->anchor_y, (size_t)(tw * th) * sizeof(float));
    memcpy(t->adapt_g, t->anchor_g, (size_t)(tw * th) * sizeof(float));
    /* Weight gradient cue according to whether target actually has crisp edges */
    t->grad_weight = (eg > 3.5f && ey > 2.5f) ? 0.35f : 0.14f;
    x2d_trk_rebuild_blend(t);

    x2d_trk_update_color_model(t, f, icx, icy, 1.0f, 1);
    x2d_trk_compute_projections(f->y, t->prev_proj_x, t->prev_proj_y);
    t->prev_proj_valid = 1;

    t->state = X2D_TRK_LOCKED;
    t->locked_frames = 1;
    t->total_frames = 1;
    t->coast_frames = 0;
    t->last_score = 1.0f;
    t->last_psr = 10.0f;
    return 1;
}

/* Process next 160x120 YCbCr frame and produce tracked AF point */
static inline struct X2dTrackResult afc_tracker_update(struct X2dTracker *t,
                                                       const struct X2dTrackFrame *f) {
    struct X2dTrackResult res;
    memset(&res, 0, sizeof(res));
    if (!t || !f || t->state == X2D_TRK_IDLE) {
        res.state = X2D_TRK_IDLE;
        return res;
    }

    ++t->total_frames;

    /* Compute dt in frames (~30fps baseline = 33.3ms) */
    float dt_frames = 1.0f;
    if (f->timestamp_us > t->last_ts_us && t->last_ts_us != 0) {
        float dt_ms = (float)(f->timestamp_us - t->last_ts_us) * 0.001f;
        dt_frames = x2d_trk_clampf(dt_ms / 33.333f, 0.25f, 3.0f);
    }
    t->last_ts_us = f->timestamp_us;

    /* Constant-velocity prediction */
    float pred_x = t->cx + t->vx * dt_frames;
    float pred_y = t->cy + t->vy * dt_frames;
    pred_x = x2d_trk_clampf(pred_x, (float)t->half_w, (float)(X2D_TRK_W - t->half_w));
    pred_y = x2d_trk_clampf(pred_y, (float)t->half_h, (float)(X2D_TRK_H - t->half_h));

    /* Rev 15: Fast 1D global camera-pan (ego-motion) estimation for instant whip-pan tracking! */
    float cur_proj_x[X2D_TRK_W], cur_proj_y[X2D_TRK_H];
    x2d_trk_compute_projections(f->y, cur_proj_x, cur_proj_y);
    int pan_dx = 0, pan_dy = 0;
    if (t->prev_proj_valid) {
        float cx_corr = 0.0f, cy_corr = 0.0f;
        int raw_dx = x2d_trk_est_shift_1d(t->prev_proj_x, cur_proj_x, X2D_TRK_W, 28, &cx_corr);
        int raw_dy = x2d_trk_est_shift_1d(t->prev_proj_y, cur_proj_y, X2D_TRK_H, 18, &cy_corr);
        int adx = raw_dx < 0 ? -raw_dx : raw_dx;
        int ady = raw_dy < 0 ? -raw_dy : raw_dy;
        if ((cx_corr >= 0.62f && adx >= 2) || (cx_corr >= 0.70f && adx >= 1)) pan_dx = raw_dx;
        if ((cy_corr >= 0.62f && ady >= 2) || (cy_corr >= 0.70f && ady >= 1)) pan_dy = raw_dy;
    }
    memcpy(t->prev_proj_x, cur_proj_x, sizeof(cur_proj_x));
    memcpy(t->prev_proj_y, cur_proj_y, sizeof(cur_proj_y));
    t->prev_proj_valid = 1;

    int pan_active = (pan_dx != 0 || pan_dy != 0);
    float ego_x = x2d_trk_clampf(t->cx + (float)pan_dx, (float)t->half_w, (float)(X2D_TRK_W - t->half_w));
    float ego_y = x2d_trk_clampf(t->cy + (float)pan_dy, (float)t->half_h, (float)(X2D_TRK_H - t->half_h));

    int pcx = (int)(pred_x + 0.5f);
    int pcy = (int)(pred_y + 0.5f);
    int ecx = (int)(ego_x + 0.5f);
    int ecy = (int)(ego_y + 0.5f);

    const struct AfcTrackTuning tune = afc_tracker_tuning(t->response_mode);

    /* Dynamic search radius: expands smoothly with subject speed, defocus transit, coasting, or lost */
    float cur_speed_30 = hypotf(t->vx, t->vy);
    int locked_r = tune.base_radius + x2d_trk_clampi((int)(cur_speed_30 * 0.7f), 0, tune.speed_radius_cap);
    if (t->defocus_freeze && locked_r + 4 <= tune.coast_radius) locked_r += 4;
    int radius = (t->state == X2D_TRK_LOCKED) ? locked_r :
                 (t->state == X2D_TRK_COASTING) ? tune.coast_radius : tune.lost_radius;
    int sx0 = x2d_trk_clampi(pcx - radius, t->half_w, X2D_TRK_W - t->half_w - 1);
    int sx1 = x2d_trk_clampi(pcx + radius, t->half_w, X2D_TRK_W - t->half_w - 1);
    int sy0 = x2d_trk_clampi(pcy - radius, t->half_h, X2D_TRK_H - t->half_h - 1);
    int sy1 = x2d_trk_clampi(pcy + radius, t->half_h, X2D_TRK_H - t->half_h - 1);

    /* Secondary pan-hypothesis window if sudden camera pan diverges from kinematic prediction */
    int use_ego_win = pan_active && (hypotf(ego_x - pred_x, ego_y - pred_y) >= 4.0f);
    int ex0 = sx0, ex1 = sx1, ey0 = sy0, ey1 = sy1;
    int gx0 = sx0, gx1 = sx1, gy0 = sy0, gy1 = sy1;
    if (use_ego_win) {
        int er = 18;
        ex0 = x2d_trk_clampi(ecx - er, t->half_w, X2D_TRK_W - t->half_w - 1);
        ex1 = x2d_trk_clampi(ecx + er, t->half_w, X2D_TRK_W - t->half_w - 1);
        ey0 = x2d_trk_clampi(ecy - er, t->half_h, X2D_TRK_H - t->half_h - 1);
        ey1 = x2d_trk_clampi(ecy + er, t->half_h, X2D_TRK_H - t->half_h - 1);
        if (ex0 < gx0) gx0 = ex0;
        if (ex1 > gx1) gx1 = ex1;
        if (ey0 < gy0) gy0 = ey0;
        if (ey1 > gy1) gy1 = ey1;
    }

    /* Compute gradient & color integral strictly over needed search bounding box */
    x2d_trk_compute_grad_roi(f->y, t->grad,
                             gx0 - t->half_w - 1, gy0 - t->half_h - 1,
                             gx1 + t->half_w + 1, gy1 + t->half_h + 1);
    x2d_trk_build_color_integral(t, f,
                                 gx0 - t->half_w, gy0 - t->half_h,
                                 gx1 + t->half_w, gy1 + t->half_h);

    const float alpha_c = t->color_alpha;
    const float alpha_s = 1.0f - alpha_c;
    const float inv_r2 = 1.0f / (float)(radius * radius + 1);
    const float locked_beta = (t->init_luma_energy < 10.0f) ? tune.locked_beta_lo_tex : tune.locked_beta_hi;
    const float motion_beta = (t->state == X2D_TRK_LOST) ? 0.03f :
                              (t->state == X2D_TRK_COASTING) ? (locked_beta * 0.70f) : locked_beta;
    const int c_hw = x2d_trk_clampi((t->half_w * 4) / 5, 4, 14);
    const int c_hh = x2d_trk_clampi((t->half_h * 4) / 5, 4, 12);

    /* Stage 1: Coarse stride-3 search (2.2x faster than stride-2; Stage 2 5x5 stride-1 refinement
     * bridges the 3px step with zero accuracy loss!) + exact branch-and-bound color early-skip */
    struct Peak { int x, y; float score; };
    struct Peak top[3] = {{pcx, pcy, -1e9f}, {pcx, pcy, -1e9f}, {pcx, pcy, -1e9f}};

    float coarse_scores[36 * 36];
    int coarse_x[36 * 36];
    int coarse_y[36 * 36];
    int coarse_n = 0;

    for (int cy = sy0; cy <= sy1; cy += 3) {
        for (int cx = sx0; cx <= sx1; cx += 3) {
            float sc = x2d_trk_eval_color_box(t, cx, cy, c_hw, c_hh);
            float ddx = (float)(cx - pcx);
            float ddy = (float)(cy - pcy);
            float d2 = ddx * ddx + ddy * ddy;
            if (use_ego_win) {
                float edx = (float)(cx - ecx);
                float edy = (float)(cy - ecy);
                float ed2 = edx * edx + edy * edy;
                if (ed2 < d2) d2 = ed2;
            }
            float prior = motion_beta * d2 * inv_r2;
            float raw_eval = 0.0f;
            float fused;
            int skipped = 0;
            /* Exact branch-and-bound early-skip when color posterior already rules out top-3 */
            if (alpha_c >= 0.25f && top[2].score > 0.35f && ((cx + cy) & 1) != 0 &&
                (alpha_s + alpha_c * sc - prior) <= top[2].score) {
                fused = alpha_c * sc - prior;
                skipped = 1;
            } else {
                float ss = x2d_trk_eval_struct(t, f, cx, cy, 2);
                raw_eval = alpha_s * ss + alpha_c * sc;
                fused = raw_eval - prior;
            }

            /* Record ONLY unskipped raw scores for true uninflated PSR & 2nd-peak ambiguity */
            if (!skipped && coarse_n < 36 * 36) {
                coarse_scores[coarse_n] = raw_eval;
                coarse_x[coarse_n] = cx;
                coarse_y[coarse_n] = cy;
                ++coarse_n;
            }
            if (fused > top[2].score) {
                /* Avoid stacking two top peaks within 4 px of each other */
                int merged = 0;
                for (int k = 0; k < 3; ++k) {
                    int ax = cx - top[k].x; if (ax < 0) ax = -ax;
                    int ay = cy - top[k].y; if (ay < 0) ay = -ay;
                    if (ax <= 4 && ay <= 4) {
                        if (fused > top[k].score) {
                            top[k].x = cx; top[k].y = cy; top[k].score = fused;
                        }
                        merged = 1;
                        break;
                    }
                }
                if (!merged) {
                    top[2].x = cx; top[2].y = cy; top[2].score = fused;
                }
                /* Keep top[0..2] sorted descending */
                for (int a = 0; a < 2; ++a) {
                    for (int b = a + 1; b < 3; ++b) {
                        if (top[b].score > top[a].score) {
                            struct Peak tmp = top[a]; top[a] = top[b]; top[b] = tmp;
                        }
                    }
                }
            }
        }
    }

    /* Secondary ego-motion pan search for points outside primary window (stride-3) */
    if (use_ego_win) {
        for (int cy = ey0; cy <= ey1; cy += 3) {
            for (int cx = ex0; cx <= ex1; cx += 3) {
                if (cx >= sx0 && cx <= sx1 && cy >= sy0 && cy <= sy1) continue;
                float sc = x2d_trk_eval_color_box(t, cx, cy, c_hw, c_hh);
                float edx = (float)(cx - ecx);
                float edy = (float)(cy - ecy);
                float prior = motion_beta * (edx * edx + edy * edy) * inv_r2;
                float raw_eval = 0.0f;
                float fused;
                int skipped = 0;
                if (alpha_c >= 0.25f && top[2].score > 0.35f && ((cx + cy) & 1) != 0 &&
                    (alpha_s + alpha_c * sc - prior) <= top[2].score) {
                    fused = alpha_c * sc - prior;
                    skipped = 1;
                } else {
                    float ss = x2d_trk_eval_struct(t, f, cx, cy, 2);
                    raw_eval = alpha_s * ss + alpha_c * sc;
                    fused = raw_eval - prior;
                }

                if (!skipped && coarse_n < 36 * 36) {
                    coarse_scores[coarse_n] = raw_eval;
                    coarse_x[coarse_n] = cx;
                    coarse_y[coarse_n] = cy;
                    ++coarse_n;
                }
                if (fused > top[2].score) {
                    int merged = 0;
                    for (int k = 0; k < 3; ++k) {
                        int ax = cx - top[k].x; if (ax < 0) ax = -ax;
                        int ay = cy - top[k].y; if (ay < 0) ay = -ay;
                        if (ax <= 4 && ay <= 4) {
                            if (fused > top[k].score) {
                                top[k].x = cx; top[k].y = cy; top[k].score = fused;
                            }
                            merged = 1;
                            break;
                        }
                    }
                    if (!merged) {
                        top[2].x = cx; top[2].y = cy; top[2].score = fused;
                    }
                    for (int a = 0; a < 2; ++a) {
                        for (int b = a + 1; b < 3; ++b) {
                            if (top[b].score > top[a].score) {
                                struct Peak tmp = top[a]; top[a] = top[b]; top[b] = tmp;
                            }
                        }
                    }
                }
            }
        }
    }

    /* Stage 2: Exact stride-1 refinement around top-3 coarse peaks */
    int best_x = top[0].x, best_y = top[0].y;
    float best_score = -1e9f;
    float best_raw_score = 0.0f;

    for (int k = 0; k < 3; ++k) {
        if (top[k].score < -1e8f) continue;
        int fx0 = x2d_trk_clampi(top[k].x - 2, gx0, gx1);
        int fx1 = x2d_trk_clampi(top[k].x + 2, gx0, gx1);
        int fy0 = x2d_trk_clampi(top[k].y - 2, gy0, gy1);
        int fy1 = x2d_trk_clampi(top[k].y + 2, gy0, gy1);
        for (int cy = fy0; cy <= fy1; ++cy) {
            for (int cx = fx0; cx <= fx1; ++cx) {
                float sc = x2d_trk_eval_color_box(t, cx, cy, c_hw, c_hh);
                float ss = x2d_trk_eval_struct(t, f, cx, cy, 1);
                float raw = alpha_s * ss + alpha_c * sc;
                float ddx = (float)(cx - pcx);
                float ddy = (float)(cy - pcy);
                float d2 = ddx * ddx + ddy * ddy;
                if (use_ego_win) {
                    float edx = (float)(cx - ecx);
                    float edy = (float)(cy - ecy);
                    float ed2 = edx * edx + edy * edy;
                    if (ed2 < d2) d2 = ed2;
                }
                float fused = raw - motion_beta * d2 * inv_r2;
                if (fused > best_score) {
                    best_score = fused;
                    best_raw_score = raw;
                    best_x = cx;
                    best_y = cy;
                }
            }
        }
    }

    /* Sub-pixel parabolic refinement around (best_x, best_y) */
    float sub_x = (float)best_x;
    float sub_y = (float)best_y;
    if (best_x > gx0 && best_x < gx1) {
        float sl = alpha_s * x2d_trk_eval_struct(t, f, best_x - 1, best_y, 1) +
                   alpha_c * x2d_trk_eval_color_box(t, best_x - 1, best_y, c_hw, c_hh);
        float sr = alpha_s * x2d_trk_eval_struct(t, f, best_x + 1, best_y, 1) +
                   alpha_c * x2d_trk_eval_color_box(t, best_x + 1, best_y, c_hw, c_hh);
        float denom = 2.0f * (sl - 2.0f * best_raw_score + sr);
        if (fabsf(denom) > 1e-4f) {
            float off = x2d_trk_clampf((sl - sr) / denom, -0.5f, 0.5f);
            sub_x += off;
        }
    }
    if (best_y > gy0 && best_y < gy1) {
        float su = alpha_s * x2d_trk_eval_struct(t, f, best_x, best_y - 1, 1) +
                   alpha_c * x2d_trk_eval_color_box(t, best_x, best_y - 1, c_hw, c_hh);
        float sd = alpha_s * x2d_trk_eval_struct(t, f, best_x, best_y + 1, 1) +
                   alpha_c * x2d_trk_eval_color_box(t, best_x, best_y + 1, c_hw, c_hh);
        float denom = 2.0f * (su - 2.0f * best_raw_score + sd);
        if (fabsf(denom) > 1e-4f) {
            float off = x2d_trk_clampf((su - sd) / denom, -0.5f, 0.5f);
            sub_y += off;
        }
    }

    /* True uninflated PSR + 2nd distant peak (>=8px) for ambiguity/distractor rejection */
    float s_mean = 0.0f, s_sq = 0.0f;
    float second_peak_raw = -1e9f;
    int s_cnt = 0;
    for (int i = 0; i < coarse_n; ++i) {
        int ax = coarse_x[i] - best_x; if (ax < 0) ax = -ax;
        int ay = coarse_y[i] - best_y; if (ay < 0) ay = -ay;
        if (ax > 6 || ay > 6) {
            float v = coarse_scores[i];
            s_mean += v;
            s_sq += v * v;
            ++s_cnt;
            if ((ax >= 8 || ay >= 8) && v > second_peak_raw) {
                second_peak_raw = v;
            }
        }
    }
    float psr = 0.0f;
    if (s_cnt >= 8) {
        s_mean /= (float)s_cnt;
        float var = (s_sq / (float)s_cnt) - s_mean * s_mean;
        float sd = var > 1e-6f ? sqrtf(var) : 0.001f;
        psr = (best_raw_score - s_mean) / (sd + 0.025f);
    }

    /* Rev 24: Incumbent Stay-Put Hysteresis + Second-Peak Ambiguity Guard.
     * Prevents distant similar-looking background patches from hijacking the box even when
     * their raw score exceeds high_score, while letting genuine subject motion & camera pans
     * track smoothly without freezing! */
    float jump_dist = hypotf(sub_x - pred_x, sub_y - pred_y);
    float stay_x = pred_x, stay_y = pred_y;
    int stay_ix = pcx, stay_iy = pcy;
    if (pan_active) {
        float ego_dist = hypotf(sub_x - ego_x, sub_y - ego_y);
        if (ego_dist < jump_dist) {
            jump_dist = ego_dist;
            stay_x = ego_x; stay_y = ego_y;
            stay_ix = ecx; stay_iy = ecy;
        }
    }
    int stay_reverted = 0;
    if (t->state == X2D_TRK_LOCKED && jump_dist > 5.0f) {
        /* Evaluate incumbent score at predicted/pan-compensated position */
        float stay_raw = alpha_s * x2d_trk_eval_struct(t, f, stay_ix, stay_iy, 1) +
                         alpha_c * x2d_trk_eval_color_box(t, stay_ix, stay_iy, c_hw, c_hh);
        if (pan_active && (stay_ix != ecx || stay_iy != ecy)) {
            float ego_raw = alpha_s * x2d_trk_eval_struct(t, f, ecx, ecy, 1) +
                            alpha_c * x2d_trk_eval_color_box(t, ecx, ecy, c_hw, c_hh);
            if (ego_raw > stay_raw) {
                stay_raw = ego_raw; stay_x = ego_x; stay_y = ego_y;
                stay_ix = ecx; stay_iy = ecy;
            }
        }
        int twin_peak_ambig = (second_peak_raw > -1e8f) &&
                              ((best_raw_score - second_peak_raw) < tune.ambiguity_margin);
        int incumbent_wins  = (stay_raw >= tune.stay_floor) &&
                              (best_raw_score < stay_raw + tune.jump_margin);
        if (incumbent_wins || (twin_peak_ambig && stay_raw >= tune.med_score)) {
            sub_x = stay_x; sub_y = stay_y;
            best_x = stay_ix; best_y = stay_iy;
            best_raw_score = stay_raw;
            jump_dist = 0.0f;
            stay_reverted = 1;
        }
    }

    t->last_score = best_raw_score;
    t->last_psr = psr;

    /* Confidence state transitions & model updates */
    float eff_med_score = (t->defocus_freeze && t->state == X2D_TRK_LOCKED)
        ? (tune.med_score - 0.04f) : tune.med_score;
    float eff_med_psr = (t->defocus_freeze && t->state == X2D_TRK_LOCKED)
        ? (tune.med_psr - 0.25f) : tune.med_psr;
    int high_conf = (t->state == X2D_TRK_LOST)
        ? (best_raw_score >= tune.lost_reacq_score && psr >= tune.lost_reacq_psr)
        : (best_raw_score >= tune.high_score && psr >= tune.high_psr);
    int med_conf = (t->state != X2D_TRK_LOST) &&
                   (best_raw_score >= eff_med_score && psr >= eff_med_psr);
    if (stay_reverted && best_raw_score >= eff_med_score) {
        med_conf = 1;
    }
    /* Rev 24: Universal anti-teleport jump guard (covers BOTH high_conf and med_conf!) */
    if (t->state == X2D_TRK_LOCKED && !stay_reverted) {
        if (high_conf && !pan_active && jump_dist > tune.max_jump_hi) {
            if (!(best_raw_score >= tune.high_score + 0.12f && psr >= tune.high_psr + 1.0f)) {
                high_conf = 0;
                med_conf = 0;
            }
        } else if (!high_conf && med_conf) {
            float max_jump = pan_active ? tune.max_jump_pan : tune.max_jump_static;
            if (jump_dist > max_jump) {
                med_conf = 0;
            }
        }
    }

    if (high_conf || med_conf) {
        float meas_vx = (sub_x - t->cx) / dt_frames;
        float meas_vy = (sub_y - t->cy) / dt_frames;
        float meas_spd = hypotf(meas_vx, meas_vy);
        if (meas_spd < 0.6f) {
            /* Rapid velocity damping on stop: prevents post-stop edge overshoot */
            t->vx *= 0.55f;
            t->vy *= 0.55f;
            t->steady_vel_frames = 0u;
        } else {
            float vel_alpha = high_conf
                ? (pan_active ? tune.vel_alpha_hi_pan : tune.vel_alpha_hi)
                : (pan_active ? tune.vel_alpha_lo_pan : tune.vel_alpha_lo);
            float prev_vx = t->vx, prev_vy = t->vy;
            t->vx = x2d_trk_clampf((1.0f - vel_alpha) * t->vx + vel_alpha * meas_vx, -28.0f, 28.0f);
            t->vy = x2d_trk_clampf((1.0f - vel_alpha) * t->vy + vel_alpha * meas_vy, -22.0f, 22.0f);
            float dot = prev_vx * meas_vx + prev_vy * meas_vy;
            if (dot > 0.0f && hypotf(t->vx, t->vy) >= tune.lead_min_v) {
                if (t->steady_vel_frames < 100u) ++t->steady_vel_frames;
            } else {
                t->steady_vel_frames = 0u;
            }
        }
        t->cx = x2d_trk_clampf(sub_x, (float)t->half_w, (float)(X2D_TRK_W - t->half_w));
        t->cy = x2d_trk_clampf(sub_y, (float)t->half_h, (float)(X2D_TRK_H - t->half_h));

        /* Adaptive One-Euro style output smoothing: tuned by Fast/Medium/Steady response mode */
        float speed = hypotf(t->cx - t->filt_x, t->cy - t->filt_y);
        float max_s = high_conf ? tune.smooth_max_hi : (pan_active ? tune.smooth_max_lo_pan : tune.smooth_max_lo);
        float smooth = x2d_trk_clampf(tune.smooth_min + speed * tune.smooth_slope, tune.smooth_min, max_s);
        t->filt_x += smooth * (t->cx - t->filt_x);
        t->filt_y += smooth * (t->cy - t->filt_y);

        t->state = X2D_TRK_LOCKED;
        t->coast_frames = 0;
        ++t->locked_frames;

        /* Scale-resilient conservative appearance adaptation on clean sharp lock.
         * Rev 23: Freeze template & color updates whenever Z-axis is defocused/in-flight
         * so transient optical blur NEVER poisons the tracker toward sharp background! */
        if (!t->defocus_freeze && high_conf &&
            best_raw_score >= tune.adapt_min_score && psr >= tune.adapt_min_psr) {
            float cur_y[X2D_TRK_MAX_PATCH];
            float cur_g[X2D_TRK_MAX_PATCH];
            int n = t->tw * t->th;
            float cur_ey = x2d_trk_extract_patch(f->y, best_x, best_y, t->tw, t->th, t->win, cur_y);
            float min_ey = t->init_luma_energy * 0.35f;
            if (min_ey < 3.0f) min_ey = 3.0f;
            if (cur_ey >= min_ey) {
                x2d_trk_extract_patch(t->grad, best_x, best_y, t->tw, t->th, t->win, cur_g);
                const float lr_s = tune.lr_struct;
                for (int i = 0; i < n; ++i) {
                    t->adapt_y[i] = (1.0f - lr_s) * t->adapt_y[i] + lr_s * cur_y[i];
                    t->adapt_g[i] = (1.0f - lr_s) * t->adapt_g[i] + lr_s * cur_g[i];
                }
                x2d_trk_rebuild_blend(t);
                x2d_trk_update_color_model(t, f, best_x, best_y, tune.lr_color, 0);
            }
        }
    } else {
        /* Occluded or lost: coast gently (riding camera pan if active!) then hold steady */
        ++t->coast_frames;
        t->steady_vel_frames = 0u;
        if (t->coast_frames <= tune.coast_max_frames && t->state != X2D_TRK_LOST) {
            t->state = X2D_TRK_COASTING;
            t->vx *= 0.78f;
            t->vy *= 0.78f;
            float dx_c = pan_active ? (float)pan_dx : (t->vx * dt_frames * 0.5f);
            float dy_c = pan_active ? (float)pan_dy : (t->vy * dt_frames * 0.5f);
            t->cx = x2d_trk_clampf(t->cx + dx_c,
                                   (float)t->half_w, (float)(X2D_TRK_W - t->half_w));
            t->cy = x2d_trk_clampf(t->cy + dy_c,
                                   (float)t->half_h, (float)(X2D_TRK_H - t->half_h));
            t->filt_x += (pan_active ? 0.50f : 0.25f) * (t->cx - t->filt_x);
            t->filt_y += (pan_active ? 0.50f : 0.25f) * (t->cy - t->filt_y);
        } else {
            t->state = X2D_TRK_LOST;
            t->vx = 0.0f;
            t->vy = 0.0f;
            /* Hold last valid filt_x/filt_y steady — never jump to random background */
        }
    }

    /* Rev 24: Bounded kinematic lead ONLY after >=4 consecutive steady-velocity frames
     * (prevents 1-2 frame jitter from pushing the AF box off the subject edge!) */
    float push_x = t->filt_x;
    float push_y = t->filt_y;
    if (t->state == X2D_TRK_LOCKED && high_conf && !stay_reverted && t->steady_vel_frames >= 4u) {
        float v_mag = hypotf(t->vx, t->vy);
        if (v_mag >= tune.lead_min_v) {
            float lead_x = x2d_trk_clampf(t->vx * tune.lead_gain, -3.0f, 3.0f);
            float lead_y = x2d_trk_clampf(t->vy * tune.lead_gain, -2.5f, 2.5f);
            push_x = x2d_trk_clampf(push_x + lead_x, (float)t->half_w, (float)(X2D_TRK_W - t->half_w));
            push_y = x2d_trk_clampf(push_y + lead_y, (float)t->half_h, (float)(X2D_TRK_H - t->half_h));
        }
    }

    int32_t out_nx = x2d_trk_clampi((int32_t)(push_x * (10000.0f / (float)X2D_TRK_W) + 0.5f), 0, 10000);
    int32_t out_ny = x2d_trk_clampi((int32_t)(push_y * (10000.0f / (float)X2D_TRK_H) + 0.5f), 0, 10000);

    /* Anti-jitter deadband tuned by response mode */
    int32_t dnx = out_nx - t->last_out_nx; if (dnx < 0) dnx = -dnx;
    int32_t dny = out_ny - t->last_out_ny; if (dny < 0) dny = -dny;
    int moved = (t->state == X2D_TRK_LOCKED || t->state == X2D_TRK_COASTING) &&
                (dnx >= tune.deadband_norm || dny >= tune.deadband_norm);
    if (moved) {
        t->last_out_nx = out_nx;
        t->last_out_ny = out_ny;
    }

    res.state = t->state;
    res.moved = moved;
    res.norm_x = t->last_out_nx;
    res.norm_y = t->last_out_ny;
    res.score = best_raw_score;
    res.psr = psr;
    res.color_alpha = t->color_alpha;
    res.raw_x = t->filt_x;
    res.raw_y = t->filt_y;
    res.pan_dx = pan_dx;
    res.pan_dy = pan_dy;
    return res;
}

#endif
