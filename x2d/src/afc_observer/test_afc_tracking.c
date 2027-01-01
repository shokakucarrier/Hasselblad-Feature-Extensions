#define _POSIX_C_SOURCE 200809L
#define X2D_AFC_HOST_ONLY 1
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "afc_track_config.h"
#include "afc_tracker_core.h"
#include "afc_phase_policy.h"
#include "afc_settle_policy.h"
#include "afc_ae_policy.h"
#include "afc_dfd.h"
#include "afc_multizone_pdaf.h"
#include "afc_trace.h"
#include "subject_tracker_core.h"

static uint32_t rng_state = 0x12345678u;
static uint32_t xorshift32(void) {
    uint32_t x = rng_state;
    x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    rng_state = x;
    return x;
}

static uint8_t clamp_u8(int v) {
    return (uint8_t)(v < 0 ? 0 : (v > 255 ? 255 : v));
}

/* Render a realistic textured background + moving target object onto 160x120 YCbCr */
static void render_scene(struct X2dTrackFrame *f, uint64_t ts_us,
                         float obj_x, float obj_y, int obj_w, int obj_h,
                         int colorful, int rotate_phase, int brightness_shift,
                         int occluded, int noise_amp) {
    f->timestamp_us = ts_us;
    f->src_w = 640;
    f->src_h = 480;

    /* Cluttered textured background (greenish/grayish waves + grid) */
    for (int y = 0; y < X2D_TRK_H; ++y) {
        for (int x = 0; x < X2D_TRK_W; ++x) {
            int bg_y = 95 + (int)(22.0f * sinf(x * 0.13f) * cosf(y * 0.11f)) +
                       ((x % 19 == 0 || y % 17 == 0) ? 16 : 0) + brightness_shift;
            int bg_cb = colorful ? 105 : 128;
            int bg_cr = colorful ? 108 : 128;
            int n = noise_amp ? ((int)(xorshift32() % (unsigned)(2 * noise_amp + 1)) - noise_amp) : 0;
            f->y[y * X2D_TRK_W + x]  = clamp_u8(bg_y + n);
            f->cb[y * X2D_TRK_W + x] = clamp_u8(bg_cb);
            f->cr[y * X2D_TRK_W + x] = clamp_u8(bg_cr);
        }
    }

    if (occluded) return;

    int hw = obj_w / 2, hh = obj_h / 2;
    int icx = (int)(obj_x + 0.5f), icy = (int)(obj_y + 0.5f);
    for (int dy = -hh; dy <= hh; ++dy) {
        int py = icy + dy;
        if (py < 0 || py >= X2D_TRK_H) continue;
        for (int dx = -hw; dx <= hw; ++dx) {
            int px = icx + dx;
            if (px < 0 || px >= X2D_TRK_W) continue;
            /* Distinctive internal texture (either steady or rotated 90 deg) */
            int tx = rotate_phase ? dy : dx;
            int ty = rotate_phase ? -dx : dy;
            int pat = ((tx >= -2 && tx <= 2) ? 55 : 0) +
                      ((ty < 0) ? 28 : -18) +
                      (((tx + ty) & 4) ? 24 : -14);
            int oy = 140 + pat + brightness_shift;
            int ocb = colorful ? 92 : 128;
            int ocr = colorful ? 196 : 128; /* Vibrant red/orange subject */
            int n = noise_amp ? ((int)(xorshift32() % (unsigned)(2 * noise_amp + 1)) - noise_amp) : 0;
            f->y[py * X2D_TRK_W + px]  = clamp_u8(oy + n);
            f->cb[py * X2D_TRK_W + px] = clamp_u8(ocb);
            f->cr[py * X2D_TRK_W + px] = clamp_u8(ocr);
        }
    }
}

static uint64_t host_now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000ULL + (uint64_t)ts.tv_nsec / 1000ULL;
}

static void test_config_parser(void) {
    assert(afc_track_parse("X2DTRK1 0\n", 10) == 0);
    assert(afc_track_parse("X2DTRK1 1\n", 10) == 1);
    assert(afc_track_parse("X2DTRK1 2\n", 10) == -1);
    assert(afc_track_parse("X2DTRK1 0", 9) == -1);
    assert(afc_track_parse("X2DAFC1 1\n", 10) == -1);
    assert(afc_track_parse(NULL, 10) == -1);
    printf("  [PASS] config_parser\n");
}

static void test_nv12_downsample(void) {
    const int W = 640, H = 480;
    uint8_t *y  = calloc((size_t)(W * H), 1);
    uint8_t *uv = calloc((size_t)(W * H / 2), 1);
    assert(y && uv);
    /* Left half dark blue, right half bright red */
    for (int r = 0; r < H; ++r) {
        for (int c = 0; c < W; ++c) {
            y[r * W + c] = (c < W / 2) ? 40 : 210;
        }
    }
    for (int r = 0; r < H / 2; ++r) {
        for (int c = 0; c < W; c += 2) {
            uv[r * W + c]     = (c < W / 2) ? 200 : 80;
            uv[r * W + c + 1] = (c < W / 2) ? 90  : 220;
        }
    }
    struct X2dTrackFrame f;
    assert(afc_downsample_nv12(y, W, uv, W, W, H, &f) == 1);
    assert(f.y[60 * X2D_TRK_W + 20] == 40);
    assert(f.y[60 * X2D_TRK_W + 140] == 210);
    assert(f.cb[60 * X2D_TRK_W + 20] == 200);
    assert(f.cr[60 * X2D_TRK_W + 140] == 220);
    free(y); free(uv);
    printf("  [PASS] nv12_downsample (640x480 -> 160x120)\n");
}

static void test_static_no_jitter(void) {
    struct X2dTracker trk;
    struct X2dTrackFrame f;
    render_scene(&f, 1000000ULL, 80.0f, 60.0f, 18, 16, 1, 0, 0, 0, 3);
    assert(afc_tracker_init(&trk, &f, 5000, 5000, 1200, 1200) == 1);
    int moves = 0;
    for (int i = 1; i <= 30; ++i) {
        render_scene(&f, 1000000ULL + (uint64_t)i * 33333ULL, 80.0f, 60.0f, 18, 16, 1, 0, 0, 0, 4);
        struct X2dTrackResult r = afc_tracker_update(&trk, &f);
        assert(r.state == X2D_TRK_LOCKED);
        if (r.moved) ++moves;
    }
    assert(moves == 0);
    printf("  [PASS] static_no_jitter (30 noisy frames, 0 false moves)\n");
}

static void test_fast_diagonal_tracking(void) {
    struct X2dTracker trk;
    struct X2dTrackFrame f;
    float x = 35.0f, y = 30.0f;
    render_scene(&f, 1000000ULL, x, y, 20, 18, 1, 0, 0, 0, 3);
    assert(afc_tracker_init(&trk, &f, (int32_t)(x * 10000 / 160), (int32_t)(y * 10000 / 120), 1250, 1500) == 1);

    double err_sum = 0.0, max_err = 0.0;
    uint64_t t0 = host_now_us();
    const int N = 24;
    for (int i = 1; i <= N; ++i) {
        /* Moves ~3.8 px/frame X and ~2.5 px/frame Y across the frame */
        x += 3.8f;
        y += 2.5f;
        render_scene(&f, 1000000ULL + (uint64_t)i * 33333ULL, x, y, 20, 18, 1, 0, 0, 0, 3);
        struct X2dTrackResult r = afc_tracker_update(&trk, &f);
        assert(r.state == X2D_TRK_LOCKED);
        double err = hypot((double)r.raw_x - (double)x, (double)r.raw_y - (double)y);
        err_sum += err;
        if (err > max_err) max_err = err;
    }
    uint64_t elapsed = host_now_us() - t0;
    double mean_err = err_sum / N;
    printf("  [PASS] fast_diagonal_tracking: mean_err=%.2f px, max_err=%.2f px, avg=%llu us/frame\n",
           mean_err, max_err, (unsigned long long)(elapsed / N));
    assert(mean_err < 2.2);
    assert(max_err < 4.0);
}

static void test_rotation_and_color_fusion(void) {
    struct X2dTracker trk;
    struct X2dTrackFrame f;
    float x = 45.0f, y = 60.0f;
    render_scene(&f, 1000000ULL, x, y, 20, 18, 1, 0, 0, 0, 2);
    assert(afc_tracker_init(&trk, &f, (int32_t)(x * 10000 / 160), (int32_t)(y * 10000 / 120), 1250, 1500) == 1);
    assert(trk.color_alpha >= 0.25f); /* Colorful subject automatically gets strong color weight */

    for (int i = 1; i <= 18; ++i) {
        x += 3.5f;
        int rot = (i >= 6) ? 1 : 0; /* Abrupt 90-degree rotation mid-motion! */
        render_scene(&f, 1000000ULL + (uint64_t)i * 33333ULL, x, y, 20, 18, 1, rot, 0, 0, 2);
        struct X2dTrackResult r = afc_tracker_update(&trk, &f);
        double err = hypot((double)r.raw_x - (double)x, (double)r.raw_y - (double)y);
        assert(err < 4.5);
    }
    printf("  [PASS] rotation_and_color_fusion (color_alpha=%.2f, tracked through 90-deg rotation)\n", trk.color_alpha);
}

static void test_monochrome_and_exposure_shift(void) {
    struct X2dTracker trk;
    struct X2dTrackFrame f;
    float x = 40.0f, y = 55.0f;
    render_scene(&f, 1000000ULL, x, y, 20, 18, 0, 0, 0, 0, 2);
    assert(afc_tracker_init(&trk, &f, (int32_t)(x * 10000 / 160), (int32_t)(y * 10000 / 120), 1250, 1500) == 1);

    for (int i = 1; i <= 18; ++i) {
        x += 3.0f;
        int shift = (i >= 8) ? 35 : 0; /* Sudden +35 brightness shift! */
        render_scene(&f, 1000000ULL + (uint64_t)i * 33333ULL, x, y, 20, 18, 0, 0, shift, 0, 2);
        struct X2dTrackResult r = afc_tracker_update(&trk, &f);
        assert(r.state == X2D_TRK_LOCKED);
        double err = hypot((double)r.raw_x - (double)x, (double)r.raw_y - (double)y);
        assert(err < 3.5);
    }
    printf("  [PASS] monochrome_and_exposure_shift (tracked monochrome through +35 luma jump)\n");
}

static void test_occlusion_hold_and_reacquire(void) {
    struct X2dTracker trk;
    struct X2dTrackFrame f;
    float x = 60.0f, y = 60.0f;
    render_scene(&f, 1000000ULL, x, y, 20, 18, 1, 0, 0, 0, 2);
    assert(afc_tracker_init(&trk, &f, (int32_t)(x * 10000 / 160), (int32_t)(y * 10000 / 120), 1250, 1500) == 1);

    /* Move 5 frames */
    for (int i = 1; i <= 5; ++i) {
        x += 2.0f;
        render_scene(&f, 1000000ULL + (uint64_t)i * 33333ULL, x, y, 20, 18, 1, 0, 0, 0, 2);
        struct X2dTrackResult r = afc_tracker_update(&trk, &f);
        assert(r.state == X2D_TRK_LOCKED);
    }
    /* Full occlusion for 12 frames -> must enter LOST and hold position without jumping far */
    int saw_lost = 0;
    float hold_x = 0.0f;
    for (int i = 6; i <= 17; ++i) {
        render_scene(&f, 1000000ULL + (uint64_t)i * 33333ULL, x, y, 20, 18, 1, 0, 0, 1, 2);
        struct X2dTrackResult r = afc_tracker_update(&trk, &f);
        if (r.state == X2D_TRK_LOST) {
            if (!saw_lost) hold_x = r.raw_x;
            else assert(fabsf(r.raw_x - hold_x) < 0.01f); /* Strictly held! */
            saw_lost = 1;
        }
    }
    assert(saw_lost == 1);

    /* Re-appear 16 pixels away -> must auto-reacquire cleanly! */
    x += 16.0f;
    render_scene(&f, 1000000ULL + 18ULL * 33333ULL, x, y, 20, 18, 1, 0, 0, 0, 2);
    struct X2dTrackResult r = afc_tracker_update(&trk, &f);
    assert(r.state == X2D_TRK_LOCKED);
    assert(hypot((double)r.raw_x - (double)x, (double)r.raw_y - (double)y) < 3.0);
    printf("  [PASS] occlusion_hold_and_reacquire (held steady when lost, snapped back on reappear)\n");
}

static void test_lowlight_clutter_stability(void) {
    struct X2dTracker trk;
    struct X2dTrackFrame f;
    float x = 50.0f, y = 55.0f;
    /* Dim low-light scene (-55 brightness) + high ISO noise (amp=10) + cluttered background */
    render_scene(&f, 1000000ULL, x, y, 20, 18, 0, 0, -55, 0, 10);
    assert(afc_tracker_init(&trk, &f, (int32_t)(x * 10000 / 160), (int32_t)(y * 10000 / 120), 1250, 1500) == 1);

    double max_err = 0.0;
    for (int i = 1; i <= 20; ++i) {
        x += 2.2f;
        y += 0.6f;
        render_scene(&f, 1000000ULL + (uint64_t)i * 33333ULL, x, y, 20, 18, 0, 0, -55, 0, 10);
        /* Inject a bright cluttered distractor 20 px away to verify anchor + motion prior resist jumping */
        int dx0 = x2d_trk_clampi((int)x - 24, 2, X2D_TRK_W - 14);
        int dy0 = x2d_trk_clampi((int)y - 18, 2, X2D_TRK_H - 14);
        for (int py = dy0; py < dy0 + 12; ++py) {
            for (int px = dx0; px < dx0 + 12; ++px) {
                f.y[py * X2D_TRK_W + px] = ((px + py) & 2) ? 180 : 30;
            }
        }
        struct X2dTrackResult r = afc_tracker_update(&trk, &f);
        assert(r.state == X2D_TRK_LOCKED);
        double err = hypot((double)r.raw_x - (double)x, (double)r.raw_y - (double)y);
        if (err > max_err) max_err = err;
    }
    assert(max_err < 3.5);
    printf("  [PASS] lowlight_clutter_stability (dim noisy + bright clutter distractor, max_err=%.2f px)\n", max_err);
}

static void test_roi_sharpness_invariance_and_blur(void) {
    /* Synthetic 1944x1248 native-res Y-plane ROI tests:
     * 1. Crisp edges -> high HF/LF
     * 2. 0.6x AE darkened crisp edges -> nearly identical HF/LF (exposure-invariant!)
     * 3. 3-pass box-blurred edges (~defocus) -> sharp drop in HF/LF (>40% drop!)
     * 4. Blank uniform wall -> valid == 0 */
    const int W = 320, H = 240;
    static uint8_t img_sharp[320 * 240];
    static uint8_t img_dark[320 * 240];
    static uint8_t img_blur[320 * 240];
    static uint8_t img_tmp[320 * 240];
    static uint8_t img_flat[320 * 240];

    for (int y = 0; y < H; ++y) {
        for (int x = 0; x < W; ++x) {
            int bar = (((x / 16) + (y / 16)) & 1) ? 200 : 60;
            img_sharp[y * W + x] = (uint8_t)bar;
            img_dark[y * W + x] = (uint8_t)((bar * 60) / 100);
            img_blur[y * W + x] = (uint8_t)bar;
            img_flat[y * W + x] = 128;
        }
    }
    /* Apply 3 passes of 3x3 box blur to simulate optical defocus */
    for (int pass = 0; pass < 3; ++pass) {
        memcpy(img_tmp, img_blur, sizeof(img_blur));
        for (int y = 1; y < H - 1; ++y) {
            for (int x = 1; x < W - 1; ++x) {
                int s = 0;
                for (int dy = -1; dy <= 1; ++dy)
                    for (int dx = -1; dx <= 1; ++dx)
                        s += img_tmp[(y + dy) * W + (x + dx)];
                img_blur[y * W + x] = (uint8_t)(s / 9);
            }
        }
    }

    struct X2dRoiSharpness r_sharp, r_dark, r_blur, r_flat;
    assert(afc_compute_roi_sharpness(img_sharp, W, W, H, 5000, 5000, 2000, 2000, 1000000ULL, &r_sharp) == 1);
    assert(afc_compute_roi_sharpness(img_dark,  W, W, H, 5000, 5000, 2000, 2000, 1000000ULL, &r_dark) == 1);
    assert(afc_compute_roi_sharpness(img_blur,  W, W, H, 5000, 5000, 2000, 2000, 1000000ULL, &r_blur) == 1);
    assert(afc_compute_roi_sharpness(img_flat,  W, W, H, 5000, 5000, 2000, 2000, 1000000ULL, &r_flat) == 1);

    assert(r_sharp.valid == 1 && r_sharp.hf_lf_milli > 150u);
    assert(r_dark.valid == 1);
    /* Exposure invariance: 40% brightness drop keeps HF/LF within +/-10%! */
    assert(r_dark.hf_lf_milli * 100u >= r_sharp.hf_lf_milli * 90u &&
           r_dark.hf_lf_milli * 100u <= r_sharp.hf_lf_milli * 110u);
    /* Optical defocus crushes HF/LF by >45%! */
    assert(r_blur.valid == 1 && r_blur.hf_lf_milli * 100u < r_sharp.hf_lf_milli * 55u);
    /* Flat blank wall rejected cleanly */
    assert(r_flat.valid == 0);
    printf("  [PASS] roi_sharpness_invariance_and_blur (sharp=%u dark=%u blur=%u)\n",
           r_sharp.hf_lf_milli, r_dark.hf_lf_milli, r_blur.hf_lf_milli);
}

static void test_plan_a_cooperation(void) {
    struct AfcPhaseState st;
    memset(&st, 0, sizeof(st));
    st.locked_fv = 1000;
    /* In Steady mode (2), post_lock_ms is 360ms when static, 170ms when 3D tracking is actively moving */
    afc_phase_on_pdaf(&st, 2, 1000000ULL, 100, 2, 40, 0, 0, 2.5f, 0, 1, 980, 600, 0, 3290, 0, NULL);
    assert(afc_phase_filter_ready(&st, 2, 1, 1000000ULL, 220, 0) == 0); /* static -> held */
    assert(afc_phase_filter_ready(&st, 2, 1, 1000000ULL, 220, 1) == 1); /* 3D moving -> responsive! */
    /* Flat lateral pan at constant distance (sharp FV=980, fdelta=1.0 < 1.60) keeps deadband intact! */
    afc_phase_on_pdaf(&st, 2, 1030000ULL, 30, 2, 40, 0, 0, 1.0f, 1, 1, 980, 600, 0, 3290, 1, NULL);
    assert(afc_phase_filter_score(&st, 2, 1, 4, 1030000ULL, 220, 1) == 0);
    assert(afc_phase_filter_score(&st, 2, 0, 4, 1030000ULL, 220, 1) == 0);
    /* Low-info protection still active when FV is sharp */
    afc_phase_on_pdaf(&st, 2, 1050000ULL, 100, 1, 8, 0, 0, 2.5f, 0, 1, 980, 600, 0, 3290, 1, NULL);
    assert(afc_phase_filter_score(&st, 2, 1, 4, 1050000ULL, 220, 1) == 0);
    /* If FV drops > 22% (subject moved blurry) and PDAF is low-info (cannot rescue), CDAF unmutes for fallback! */
    afc_phase_on_pdaf(&st, 2, 1070000ULL, 100, 1, 8, 0, 0, 2.5f, 0, 1, 720, 600, 0, 3290, 1, NULL);
    assert(afc_phase_filter_score(&st, 2, 0, 4, 1070000ULL, 220, 1) == 5);
    printf("  [PASS] plan_a_cooperation\n");
}

/* Rev 15: Render scene with global horizontal camera pan offset (bg_pan_x) to test whip panning! */
static void render_pan_scene(struct X2dTrackFrame *f, uint64_t ts_us,
                             float obj_x, float obj_y, int bg_pan_x, int noise_amp) {
    f->timestamp_us = ts_us;
    f->src_w = 640;
    f->src_h = 480;
    for (int y = 0; y < X2D_TRK_H; ++y) {
        for (int x = 0; x < X2D_TRK_W; ++x) {
            int wx = x - bg_pan_x;
            int bg_y = 95 + (int)(26.0f * sinf(wx * 0.14f) * cosf(y * 0.11f)) +
                       (((wx & 15) < 4) ? 20 : -10);
            int n = noise_amp ? ((int)(xorshift32() % (unsigned)(2 * noise_amp + 1)) - noise_amp) : 0;
            f->y[y * X2D_TRK_W + x]  = clamp_u8(bg_y + n);
            f->cb[y * X2D_TRK_W + x] = 108;
            f->cr[y * X2D_TRK_W + x] = 110;
        }
    }
    int hw = 10, hh = 9;
    int icx = (int)(obj_x + 0.5f), icy = (int)(obj_y + 0.5f);
    for (int dy = -hh; dy <= hh; ++dy) {
        int py = icy + dy;
        if (py < 0 || py >= X2D_TRK_H) continue;
        for (int dx = -hw; dx <= hw; ++dx) {
            int px = icx + dx;
            if (px < 0 || px >= X2D_TRK_W) continue;
            int pat = ((dx >= -2 && dx <= 2) ? 55 : 0) + ((dy < 0) ? 28 : -18) + (((dx + dy) & 4) ? 24 : -14);
            f->y[py * X2D_TRK_W + px]  = clamp_u8(140 + pat);
            f->cb[py * X2D_TRK_W + px] = 92;
            f->cr[py * X2D_TRK_W + px] = 196;
        }
    }
}

static void test_whip_horizontal_pan_and_60hz_lead(void) {
    struct X2dTracker trk;
    struct X2dTrackFrame f;
    float x = 50.0f, y = 60.0f;
    int bg_pan = 0;
    render_pan_scene(&f, 1000000ULL, x, y, bg_pan, 2);
    assert(afc_tracker_init(&trk, &f, (int32_t)(x * 10000 / 160), (int32_t)(y * 10000 / 120), 1250, 1500) == 1);

    /* Sudden horizontal whip pan: +18 px in 1 single frame (from zero initial velocity!) */
    x += 18.0f;
    bg_pan += 18;
    render_pan_scene(&f, 1016667ULL, x, y, bg_pan, 2);
    struct X2dTrackResult r = afc_tracker_update(&trk, &f);
    assert(r.state == X2D_TRK_LOCKED);
    assert(r.pan_dx >= 14 && r.pan_dx <= 22);
    assert(fabsf(r.raw_x - x) < 2.5f);

    /* Continue fast 60Hz pan (+4 px per 16.67ms frame = +8 px per 33ms):
     * verify locked tracking AND bounded predictive ROI lead pushes norm_x slightly ahead of raw_x! */
    int saw_lead = 0;
    for (int i = 2; i <= 14; ++i) {
        x += 4.0f;
        bg_pan += 4;
        render_pan_scene(&f, 1000000ULL + (uint64_t)i * 16667ULL, x, y, bg_pan, 2);
        r = afc_tracker_update(&trk, &f);
        assert(r.state == X2D_TRK_LOCKED);
        assert(fabsf(r.raw_x - x) < 3.0f);
        float out_x_px = (float)r.norm_x * ((float)X2D_TRK_W / 10000.0f);
        if (i >= 5 && out_x_px > r.raw_x + 1.0f) saw_lead = 1;
    }
    assert(saw_lead == 1);
    printf("  [PASS] whip_horizontal_pan_and_60hz_lead (instant +18px pan + 60Hz predictive ROI lead)\n");
}

static void test_dfd_shadow_calibration_and_prediction(void) {
    /* 1) Verify multi-scale blur sigma^2 increases monotonically with blur & is exposure-invariant */
    const int W = 1944, H = 1248;
    uint8_t *img_sharp = (uint8_t *)malloc((size_t)W * H);
    uint8_t *img_dark  = (uint8_t *)malloc((size_t)W * H);
    uint8_t *img_blur1 = (uint8_t *)malloc((size_t)W * H);
    uint8_t *img_blur2 = (uint8_t *)malloc((size_t)W * H);
    assert(img_sharp && img_dark && img_blur1 && img_blur2);

    for (int y = 0; y < H; ++y) {
        for (int x = 0; x < W; ++x) {
            uint8_t v = (((x / 24) + (y / 24)) & 1) ? 200u : 40u;
            img_sharp[y * W + x] = v;
            img_dark[y * W + x]  = (uint8_t)(v / 2);
        }
    }
    memcpy(img_blur1, img_sharp, (size_t)W * H);
    for (int y = 580; y < 670; ++y) {
        for (int x = 920; x < 1020; ++x) {
            int s = 0;
            for (int dy = -2; dy <= 2; ++dy)
                for (int dx = -2; dx <= 2; ++dx)
                    s += img_sharp[(y + dy) * W + (x + dx)];
            img_blur1[y * W + x] = (uint8_t)(s / 25);
        }
    }
    memcpy(img_blur2, img_blur1, (size_t)W * H);
    for (int y = 580; y < 670; ++y) {
        for (int x = 920; x < 1020; ++x) {
            int s = 0;
            for (int dy = -3; dy <= 3; ++dy)
                for (int dx = -3; dx <= 3; ++dx)
                    s += img_blur1[(y + dy) * W + (x + dx)];
            img_blur2[y * W + x] = (uint8_t)(s / 49);
        }
    }

    struct X2dRoiSharpness rs, rd, rb1, rb2;
    assert(afc_compute_roi_sharpness(img_sharp, W, W, H, 5000, 5000, 1000, 1000, 100000ULL, &rs));
    assert(afc_compute_roi_sharpness(img_dark,  W, W, H, 5000, 5000, 1000, 1000, 120000ULL, &rd));
    assert(afc_compute_roi_sharpness(img_blur1, W, W, H, 5000, 5000, 1000, 1000, 140000ULL, &rb1));
    assert(afc_compute_roi_sharpness(img_blur2, W, W, H, 5000, 5000, 1000, 1000, 160000ULL, &rb2));
    assert(rs.dfd_valid && rd.dfd_valid && rb1.dfd_valid && rb2.dfd_valid);
    assert(rb1.dfd_sigma2_milli > rs.dfd_sigma2_milli + 500u);
    assert(rb2.dfd_sigma2_milli > rb1.dfd_sigma2_milli + 1500u);
    int32_t exp_diff = (int32_t)rs.dfd_sigma2_milli - (int32_t)rd.dfd_sigma2_milli;
    if (exp_diff < 0) exp_diff = -exp_diff;
    assert(exp_diff < 350);

    free(img_sharp); free(img_dark); free(img_blur1); free(img_blur2);

    /* 2) Verify spf-adaptive analytical prior across all XCD lenses & online EMA convergence */
    double k_f25  = x2d_dfd_prior_k2_from_spf(4.70); /* XCD 25V/38V/55V/90V F2.5 */
    double k_135  = x2d_dfd_prior_k2_from_spf(5.30); /* XCD 135/2.8 */
    double k_75   = x2d_dfd_prior_k2_from_spf(6.32); /* XCD 75/3.4 */
    double k_28   = x2d_dfd_prior_k2_from_spf(7.52); /* XCD 28/4.0 */
    assert(k_f25 > k_135 && k_135 > k_75 && k_75 > k_28);
    assert(k_135 > 0.012 && k_135 < 0.015);
    assert(k_75  > 0.007 && k_75  < 0.010);
    assert(k_28  > 0.004 && k_28  < 0.007);

    struct X2dDfdState st;
    afc_dfd_init(&st);
    const double true_k2 = 0.016;
    const double spf = 5.30;
    const int32_t p_star = 1200;
    const int32_t positions[6] = { 1080, 1110, 1140, 1170, 1320, 1270 };
    uint64_t ts = 1000000ULL;
    for (int i = 0; i < 6; ++i) {
        ts += 40000ULL;
        int32_t p = positions[i];
        double dz_star = (double)(p - p_star) / spf;
        double sig2 = 0.4 + true_k2 * dz_star * dz_star;
        struct X2dRoiSharpness roi;
        memset(&roi, 0, sizeof(roi));
        roi.timestamp_us = ts - 5000ULL;
        roi.valid = 1;
        roi.high_res = 1;
        roi.dfd_valid = 1;
        roi.dfd_sigma2_milli = (uint32_t)(sig2 * 1000.0 + 0.5);
        roi.anisotropy_milli = 1050u;
        roi.frame_motion_milli = 10u;
        roi.mean_luma = 120u;
        afc_dfd_on_frame(&st, ts, p, 0, 3000, spf, p_star - p, 85u, 0, &roi);
    }
    assert(st.calib_samples >= 3);
    assert(x2d_dfd_fabs(st.kappa2_ema - true_k2) < 0.003);
    assert(st.pairs_total >= 4);
    assert(st.dir_ok == st.pairs_total);

    /* Verify hot-swap / zoom spf change (>12%) automatically resets prior & calibration! */
    struct X2dRoiSharpness roi_swap;
    memset(&roi_swap, 0, sizeof(roi_swap));
    roi_swap.timestamp_us = ts + 50000ULL; roi_swap.valid = 1; roi_swap.high_res = 1;
    roi_swap.dfd_valid = 1; roi_swap.dfd_sigma2_milli = 1000u; roi_swap.anisotropy_milli = 1050u;
    afc_dfd_on_frame(&st, ts + 55000ULL, 100, -2147483647, 2147483647, 7.52, 0, 80u, 0, &roi_swap);
    assert(st.calib_samples == 0);
    assert(x2d_dfd_fabs(st.kappa2_ema - k_28) < 0.0002);

    /* 3) Verify Phase 2 blind-PDAF DFD assist target (75% damped jump, consumed once) */
    struct X2dDfdState st2;
    afc_dfd_init(&st2);
    const double spf135 = 5.30;
    struct X2dRoiSharpness r1, r2;
    memset(&r1, 0, sizeof(r1)); memset(&r2, 0, sizeof(r2));
    r1.timestamp_us = 2000000ULL; r1.valid = 1; r1.high_res = 1; r1.dfd_valid = 1;
    r1.dfd_sigma2_milli = 6270u;  r1.anisotropy_milli = 1100u; r1.frame_motion_milli = 6u; r1.mean_luma = 110u;
    r2.timestamp_us = 2033000ULL; r2.valid = 1; r2.high_res = 1; r2.dfd_valid = 1;
    r2.dfd_sigma2_milli = 2180u;  r2.anisotropy_milli = 1100u; r2.frame_motion_milli = 6u; r2.mean_luma = 110u;
    afc_dfd_on_frame(&st2, 2005000ULL, 1499, -50, 2500, spf135, 0, 0u, 1, &r1);
    afc_dfd_on_frame(&st2, 2038000ULL, 1544, -50, 2500, spf135, 0, 0u, 1, &r2);
    int32_t assist_pk = 0;
    assert(afc_dfd_query_blind_pdaf_target(&st2, 2045000ULL, 1544, -50, 2500, spf135, &assist_pk) == 1);
    assert(assist_pk >= 1575 && assist_pk <= 1645);
    assert(afc_dfd_query_blind_pdaf_target(&st2, 2046000ULL, 1544, -50, 2500, spf135, &assist_pk) == 0);

    printf("  [PASS] dfd_on_camera_engine (priors=%.4f/%.4f/%.4f/%.4f, k2=%.4f, assistPk=%d)\n",
           k_f25, k_135, k_75, k_28, st.kappa2_ema, assist_pk);
}

static void test_multizone_weighted_pdaf(void) {
    /* 1) Verify 5-zone cluster geometry & edge clamping */
    struct AfcPdafRoi24 tiny = { 0, 0.49f, 0.49f, 0.02f, 0.02f, 0 };
    struct AfcPdafRoi24 c;
    struct AfcPdafRoi24 aux[X2D_MZ_AUX_COUNT];
    assert(afc_mz_build_cluster(&tiny, &c, aux) == 1);
    assert(c.w >= 0.079f && c.h >= 0.099f);
    for (int k = 0; k < X2D_MZ_AUX_COUNT; ++k) {
        assert(aux[k].x >= 0.009f && aux[k].x + aux[k].w <= 0.991f);
        assert(aux[k].y >= 0.009f && aux[k].y + aux[k].h <= 0.991f);
    }

    /* 2) Mode A: Center healthy + 3 agreeing aux + 1 distant background outlier -> outlier rejected! */
    struct AfcPdafMultiPeak84 mp;
    memset(&mp, 0, sizeof(mp));
    mp.frame_id = 100u;
    mp.items[0].conf = 80;  mp.items[0].peak_pos = 1008; /* agrees */
    mp.items[1].conf = 70;  mp.items[1].peak_pos = 1004; /* agrees */
    mp.items[2].conf = 60;  mp.items[2].peak_pos = 996;  /* agrees */
    mp.items[3].conf = 120; mp.items[3].peak_pos = 400;  /* high-conf background outlier! */
    struct X2dMzFusionResult r;
    afc_mz_fuse_peaks(1000, 950, 0, 3000, 6.32, 2u, 100, 0, &mp, 101u, &r);
    assert(r.weighted_used == 1 && r.relay_used == 0);
    assert(r.agreed_aux == 3u && r.rejected_outliers == 1u);
    assert(r.fused_peak >= 1000 && r.fused_peak <= 1004); /* Background 400 completely ignored! */

    /* 3) Mode B: Center blind (rlt=1, conf=10) -> 2 agreeing aux zones seamlessly relay focus! */
    memset(&mp, 0, sizeof(mp));
    mp.frame_id = 105u;
    mp.items[0].conf = 65; mp.items[0].peak_pos = 1210;
    mp.items[1].conf = 55; mp.items[1].peak_pos = 1220;
    mp.items[2].conf = 45; mp.items[2].peak_pos = 500; /* distant background */
    mp.items[3].conf = 10; mp.items[3].peak_pos = 900; /* low conf */
    afc_mz_fuse_peaks(1000, 1180, 0, 3000, 6.32, 1u, 10, 0, &mp, 106u, &r);
    assert(r.relay_used == 1 && r.agreed_aux == 2u);
    assert(r.fused_peak >= 1212 && r.fused_peak <= 1218);

    printf("  [PASS] multizone_weighted_pdaf (ModeA=%d outliers=%u, ModeB_relay=%d)\n",
           r.fused_peak, 1u, r.fused_peak);
}

static void test_anchor_drift_and_frozen_pdaf_guard(void) {
    struct AfcPhaseState s;
    memset(&s, 0, sizeof(s));
    struct X2dRoiSharpness roi;
    memset(&roi, 0, sizeof(roi));
    roi.valid = 1;
    roi.high_res = 1;
    roi.anisotropy_milli = 1050u;
    roi.mean_luma = 120u;

    /* 1) Establish sharp locked anchor at lens_pos = 226 */
    uint64_t t = 1000000ULL;
    roi.timestamp_us = t;
    roi.hf_lf_milli = 400u;
    roi.hflf_best_milli = 400u;
    roi.norm_sml_milli = 300u;
    afc_phase_on_pdaf(&s, 0, t, 0, 2u, 64, 0, 0, 0.0f, 0, 1, 1000ULL, 226, 0, 1000, 0, &roi);
    assert(s.locked_lens_pos_valid == 1 && s.locked_lens_pos == 226);

    /* 2) Minor 10% LiveView HF/LF noise while ISP cur_fv stays >= 92% must remain quiet (no twitch) */
    t += 33000ULL;
    roi.timestamp_us = t;
    roi.hf_lf_milli = 355u; /* 88.75% of 400 -> vetoed by isp_fv_sharp >= 92% */
    roi.hflf_best_milli = 355u;
    afc_phase_on_pdaf(&s, 0, t, -4, 2u, 64, 0, 0, 0.6f, 0, 1, 950ULL, 226, 0, 1000, 0, &roi);
    assert(afc_phase_contrast_drop_mild(&s, t) == 0);

    /* 3) Real 24% LiveView HF/LF drop (<78%) must NOT be masked by lagging ISP cur_fv */
    t += 33000ULL;
    roi.timestamp_us = t;
    roi.hf_lf_milli = 300u; /* 75% of 400 */
    roi.hflf_best_milli = 300u;
    afc_phase_on_pdaf(&s, 0, t, -9, 2u, 64, 0, 0, 1.4f, 0, 1, 950ULL, 226, 0, 1000, 0, &roi);
    assert(afc_phase_contrast_drop_mild(&s, t) == 1);

    /* 4) Rev 28: Simulate same-direction micro-step drift with high-confidence clean PDAF:
     *    - After 2 runs (8 steps from anchor, frozen_pdaf_moves=2 < 3), clean PDAF must NOT
     *      falsely arm a CDAF coarse sweep (Rev 28 CDAF firewall).
     *    - On the 3rd identical defocus/conf move (frozen_pdaf_moves >= 3 -> frozen_pdaf_walk),
     *      must disarm hot_tracking/z_pursuit, learn same-dir bias, and arm 1-shot CDAF rescue. */
    memset(&s, 0, sizeof(s));
    t = 2000000ULL;
    roi.timestamp_us = t;
    roi.hf_lf_milli = 400u; roi.hflf_best_milli = 400u; roi.norm_sml_milli = 300u;
    afc_phase_on_pdaf(&s, 0, t, 0, 2u, 64, 0, 0, 0.0f, 0, 1, 1000ULL, 226, 0, 1000, 0, &roi);
    /* Active run 1: 226 -> 222 (4 steps) */
    t += 20000ULL; roi.timestamp_us = t;
    afc_phase_on_pdaf(&s, 0, t, -4, 2u, 64, 0, 0, 1.4f, 0, 0, 990ULL, 226, 0, 1000, 0, &roi);
    s.last_run_promoted_pdaf = 1;
    s.last_direct_promo_us = t;
    s.last_direct_sign = -1;
    for (int f = 0; f < 3; ++f) {
        t += 16000ULL; roi.timestamp_us = t; roi.hf_lf_milli = 360u; roi.hflf_best_milli = 360u;
        afc_phase_on_pdaf(&s, 0, t, -4, 2u, 64, 0, 0, 1.4f, 0, 1, 960ULL, 222, 0, 1000, 0, &roi);
    }
    /* Active run 2: 222 -> 218 (4 steps, cumulative 8 steps from anchor 226, ROI down to 320 = 80%) */
    t += 20000ULL; roi.timestamp_us = t;
    afc_phase_on_pdaf(&s, 0, t, -4, 2u, 64, 0, 0, 1.4f, 0, 0, 950ULL, 222, 0, 1000, 0, &roi);
    s.last_run_promoted_pdaf = 1;
    s.last_direct_promo_us = t;
    s.last_direct_sign = -1;
    for (int f = 0; f < 3; ++f) {
        t += 16000ULL; roi.timestamp_us = t; roi.hf_lf_milli = 320u; roi.hflf_best_milli = 320u;
        afc_phase_on_pdaf(&s, 0, t, -4, 2u, 64, 0, 0, 1.4f, 0, 1, 930ULL, 218, 0, 1000, 0, &roi);
    }
    /* Rev 28: Clean PDAF after only 2 moves must NOT fire a CDAF coarse sweep yet */
    assert(s.cdaf_verify_needed == 0);
    /* Active run 3: 218 -> 214 (3rd identical defocus/conf move -> frozen_pdaf_walk triggers rescue) */
    t += 20000ULL; roi.timestamp_us = t;
    afc_phase_on_pdaf(&s, 0, t, -4, 2u, 64, 0, 0, 1.4f, 0, 0, 920ULL, 218, 0, 1000, 0, &roi);
    s.last_run_promoted_pdaf = 1;
    s.last_direct_promo_us = t;
    s.last_direct_sign = -1;
    for (int f = 0; f < 3; ++f) {
        t += 16000ULL; roi.timestamp_us = t; roi.hf_lf_milli = 290u; roi.hflf_best_milli = 290u;
        afc_phase_on_pdaf(&s, 0, t, -4, 2u, 64, 0, 0, 1.4f, 0, 1, 900ULL, 214, 0, 1000, 0, &roi);
    }
    assert(s.cdaf_verify_needed == 1);
    assert(s.pdaf_bias_sign == -1);
    assert(s.last_direct_promo_us == 0);
    assert(s.z_vel_streak == 0u);
    printf("  [PASS] anchor_drift_and_frozen_pdaf_guard (bias_sign=%d, cdaf_rescue=%d)\n",
           s.pdaf_bias_sign, s.cdaf_verify_needed);
}

static void test_response_mode_redesign(void) {
    /* 1) Core AF focus-drive tuning MUST be identical across Fast(0), Medium(1), Steady(2) */
    struct AfcPhaseTuning p0 = afc_phase_tuning(0);
    struct AfcPhaseTuning p1 = afc_phase_tuning(1);
    struct AfcPhaseTuning p2 = afc_phase_tuning(2);
    assert(memcmp(&p0, &p1, sizeof(p0)) == 0);
    assert(memcmp(&p1, &p2, sizeof(p1)) == 0);
    assert(afc_settle_frames_for_mode(0) == 5u);
    assert(afc_settle_frames_for_mode(1) == 5u);
    assert(afc_settle_frames_for_mode(2) == 5u);
    assert(afc_ae_target_shu_idx(0, 1, 0, 0) == afc_ae_target_shu_idx(1, 1, 0, 0));
    assert(afc_ae_target_shu_idx(1, 1, 0, 0) == afc_ae_target_shu_idx(2, 1, 0, 0));

    /* 2) 3D-Tracking tuning MUST clearly differentiate Fast vs Medium vs Steady */
    struct AfcTrackTuning t0 = afc_tracker_tuning(0);
    struct AfcTrackTuning t1 = afc_tracker_tuning(1);
    struct AfcTrackTuning t2 = afc_tracker_tuning(2);
    assert(t0.base_radius > t1.base_radius && t1.base_radius > t2.base_radius);
    assert(t0.smooth_min > t1.smooth_min && t1.smooth_min > t2.smooth_min);
    assert(t0.deadband_norm < t1.deadband_norm && t1.deadband_norm < t2.deadband_norm);
    assert(t0.coast_max_frames < t1.coast_max_frames && t1.coast_max_frames < t2.coast_max_frames);
    assert(t0.high_score < t1.high_score && t1.high_score < t2.high_score);

    /* 3) YOLO Subject Detection confidence & anti-hijack gating across 3 modes */
    struct X2dSubjTuning s0 = x2d_subj_tuning(0);
    struct X2dSubjTuning s1 = x2d_subj_tuning(1);
    struct X2dSubjTuning s2 = x2d_subj_tuning(2);
    assert(s0.det_conf_milli < s1.det_conf_milli && s1.det_conf_milli < s2.det_conf_milli);
    assert(s0.af_acquire_conf < s1.af_acquire_conf && s1.af_acquire_conf < s2.af_acquire_conf);
    assert(s0.confirm_frames < s1.confirm_frames && s1.confirm_frames < s2.confirm_frames);

    /* Low-confidence 0.30 false positive must NEVER hijack AF in ANY mode */
    struct X2dSubjectDet low_fp = {3000, 3000, 6000, 6000, 4500, 4080, 300, 16, X2D_SUBJ_CAT_PET};
    for (int m = 0; m <= 2; ++m) {
        struct X2dSubjMultiTracker mt;
        memset(&mt, 0, sizeof(mt));
        x2d_subj_tracker_reset(&mt);
        x2d_subj_tracker_set_mode(&mt, m);
        for (int f = 0; f < 5; ++f) {
            x2d_subj_tracker_update(&mt, &low_fp, 1, X2D_SUBJ_MASK_PET);
        }
        struct X2dSubjectBox prim;
        assert(x2d_subj_tracker_pick_primary(&mt, 4500, 4500, &prim) == 0);
    }

    /* 0.48 normal pet: Fast confirms in 2 frames & acquires AF; Medium & Steady reject */
    struct X2dSubjectDet mid_pet = {3000, 3000, 6000, 6000, 4500, 4080, 480, 16, X2D_SUBJ_CAT_PET};
    struct X2dSubjMultiTracker mt_fast, mt_med, mt_steady;
    struct X2dSubjectBox prim;
    memset(&mt_fast, 0, sizeof(mt_fast)); x2d_subj_tracker_reset(&mt_fast); x2d_subj_tracker_set_mode(&mt_fast, 0);
    memset(&mt_med, 0, sizeof(mt_med));   x2d_subj_tracker_reset(&mt_med);  x2d_subj_tracker_set_mode(&mt_med, 1);
    memset(&mt_steady, 0, sizeof(mt_steady)); x2d_subj_tracker_reset(&mt_steady); x2d_subj_tracker_set_mode(&mt_steady, 2);
    x2d_subj_tracker_update(&mt_fast, &mid_pet, 1, X2D_SUBJ_MASK_PET);
    assert(x2d_subj_tracker_pick_primary(&mt_fast, 4500, 4500, &prim) == 0); /* frame 1: unconfirmed */
    x2d_subj_tracker_update(&mt_fast, &mid_pet, 1, X2D_SUBJ_MASK_PET);
    assert(x2d_subj_tracker_pick_primary(&mt_fast, 4500, 4500, &prim) == 1); /* frame 2: confirmed in Fast */
    for (int f = 0; f < 5; ++f) {
        x2d_subj_tracker_update(&mt_med, &mid_pet, 1, X2D_SUBJ_MASK_PET);
        x2d_subj_tracker_update(&mt_steady, &mid_pet, 1, X2D_SUBJ_MASK_PET);
    }
    assert(x2d_subj_tracker_pick_primary(&mt_med, 4500, 4500, &prim) == 0);
    assert(x2d_subj_tracker_pick_primary(&mt_steady, 4500, 4500, &prim) == 0);

    /* 0.70 normal pet: instant-confirms frame 1 in Medium, requires 4 frames in Steady */
    struct X2dSubjectDet hi_pet = {3000, 3000, 6000, 6000, 4500, 4080, 700, 16, X2D_SUBJ_CAT_PET};
    x2d_subj_tracker_reset(&mt_med);
    x2d_subj_tracker_reset(&mt_steady);
    x2d_subj_tracker_update(&mt_med, &hi_pet, 1, X2D_SUBJ_MASK_PET);
    assert(x2d_subj_tracker_pick_primary(&mt_med, 4500, 4500, &prim) == 1);
    for (int f = 0; f < 3; ++f) {
        x2d_subj_tracker_update(&mt_steady, &hi_pet, 1, X2D_SUBJ_MASK_PET);
        assert(x2d_subj_tracker_pick_primary(&mt_steady, 4500, 4500, &prim) == 0);
    }
    x2d_subj_tracker_update(&mt_steady, &hi_pet, 1, X2D_SUBJ_MASK_PET);
    assert(x2d_subj_tracker_pick_primary(&mt_steady, 4500, 4500, &prim) == 1);

    /* Target-switching stickiness: Steady holds existing primary even when distractor is closer */
    struct X2dSubjectDet two[2] = {
        {1000, 3000, 3000, 6000, 2000, 4080, 820, 16, X2D_SUBJ_CAT_PET}, /* dist to (5000,4080) = 3000 */
        {6500, 3000, 8500, 6000, 7500, 4080, 820, 16, X2D_SUBJ_CAT_PET}  /* dist to (5000,4080) = 2500 */
    };
    x2d_subj_tracker_reset(&mt_fast);
    x2d_subj_tracker_reset(&mt_steady);
    x2d_subj_tracker_update(&mt_fast, &two[0], 1, X2D_SUBJ_MASK_PET);
    x2d_subj_tracker_update(&mt_steady, &two[0], 1, X2D_SUBJ_MASK_PET);
    assert(x2d_subj_tracker_pick_primary(&mt_fast, 5000, 4080, &prim) == 1);
    uint32_t fast_orig = prim.track_id;
    mt_fast.last_primary_id = fast_orig;
    assert(x2d_subj_tracker_pick_primary(&mt_steady, 5000, 4080, &prim) == 1);
    uint32_t steady_orig = prim.track_id;
    mt_steady.last_primary_id = steady_orig;
    x2d_subj_tracker_update(&mt_fast, two, 2, X2D_SUBJ_MASK_PET);
    x2d_subj_tracker_update(&mt_steady, two, 2, X2D_SUBJ_MASK_PET);
    assert(x2d_subj_tracker_pick_primary(&mt_fast, 5000, 4080, &prim) == 1);
    assert(prim.track_id != fast_orig); /* Fast switches to closer distractor (3000*0.85=2550 > 2500) */
    assert(x2d_subj_tracker_pick_primary(&mt_steady, 5000, 4080, &prim) == 1);
    assert(prim.track_id == steady_orig); /* Steady stays sticky on original (3000*0.40=1200 < 2500) */
    printf("  [PASS] response_mode_redesign (AF unified; 3D-Track & YOLO conf/hysteresis differentiated)\n");
}

static void test_rev22_no_defocus_backtrack(void) {
    /* 1. Cold-start Frame-1 direct promotion (StateAfSingle initial acquisition):
     *    Even on frame 1 with crisp SNR (conf=212, defocus=-4) OR near-focus moderate SNR
     *    (conf=13, defocus=+8), filter_peak_conf must promote to direct_thr immediately
     *    instead of falling through to stock +/-157-step safe_range_start_pos CDAF scan! */
    struct AfcPhaseState st;
    memset(&st, 0, sizeof(st));
    uint64_t t0 = 5000000ULL;
    afc_phase_on_pdaf(&st, 1, t0, -4, 2u, 212, 0, 0, 0.63f, 0, 0, 18000ULL, 867, 0, 3500, 0, NULL);
    int32_t pk1 = 863;
    uint8_t c1 = afc_phase_filter_peak_conf(&st, 1, &pk1, 867, 0, 3500, 80u, 110u, 110u, 110u, 100u,
                                            2u, 212, 0, 0, -4, 0, 6.32, t0);
    assert(c1 >= 110u);
    assert(pk1 == 863);

    /* Near-focus rlt=2 conf=13 (defocus=+8, fdelta=1.27): must promote on frame 1, not CDAF-backtrack */
    memset(&st, 0, sizeof(st));
    afc_phase_on_pdaf(&st, 1, t0, 8, 2u, 13, 0, 0, 1.27f, 0, 0, 12000ULL, 854, 0, 3500, 0, NULL);
    int32_t pk2 = 862;
    uint8_t c2 = afc_phase_filter_peak_conf(&st, 1, &pk2, 854, 0, 3500, 75u, 110u, 110u, 110u, 100u,
                                            2u, 13, 0, 0, 8, 0, 6.32, t0);
    assert(c2 >= 110u);
    assert(pk2 == 862);

    /* 2. Panning / moving scene raw ISP FV drop (28254 -> 2273) while PDAF confirms in-focus:
     *    Must NOT set cdaf_verify_needed, must re-anchor locked_fv, and must keep CDAF (alg=0) muted! */
    memset(&st, 0, sizeof(st));
    st.prev_haf_idle = 1;
    afc_phase_on_pdaf(&st, 1, t0, 2, 2u, 55, 0, 0, 0.32f, 0, 1, 28254ULL, 890, 0, 3500, 0, NULL);
    assert(st.locked_fv == 28254ULL);
    /* Start active run and move 15 steps while panning (Rev 28 TRACE C: real pan = imu_level >= 2) */
    st.last_imu_level = 2;
    afc_phase_on_pdaf(&st, 1, t0 + 17000ULL, -15, 2u, 48, 0, 0, 2.37f, 1, 0, 28254ULL, 890, 0, 3500, 0, NULL);
    int32_t pk3 = 875;
    uint8_t c3 = afc_phase_filter_peak_conf(&st, 1, &pk3, 890, 0, 3500, 75u, 110u, 110u, 110u, 100u,
                                            2u, 48, 0, 0, -15, 0, 6.32, t0 + 17000ULL);
    assert(c3 >= 110u);
    /* 3 settled idle frames on smoother target texture (cur_fv=2273) while PDAF confirms in-focus (def=-3) */
    for (int i = 1; i <= 3; ++i) {
        afc_phase_on_pdaf(&st, 1, t0 + (uint64_t)(17000 + i * 17000), -3, 2u, 48, 0, 0, 0.47f,
                          1, 1, 2273ULL, 875, 0, 3500, 0, NULL);
    }
    assert(st.cdaf_verify_needed == 0);
    assert(st.locked_fv == 2273ULL);
    /* Even if a sudden FV drop happens on a fresh frame while PDAF confirms in-focus, alg=0 stays muted */
    st.locked_fv = 28254ULL;
    int cdaf_sc = afc_phase_filter_score(&st, 1, 0, 8, t0 + 68000ULL, 300u, 0);
    assert(cdaf_sc == 0);

    /* 3. Inter-session >350 ms gap resets stale locked_fv / cdaf_verify_needed / bias */
    st.cdaf_verify_needed = 1;
    st.cdaf_verify_set_us = t0 + 68000ULL;
    st.pdaf_bias_sign = -1;
    st.pdaf_bias_until_us = t0 + 2068000ULL;
    afc_phase_on_pdaf(&st, 1, t0 + 500000ULL, -4, 2u, 180, 0, 0, 0.63f, 0, 0, 9000ULL, 875, 0, 3500, 0, NULL);
    assert(st.cdaf_verify_needed == 0);
    assert(st.pdaf_bias_sign == 0);
    assert(st.locked_fv == 0ULL);
    printf("  [PASS] rev22_no_defocus_backtrack (frame1_promo=ok, pan_fv_drop_cdaf=0, session_reset=ok)\n");
}

static void test_rev23_unified_architecture(void) {
    /* 1. Dynamic Settle (1 frame in ACQUIRE/PURSUIT, 5 frames in LOCKED, AF-S untouched) */
    assert(afc_settle_frames_for_state(1, 1) == 1);
    assert(afc_settle_frames_for_state(1, 0) == 5);
    assert(afc_settle_result_for_state(1, 0, 1, 1, 6000, 1, 1) == 0); /* 1-frame fast settle */
    assert(afc_settle_result_for_state(1, 0, 1, 1, 6000, 1, 0) == 1); /* LOCKED holds at 1 frame */
    assert(afc_settle_result_for_state(1, 0, 1, 5, 6000, 1, 0) == 0); /* LOCKED settles at 5 frames */
    assert(afc_settle_result_for_state(1, 0, 0, 10, 6000, 1, 1) == 1); /* AF-S untouched */

    /* 2. 3D-Tracking Defocus Template Freeze (bit-exact adapt_y preservation when frozen) */
    struct X2dTracker trk;
    struct X2dTrackFrame f1, f2;
    render_scene(&f1, 1000000ULL, 80.0f, 60.0f, 20, 18, 1, 0, 0, 0, 3);
    assert(afc_tracker_init(&trk, &f1, 5000, 5000, 1250, 1500) == 1);
    render_scene(&f2, 1017000ULL, 80.0f, 60.0f, 20, 18, 1, 0, 1, 0, 3);
    float saved_tpl[X2D_TRK_MAX_PATCH];
    memcpy(saved_tpl, trk.adapt_y, sizeof(saved_tpl));
    afc_tracker_set_defocus_freeze(&trk, 1);
    struct X2dTrackResult r_frozen = afc_tracker_update(&trk, &f2);
    assert(r_frozen.state == X2D_TRK_LOCKED);
    assert(memcmp(saved_tpl, trk.adapt_y, sizeof(saved_tpl)) == 0);
    afc_tracker_set_defocus_freeze(&trk, 0);
    f2.timestamp_us = 1034000ULL;
    struct X2dTrackResult r_live = afc_tracker_update(&trk, &f2);
    assert(r_live.state == X2D_TRK_LOCKED);
    assert(memcmp(saved_tpl, trk.adapt_y, sizeof(saved_tpl)) != 0);

    /* 3. XY->Z Target Switch Reset + 5-State Machine + Adaptive Single-ROI Breathing */
    struct AfcPhaseState st;
    memset(&st, 0, sizeof(st));
    uint64_t t0 = 5000000ULL;
    st.locked_fv = 25000ULL;
    st.pdaf_bias_sign = 1;
    st.pdaf_bias_until_us = t0 + 1000000ULL;
    st.cdaf_verify_needed = 1;
    st.cdaf_verify_set_us = t0;
    struct X2dAfXyState xy;
    memset(&xy, 0, sizeof(xy));
    xy.ts_us = t0;
    xy.target_switch_us = t0;
    xy.box_scale_rate_milli = 0;
    afc_phase_on_xy_state(&st, &xy, t0);
    assert(st.target_switch_resets == 1u);
    assert(st.locked_fv == 0ULL && st.pdaf_bias_sign == 0 && st.cdaf_verify_needed == 0);
    assert(st.af_state == X2D_AF_STATE_ACQUIRE);

    struct X2dAfZState zs;
    afc_phase_build_z_state(&st, 500u, t0, 1, &zs);
    assert(zs.settle_fast == 1u);

    /* After switch window (>300ms), settled clean in-focus frame transitions to LOCKED */
    st.had_active_run = 1;
    afc_phase_on_pdaf(&st, 1, t0 + 400000ULL, 1, 2u, 60, 0, 0, 0.2f, 0, 1, 20000ULL, 900, 0, 3500, 0, NULL);
    assert(st.af_state == X2D_AF_STATE_LOCKED);
    afc_phase_build_z_state(&st, 400u, t0 + 400000ULL, 1, &zs);
    assert(zs.settle_fast == 0u && zs.defocus_freeze_tpl == 0u);

    /* Adaptive Single-ROI Breathing (Rev 26): 4 stationary low-conf frames expand, 2 clean frames contract */
    afc_phase_on_pdaf(&st, 1, t0 + 417000ULL, 0, 1u, 5, 0, 0, 0.0f, 0, 1, 20000ULL, 900, 0, 3500, 0, NULL);
    afc_phase_on_pdaf(&st, 1, t0 + 434000ULL, 0, 1u, 5, 0, 0, 0.0f, 0, 1, 20000ULL, 900, 0, 3500, 0, NULL);
    afc_phase_on_pdaf(&st, 1, t0 + 451000ULL, 0, 1u, 5, 0, 0, 0.0f, 0, 1, 20000ULL, 900, 0, 3500, 0, NULL);
    assert(st.roi_breathing_expanded == 0 && st.af_state == X2D_AF_STATE_RESCUE);
    afc_phase_build_z_state(&st, 400u, t0 + 451000ULL, 1, &zs);
    assert(zs.defocus_freeze_tpl == 0u); /* Rev 26: stationary low-conf at focus does NOT over-freeze template */
    afc_phase_on_pdaf(&st, 1, t0 + 468000ULL, 0, 1u, 5, 0, 0, 0.0f, 0, 1, 20000ULL, 900, 0, 3500, 0, NULL);
    assert(st.roi_breathing_expanded == 1);
    st.cdaf_verify_needed = 1; st.cdaf_verify_set_us = t0 + 468000ULL;
    afc_phase_build_z_state(&st, 400u, t0 + 468000ULL, 1, &zs);
    assert(zs.defocus_freeze_tpl == 1u); /* Active CDAF rescue sweep freezes template */
    st.cdaf_verify_needed = 0;
    afc_phase_on_pdaf(&st, 1, t0 + 485000ULL, 2, 2u, 60, 0, 0, 0.3f, 0, 1, 20000ULL, 900, 0, 3500, 0, NULL);
    assert(st.roi_breathing_expanded == 1);
    afc_phase_on_pdaf(&st, 1, t0 + 502000ULL, 2, 2u, 60, 0, 0, 0.3f, 0, 1, 20000ULL, 900, 0, 3500, 0, NULL);
    assert(st.roi_breathing_expanded == 0);

    /* 4. XCD STM 48ms In-Flight Lag Guard */
    st.pdaf_osc_count = 0;
    st.pdaf_trust = 75;
    st.cdaf_verify_needed = 0;
    st.retarget_count_in_run = 0;
    st.last_retarget_us = 0;
    st.last_cmd_target_pos = 1100;
    st.last_cmd_ts_us = t0 + 500000ULL;
    st.last_direct_sign = 1;
    int32_t new_pk = 0;
    /* At +20ms (<48ms), stale frame says target=1020 (pulling back short of 1100) -> guarded! */
    int rt_guard = afc_phase_in_flight_retarget(&st, 1, 1u, 1100, 960, 0, 3500,
                                                60, 2u, 80, 0, 0, 6.0, t0 + 520000ULL, &new_pk);
    assert(rt_guard == 0 && st.inflight_lag_guarded == 1u);
    /* Forward extension (cur=1020, defocus=+140 -> target=1160 > 1100) is still allowed! */
    int rt_fwd = afc_phase_in_flight_retarget(&st, 1, 1u, 1100, 1020, 0, 3500,
                                              140, 2u, 80, 0, 0, 6.0, t0 + 520000ULL, &new_pk);
    assert(rt_fwd == 1 && new_pk == 1160);

    printf("  [PASS] rev23_unified_architecture (settle=1/5, tpl_freeze=ok, 5state=ok, roi_breath=ok, stm_lag_guard=ok)\n");
}

static void test_rev24_anti_drift_and_steady_pan(void) {
    /* 1. Twin-target / distractor anti-teleport across ALL 3 modes (Fast/Medium/Steady) */
    for (int mode = 0; mode <= 2; ++mode) {
        struct X2dTracker trk;
        struct X2dTrackFrame f;
        render_scene(&f, 1000000ULL, 70.0f, 60.0f, 20, 18, 1, 0, 0, 0, 3);
        assert(afc_tracker_init(&trk, &f, (int32_t)(70.0f * 10000 / 160), (int32_t)(60.0f * 10000 / 120), 1250, 1500) == 1);
        afc_tracker_set_mode(&trk, mode);
        for (int i = 1; i <= 10; ++i) {
            render_scene(&f, 1000000ULL + (uint64_t)i * 16667ULL, 70.0f, 60.0f, 20, 18, 1, 0, 0, 0, 3);
            for (int r = 48; r <= 72; ++r) {
                for (int c = 58; c <= 82; ++c) {
                    int dc = c + 16;
                    if (dc < X2D_TRK_W) {
                        f.y[r * X2D_TRK_W + dc] = f.y[r * X2D_TRK_W + c];
                        f.cb[r * X2D_TRK_W + dc] = f.cb[r * X2D_TRK_W + c];
                        f.cr[r * X2D_TRK_W + dc] = f.cr[r * X2D_TRK_W + c];
                    }
                }
            }
            struct X2dTrackResult res = afc_tracker_update(&trk, &f);
            assert(res.state == X2D_TRK_LOCKED);
            assert(fabsf(res.raw_x - 70.0f) < 2.5f && fabsf(res.raw_y - 60.0f) < 2.5f);
        }
    }

    /* 2. Steady mode (mode == 2) MUST smoothly track a moving subject without freezing */
    struct X2dTracker st;
    struct X2dTrackFrame fm;
    float sx = 40.0f, sy = 55.0f;
    render_scene(&fm, 2000000ULL, sx, sy, 20, 18, 1, 0, 0, 0, 3);
    assert(afc_tracker_init(&st, &fm, (int32_t)(sx * 10000 / 160), (int32_t)(sy * 10000 / 120), 1250, 1500) == 1);
    afc_tracker_set_mode(&st, 2);
    for (int i = 1; i <= 20; ++i) {
        sx += 3.2f;
        sy += 1.2f;
        render_scene(&fm, 2000000ULL + (uint64_t)i * 16667ULL, sx, sy, 20, 18, 1, 0, 0, 0, 3);
        struct X2dTrackResult r = afc_tracker_update(&st, &fm);
        assert(r.state == X2D_TRK_LOCKED);
        double err = hypot((double)r.raw_x - (double)sx, (double)r.raw_y - (double)sy);
        assert(err < 4.0);
    }
    assert(st.cx > 95.0f);
    printf("  [PASS] rev24_anti_drift_and_steady_pan (3mode_twin_distractor=locked, steady_motion_follow=ok)\n");
}

static void test_rev25_sparse_pdaf_handoff_silent_hold(void) {
    struct AfcPhaseState st;
    memset(&st, 0, sizeof(st));
    st.pdaf_trust = 70;
    st.pdaf_trust_initialized = 1;
    uint64_t t0 = 8000000ULL;

    /* 1. Brief 1-2 frame sparse-PDAF handoff dip (rlt=1, raw_conf=0) during pan holds cur_lens_pos */
    st.low_conf_streak = 2u;
    int32_t pk = 1200;
    uint8_t c1 = afc_phase_filter_peak_conf(&st, 1, &pk, 900, 0, 3500, 40u, 110u, 110u, 110u, 100u,
                                            1u, 0, 0, 0, 0, 0, 6.0, t0);
    assert(c1 >= 110u && pk == 900);

    /* 2. Rev 28: 6-frame dip is still silently held; persistent >=8-frame blindness falls back to CDAF */
    st.low_conf_streak = 6u;
    st.last_xy_pan_active = 0;
    st.last_pan_us = 0;
    st.motion_blur_score = 0u;
    pk = 1200;
    uint8_t c2_hold = afc_phase_filter_peak_conf(&st, 1, &pk, 900, 0, 3500, 40u, 110u, 110u, 110u, 100u,
                                                 1u, 0, 0, 0, 0, 0, 6.0, t0 + 17000ULL);
    assert(c2_hold >= 110u && pk == 900);
    st.low_conf_streak = 8u;
    pk = 1200;
    uint8_t c2 = afc_phase_filter_peak_conf(&st, 1, &pk, 900, 0, 3500, 40u, 110u, 110u, 110u, 100u,
                                            1u, 0, 0, 0, 0, 0, 6.0, t0 + 34000ULL);
    assert(c2 == 40u);

    /* 3. Frame 1 of a 2-frame medium-defocus confirmation holds cur_lens_pos instead of CDAF sweep */
    st.low_conf_streak = 0u;
    st.pdaf_ready_streak = 1u;
    st.peak_streak = 0u;
    pk = 980;
    uint8_t c3 = afc_phase_filter_peak_conf(&st, 1, &pk, 900, 0, 3500, 60u, 110u, 110u, 110u, 100u,
                                            2u, 22, 0, 0, 80, 0, 6.0, t0 + 34000ULL);
    assert(c3 >= 110u && pk == 900);
    printf("  [PASS] rev25_sparse_pdaf_handoff_silent_hold (handoff_hold=ok, 4frame_blind_cdaf=ok, frame1_hold=ok)\n");
}

static void test_rev26_lowlight_pan_bg_lockon(void) {
    struct AfcPhaseState st;
    memset(&st, 0, sizeof(st));
    st.pdaf_trust = 85;
    st.pdaf_trust_initialized = 1;
    st.locked_lens_pos = 1800;
    st.locked_lens_pos_valid = 1;
    st.had_active_run = 1;
    uint64_t t0 = 9000000ULL;

    /* 1. Pan-tail bridges shake turnaround zero-crossing (pan_active=0 100ms after pan) */
    struct X2dAfXyState xy;
    memset(&xy, 0, sizeof(xy));
    xy.ts_us = t0;
    xy.pan_active = 1u;
    afc_phase_on_xy_state(&st, &xy, t0);
    xy.ts_us = t0 + 100000ULL;
    xy.pan_active = 0u;
    afc_phase_on_xy_state(&st, &xy, t0 + 100000ULL);
    assert(afc_phase_pan_recent(&st, t0 + 100000ULL) == 1);

    /* 2. Low-light shake turnaround with low_conf_streak=8 holds cur_lens_pos (no CDAF sweep!) */
    st.low_conf_streak = 8u;
    int32_t pk = 600;
    uint8_t c_hold = afc_phase_filter_peak_conf(&st, 1, &pk, 1800, 0, 3500, 30u, 110u, 110u, 110u, 100u,
                                                1u, 0, 0, 0, 0, 0, 6.0, t0 + 100000ULL);
    assert(c_hold >= 110u && pk == 1800);

    /* 3. Sudden 1-4 frame distant-background jump during pan is suppressed (0 motor steps!), then
     *    confirms cleanly on Frame 5 when user genuinely holds on the distant background! */
    st.low_conf_streak = 0u;
    st.pdaf_ready_streak = 5u;
    for (int f = 1; f <= 4; ++f) {
        pk = 1200; /* -600 steps = -100 F-deltas toward distant background */
        uint8_t cf = afc_phase_filter_peak_conf(&st, 1, &pk, 1800, 0, 3500, 70u, 110u, 110u, 110u, 100u,
                                                2u, 85, 0, 0, -600, 0, 6.0, t0 + 100000ULL + (uint64_t)f * 17000ULL);
        assert(cf >= 110u && pk == 1800);
    }
    assert(st.pdaf_bg_jump_suppressed >= 4u);
    pk = 1200;
    uint8_t c5 = afc_phase_filter_peak_conf(&st, 1, &pk, 1800, 0, 3500, 70u, 110u, 110u, 110u, 100u,
                                            2u, 85, 0, 0, -600, 0, 6.0, t0 + 185000ULL);
    assert(c5 >= 110u && pk < 1800); /* Deliberate 5-frame hold confirms transition! */

    /* 4. ROI Breathing stays compact during pan on a locked foreground subject */
    st.roi_breathing_expanded = 1;
    afc_phase_on_pdaf(&st, 1, t0 + 202000ULL, 0, 1u, 5, 0, 0, 0.0f, 1, 1, 3000ULL, 1800, 0, 3500, 1, NULL);
    assert(st.roi_breathing_expanded == 0);
    printf("  [PASS] rev26_lowlight_pan_bg_lockon (pan_tail=ok, bg_jump_5f_lockon=ok, compact_roi=ok)\n");
}

static void test_rev27_bus_roi_continuous_servo_smart_lockon_trace(void) {
    /* 1. Zero-Latency Bus-Direct PDAF ROI with bounded 1-frame velocity feedforward */
    uint64_t t0 = 12000000ULL;
    struct X2dAfXyState xy;
    memset(&xy, 0, sizeof(xy));
    xy.ts_us = t0;
    xy.roi_norm_x = 6500;
    xy.roi_norm_y = 5500;
    xy.track_vel_x_milli = 6000; /* +6.0 px / 33.3ms on 160-wide */
    xy.track_vel_y_milli = -3000;/* -3.0 px / 33.3ms on 120-high */
    xy.track_state = X2D_TRK_LOCKED;
    xy.roi_valid = 1u;

    float ox = 0.0f, oy = 0.0f, ow = 0.0f, oh = 0.0f;
    int lead = 0;
    /* Stock stale ROI at (0.20, 0.20) is overridden directly to bus (0.65, 0.55) + velocity lead! */
    int used = afc_phase_compute_direct_pdaf_roi(0.16f, 0.15f, 0.08f, 0.10f,
                                                 &xy, t0 + 10000ULL, 0, 0,
                                                 &ox, &oy, &ow, &oh, &lead);
    assert(used == 1 && lead == 1);
    float cx = ox + ow * 0.5f;
    float cy = oy + oh * 0.5f;
    assert(cx > 0.665f && cx < 0.700f); /* 0.65 + lead (~+0.03) */
    assert(cy < 0.540f && cy > 0.505f); /* 0.55 + lead (~-0.02) */
    assert(fabsf(ow - 0.08f) < 1e-4f && fabsf(oh - 0.10f) < 1e-4f);

    /* Face AF active OR stale bus (>80ms) OR roi_valid=0 falls back cleanly to stock ROI */
    int used_face = afc_phase_compute_direct_pdaf_roi(0.16f, 0.15f, 0.08f, 0.10f,
                                                      &xy, t0 + 10000ULL, 0, 1,
                                                      &ox, &oy, &ow, &oh, &lead);
    assert(used_face == 0 && lead == 0 && fabsf((ox + ow * 0.5f) - 0.20f) < 1e-4f);
    int used_stale = afc_phase_compute_direct_pdaf_roi(0.16f, 0.15f, 0.08f, 0.10f,
                                                       &xy, t0 + 100000ULL, 1, 0,
                                                       &ox, &oy, &ow, &oh, &lead);
    assert(used_stale == 0 && fabsf(ow - 0.13f) < 1e-4f && fabsf(oh - 0.15f) < 1e-4f);

    /* Stationary locked target: overrides center, ZERO velocity lead */
    xy.track_vel_x_milli = 300; xy.track_vel_y_milli = -200;
    int used_still = afc_phase_compute_direct_pdaf_roi(0.16f, 0.15f, 0.08f, 0.10f,
                                                       &xy, t0 + 5000ULL, 0, 0,
                                                       &ox, &oy, &ow, &oh, &lead);
    assert(used_still == 1 && lead == 0 && fabsf((ox + ow * 0.5f) - 0.65f) < 1e-4f);

    /* 2. Rev 28: Continuous 60Hz In-Flight Servo in PURSUIT state (16ms gap, cap=16) */
    struct AfcPhaseState st;
    memset(&st, 0, sizeof(st));
    st.pdaf_trust = 85;
    st.pdaf_trust_initialized = 1;
    st.af_state = X2D_AF_STATE_PURSUIT;
    st.last_direct_sign = 1;
    int32_t old_pk = 1000, new_pk = 0;
    uint64_t ts = t0;
    /* Near landing (cur=994, rem=6 steps = 1.0 fd <= 1.5), same-direction advance +9 steps (1.5 fd):
     * Rev 26 rejected (min_fd=2.2 + rem<=1.5 wall); Rev 27+28 glides smoothly! */
    assert(afc_phase_in_flight_retarget(&st, 1, 1u, old_pk, 994, 0, 3500,
                                        15, 2u, 40, 0, 0, 6.0, ts, &new_pk) == 1);
    assert(new_pk == 1009 && st.retarget_count_in_run == 1u);
    /* Rate-limited at 12ms (<16ms), allowed at 16ms */
    assert(afc_phase_in_flight_retarget(&st, 1, 1u, new_pk, 1002, 0, 3500,
                                        16, 2u, 40, 0, 0, 6.0, ts + 12000ULL, &new_pk) == 0);
    /* Run retargets #2..#16 continuously at 16ms (60Hz) spacing without braking! */
    int32_t cur_pk = new_pk;
    ts += 16000ULL;
    for (int k = 2; k <= 16; ++k) {
        int ok = afc_phase_in_flight_retarget(&st, 1, 1u, cur_pk, cur_pk - 5, 0, 3500,
                                              15, 2u, 40, 0, 0, 6.0, ts, &new_pk);
        assert(ok == 1 && new_pk == cur_pk + 10);
        cur_pk = new_pk;
        ts += 16000ULL;
    }
    assert(st.retarget_count_in_run == 16u);
    /* 17th retarget capped cleanly */
    assert(afc_phase_in_flight_retarget(&st, 1, 1u, cur_pk, cur_pk - 5, 0, 3500,
                                        15, 2u, 40, 0, 0, 6.0, ts, &new_pk) == 0);

    /* Non-pursuit (LOCKED): near-landing 1.5 fd is STILL suppressed so stationary targets settle cleanly */
    st.af_state = X2D_AF_STATE_LOCKED;
    st.retarget_count_in_run = 0u;
    st.last_retarget_us = 0ULL;
    assert(afc_phase_in_flight_retarget(&st, 1, 1u, 1000, 994, 0, 3500,
                                        15, 2u, 40, 0, 0, 6.0, ts + 50000ULL, &new_pk) == 0);

    /* 3. Smart Lock-On: true continuous depth motion bypasses 5-frame hold, 1-frame cliff still blocked */
    memset(&st, 0, sizeof(st));
    st.pdaf_trust = 85;
    st.pdaf_trust_initialized = 1;
    st.locked_lens_pos = 1800;
    st.locked_lens_pos_valid = 1;
    st.last_xy_pan_active = 1;
    st.last_pan_us = t0;
    st.last_xy_scale_rate_milli = -220; /* Subject visibly shrinking -> genuinely receding! */
    st.pdaf_ready_streak = 1u;
    int32_t pk_rec = 1740; /* -60 steps = -10 F-deltas (<= 15 fd) while panning */
    uint8_t c_rec = afc_phase_filter_peak_conf(&st, 1, &pk_rec, 1800, 0, 3500, 70u, 110u, 110u, 110u, 100u,
                                               2u, 50, 0, 0, -60, 0, 6.0, t0 + 17000ULL);
    assert(c_rec >= 110u && pk_rec == 1740 && st.true_z_motion_bypasses == 1u);

    /* Sudden >15 F-delta background cliff (-120 steps = -20 F-deltas) EVEN with scale_rate=-220 is STILL held! */
    st.peak_streak = 0u;
    int32_t pk_cliff = 1680;
    uint8_t c_cliff = afc_phase_filter_peak_conf(&st, 1, &pk_cliff, 1800, 0, 3500, 70u, 110u, 110u, 110u, 100u,
                                                 2u, 50, 0, 0, -120, 0, 6.0, t0 + 100000ULL);
    assert(c_cliff >= 110u && pk_cliff == 1800 && st.pdaf_bg_jump_suppressed >= 1u);

    /* 4. 2-Second 128-frame Blackbox Ring Buffer & CSV Formatter */
    struct AfcTraceRing ring;
    memset(&ring, 0, sizeof(ring));
    for (uint32_t i = 0; i < 150u; ++i) {
        struct AfcTraceEntry e;
        memset(&e, 0, sizeof(e));
        e.ts_us = 1000000ULL + (uint64_t)i * 16667ULL;
        e.lens_pos = 1000 + (int32_t)i;
        e.defocus = -12;
        e.fdelta_centi = 190;
        e.raw_conf = 52;
        e.target_pos = 988 + (int32_t)i;
        e.roi_x = 5100;
        e.roi_y = 4900;
        e.rlt = 2u;
        e.af_state = X2D_AF_STATE_PURSUIT;
        e.pan = 1u;
        e.flags = X2D_TRC_FLG_BUS_ROI | X2D_TRC_FLG_Z_PURSUIT;
        e.event = X2D_TRC_EV_TICK;
        afc_trace_push(&ring, &e);
    }
    afc_trace_annotate_latest(&ring, 1000000ULL + 149ULL * 16667ULL + 2000ULL, 1200, X2D_TRC_EV_RETARGET);
    static char csv[12288];
    size_t csv_len = afc_trace_format_csv(&ring, csv, sizeof(csv));
    assert(csv_len > 500u && strncmp(csv, "ts_ms,lens_pos,defocus,", 23) == 0);
    unsigned lines = 0u;
    for (size_t i = 0; i < csv_len; ++i) if (csv[i] == '\n') ++lines;
    assert(lines == 129u); /* 1 header + 128 chronological frames */
    assert(strstr(csv, ",1022,-12,") != NULL); /* Oldest kept frame = 150 - 128 = 22 -> lens_pos 1022 */
    assert(strstr(csv, ",1149,-12,190,52,2,3,1200,1,24,5100,4900,RETARGET\n") != NULL);
    printf("  [PASS] rev27_bus_roi_continuous_servo_smart_lockon_trace (bus_roi=ok, servo14=ok, smart_lockon=ok, trace128=ok)\n");
}

int main(void) {
    printf("=== X2D AF-C 3D-Tracking Host Verification ===\n");
    test_config_parser();
    test_nv12_downsample();
    test_static_no_jitter();
    test_fast_diagonal_tracking();
    test_rotation_and_color_fusion();
    test_monochrome_and_exposure_shift();
    test_occlusion_hold_and_reacquire();
    test_lowlight_clutter_stability();
    test_roi_sharpness_invariance_and_blur();
    test_plan_a_cooperation();
    test_whip_horizontal_pan_and_60hz_lead();
    test_dfd_shadow_calibration_and_prediction();
    test_multizone_weighted_pdaf();
    test_anchor_drift_and_frozen_pdaf_guard();
    test_response_mode_redesign();
    test_rev22_no_defocus_backtrack();
    test_rev23_unified_architecture();
    test_rev24_anti_drift_and_steady_pan();
    test_rev25_sparse_pdaf_handoff_silent_hold();
    test_rev26_lowlight_pan_bg_lockon();
    test_rev27_bus_roi_continuous_servo_smart_lockon_trace();
    printf("ALL_AFC_3D_TRACKING_HOST_TESTS_PASS\n");
    return 0;
}
