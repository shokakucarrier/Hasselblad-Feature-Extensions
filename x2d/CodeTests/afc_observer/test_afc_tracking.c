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

    /* 4) Simulate same-direction micro-step drift (3 steps x 2 runs = 6 steps from anchor)
     * with softening ROI sharpness: must disarm hot_tracking/z_pursuit, learn same-dir bias,
     * and trigger 1-shot CDAF rescue even though single-run moved_steps < 6! */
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
    printf("ALL_AFC_3D_TRACKING_HOST_TESTS_PASS\n");
    return 0;
}
