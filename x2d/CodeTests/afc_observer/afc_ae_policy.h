/* X2D 4.2.0: AF-C LiveView Shutter Speed Floor + EV-Neutral Analog Gain Compensation (Rev 14).
 *
 * Physics & libaaa.so APEX Index Invariants (verified against X2D FW 4.2.0 g_shu_lut & g_gain_lut):
 *   - shu_idx: 128 steps = +1.0 EV faster shutter (half exposure time).
 *       1536 = 1.0s, 2048 = 1/16s, 2176 = 1/32s, 2304 = 1/64s,
 *       2387 = 1/100s (50Hz 1x), 2421 = 1/120s (60Hz 1x), 2428 = 1/125s,
 *       2473 = 1/160s, 2515 = 1/200s (50Hz 2x), 2549 = 1/240s (60Hz 2x), 2556 = 1/250s.
 *   - agc_idx: 128 steps = -1.0 EV analog gain (base ISO 64 = 1.0x = idx 1408).
 *       640 = 64x (ISO 4096), 558 = 100x (ISO 6400), 512 = 128x (ISO 8192),
 *       471 = 160x (ISO 10240), 430 = 200x (ISO 12800).
 *
 *   Because (shu_idx + delta) + (agc_idx - delta) == shu_idx + agc_idx (exact to 1/128 EV):
 *     1. LiveView brightness (including Exposure Simulation) is 100% EV-neutral (unchanged).
 *     2. Still Capture exposure (computed via BV = Av + Tv - Sv in ae_alg_update_still_inner_rst)
 *        is 100.000% UNTOUCHED (still shutter, aperture, and ISO never change).
 *     3. Strictly bounded by BOTH sensor hardware limits (hw_min_agc_idx, hw_max_shu_idx) AND
 *        clean analog-gain noise ceilings (never touches digital gain!): in dim light, delta
 *        smoothly relaxes to 0 so the viewfinder NEVER darkens and AF NEVER drowns in high-ISO noise.
 *     4. Respects 50Hz / 60Hz anti-flicker harmonics and applies strictly in AF-C still mode only
 *        (AF-S remains 100% stock untouched).
 *
 * Pure C11 header for host unit tests and on-device camera-service execution. */
#ifndef X2D_AFC_AE_POLICY_H
#define X2D_AFC_AE_POLICY_H

#include <stdint.h>

#define X2D_AE_SHU_1_100   2387
#define X2D_AE_SHU_1_120   2421
#define X2D_AE_SHU_1_125   2428
#define X2D_AE_SHU_1_160   2473
#define X2D_AE_SHU_1_200   2515
#define X2D_AE_SHU_1_240   2549
#define X2D_AE_SHU_1_250   2556

/* Clean analog-gain ceilings (base ISO 64 = 1408, -128 per +1 EV) */
#define X2D_AE_AGC_ISO6400   558   /* ~100x analog gain (idle AF-C clean viewfinder cap) */
#define X2D_AE_AGC_ISO10240  471   /* ~160x analog gain (active AF-C half-press cap) */
#define X2D_AE_MAX_BOOST_IDX 320   /* +2.50 EV maximum single-stage boost */

struct AfcAeState {
    uint32_t boost_frames;
    uint32_t clamped_noise_frames;
    int32_t  last_stock_shu_idx;
    int32_t  last_boost_shu_idx;
    int32_t  last_stock_agc_idx;
    int32_t  last_boost_agc_idx;
    int32_t  last_hw_min_agc_idx;
    int32_t  last_hw_max_shu_idx;
    int32_t  last_antflk_eff;
};

static inline int afc_ae_resolve_antflk(int antflk_mode, int detected_antflk) {
    if (antflk_mode == 1) return 1; /* Forced 50Hz */
    if (antflk_mode == 2) return 2; /* Forced 60Hz */
    if (antflk_mode == 0) {
        /* Auto anti-flicker: 1=50Hz, 2=60Hz, 0=none */
        if (detected_antflk == 1 || detected_antflk == 2) return detected_antflk;
    }
    return 0;
}

static inline int afc_ae_target_shu_idx(int mode, int afc_active, int moving, int eff_antflk) {
    if (eff_antflk == 1) {
        /* 50Hz mains: 1/100s (1 full 100Hz ripple cycle) idle/steady;
         * 1/200s (2x harmonic) during active AF-C Fast or Medium+moving to freeze motion blur. */
        if (afc_active && (mode == 0 || (mode == 1 && moving))) {
            return X2D_AE_SHU_1_200;
        }
        return X2D_AE_SHU_1_100;
    }
    if (eff_antflk == 2) {
        /* 60Hz mains: 1/120s (1 full 120Hz ripple cycle) idle/steady;
         * 1/240s (2x harmonic) during active AF-C Fast or Medium+moving. */
        if (afc_active && (mode == 0 || (mode == 1 && moving))) {
            return X2D_AE_SHU_1_240;
        }
        return X2D_AE_SHU_1_120;
    }
    /* Anti-flicker OFF (or outdoor/DC lighting) */
    if (afc_active) {
        if (mode == 0) return X2D_AE_SHU_1_250;
        if (mode == 1) return X2D_AE_SHU_1_200;
        return X2D_AE_SHU_1_160;
    }
    return (mode == 2) ? X2D_AE_SHU_1_125 : X2D_AE_SHU_1_160;
}

/* Computes and applies an EV-neutral LiveView shutter floor shift (shu_idx += delta, agc_idx -= delta).
 * Returns applied delta (> 0 if modified, 0 if untouched). */
static inline int afc_ae_apply_shutter_floor(struct AfcAeState *s, int mode,
                                             int afc_active, int moving, int eff_antflk,
                                             int hw_min_shu_idx, int hw_max_shu_idx,
                                             int hw_min_agc_idx, int hw_max_agc_idx,
                                             int16_t *shu_idx_io, int16_t *agc_idx_io) {
    if (!shu_idx_io || !agc_idx_io) return 0;

    int cur_shu = (int)(*shu_idx_io);
    int cur_agc = (int)(*agc_idx_io);

    /* Strict hardware bounds sanity check (matches g_shu_lut [0..3328] & g_gain_lut [0..1408]) */
    if (hw_min_shu_idx < 0 || hw_max_shu_idx > 3328 || hw_min_shu_idx >= hw_max_shu_idx) return 0;
    if (hw_min_agc_idx < 0 || hw_max_agc_idx > 1408 || hw_min_agc_idx >= hw_max_agc_idx) return 0;
    if (cur_shu < hw_min_shu_idx || cur_shu > hw_max_shu_idx) return 0;
    if (cur_agc < hw_min_agc_idx || cur_agc > hw_max_agc_idx) return 0;

    int target_shu = afc_ae_target_shu_idx(mode, afc_active, moving, eff_antflk);
    int noise_min_agc = afc_active ? X2D_AE_AGC_ISO10240 : X2D_AE_AGC_ISO6400;
    int eff_min_agc = hw_min_agc_idx > noise_min_agc ? hw_min_agc_idx : noise_min_agc;

    int want_delta = target_shu - cur_shu;
    if (want_delta <= 0) {
        if (s) {
            s->last_stock_shu_idx = cur_shu;
            s->last_boost_shu_idx = cur_shu;
            s->last_stock_agc_idx = cur_agc;
            s->last_boost_agc_idx = cur_agc;
            s->last_hw_min_agc_idx = hw_min_agc_idx;
            s->last_hw_max_shu_idx = hw_max_shu_idx;
            s->last_antflk_eff = eff_antflk;
        }
        return 0;
    }

    int agc_headroom = (cur_agc > eff_min_agc) ? (cur_agc - eff_min_agc) : 0;
    int shu_headroom = (hw_max_shu_idx > cur_shu) ? (hw_max_shu_idx - cur_shu) : 0;

    int delta = want_delta;
    int noise_clamped = 0;
    if (delta > agc_headroom) {
        delta = agc_headroom;
        noise_clamped = 1;
    }
    if (delta > shu_headroom) delta = shu_headroom;
    if (delta > X2D_AE_MAX_BOOST_IDX) delta = X2D_AE_MAX_BOOST_IDX;

    /* Flicker-harmonic guard: under 50Hz/60Hz indoor lights, if already at or above the 1x
     * flicker-free base (1/100s or 1/120s), avoid parking halfway (e.g. 1/140s) where partial
     * AC ripple is worst — only step up to the 2x speed when >= 0.75 EV headroom is available! */
    if (eff_antflk == 1 && cur_shu >= X2D_AE_SHU_1_100 && delta > 0 && delta < 96) {
        delta = 0;
        noise_clamped = 1;
    } else if (eff_antflk == 2 && cur_shu >= X2D_AE_SHU_1_120 && delta > 0 && delta < 96) {
        delta = 0;
        noise_clamped = 1;
    }

    int new_shu = cur_shu + delta;
    int new_agc = cur_agc - delta;

    /* Final paranoia bounds guard */
    if (delta <= 0 || new_shu > hw_max_shu_idx || new_agc < eff_min_agc) {
        if (s) {
            if (noise_clamped) ++s->clamped_noise_frames;
            s->last_stock_shu_idx = cur_shu;
            s->last_boost_shu_idx = cur_shu;
            s->last_stock_agc_idx = cur_agc;
            s->last_boost_agc_idx = cur_agc;
            s->last_hw_min_agc_idx = hw_min_agc_idx;
            s->last_hw_max_shu_idx = hw_max_shu_idx;
            s->last_antflk_eff = eff_antflk;
        }
        return 0;
    }

    *shu_idx_io = (int16_t)new_shu;
    *agc_idx_io = (int16_t)new_agc;
    if (s) {
        ++s->boost_frames;
        if (noise_clamped) ++s->clamped_noise_frames;
        s->last_stock_shu_idx = cur_shu;
        s->last_boost_shu_idx = new_shu;
        s->last_stock_agc_idx = cur_agc;
        s->last_boost_agc_idx = new_agc;
        s->last_hw_min_agc_idx = hw_min_agc_idx;
        s->last_hw_max_shu_idx = hw_max_shu_idx;
        s->last_antflk_eff = eff_antflk;
    }
    return delta;
}

#endif
