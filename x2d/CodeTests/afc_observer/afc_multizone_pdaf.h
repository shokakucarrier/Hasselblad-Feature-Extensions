/* X2D 4.2.0: Implicit 5-Zone Dynamic-Area Weighted PDAF Fusion (Center + 4 Surrounding Aux ROIs).
 *
 * Uses libaaa.so's native multi-ROI Type 3 PDAF hardware pipeline (pdaf_type3_append_roi +
 * pdaf_type3_set_multi_peak + alg_get_multi_peak) to implicitly guarantee ~10-15 physical IMX461
 * PDAF zones are always active in AF-C without enlarging the visible AF box or letting background
 * contrast pull focus off small subjects:
 *   - Mode A (Center Healthy): Center zone gets 3x priority weight; surrounding aux zones within
 *     +/-3.0 F-delta of center are confidence-weighted in; background/foreground outliers are rejected.
 *   - Mode B (Center Blind/Low-Conf/Periodic): Seamless Dynamic-Area relay from agreeing aux zones
 *     (preferring consensus cluster closest to current lens plane) -> avoids 300ms CDAF fallback!
 *
 * Freestanding C11 (zero libm / stdio dependency for -nostdlib libx2d_afc_phase.so).
 */
#ifndef X2D_AFC_MULTIZONE_PDAF_H
#define X2D_AFC_MULTIZONE_PDAF_H

#include <stdint.h>
#include <stddef.h>

#define X2D_MZ_AUX_COUNT 4

struct AfcPdafRoi24 {
    uint32_t type;
    float x;
    float y;
    float w;
    float h;
    uint32_t extra;
};

/* Exact 84-byte (0x54) layout written by pdaf_type3_set_multi_peak -> alg_set_multi_peak(ch, 1, ptr) */
struct AfcPdafMultiPeakItem {
    uint8_t conf;
    uint8_t pad[3];
    int32_t peak_pos;
};

struct AfcPdafMultiPeak84 {
    uint32_t frame_id;
    struct AfcPdafMultiPeakItem items[10];
};

struct X2dMzFusionResult {
    int32_t  fused_peak;
    uint32_t valid_aux;
    uint32_t agreed_aux;
    uint32_t rejected_outliers;
    int      weighted_used;  /* 1 if Mode A center + agreeing aux weighted average was applied */
    int      relay_used;     /* 1 if Mode B blind-center relay from aux consensus was applied */
};

static inline float x2d_mz_clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline int32_t x2d_mz_abs32(int32_t v) {
    return v < 0 ? -v : v;
}

/* Build compact center ROI (min 0.08 x 0.10) + 4 surrounding Dynamic-Area aux ROIs (Up/Down/Left/Right).
 * Returns 1 if valid, 0 if input ROI is degenerate. */
static inline int afc_mz_build_cluster(const struct AfcPdafRoi24 *in_roi,
                                       struct AfcPdafRoi24 *out_center,
                                       struct AfcPdafRoi24 out_aux[X2D_MZ_AUX_COUNT]) {
    if (!in_roi || !out_center || !out_aux) return 0;
    if (!(in_roi->w > 0.001f && in_roi->w < 0.99f && in_roi->h > 0.001f && in_roi->h < 0.99f &&
          in_roi->x >= 0.0f && in_roi->x <= 1.0f && in_roi->y >= 0.0f && in_roi->y <= 1.0f)) {
        return 0;
    }

    float cx = x2d_mz_clampf(in_roi->x + in_roi->w * 0.5f, 0.04f, 0.96f);
    float cy = x2d_mz_clampf(in_roi->y + in_roi->h * 0.5f, 0.05f, 0.95f);

    /* Center slot 0: compact floor 0.08 x 0.10 (covers 2-4 physical PDAF zones right on target) */
    float cw = in_roi->w < 0.08f ? 0.08f : in_roi->w;
    float ch = in_roi->h < 0.10f ? 0.10f : in_roi->h;
    if (cw > 0.92f) cw = 0.92f;
    if (ch > 0.92f) ch = 0.92f;
    *out_center = *in_roi;
    out_center->w = cw;
    out_center->h = ch;
    out_center->x = x2d_mz_clampf(cx - cw * 0.5f, 0.01f, 0.99f - cw);
    out_center->y = x2d_mz_clampf(cy - ch * 0.5f, 0.01f, 0.99f - ch);

    /* 4 surrounding auxiliary zones (each 0.08 x 0.10, placed around center perimeter) */
    const float aw = 0.08f;
    const float ah = 0.10f;
    float dx = cw * 0.55f;
    float dy = ch * 0.55f;
    if (dx < 0.055f) dx = 0.055f;
    if (dy < 0.065f) dy = 0.065f;
    if (dx > 0.18f)  dx = 0.18f;
    if (dy > 0.20f)  dy = 0.20f;

    const float ox[X2D_MZ_AUX_COUNT] = { 0.0f, 0.0f, -dx, +dx };
    const float oy[X2D_MZ_AUX_COUNT] = { -dy, +dy, 0.0f, 0.0f };
    for (int k = 0; k < X2D_MZ_AUX_COUNT; ++k) {
        out_aux[k] = *in_roi;
        out_aux[k].w = aw;
        out_aux[k].h = ah;
        float ax = x2d_mz_clampf(cx + ox[k] - aw * 0.5f, 0.01f, 0.99f - aw);
        float ay = x2d_mz_clampf(cy + oy[k] - ah * 0.5f, 0.01f, 0.99f - ah);
        out_aux[k].x = ax;
        out_aux[k].y = ay;
    }
    return 1;
}

/* Fuse center slot 0 with up to 4 auxiliary zones from alg_get_multi_peak(ch, 1, &mp). */
static inline void afc_mz_fuse_peaks(int32_t center_peak, int32_t cur_lens_pos,
                                     int32_t inf_pos, int32_t near_pos, double spf,
                                     uint32_t center_rlt, int32_t center_raw_conf,
                                     int32_t center_periodic,
                                     const struct AfcPdafMultiPeak84 *mp,
                                     uint32_t cur_frame_id,
                                     struct X2dMzFusionResult *out) {
    if (!out) return;
    out->fused_peak = center_peak;
    out->valid_aux = 0;
    out->agreed_aux = 0;
    out->rejected_outliers = 0;
    out->weighted_used = 0;
    out->relay_used = 0;

    if (!mp || !(spf > 0.05 && spf < 50000.0)) return;
    /* Validate frame freshness (pdaf_type3_set_multi_peak stores frame_id - 1) */
    uint32_t age = cur_frame_id >= mp->frame_id ? (cur_frame_id - mp->frame_id) : 99u;
    if (mp->frame_id == 0u || age > 3u) return;

    int32_t aux_pk[X2D_MZ_AUX_COUNT];
    uint32_t aux_cf[X2D_MZ_AUX_COUNT];
    uint32_t n_valid = 0;
    for (int k = 0; k < X2D_MZ_AUX_COUNT; ++k) {
        uint32_t c = (uint32_t)mp->items[k].conf;
        int32_t p = mp->items[k].peak_pos;
        if (c >= 25u && (inf_pos >= near_pos || (p >= inf_pos && p <= near_pos))) {
            /* Guard against absurd >200 F-delta hardware glitches */
            if ((double)x2d_mz_abs32(p - cur_lens_pos) <= spf * 200.0) {
                aux_pk[n_valid] = p;
                aux_cf[n_valid] = c;
                n_valid++;
            }
        }
    }
    out->valid_aux = n_valid;
    if (n_valid == 0u) return;

    int center_healthy = (center_rlt >= 2u && center_raw_conf >= 25 && center_periodic == 0);
    double tol_steps = spf * 3.0;
    if (tol_steps < 12.0) tol_steps = 12.0;

    if (center_healthy) {
        /* Mode A: Center priority (3x weight) + agreeing aux zones, reject background outliers */
        double w_center = 3.0 * (double)(center_raw_conf > 255 ? 255 : center_raw_conf);
        double w_sum = w_center;
        double wp_sum = w_center * (double)center_peak;
        for (uint32_t i = 0; i < n_valid; ++i) {
            if ((double)x2d_mz_abs32(aux_pk[i] - center_peak) <= tol_steps) {
                double wi = (double)aux_cf[i];
                w_sum += wi;
                wp_sum += wi * (double)aux_pk[i];
                out->agreed_aux++;
            } else {
                out->rejected_outliers++;
            }
        }
        if (out->agreed_aux > 0u) {
            double avg = wp_sum / w_sum;
            int32_t pk = avg >= 0.0 ? (int32_t)(avg + 0.5) : (int32_t)(avg - 0.5);
            if (inf_pos < near_pos) {
                if (pk < inf_pos) pk = inf_pos;
                if (pk > near_pos) pk = near_pos;
            }
            out->fused_peak = pk;
            out->weighted_used = 1;
        }
        return;
    }

    /* Mode B: Center blind / low-conf / periodic -> Dynamic-Area consensus relay from aux zones!
     * Pick the strongest consensus cluster (preferring >=2 agreeing zones, tie-breaking closest to cur_lens_pos). */
    double relay_tol = spf * 3.5;
    if (relay_tol < 15.0) relay_tol = 15.0;
    int best_cnt = 0;
    double best_w = 0.0;
    double best_pk = (double)cur_lens_pos;
    int32_t best_dist = 0x7fffffff;

    for (uint32_t i = 0; i < n_valid; ++i) {
        if (aux_cf[i] < 35u) continue;
        int cnt = 0;
        double w_sum = 0.0, wp_sum = 0.0;
        for (uint32_t j = 0; j < n_valid; ++j) {
            if (aux_cf[j] < 35u) continue;
            if ((double)x2d_mz_abs32(aux_pk[j] - aux_pk[i]) <= relay_tol) {
                cnt++;
                w_sum += (double)aux_cf[j];
                wp_sum += (double)aux_cf[j] * (double)aux_pk[j];
            }
        }
        if (cnt == 0) continue;
        double mean_pk = wp_sum / w_sum;
        int32_t dist = x2d_mz_abs32((int32_t)mean_pk - cur_lens_pos);
        if (cnt > best_cnt ||
            (cnt == best_cnt && dist < best_dist) ||
            (cnt == best_cnt && dist == best_dist && w_sum > best_w)) {
            best_cnt = cnt;
            best_w = w_sum;
            best_pk = mean_pk;
            best_dist = dist;
        }
    }

    /* Require >= 2 agreeing aux zones OR 1 very strong (>=65 conf) aux zone within 15 F-delta of cur_pos */
    if (best_cnt >= 2 || (best_cnt == 1 && best_w >= 65.0 && (double)best_dist <= spf * 15.0)) {
        int32_t pk = best_pk >= 0.0 ? (int32_t)(best_pk + 0.5) : (int32_t)(best_pk - 0.5);
        if (inf_pos < near_pos) {
            if (pk < inf_pos) pk = inf_pos;
            if (pk > near_pos) pk = near_pos;
        }
        out->fused_peak = pk;
        out->agreed_aux = (uint32_t)best_cnt;
        out->relay_used = 1;
    }
}

#endif
