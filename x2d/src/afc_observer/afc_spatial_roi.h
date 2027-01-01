/* X2D 4.2.0: Rev 28 Spatial ROI Isolation & Zero-Latency Bus-Direct PDAF Window.
 *
 * Eliminates the legacy libx2d_afc_roi.so 200%x200% (4x area) background-leakage inflation
 * while preserving IMX461 sparse horizontal PDAF coverage:
 *   - Reads live 60Hz (roi_norm_x, roi_norm_y, roi_norm_w, roi_norm_h) straight from lock-free
 *     X2dAfXyState (<1 us), bypassing 50-67ms Qt/IPC/ISP lag without altering the UI display box.
 *   - Applies bounded 1-frame velocity lead when track_state == LOCKED.
 *   - Subject-tight sizing: YOLO subject AF uses 75% of the inner subject core clamped to
 *     [min_w..0.16] x [min_h..0.18]; point 3D-tracking hard-caps window size to
 *     [min_w..0.11/0.15] x [min_h..0.13/0.17]; static Spot/Normal AF-C caps inflated inputs
 *     (<= 0.28) to 0.12 x 0.14 (0.15 x 0.17 when breathing) while keeping explicit Zone boxes.
 *
 * Pure freestanding C11 header (zero libm, zero heap). */
#ifndef X2D_AFC_SPATIAL_ROI_H
#define X2D_AFC_SPATIAL_ROI_H

#include <stdint.h>
#include "afc_bus.h"

static inline float afc_spatial_clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline int afc_phase_compute_direct_pdaf_roi(
    float in_x, float in_y, float in_w, float in_h,
    const struct X2dAfXyState *xy, uint64_t now_us,
    int breathe, int face_active,
    float *out_x, float *out_y, float *out_w, float *out_h,
    int *lead_applied_out) {
    float cx = afc_spatial_clampf(in_x + in_w * 0.5f, 0.04f, 0.96f);
    float cy = afc_spatial_clampf(in_y + in_h * 0.5f, 0.05f, 0.95f);
    int used_bus = 0;
    int used_lead = 0;
    int subj_active = 0;

    if (!face_active && xy && xy->roi_valid && xy->ts_us != 0 &&
        now_us >= xy->ts_us && (now_us - xy->ts_us) <= 80000ULL &&
        (xy->track_state == 1u || xy->track_state == 2u) &&
        xy->roi_norm_x >= 0 && xy->roi_norm_x <= 10000 &&
        xy->roi_norm_y >= 0 && xy->roi_norm_y <= 10000) {
        float bus_cx = (float)xy->roi_norm_x * 0.0001f;
        float bus_cy = (float)xy->roi_norm_y * 0.0001f;
        /* Bounded 1-frame (~16.7ms + bus age) velocity feedforward ONLY while LOCKED */
        if (xy->track_state == 1u) {
            float vx = (float)xy->track_vel_x_milli * 0.001f; /* px per 33.33ms on 160-wide */
            float vy = (float)xy->track_vel_y_milli * 0.001f; /* px per 33.33ms on 120-high */
            float avx = vx < 0.0f ? -vx : vx;
            float avy = vy < 0.0f ? -vy : vy;
            if (avx >= 1.2f || avy >= 1.2f) {
                uint64_t age_us = now_us - xy->ts_us;
                if (age_us > 25000ULL) age_us = 25000ULL;
                float lead_33ms = 0.50f + (float)age_us * (1.0f / 33333.0f);
                if (lead_33ms > 1.0f) lead_33ms = 1.0f;
                bus_cx += afc_spatial_clampf((vx * lead_33ms) / 160.0f, -0.045f, 0.045f);
                bus_cy += afc_spatial_clampf((vy * lead_33ms) / 120.0f, -0.045f, 0.045f);
                used_lead = 1;
            }
        }
        cx = afc_spatial_clampf(bus_cx, 0.04f, 0.96f);
        cy = afc_spatial_clampf(bus_cy, 0.05f, 0.95f);
        used_bus = 1;
        subj_active = xy->subj_active ? 1 : 0;
    }

    float min_w = breathe ? 0.13f : 0.075f;
    float min_h = breathe ? 0.15f : 0.095f;
    float cw = in_w;
    float ch_h = in_h;

    if (used_bus) {
        if (subj_active && xy->roi_norm_w >= 300 && xy->roi_norm_h >= 300) {
            /* YOLO subject AF: isolate inner 75% subject core to exclude edge background */
            float core_w = (float)xy->roi_norm_w * 0.0001f * 0.75f;
            float core_h = (float)xy->roi_norm_h * 0.0001f * 0.75f;
            cw = afc_spatial_clampf(core_w, min_w, 0.16f);
            ch_h = afc_spatial_clampf(core_h, min_h, 0.18f);
        } else {
            /* Point 3D-Tracking: hard-cap window to reject inflated legacy ROI sizes */
            float max_w = breathe ? 0.15f : 0.11f;
            float max_h = breathe ? 0.17f : 0.13f;
            cw = afc_spatial_clampf(in_w, min_w, max_w);
            ch_h = afc_spatial_clampf(in_h, min_h, max_h);
        }
    } else {
        /* Static Spot/Normal AF-C point (preserve explicit large Zone boxes > 0.28) */
        cw = cw < min_w ? min_w : cw;
        ch_h = ch_h < min_h ? min_h : ch_h;
        if (!face_active && in_w <= 0.28f && in_h <= 0.28f) {
            float max_w = breathe ? 0.15f : 0.12f;
            float max_h = breathe ? 0.17f : 0.14f;
            if (cw > max_w) cw = max_w;
            if (ch_h > max_h) ch_h = max_h;
        }
    }

    if (cw > 0.92f) cw = 0.92f;
    if (ch_h > 0.92f) ch_h = 0.92f;
    if (out_w) *out_w = cw;
    if (out_h) *out_h = ch_h;
    if (out_x) *out_x = afc_spatial_clampf(cx - cw * 0.5f, 0.01f, 0.99f - cw);
    if (out_y) *out_y = afc_spatial_clampf(cy - ch_h * 0.5f, 0.01f, 0.99f - ch_h);
    if (lead_applied_out) *lead_applied_out = used_lead;
    return used_bus;
}

#endif
