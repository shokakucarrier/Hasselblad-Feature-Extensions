#ifndef X2D_SUBJECT_TRACKER_CORE_H
#define X2D_SUBJECT_TRACKER_CORE_H

#include <stdint.h>
#include <string.h>
#include "x2d_subject_ipc.h"

/* Pure-C multi-object IoU + EMA temporal tracker for Pet & Vehicle/Aircraft AF.
 * Rev 19:
 *  - Supports 2-scale SAHI-lite (Full-Frame + Zoomed Telephoto ROI Crop) without
 *    expiring tracks outside the crop window or tiny tracks during full-frame passes.
 *  - 2-frame temporal confirmation for low-confidence distant birds/aircraft (0.22..0.33),
 *    while high-confidence detections (>=0.34) confirm immediately on frame 1.
 *  - Computes next dynamic ROI crop window for small-subject optical magnification. */

#define X2D_SUBJ_TRACK_SLOTS        12
#define X2D_SUBJ_MISS_GRACE         3
#define X2D_SUBJ_INSTANT_CONF_MILLI 340

struct X2dSubjTrackSlot {
    int active;
    uint32_t track_id;
    int32_t x1, y1, x2, y2;
    int32_t aim_x, aim_y;
    uint16_t conf_milli;
    uint8_t coco_cls;
    uint8_t category;
    uint8_t confirmed; /* 1 once conf >= 0.34 or matched across >= 2 frames */
    uint16_t age_frames;
    uint16_t miss_frames;
};

struct X2dSubjMultiTracker {
    struct X2dSubjTrackSlot slots[X2D_SUBJ_TRACK_SLOTS];
    uint32_t next_id;
    uint32_t locked_id;
    uint32_t active_af_id;
};

struct X2dSubjCropBox {
    int32_t x1, y1, x2, y2; /* normalized 0..10000 */
    int is_zoomed;          /* 1 if smaller than full frame */
};

static inline int32_t x2d_st_clamp(int32_t v, int32_t lo, int32_t hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline int32_t x2d_st_abs(int32_t v) {
    return v < 0 ? -v : v;
}

static inline void x2d_st_compute_aim(int32_t x1, int32_t y1, int32_t x2, int32_t y2,
                                      uint8_t category, int32_t *ax, int32_t *ay) {
    int32_t cx = (x1 + x2) / 2;
    int32_t h = y2 - y1;
    int32_t cy;
    if (category == X2D_SUBJ_CAT_PET) {
        /* Pets/birds/animals: bias slightly toward upper-third where head/eyes sit */
        cy = y1 + (h * 36) / 100;
    } else {
        /* Vehicles/aircraft: geometric center of body/fuselage */
        cy = (y1 + y2) / 2;
    }
    *ax = x2d_st_clamp(cx, 0, 10000);
    *ay = x2d_st_clamp(cy, 0, 10000);
}

static inline int32_t x2d_st_iou_milli(int32_t ax1, int32_t ay1, int32_t ax2, int32_t ay2,
                                       int32_t bx1, int32_t by1, int32_t bx2, int32_t by2) {
    int32_t ix1 = ax1 > bx1 ? ax1 : bx1;
    int32_t iy1 = ay1 > by1 ? ay1 : by1;
    int32_t ix2 = ax2 < bx2 ? ax2 : bx2;
    int32_t iy2 = ay2 < by2 ? ay2 : by2;
    if (ix2 <= ix1 || iy2 <= iy1) return 0;
    int64_t inter = (int64_t)(ix2 - ix1) * (int64_t)(iy2 - iy1);
    int64_t area_a = (int64_t)(ax2 - ax1) * (int64_t)(ay2 - ay1);
    int64_t area_b = (int64_t)(bx2 - bx1) * (int64_t)(by2 - by1);
    int64_t uni = area_a + area_b - inter;
    if (uni <= 0) return 0;
    return (int32_t)((inter * 1000LL) / uni);
}

/* Map crop-relative [0..10000] detection boxes back to full-frame [0..10000] coordinates */
static inline void x2d_subj_remap_dets_from_crop(struct X2dSubjectDet *dets, int det_count,
                                                 const struct X2dSubjCropBox *crop) {
    if (!dets || det_count <= 0 || !crop || !crop->is_zoomed) return;
    int32_t cw = crop->x2 - crop->x1;
    int32_t ch = crop->y2 - crop->y1;
    if (cw <= 0 || ch <= 0) return;
    for (int i = 0; i < det_count; ++i) {
        dets[i].x1 = x2d_st_clamp(crop->x1 + (int32_t)(((int64_t)dets[i].x1 * cw) / 10000LL), 0, 10000);
        dets[i].y1 = x2d_st_clamp(crop->y1 + (int32_t)(((int64_t)dets[i].y1 * ch) / 10000LL), 0, 10000);
        dets[i].x2 = x2d_st_clamp(crop->x1 + (int32_t)(((int64_t)dets[i].x2 * cw) / 10000LL), 0, 10000);
        dets[i].y2 = x2d_st_clamp(crop->y1 + (int32_t)(((int64_t)dets[i].y2 * ch) / 10000LL), 0, 10000);
        x2d_st_compute_aim(dets[i].x1, dets[i].y1, dets[i].x2, dets[i].y2,
                           dets[i].category, &dets[i].aim_x, &dets[i].aim_y);
    }
}

/* Build a clamped square-aspect normalized crop box centered at (cx, cy) of width/height `span` */
static inline struct X2dSubjCropBox x2d_subj_make_crop(int32_t cx, int32_t cy, int32_t span) {
    struct X2dSubjCropBox c;
    if (span >= 9500) {
        c.x1 = 0; c.y1 = 0; c.x2 = 10000; c.y2 = 10000; c.is_zoomed = 0;
        return c;
    }
    span = x2d_st_clamp(span, 3400, 8000);
    int32_t half = span / 2;
    int32_t x1 = cx - half;
    int32_t y1 = cy - half;
    if (x1 < 0) x1 = 0;
    if (y1 < 0) y1 = 0;
    if (x1 + span > 10000) x1 = 10000 - span;
    if (y1 + span > 10000) y1 = 10000 - span;
    c.x1 = x1; c.y1 = y1; c.x2 = x1 + span; c.y2 = y1 + span;
    c.is_zoomed = 1;
    return c;
}

static inline void x2d_subj_tracker_reset(struct X2dSubjMultiTracker *t) {
    memset(t, 0, sizeof(*t));
    t->next_id = 1u;
}

static inline void x2d_subj_tracker_set_lock(struct X2dSubjMultiTracker *t, uint32_t track_id) {
    if (!t) return;
    if (track_id == 0u) {
        t->locked_id = 0u;
        return;
    }
    for (int i = 0; i < X2D_SUBJ_TRACK_SLOTS; ++i) {
        if (t->slots[i].active && t->slots[i].confirmed && t->slots[i].track_id == track_id) {
            t->locked_id = track_id;
            return;
        }
    }
}

/* ROI-aware temporal update:
 *  - Only ages unmatched tracks that were actually visible inside `crop` (so zoomed passes
 *    never drop full-frame tracks outside the crop).
 *  - During full-frame passes, tiny confirmed tracks (<16% span) receive extended grace so
 *    they stay rock-solid across alternating full/zoomed passes. */
static inline void x2d_subj_tracker_update_roi(struct X2dSubjMultiTracker *t,
                                               const struct X2dSubjectDet *dets,
                                               int det_count,
                                               uint32_t enabled_mask,
                                               const struct X2dSubjCropBox *crop) {
    if (!t) return;
    if (det_count < 0) det_count = 0;
    if (det_count > X2D_SUBJ_MAX_BOXES) det_count = X2D_SUBJ_MAX_BOXES;
    int zoomed = (crop && crop->is_zoomed) ? 1 : 0;

    /* Drop slots whose category was disabled */
    for (int s = 0; s < X2D_SUBJ_TRACK_SLOTS; ++s) {
        if (!t->slots[s].active) continue;
        int keep = (t->slots[s].category == X2D_SUBJ_CAT_PET && (enabled_mask & X2D_SUBJ_MASK_PET)) ||
                   (t->slots[s].category == X2D_SUBJ_CAT_VEHICLE && (enabled_mask & X2D_SUBJ_MASK_VEHICLE));
        if (!keep) {
            if (t->locked_id == t->slots[s].track_id) t->locked_id = 0u;
            if (t->active_af_id == t->slots[s].track_id) t->active_af_id = 0u;
            t->slots[s].active = 0;
        }
    }

    int slot_matched[X2D_SUBJ_TRACK_SLOTS];
    int det_matched[X2D_SUBJ_MAX_BOXES];
    memset(slot_matched, 0, sizeof(slot_matched));
    memset(det_matched, 0, sizeof(det_matched));

    /* Greedy association: prefer highest IoU (same category), fallback to close center */
    for (;;) {
        int best_s = -1, best_d = -1;
        int32_t best_score = 0;
        for (int s = 0; s < X2D_SUBJ_TRACK_SLOTS; ++s) {
            if (!t->slots[s].active || slot_matched[s]) continue;
            int32_t scx = (t->slots[s].x1 + t->slots[s].x2) / 2;
            int32_t scy = (t->slots[s].y1 + t->slots[s].y2) / 2;
            for (int d = 0; d < det_count; ++d) {
                if (det_matched[d]) continue;
                if (dets[d].category != t->slots[s].category) continue;
                int32_t iou = x2d_st_iou_milli(
                    t->slots[s].x1, t->slots[s].y1, t->slots[s].x2, t->slots[s].y2,
                    dets[d].x1, dets[d].y1, dets[d].x2, dets[d].y2);
                int32_t dcx = (dets[d].x1 + dets[d].x2) / 2;
                int32_t dcy = (dets[d].y1 + dets[d].y2) / 2;
                int32_t dist = x2d_st_abs(dcx - scx) + x2d_st_abs(dcy - scy);
                int32_t score = 0;
                if (iou >= 180) {
                    score = 1000 + iou;
                } else if (dist < 1400) {
                    score = 1000 - (dist / 2);
                }
                if (score > best_score) {
                    best_score = score;
                    best_s = s;
                    best_d = d;
                }
            }
        }
        if (best_s < 0) break;
        slot_matched[best_s] = 1;
        det_matched[best_d] = 1;

        struct X2dSubjTrackSlot *sl = &t->slots[best_s];
        const struct X2dSubjectDet *dt = &dets[best_d];
        int32_t old_cx = (sl->x1 + sl->x2) / 2;
        int32_t old_cy = (sl->y1 + sl->y2) / 2;
        int32_t new_cx = (dt->x1 + dt->x2) / 2;
        int32_t new_cy = (dt->y1 + dt->y2) / 2;
        int32_t move = x2d_st_abs(new_cx - old_cx) + x2d_st_abs(new_cy - old_cy);
        int32_t alpha = (move >= 300) ? 78 : 55;
        int32_t inv = 100 - alpha;
        sl->x1 = (sl->x1 * inv + dt->x1 * alpha) / 100;
        sl->y1 = (sl->y1 * inv + dt->y1 * alpha) / 100;
        sl->x2 = (sl->x2 * inv + dt->x2 * alpha) / 100;
        sl->y2 = (sl->y2 * inv + dt->y2 * alpha) / 100;
        x2d_st_compute_aim(sl->x1, sl->y1, sl->x2, sl->y2, sl->category, &sl->aim_x, &sl->aim_y);
        sl->conf_milli = dt->conf_milli;
        sl->coco_cls = dt->coco_cls;
        sl->miss_frames = 0;
        if (sl->age_frames < 65000) sl->age_frames++;
        if (sl->age_frames >= 2 || sl->conf_milli >= X2D_SUBJ_INSTANT_CONF_MILLI) {
            sl->confirmed = 1u;
        }
    }

    /* Age unmatched slots selectively based on crop coverage */
    for (int s = 0; s < X2D_SUBJ_TRACK_SLOTS; ++s) {
        struct X2dSubjTrackSlot *sl = &t->slots[s];
        if (!sl->active || slot_matched[s]) continue;
        int32_t scx = (sl->x1 + sl->x2) / 2;
        int32_t scy = (sl->y1 + sl->y2) / 2;
        int32_t sw = sl->x2 - sl->x1;
        int32_t sh = sl->y2 - sl->y1;
        if (zoomed) {
            /* Do not penalize tracks lying outside the zoomed crop or too large for the crop */
            int32_t cw = crop->x2 - crop->x1;
            int32_t ch = crop->y2 - crop->y1;
            if (scx < crop->x1 + 200 || scx > crop->x2 - 200 ||
                scy < crop->y1 + 200 || scy > crop->y2 - 200 ||
                sw > (cw * 85) / 100 || sh > (ch * 85) / 100) {
                continue;
            }
        }
        sl->miss_frames++;
        int is_small = (sw < 1600 && sh < 1600);
        int grace = (sl->track_id == t->locked_id || sl->track_id == t->active_af_id)
                    ? (X2D_SUBJ_MISS_GRACE + 3)
                    : (is_small && !zoomed ? (X2D_SUBJ_MISS_GRACE + 2) : X2D_SUBJ_MISS_GRACE);
        if (!sl->confirmed) grace = 1; /* Unconfirmed low-conf candidates expire rapidly */
        if (sl->miss_frames > grace) {
            if (t->active_af_id == sl->track_id) t->active_af_id = 0u;
            if (t->locked_id == sl->track_id) t->locked_id = 0u;
            sl->active = 0;
        }
    }

    /* Spawn new slots for unmatched detections */
    for (int d = 0; d < det_count; ++d) {
        if (det_matched[d]) continue;
        int free_s = -1;
        for (int s = 0; s < X2D_SUBJ_TRACK_SLOTS; ++s) {
            if (!t->slots[s].active) { free_s = s; break; }
        }
        if (free_s < 0) break;
        struct X2dSubjTrackSlot *sl = &t->slots[free_s];
        sl->active = 1;
        sl->track_id = t->next_id++;
        if (t->next_id == 0u) t->next_id = 1u;
        sl->x1 = x2d_st_clamp(dets[d].x1, 0, 10000);
        sl->y1 = x2d_st_clamp(dets[d].y1, 0, 10000);
        sl->x2 = x2d_st_clamp(dets[d].x2, 0, 10000);
        sl->y2 = x2d_st_clamp(dets[d].y2, 0, 10000);
        sl->category = dets[d].category;
        sl->coco_cls = dets[d].coco_cls;
        sl->conf_milli = dets[d].conf_milli;
        sl->age_frames = 1;
        sl->miss_frames = 0;
        sl->confirmed = (sl->conf_milli >= X2D_SUBJ_INSTANT_CONF_MILLI) ? 1u : 0u;
        x2d_st_compute_aim(sl->x1, sl->y1, sl->x2, sl->y2, sl->category, &sl->aim_x, &sl->aim_y);
    }
}

static inline void x2d_subj_tracker_update(struct X2dSubjMultiTracker *t,
                                           const struct X2dSubjectDet *dets,
                                           int det_count,
                                           uint32_t enabled_mask) {
    struct X2dSubjCropBox full = {0, 0, 10000, 10000, 0};
    x2d_subj_tracker_update_roi(t, dets, det_count, enabled_mask, &full);
}

/* Pick best confirmed target for AF: locked_id > active_af_id > nearest to (af_x, af_y). */
static inline int x2d_subj_tracker_pick_primary(const struct X2dSubjMultiTracker *t,
                                                int32_t af_x, int32_t af_y,
                                                struct X2dSubjectBox *out_box) {
    if (!t) return 0;
    int best_s = -1;
    if (t->locked_id != 0u) {
        for (int s = 0; s < X2D_SUBJ_TRACK_SLOTS; ++s) {
            if (t->slots[s].active && t->slots[s].confirmed && t->slots[s].track_id == t->locked_id) {
                best_s = s;
                break;
            }
        }
    }
    if (best_s < 0 && t->active_af_id != 0u) {
        for (int s = 0; s < X2D_SUBJ_TRACK_SLOTS; ++s) {
            if (t->slots[s].active && t->slots[s].confirmed && t->slots[s].track_id == t->active_af_id) {
                best_s = s;
                break;
            }
        }
    }
    if (best_s < 0) {
        int64_t best_dist2 = (1LL << 60);
        for (int s = 0; s < X2D_SUBJ_TRACK_SLOTS; ++s) {
            const struct X2dSubjTrackSlot *sl = &t->slots[s];
            if (!sl->active || !sl->confirmed) continue;
            int64_t dx = (int64_t)sl->aim_x - (int64_t)af_x;
            int64_t dy = (int64_t)sl->aim_y - (int64_t)af_y;
            int64_t d2 = dx * dx + dy * dy;
            if (af_x >= sl->x1 && af_x <= sl->x2 && af_y >= sl->y1 && af_y <= sl->y2) {
                d2 /= 4;
            }
            if (d2 < best_dist2) {
                best_dist2 = d2;
                best_s = s;
            }
        }
    }
    if (best_s < 0) return 0;
    if (out_box) {
        const struct X2dSubjTrackSlot *sl = &t->slots[best_s];
        out_box->track_id = sl->track_id;
        out_box->x1 = sl->x1; out_box->y1 = sl->y1;
        out_box->x2 = sl->x2; out_box->y2 = sl->y2;
        out_box->aim_x = sl->aim_x; out_box->aim_y = sl->aim_y;
        out_box->conf_milli = sl->conf_milli;
        out_box->coco_cls = sl->coco_cls;
        out_box->category = sl->category;
        out_box->is_locked = (sl->track_id == t->locked_id) ? 1u : 0u;
        out_box->is_primary = 1u;
        out_box->age_frames = sl->age_frames;
    }
    return 1;
}

/* Compute next SAHI-lite crop window:
 *  - If tracking a small subject (< 24% span): zoom tightly onto it (2.8x box, min 36% crop -> ~2.8x optical boost)
 *    with periodic full-frame refresh every 4th idle frame.
 *  - Otherwise: alternate Full-Frame (even frames) and 44% Zoomed ROI around current AF point (odd frames)
 *    so tiny distant birds/planes near the photographer's aim point are detected at ~2.3x resolution! */
static inline struct X2dSubjCropBox x2d_subj_plan_next_crop(const struct X2dSubjMultiTracker *t,
                                                            int32_t af_x, int32_t af_y,
                                                            int afc_active, uint32_t frame_idx) {
    struct X2dSubjectBox prim;
    if (t && x2d_subj_tracker_pick_primary(t, af_x, af_y, &prim)) {
        int32_t bw = prim.x2 - prim.x1;
        int32_t bh = prim.y2 - prim.y1;
        int32_t max_dim = bw > bh ? bw : bh;
        if (max_dim < 2600) {
            /* Small distant target: keep telephoto zoom locked on it! */
            if (!afc_active && (frame_idx % 4u) == 0u) {
                return x2d_subj_make_crop(5000, 5000, 10000);
            }
            int32_t cx = (prim.x1 + prim.x2) / 2;
            int32_t cy = (prim.y1 + prim.y2) / 2;
            int32_t span = (max_dim * 30) / 10; /* 3.0x box margin for fast flight/motion */
            if (span < 3600) span = 3600;
            if (span > 6800) span = 6800;
            return x2d_subj_make_crop(cx, cy, span);
        }
        /* Large/medium target: full frame is already ideal */
        return x2d_subj_make_crop(5000, 5000, 10000);
    }
    /* No confirmed subject yet: check if there's an unconfirmed small candidate to immediately verify! */
    if (t) {
        for (int s = 0; s < X2D_SUBJ_TRACK_SLOTS; ++s) {
            const struct X2dSubjTrackSlot *sl = &t->slots[s];
            if (sl->active && !sl->confirmed) {
                int32_t bw = sl->x2 - sl->x1;
                int32_t bh = sl->y2 - sl->y1;
                int32_t max_dim = bw > bh ? bw : bh;
                if (max_dim < 2600) {
                    int32_t span = (max_dim * 30) / 10;
                    if (span < 3600) span = 3600;
                    return x2d_subj_make_crop((sl->x1 + sl->x2) / 2, (sl->y1 + sl->y2) / 2, span);
                }
            }
        }
    }
    /* Idle search: alternate Full-Frame (even) and 44% Zoomed ROI around AF point (odd) */
    if ((frame_idx & 1u) != 0u) {
        return x2d_subj_make_crop(af_x, af_y, 4400);
    }
    return x2d_subj_make_crop(5000, 5000, 10000);
}

static inline void x2d_subj_tracker_export(const struct X2dSubjMultiTracker *t,
                                           int32_t af_x, int32_t af_y,
                                           uint32_t seq, uint32_t enabled_mask,
                                           uint64_t timestamp_ms, uint32_t face_yielding,
                                           uint32_t last_infer_ms, uint32_t model_ready,
                                           struct X2dSubjectBoxesMsg *msg) {
    memset(msg, 0, sizeof(*msg));
    msg->magic = X2D_SUBJ_BOXES_MAGIC;
    msg->version = X2D_SUBJ_BOXES_VER;
    msg->seq = seq;
    msg->enabled_mask = enabled_mask;
    msg->timestamp_ms = timestamp_ms;
    msg->active_af_id = t ? t->active_af_id : 0u;
    msg->locked_id = t ? t->locked_id : 0u;
    msg->face_yielding = face_yielding;
    msg->last_infer_ms = last_infer_ms;
    msg->model_ready = model_ready;
    if (!t || enabled_mask == 0u || face_yielding) return;

    struct X2dSubjectBox primary;
    uint32_t primary_id = 0u;
    if (x2d_subj_tracker_pick_primary(t, af_x, af_y, &primary)) {
        primary_id = primary.track_id;
    }

    uint32_t out_n = 0u;
    for (int pass = 0; pass < 2 && out_n < X2D_SUBJ_MAX_BOXES; ++pass) {
        for (int s = 0; s < X2D_SUBJ_TRACK_SLOTS && out_n < X2D_SUBJ_MAX_BOXES; ++s) {
            const struct X2dSubjTrackSlot *sl = &t->slots[s];
            if (!sl->active || !sl->confirmed) continue;
            int is_prim = (sl->track_id == primary_id);
            if ((pass == 0) != is_prim) continue;
            struct X2dSubjectBox *b = &msg->boxes[out_n++];
            b->track_id = sl->track_id;
            b->x1 = sl->x1; b->y1 = sl->y1;
            b->x2 = sl->x2; b->y2 = sl->y2;
            b->aim_x = sl->aim_x; b->aim_y = sl->aim_y;
            b->conf_milli = sl->conf_milli;
            b->coco_cls = sl->coco_cls;
            b->category = sl->category;
            b->is_locked = (sl->track_id == t->locked_id) ? 1u : 0u;
            b->is_primary = is_prim ? 1u : 0u;
            b->age_frames = sl->age_frames;
        }
    }
    msg->count = out_n;
}

#endif
