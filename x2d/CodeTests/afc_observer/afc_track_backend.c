/* X2D 4.2.0: AF-C 3D-Tracking backend preload library (libx2d_afc_track.so).
 * Nikon 3D-Tracking UX:
 *   - Idle: initial AF box stays wherever user positioned it (zero overhead).
 *   - Half-press / AF-ON in AF-C (when enabled & Face/Eye AF not owning a face):
 *     locks onto subject in initial AF box, tracks in real time on liveview NV12
 *     frames (dcam_dequeue -> 160x120 YCbCr -> Staple-lite ZNCC + 3D Color +
 *     Kalman tracker in dedicated worker thread), updates CameraObjectImpl::setFocus_point
 *     on Qt main thread so both AF ROI (PDAF/CDAF) and LCD/EVF AF box follow live.
 *   - Full-press exposure: freezes template/tracking across shutter blackout.
 *   - Release half-press / AF-ON: stops tracking and restores exact initial AF point.
 *
 * Strict safety: zero modification to stock binaries; verifies every target prologue
 * and vtable/GOT slot before patching; runtime kill-switch via /blackbox/x2d-afc-tracking.txt. */
#define _GNU_SOURCE
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <link.h>
#include <pthread.h>
#include <sched.h>
#if defined(__ARM_NEON) || defined(__aarch64__)
#include <arm_neon.h>
#endif
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <time.h>
#include <unistd.h>

#include "afc_response_config.h"
#include "afc_track_config.h"
#include "afc_tracker_core.h"
#include "afc_roi_sharpness.h"
#include "afc_bus.h"
#include "x2d_subject_ipc.h"
#include "subject_tracker_core.h"

typedef uintptr_t U;

/* Exact X2D 4.2.0 camera-service offsets (verified against fw 4.2.0 sysroot) */
#define CS_VTABLE_FSM_BASE       0x7a25d0UL
#define CS_SLOT_START_SESSION    (CS_VTABLE_FSM_BASE + 0xd0UL)
#define CS_SLOT_STOP_SESSION     (CS_VTABLE_FSM_BASE + 0xd8UL)
#define CS_SLOT_START_EXPOSING   (CS_VTABLE_FSM_BASE + 0xe0UL)
#define CS_SLOT_STOP_EXPOSING    (CS_VTABLE_FSM_BASE + 0xe8UL)
#define CS_SLOT_FIND_FOCUS_START (CS_VTABLE_FSM_BASE + 0xf8UL)
#define CS_SLOT_FIND_FOCUS_STOP  (CS_VTABLE_FSM_BASE + 0x100UL)

#define CS_VTABLE_CAM_BASE       0x79df48UL
#define CS_SLOT_CAM_EVENT        (CS_VTABLE_CAM_BASE + 0x38UL)

/* Real hardware state-machine vtable slots (physical shutter half-press, AF-ON, full-press exposure) */
#define CS_SLOT_ST_AFC_ENTRY     (0x7a4638UL + 0x80UL) /* x2d::StateAfContinuousFocus::onHblEntry */
#define CS_SLOT_ST_AFC_EXIT      (0x7a4638UL + 0x88UL) /* x2d::StateAfContinuousFocus::onHblExit */
#define CS_SLOT_ST_SESS_INIT     (0x7a2938UL + 0x80UL) /* x2d::StateSessionInitial::onHblEntry */
#define CS_SLOT_ST_SESS_END      (0x7a2a88UL + 0x80UL) /* x2d::StateSessionEnd::onHblEntry */
#define CS_SLOT_ST_EXP_ENTRY     (0x7a3310UL + 0x80UL) /* x2d::StateGroupExposure::onHblEntry */
#define CS_SLOT_ST_EXP_EXIT      (0x7a3310UL + 0x88UL) /* x2d::StateGroupExposure::onHblExit */

#define CS_FN_START_SESSION      0x110c98UL
#define CS_FN_STOP_SESSION       0x111498UL
#define CS_FN_START_EXPOSING     0x1115f8UL
#define CS_FN_STOP_EXPOSING      0x1116c8UL
#define CS_FN_FIND_FOCUS_START   0x1119f8UL
#define CS_FN_FIND_FOCUS_STOP    0x112140UL
#define CS_FN_ST_AFC_ENTRY       0x134ab0UL
#define CS_FN_ST_AFC_EXIT        0x134b28UL
#define CS_FN_ST_SESS_INIT       0x121d40UL
#define CS_FN_ST_SESS_END        0x12f238UL
#define CS_FN_ST_EXP_ENTRY       0x124f38UL
#define CS_FN_ST_EXP_EXIT        0x0e1338UL
#define CS_FN_STATE_MACHINE      0x442a20UL
#define CS_FN_META_CAST          0x308788UL
#define CS_GOT_FSM_METAOBJ       0x7baad8UL
#define CS_FN_QOBJECT_EVENT      0x32ae88UL
#define CS_FN_SET_FOCUS_POINT    0x18d148UL
#define CS_FN_POST_EVENT         0x3020a0UL
#define CS_FN_QEVENT_CTOR        0x306bc8UL
#define CS_FN_EXPOSURE_STATUS    0x106e88UL
#define CS_FN_IN_SESSION         0x1093b8UL
#define CS_GOT_OPERATOR_NEW      0x7bf220UL

/* Offsets inside X2DCameraStateMachine & CameraObjectImpl */
#define FSM_OFF_CAM_PTR          0x920UL
#define FSM_OFF_FULL_PRESS       0x941UL
#define FSM_OFF_HALF_PRESS       0x942UL

#define CAM_VT_FACE_DETECTION    0x358UL
#define CAM_VT_FOCUS_MODE        0x3c0UL
#define CAM_VT_SET_FOCUS_POINT   0x3d8UL
#define CAM_VT_FOCUS_POINT       0x3e0UL
#define CAM_VT_FOCUS_SIZE        0x400UL

#define CAM_OFF_FACE_ID          0x1d8UL
#define CAM_OFF_FACE_X1          0x1e4UL
#define CAM_OFF_FACE_Y1          0x1e8UL
#define CAM_OFF_FACE_X2          0x1ecUL
#define CAM_OFF_FACE_Y2          0x1f0UL
#define CAM_OFF_FACE_ACTIVE      0x308UL

/* Exact libdcam_frwk.so GOT offsets (BIND_NOW verified) */
#define FRWK_GOT_MEM_MAP         0x13f940UL
#define FRWK_GOT_MEM_SYNC        0x13f948UL
#define FRWK_GOT_DCAM_DEQUEUE    0x13fea0UL

/* duss_frame_buffer_t offsets (verified from cam_comm_histogram_factory_create) */
#define FB_OFF_FLAGS_BYTE        0x03UL
#define FB_OFF_MEM_HANDLE        0x20UL
#define FB_OFF_PIXEL_FORMAT      0x28UL
#define FB_OFF_WIDTH             0x38UL
#define FB_OFF_HEIGHT            0x3cUL
#define FB_OFF_Y_STRIDE          0x40UL
#define FB_OFF_Y_OFFSET          0x44UL
#define FB_OFF_UV_STRIDE         0x50UL
#define FB_OFF_UV_OFFSET         0x54UL

#define DUSS_PIXFMT_NV12         2
#define X2D_TRACK_QEVENT_TYPE    1061 /* QEvent::User + 61 */

static U cs_base;
static U frwk_base;

/* Original function pointers */
static void (*orig_start_session)(void *, int, const void *);
static void (*orig_stop_session)(void *, const void *);
static void (*orig_start_exposing)(void *, const void *);
static void (*orig_stop_exposing)(void *, const void *);
static void (*orig_find_focus_start)(void *, const void *, int);
static void (*orig_find_focus_stop)(void *, const void *);
static void (*orig_st_afc_entry)(void *, void *);
static void (*orig_st_afc_exit)(void *, void *);
static void (*orig_st_sess_init)(void *, void *);
static void (*orig_st_sess_end)(void *, void *);
static void (*orig_st_exp_entry)(void *, void *);
static void (*orig_st_exp_exit)(void *, void *);
static void *(*fn_state_machine)(const void *);
static void *(*fn_meta_cast)(const void *, const void *);
static const void *g_fsm_meta_obj;
static uint8_t (*orig_cam_event)(void *, void *);
static void (*fn_set_focus_point)(void *, unsigned int);
static void (*fn_post_event)(void *, void *, int);
static void (*fn_qevent_ctor)(void *, int);
static int (*fn_exposure_status)(const void *);
static int (*fn_in_session)(const void *);
static void *(*fn_operator_new)(size_t);

static int (*orig_dcam_dequeue)(void *, void *, void **);
static int (*fn_mem_map)(void *, void **);
static int (*fn_phase_get_z_state)(struct X2dAfZState *);
static uint32_t g_xy_seq;
static struct X2dAfXyState g_xy_state;
static uint64_t g_xy_target_switch_us;
static int32_t g_xy_scale_rate_milli;
static uint32_t g_tel_tpl_freeze_frames;
static int (*fn_mem_sync)(void *, int);

/* Shared runtime state */
static int g_config_enabled = X2D_AFC_TRACK_DEFAULT;
static int g_track_active = 0;        /* 1 while AF-C 3D-Tracking session is active */
static int g_afc_session_active = 0;  /* 1 during ANY AF-C half-press session (for passive ROI sharpness) */
static int g_exposing = 0;            /* 1 while shutter full-press exposure is in flight */
static uint32_t g_session_gen = 0;    /* Increments on every session start/stop */
static uint64_t g_last_move_us = 0;   /* Exported to libx2d_afc_phase.so */
static int g_face_active = 0;         /* Exported to libx2d_afc_phase.so for Face/Eye AF precision */

/* Active AF ROI (0..10000) & lock-free seqlock passive ROI sharpness snapshot */
static int32_t g_cur_roi_nx = 5000, g_cur_roi_ny = 5000, g_cur_roi_nw = 1000, g_cur_roi_nh = 1000;
static void *g_session_cam = NULL;    /* Active CameraObjectImpl* during AF-C session (for live face ROI) */
static int32_t g_last_face_nx = 5000, g_last_face_ny = 5000;
static uint32_t g_sharp_seq = 0;
static struct X2dRoiSharpness g_roi_sharp;
static uint64_t g_last_sharp_us = 0;

/* Qt-main-thread session bookkeeping */
static pthread_mutex_t g_session_mtx = PTHREAD_MUTEX_INITIALIZER;
static void *g_active_cam = NULL;
static uint32_t g_saved_initial_point = 0;
static int32_t g_init_nx = 5000, g_init_ny = 5000, g_init_nw = 1000, g_init_nh = 1000;
static uint32_t g_pending_point = 0;
static uint32_t g_pending_gen = 0;
static int g_event_in_flight = 0;
static int32_t g_last_pushed_nx = 5000, g_last_pushed_ny = 5000;

/* Single-slot handoff from dcam_dequeue -> background tracker worker (never queues!) */
static pthread_mutex_t g_frame_mtx = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t  g_frame_cv  = PTHREAD_COND_INITIALIZER;
static struct X2dTrackFrame g_slot_frame;
static int g_slot_ready = 0;
static int g_slot_busy = 0;           /* 1 while worker is copying/processing */
static uint32_t g_slot_gen = 0;

/* Stream deduplication (protected by dcam_dequeue fast check) */
static void *g_ml_stream = NULL;
static uint64_t g_ml_last_us = 0;
static uint64_t g_hires_last_us = 0;
static void *g_lv_stream = NULL;
static uint64_t g_last_grab_us = 0;
static uint8_t g_motion_grid[X2D_MOTION_GRID_N];
static int g_motion_grid_valid = 0;
static int32_t g_motion_grid_w = 0;
static int32_t g_motion_grid_h = 0;

/* Dedicated tracker state (owned exclusively by worker thread) */
static struct X2dTracker g_tracker;
static struct X2dTrackFrame g_work_frame;
static uint32_t g_worker_gen = 0;
static int g_response_mode = X2D_AFC_MODE_MEDIUM;

/* On-camera Pet & Vehicle/Aircraft subject detector state (YOLO11n FP16 NCNN via dlopen) */
#define X2D_SUBJ_IN_W 320
#define X2D_SUBJ_IN_H 240
static uint32_t g_subj_mask = 0u;
static int g_face_mode_enabled = 0; /* 1 when stock Face / Face+Eye mode is ON -> disables ALL object detection */
static int g_multishot_busy = 0;    /* 1 while MultiShot 400MP/1600MP is capturing/merging -> unloads YOLO11n */
static int g_subj_af_active = 0;
static int32_t g_idle_af_x = 5000, g_idle_af_y = 5000;

static pthread_mutex_t g_subj_frame_mtx = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t  g_subj_frame_cv  = PTHREAD_COND_INITIALIZER;
static uint8_t g_subj_slot_y[X2D_SUBJ_IN_W * X2D_SUBJ_IN_H];
static uint8_t g_subj_slot_uv[X2D_SUBJ_IN_W * (X2D_SUBJ_IN_H / 2)];
static uint8_t g_subj_work_y[X2D_SUBJ_IN_W * X2D_SUBJ_IN_H];
static uint8_t g_subj_work_uv[X2D_SUBJ_IN_W * (X2D_SUBJ_IN_H / 2)];
static struct X2dSubjCropBox g_subj_next_crop = {0, 0, 10000, 10000, 0};
static struct X2dSubjCropBox g_subj_slot_crop = {0, 0, 10000, 10000, 0};
static struct X2dSubjCropBox g_subj_work_crop = {0, 0, 10000, 10000, 0};
static int g_subj_slot_ready = 0;
static int g_subj_slot_busy = 0;
static int g_subj_wake_unload = 0;
static uint64_t g_subj_last_grab_us = 0;

static pthread_mutex_t g_subj_trk_mtx = PTHREAD_MUTEX_INITIALIZER;
static struct X2dSubjMultiTracker g_subj_trk;
static uint32_t g_subj_pub_seq = 0;
static uint32_t g_subj_cmd_last_seq = 0;
static uint32_t g_subj_frame_idx = 0;

/* Re-anchor handoff from YOLO11n (~16 FPS) -> 60Hz tracker worker */
static uint32_t g_subj_reanchor_seq = 0;
static uint32_t g_subj_reanchor_gen = 0;
static int32_t g_subj_reanchor_x = 5000, g_subj_reanchor_y = 5000;
static int32_t g_subj_reanchor_w = 1000, g_subj_reanchor_h = 1000;
static uint32_t g_worker_reanchor_seq = 0;

/* Subject detector telemetry */
static uint32_t g_tel_subj_ready = 0;
static uint32_t g_tel_subj_frames = 0;
static uint32_t g_tel_subj_count = 0;
static uint32_t g_tel_subj_infer_ms = 0;
static uint32_t g_tel_subj_locked = 0;
static uint32_t g_tel_subj_af_id = 0;
static uint32_t g_tel_subj_zoom = 0;
static uint32_t g_tel_subj_grab_us = 0;
static uint32_t g_tel_subj_grab_max_us = 0;

/* Telemetry counters */
static uint32_t g_tel_sessions = 0;
static uint32_t g_tel_resets = 0;
static uint32_t g_tel_afc_entries = 0;
static uint32_t g_tel_face_defers = 0;
static uint32_t g_tel_frames_ok = 0;
static uint32_t g_tel_frames_drop = 0;
static uint32_t g_tel_updates_sent = 0;
static uint32_t g_tel_pan_events = 0;
static uint32_t g_tel_map_fail = 0;
static uint32_t g_tel_last_us = 0;
static uint32_t g_tel_max_us = 0;
static int32_t  g_tel_src_w = 0;
static int32_t  g_tel_src_h = 0;
static int32_t  g_tel_state = X2D_TRK_IDLE;
static int32_t  g_tel_score_milli = 0;
static int32_t  g_tel_psr_centi = 0;
static int32_t  g_tel_out_x = 5000;
static int32_t  g_tel_out_y = 5000;

static uint64_t now_us(void) {
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) return 0;
    return (uint64_t)ts.tv_sec * 1000000ULL + (uint64_t)ts.tv_nsec / 1000ULL;
}

#ifndef SCHED_IDLE
#define SCHED_IDLE 5
#endif

static void set_subject_thread_idle_policy(void) {
    /* On X2D's 4-core Cortex-A55 PREEMPT_RT kernel, SCHED_IDLE + nice +19 guarantees YOLO11n
     * yields within microseconds to weston (SCHED_FIFO), camera-gui (nice -15), camera-service
     * (nice -5), and tracker_worker_thread (nice 0) across all 4 cores — zero LiveView drops! */
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    (void)sched_setscheduler(0, SCHED_IDLE, &sp);
    (void)setpriority(PRIO_PROCESS, 0, 19);
}

/* Check whether 400MP/1600MP MultiShot capture or synthesis is currently active */
static int read_multishot_busy(void) {
    int fd = open("/tmp/x2d-pixel-overclock/status.json", O_RDONLY | O_CLOEXEC | O_NOFOLLOW);
    if (fd < 0) return 0;
    char buf[768];
    ssize_t n = read(fd, buf, sizeof(buf) - 1);
    close(fd);
    if (n <= 0) return 0;
    buf[n] = '\0';
    return (strstr(buf, "\"busy\":true") != NULL || strstr(buf, "\"preparing\":true") != NULL) ? 1 : 0;
}

static void publish_subject_boxes(const struct X2dSubjectBoxesMsg *msg) {
    int fd = open("/tmp/x2d-subject-boxes.next",
                  O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC | O_NOFOLLOW, 0644);
    if (fd < 0) return;
    ssize_t w = write(fd, msg, sizeof(*msg));
    close(fd);
    if (w == (ssize_t)sizeof(*msg)) {
        rename("/tmp/x2d-subject-boxes.next", X2D_SUBJ_BOXES_PATH);
    } else {
        unlink("/tmp/x2d-subject-boxes.next");
    }
}

static void poll_subject_cmd_locked(void) {
    int fd = open(X2D_SUBJ_CMD_PATH, O_RDONLY | O_CLOEXEC | O_NOFOLLOW);
    if (fd < 0) return;
    char buf[96];
    ssize_t n = read(fd, buf, sizeof(buf) - 1);
    close(fd);
    if (n <= 0) return;
    buf[n] = '\0';
    unsigned seq = 0, cmd = 0, tid = 0;
    if (sscanf(buf, "X2DSUBC1 %u %u %u", &seq, &cmd, &tid) != 3) return;
    if (seq == 0u || seq == g_subj_cmd_last_seq) return;
    g_subj_cmd_last_seq = seq;
    if (cmd == X2D_SUBJ_CMD_LOCK && tid != 0u) {
        x2d_subj_tracker_set_lock(&g_subj_trk, tid);
    } else if (cmd == X2D_SUBJ_CMD_UNLOCK) {
        x2d_subj_tracker_set_lock(&g_subj_trk, 0u);
    }
}

/* Anti-aliased 2x2 area-averaged NV12 crop -> 320x240 NV12 (< 0.08 ms NEON full-frame, < 0.25 ms crop).
 * Eliminates nearest-neighbor aliasing/moire on small birds and distant aircraft without stalling LiveView. */
static int extract_nv12_crop_aa_320x240(const uint8_t *y_plane, int y_stride,
                                        const uint8_t *uv_plane, int uv_stride,
                                        int src_w, int src_h,
                                        const struct X2dSubjCropBox *crop,
                                        uint8_t *dst_y, uint8_t *dst_uv) {
    if (!y_plane || !uv_plane || !dst_y || !dst_uv) return 0;
    if (src_w < 64 || src_h < 48 || y_stride < src_w || uv_stride < src_w) return 0;

    int cx1 = 0, cy1 = 0, cw = src_w, ch = src_h;
    if (crop && crop->is_zoomed) {
        cx1 = (int)(((int64_t)crop->x1 * src_w) / 10000LL) & ~1;
        cy1 = (int)(((int64_t)crop->y1 * src_h) / 10000LL) & ~1;
        int cx2 = (int)(((int64_t)crop->x2 * src_w) / 10000LL) & ~1;
        int cy2 = (int)(((int64_t)crop->y2 * src_h) / 10000LL) & ~1;
        if (cx1 < 0) cx1 = 0;
        if (cy1 < 0) cy1 = 0;
        if (cx2 > src_w) cx2 = src_w & ~1;
        if (cy2 > src_h) cy2 = src_h & ~1;
        cw = cx2 - cx1;
        ch = cy2 - cy1;
        if (cw < 64 || ch < 48) { cx1 = 0; cy1 = 0; cw = src_w; ch = src_h; }
    }

#if defined(__ARM_NEON) || defined(__aarch64__)
    /* Fast exact 2x2 NEON path for 640x480 liveview_ml -> 320x240 (< 0.08 ms on Cortex-A55) */
    if (cx1 == 0 && cy1 == 0 && cw == X2D_SUBJ_IN_W * 2 && ch == X2D_SUBJ_IN_H * 2) {
        for (int dy = 0; dy < X2D_SUBJ_IN_H; ++dy) {
            const uint8_t *r0 = y_plane + (size_t)(dy * 2) * (size_t)y_stride;
            const uint8_t *r1 = r0 + (size_t)y_stride;
            uint8_t *drow = dst_y + (size_t)dy * X2D_SUBJ_IN_W;
            for (int dx = 0; dx < X2D_SUBJ_IN_W; dx += 16) {
                uint8x16x2_t p0 = vld2q_u8(r0 + dx * 2);
                uint8x16x2_t p1 = vld2q_u8(r1 + dx * 2);
                uint8x16_t a0 = vrhaddq_u8(p0.val[0], p0.val[1]);
                uint8x16_t a1 = vrhaddq_u8(p1.val[0], p1.val[1]);
                vst1q_u8(drow + dx, vrhaddq_u8(a0, a1));
            }
        }
        const int uv_h = X2D_SUBJ_IN_H / 2;
        const int uv_w_pairs = X2D_SUBJ_IN_W / 2;
        for (int dy = 0; dy < uv_h; ++dy) {
            const uint16_t *srow = (const uint16_t *)(uv_plane + (size_t)(dy * 2) * (size_t)uv_stride);
            uint16_t *drow = (uint16_t *)(dst_uv + (size_t)dy * X2D_SUBJ_IN_W);
            for (int dx = 0; dx < uv_w_pairs; dx += 8) {
                uint16x8x2_t p = vld2q_u16(srow + dx * 2);
                vst1q_u16(drow + dx, p.val[0]);
            }
        }
        return 1;
    }
#endif

    const int max_x = src_w - 2;
    const int max_y = src_h - 2;
    const uint32_t sx_step = ((uint32_t)cw << 16) / X2D_SUBJ_IN_W;
    const uint32_t sy_step = ((uint32_t)ch << 16) / X2D_SUBJ_IN_H;
    const int do_2x2 = (cw >= X2D_SUBJ_IN_W + 64 && ch >= X2D_SUBJ_IN_H + 48);

    /* Precompute X lookup table once before the Y loop (3x faster on 1944x1248 crops) */
    int sx_lut[X2D_SUBJ_IN_W];
    uint32_t fx = sx_step >> 1;
    const int x_cap = do_2x2 ? max_x : (src_w - 1);
    for (int dx = 0; dx < X2D_SUBJ_IN_W; ++dx, fx += sx_step) {
        int sx = cx1 + (int)(fx >> 16);
        if (sx > x_cap) sx = x_cap;
        sx_lut[dx] = sx;
    }

    uint32_t fy = sy_step >> 1;
    for (int dy = 0; dy < X2D_SUBJ_IN_H; ++dy, fy += sy_step) {
        int sy = cy1 + (int)(fy >> 16);
        if (sy > max_y) sy = max_y;
        const uint8_t *r0 = y_plane + (size_t)sy * (size_t)y_stride;
        const uint8_t *r1 = r0 + (size_t)y_stride;
        uint8_t *drow = dst_y + (size_t)dy * X2D_SUBJ_IN_W;
        if (do_2x2) {
            for (int dx = 0; dx < X2D_SUBJ_IN_W; ++dx) {
                int sx = sx_lut[dx];
                drow[dx] = (uint8_t)(((unsigned)r0[sx] + r0[sx + 1] + r1[sx] + r1[sx + 1] + 2u) >> 2);
            }
        } else {
            for (int dx = 0; dx < X2D_SUBJ_IN_W; ++dx) {
                drow[dx] = r0[sx_lut[dx]];
            }
        }
    }

    const int uv_h = X2D_SUBJ_IN_H / 2;
    const int uv_w_pairs = X2D_SUBJ_IN_W / 2;
    const int src_uv_x0 = cx1 >> 1;
    const int src_uv_y0 = cy1 >> 1;
    const int src_uv_w = cw >> 1;
    const int src_uv_h = ch >> 1;
    const int max_uv_y = (src_h >> 1) - 1;
    const int max_uv_x = (src_w >> 1) - 1;
    const uint32_t uvy_step = ((uint32_t)src_uv_h << 16) / (uint32_t)uv_h;
    const uint32_t uvx_step = ((uint32_t)src_uv_w << 16) / (uint32_t)uv_w_pairs;

    int uvx_lut[X2D_SUBJ_IN_W / 2];
    uint32_t fux = uvx_step >> 1;
    for (int dx = 0; dx < uv_w_pairs; ++dx, fux += uvx_step) {
        int sp = src_uv_x0 + (int)(fux >> 16);
        if (sp > max_uv_x) sp = max_uv_x;
        uvx_lut[dx] = sp;
    }

    uint32_t fuy = uvy_step >> 1;
    for (int dy = 0; dy < uv_h; ++dy, fuy += uvy_step) {
        int sy = src_uv_y0 + (int)(fuy >> 16);
        if (sy > max_uv_y) sy = max_uv_y;
        const uint16_t *srow = (const uint16_t *)(uv_plane + (size_t)sy * (size_t)uv_stride);
        uint16_t *drow = (uint16_t *)(dst_uv + (size_t)dy * X2D_SUBJ_IN_W);
        for (int dx = 0; dx < uv_w_pairs; ++dx) {
            drow[dx] = srow[uvx_lut[dx]];
        }
    }
    return 1;
}

/* Exported cooperation symbols for libx2d_afc_phase.so */
__attribute__((visibility("default")))
uint64_t x2d_afc_track_last_move_us(void) {
    return __atomic_load_n(&g_last_move_us, __ATOMIC_ACQUIRE);
}

__attribute__((visibility("default")))
int x2d_afc_track_face_active(void) {
    return __atomic_load_n(&g_face_active, __ATOMIC_ACQUIRE);
}

__attribute__((visibility("default")))
int x2d_afc_track_session_active(void) {
    return __atomic_load_n(&g_afc_session_active, __ATOMIC_ACQUIRE);
}

static inline void publish_roi_sharpness(const struct X2dRoiSharpness *s) {
    uint32_t seq = __atomic_load_n(&g_sharp_seq, __ATOMIC_RELAXED);
    __atomic_store_n(&g_sharp_seq, seq + 1u, __ATOMIC_RELEASE);
    g_roi_sharp = *s;
    __atomic_store_n(&g_sharp_seq, seq + 2u, __ATOMIC_RELEASE);
}

static inline void compute_and_publish_sharpness(const uint8_t *y_plane, int y_stride,
                                                 int w, int h, uint64_t ts) {
    struct X2dRoiSharpness sh;
    if (!afc_compute_roi_sharpness(y_plane, y_stride, w, h,
                                   __atomic_load_n(&g_cur_roi_nx, __ATOMIC_RELAXED),
                                   __atomic_load_n(&g_cur_roi_ny, __ATOMIC_RELAXED),
                                   __atomic_load_n(&g_cur_roi_nw, __ATOMIC_RELAXED),
                                   __atomic_load_n(&g_cur_roi_nh, __ATOMIC_RELAXED),
                                   ts, &sh)) {
        return;
    }
    if (w != g_motion_grid_w || h != g_motion_grid_h) {
        g_motion_grid_valid = 0;
        g_motion_grid_w = w;
        g_motion_grid_h = h;
    }
    sh.frame_motion_milli = afc_compute_frame_motion_milli(
        y_plane, y_stride, w, h, g_motion_grid, &g_motion_grid_valid);
    publish_roi_sharpness(&sh);
    __atomic_store_n(&g_last_sharp_us, ts, __ATOMIC_RELAXED);
}

__attribute__((visibility("default")))
int x2d_afc_track_get_sharpness(struct X2dRoiSharpness *out) {
    if (!out) return 0;
    for (int tries = 0; tries < 4; ++tries) {
        uint32_t s1 = __atomic_load_n(&g_sharp_seq, __ATOMIC_ACQUIRE);
        if (s1 == 0u || (s1 & 1u) != 0u) continue;
        struct X2dRoiSharpness snap = g_roi_sharp;
        uint32_t s2 = __atomic_load_n(&g_sharp_seq, __ATOMIC_ACQUIRE);
        if (s1 == s2) {
            *out = snap;
            return 1;
        }
    }
    return 0;
}

static inline void publish_xy_state(const struct X2dAfXyState *s) {
    uint32_t seq = __atomic_load_n(&g_xy_seq, __ATOMIC_RELAXED);
    __atomic_store_n(&g_xy_seq, seq + 1u, __ATOMIC_RELEASE);
    g_xy_state = *s;
    __atomic_store_n(&g_xy_seq, seq + 2u, __ATOMIC_RELEASE);
}

__attribute__((visibility("default")))
int x2d_afc_track_get_xy_state(struct X2dAfXyState *out) {
    if (!out) return 0;
    for (int tries = 0; tries < 4; ++tries) {
        uint32_t s1 = __atomic_load_n(&g_xy_seq, __ATOMIC_ACQUIRE);
        if (s1 == 0u || (s1 & 1u) != 0u) continue;
        struct X2dAfXyState snap = g_xy_state;
        uint32_t s2 = __atomic_load_n(&g_xy_seq, __ATOMIC_ACQUIRE);
        if (s1 == s2) {
            *out = snap;
            return 1;
        }
    }
    return 0;
}

static int cam_focus_mode(void *cam) {
    if (!cam) return -1;
    U *vt = *(U **)cam;
    if (!vt) return -1;
    int (*fn)(const void *) = (int (*)(const void *))vt[CAM_VT_FOCUS_MODE / 8];
    return fn ? (fn(cam) & 0xff) : -1;
}

static unsigned int cam_focus_point(void *cam) {
    if (!cam) return (5000u << 16) | 5000u;
    U *vt = *(U **)cam;
    unsigned int (*fn)(const void *) = (unsigned int (*)(const void *))vt[CAM_VT_FOCUS_POINT / 8];
    return fn ? fn(cam) : ((5000u << 16) | 5000u);
}

static unsigned int cam_focus_size(void *cam) {
    if (!cam) return (1000u << 16) | 1000u;
    U *vt = *(U **)cam;
    unsigned int (*fn)(const void *) = (unsigned int (*)(const void *))vt[CAM_VT_FOCUS_SIZE / 8];
    return fn ? fn(cam) : ((1000u << 16) | 1000u);
}

static int cam_face_mode_on(void *cam) {
    if (!cam) return 0;
    U *vt = *(U **)cam;
    if (!vt) return 0;
    int (*fn_fd)(const void *) = (int (*)(const void *))vt[CAM_VT_FACE_DETECTION / 8];
    if (!fn_fd) return 0;
    int fm = fn_fd(cam) & 0xff;
    return (fm == 1 || fm == 2) ? 1 : 0;
}

static int cam_face_owns_roi(void *cam) {
    if (!cam_face_mode_on(cam)) return 0;
    const uint8_t *b = (const uint8_t *)cam;
    if (b[CAM_OFF_FACE_ACTIVE] == 0) return 0;
    int32_t fid = *(const int32_t *)(b + CAM_OFF_FACE_ID);
    /* Matches CameraObjectImpl::updateActiveFocusRegion: cmn w8,#3; b.hi */
    if (fid == -1 || fid == -2) return 0;
    int32_t x1 = *(const int32_t *)(b + CAM_OFF_FACE_X1);
    int32_t y1 = *(const int32_t *)(b + CAM_OFF_FACE_Y1);
    int32_t x2 = *(const int32_t *)(b + CAM_OFF_FACE_X2);
    int32_t y2 = *(const int32_t *)(b + CAM_OFF_FACE_Y2);
    return (x1 <= x2 && y1 <= y2);
}

static void update_face_roi_from_cam(void *cam, uint64_t ts) {
    if (!cam) return;
    const uint8_t *b = (const uint8_t *)cam;
    if (b[CAM_OFF_FACE_ACTIVE] == 0) return;
    int32_t fid = *(const int32_t *)(b + CAM_OFF_FACE_ID);
    if (fid == -1 || fid == -2) return;
    int32_t x1 = *(const int32_t *)(b + CAM_OFF_FACE_X1);
    int32_t y1 = *(const int32_t *)(b + CAM_OFF_FACE_Y1);
    int32_t x2 = *(const int32_t *)(b + CAM_OFF_FACE_X2);
    int32_t y2 = *(const int32_t *)(b + CAM_OFF_FACE_Y2);
    if (x1 < 0 || y1 < 0 || x2 > 10000 || y2 > 10000 || x1 > x2 || y1 > y2) return;
    int32_t cx = (x1 + x2) / 2;
    int32_t cy = (y1 + y2) / 2;
    int32_t rw = x2 - x1;
    int32_t rh = y2 - y1;
    if (rw < 400) rw = 400;
    if (rh < 400) rh = 400;
    if (rw > 4000) rw = 4000;
    if (rh > 4000) rh = 4000;
    __atomic_store_n(&g_cur_roi_nx, cx, __ATOMIC_RELAXED);
    __atomic_store_n(&g_cur_roi_ny, cy, __ATOMIC_RELAXED);
    __atomic_store_n(&g_cur_roi_nw, rw, __ATOMIC_RELAXED);
    __atomic_store_n(&g_cur_roi_nh, rh, __ATOMIC_RELAXED);
    if (ts == 0) {
        /* Session start: seed anchor without flagging spurious motion */
        __atomic_store_n(&g_last_face_nx, cx, __ATOMIC_RELAXED);
        __atomic_store_n(&g_last_face_ny, cy, __ATOMIC_RELAXED);
        return;
    }
    int32_t prev_x = __atomic_load_n(&g_last_face_nx, __ATOMIC_RELAXED);
    int32_t prev_y = __atomic_load_n(&g_last_face_ny, __ATOMIC_RELAXED);
    int32_t dx = cx - prev_x; if (dx < 0) dx = -dx;
    int32_t dy = cy - prev_y; if (dy < 0) dy = -dy;
    /* Ignore <2.6% ML bounding-box jitter so stationary faces stay rock-steady under Silent-Hold;
     * real lateral/approaching face motion (>= 260 in 0..10000) immediately wakes responsive AF-C. */
    if (dx >= 260 || dy >= 260) {
        __atomic_store_n(&g_last_face_nx, cx, __ATOMIC_RELAXED);
        __atomic_store_n(&g_last_face_ny, cy, __ATOMIC_RELAXED);
        __atomic_store_n(&g_last_move_us, ts, __ATOMIC_RELEASE);
    }
}

static void session_begin_on_main(void *fsm) {
    if (!fsm) return;
    void *cam = *(void **)((uint8_t *)fsm + FSM_OFF_CAM_PTR);
    if (!cam) return;
    if (cam_focus_mode(cam) != 2) {
        __atomic_store_n(&g_face_active, 0, __ATOMIC_RELEASE);
        __atomic_store_n(&g_session_cam, NULL, __ATOMIC_RELEASE);
        __atomic_store_n(&g_afc_session_active, 0, __ATOMIC_RELEASE);
        return; /* AF-C ONLY */
    }

    int face_mode = cam_face_mode_on(cam);
    __atomic_store_n(&g_face_mode_enabled, face_mode, __ATOMIC_RELEASE);
    int face_owns = face_mode ? cam_face_owns_roi(cam) : 0;
    __atomic_store_n(&g_face_active, face_owns ? 1 : 0, __ATOMIC_RELEASE);
    __atomic_store_n(&g_session_cam, cam, __ATOMIC_RELEASE);

    /* Always capture active AF ROI & enable zero-motion passive ROI sharpness during AF-C */
    unsigned int init_pt = cam_focus_point(cam);
    unsigned int init_sz = cam_focus_size(cam);
    int32_t inx = (int32_t)(init_pt & 0xffffu);
    int32_t iny = (int32_t)((init_pt >> 16) & 0xffffu);
    int32_t inw = (int32_t)(init_sz & 0xffffu);
    int32_t inh = (int32_t)((init_sz >> 16) & 0xffffu);
    if (inx > 10000) inx = 5000;
    if (iny > 10000) iny = 5000;
    if (inw < 200 || inw > 5000) inw = 1000;
    if (inh < 200 || inh > 5000) inh = 1000;
    __atomic_store_n(&g_cur_roi_nx, inx, __ATOMIC_RELAXED);
    __atomic_store_n(&g_cur_roi_ny, iny, __ATOMIC_RELAXED);
    __atomic_store_n(&g_cur_roi_nw, inw, __ATOMIC_RELAXED);
    __atomic_store_n(&g_cur_roi_nh, inh, __ATOMIC_RELAXED);
    __atomic_store_n(&g_idle_af_x, inx, __ATOMIC_RELAXED);
    __atomic_store_n(&g_idle_af_y, iny, __ATOMIC_RELAXED);
    if (face_owns) {
        update_face_roi_from_cam(cam, 0);
    }
    __atomic_store_n(&g_xy_target_switch_us, now_us(), __ATOMIC_RELEASE);
    __atomic_store_n(&g_xy_scale_rate_milli, 0, __ATOMIC_RELAXED);
    __atomic_store_n(&g_afc_session_active, 1, __ATOMIC_RELEASE);

    /* Pet / Vehicle subject AF ONLY when stock Face/Eye detection mode is OFF */
    int subj_acquired = 0;
    struct X2dSubjectBox subj_prim;
    memset(&subj_prim, 0, sizeof(subj_prim));
    if (!face_mode && __atomic_load_n(&g_subj_mask, __ATOMIC_ACQUIRE) != 0u) {
        pthread_mutex_lock(&g_subj_trk_mtx);
        x2d_subj_tracker_set_mode(&g_subj_trk, __atomic_load_n(&g_response_mode, __ATOMIC_ACQUIRE));
        poll_subject_cmd_locked();
        if (x2d_subj_tracker_pick_primary(&g_subj_trk, inx, iny, &subj_prim)) {
            g_subj_trk.active_af_id = subj_prim.track_id;
            g_subj_trk.last_primary_id = subj_prim.track_id;
            subj_acquired = 1;
        }
        pthread_mutex_unlock(&g_subj_trk_mtx);
    }

    if (!__atomic_load_n(&g_config_enabled, __ATOMIC_ACQUIRE) && !subj_acquired) return;

    if (face_owns) {
        __atomic_add_fetch(&g_tel_face_defers, 1, __ATOMIC_RELAXED);
        return;
    }

    pthread_mutex_lock(&g_session_mtx);
    if (!__atomic_load_n(&g_track_active, __ATOMIC_ACQUIRE)) {
        unsigned int pt = init_pt;
        int32_t nx = inx, ny = iny, nw = inw, nh = inh;
        if (subj_acquired) {
            nx = x2d_trk_clampi(subj_prim.aim_x, 0, 10000);
            ny = x2d_trk_clampi(subj_prim.aim_y, 0, 10000);
            nw = x2d_trk_clampi(subj_prim.x2 - subj_prim.x1, 600, 3500);
            nh = x2d_trk_clampi(subj_prim.y2 - subj_prim.y1, 600, 3500);
            __atomic_store_n(&g_cur_roi_nx, nx, __ATOMIC_RELAXED);
            __atomic_store_n(&g_cur_roi_ny, ny, __ATOMIC_RELAXED);
            __atomic_store_n(&g_cur_roi_nw, nw, __ATOMIC_RELAXED);
            __atomic_store_n(&g_cur_roi_nh, nh, __ATOMIC_RELAXED);
            __atomic_store_n(&g_subj_af_active, 1, __ATOMIC_RELEASE);
            __atomic_store_n(&g_tel_subj_af_id, subj_prim.track_id, __ATOMIC_RELAXED);
        } else {
            __atomic_store_n(&g_subj_af_active, 0, __ATOMIC_RELEASE);
            __atomic_store_n(&g_tel_subj_af_id, 0u, __ATOMIC_RELAXED);
        }

        g_active_cam = cam;
        g_saved_initial_point = pt;
        g_init_nx = nx;
        g_init_ny = ny;
        g_init_nw = nw;
        g_init_nh = nh;
        g_last_pushed_nx = nx;
        g_last_pushed_ny = ny;
        g_event_in_flight = 0;

        uint32_t gen = __atomic_add_fetch(&g_session_gen, 1, __ATOMIC_ACQ_REL);
        g_pending_gen = gen;
        __atomic_store_n(&g_exposing, 0, __ATOMIC_RELEASE);
        __atomic_store_n(&g_track_active, 1, __ATOMIC_RELEASE);
        __atomic_add_fetch(&g_tel_sessions, 1, __ATOMIC_RELAXED);
        __atomic_store_n(&g_tel_out_x, nx, __ATOMIC_RELAXED);
        __atomic_store_n(&g_tel_out_y, ny, __ATOMIC_RELAXED);
        /* Rev 27: Immediately publish initial tracked ROI onto lock-free XY->Z bus
         * so even the very first PDAF frame uses zero-lag coordinates! */
        struct X2dAfXyState init_xys;
        memset(&init_xys, 0, sizeof(init_xys));
        init_xys.ts_us = now_us();
        init_xys.target_switch_us = __atomic_load_n(&g_xy_target_switch_us, __ATOMIC_ACQUIRE);
        init_xys.roi_norm_x = nx;
        init_xys.roi_norm_y = ny;
        init_xys.roi_norm_w = nw;
        init_xys.roi_norm_h = nh;
        init_xys.track_state = X2D_TRK_LOCKED;
        init_xys.subj_active = subj_acquired ? 1u : 0u;
        init_xys.roi_valid = 1u;
        publish_xy_state(&init_xys);
    }
    pthread_mutex_unlock(&g_session_mtx);

    /* Immediately jump AF point onto the detected Pet/Vehicle before PDAF starts! */
    if (subj_acquired && fn_set_focus_point) {
        uint32_t packed = ((uint32_t)x2d_trk_clampi(subj_prim.aim_y, 0, 10000) << 16) |
                          (uint32_t)x2d_trk_clampi(subj_prim.aim_x, 0, 10000);
        fn_set_focus_point(cam, packed);
        __atomic_store_n(&g_last_move_us, now_us(), __ATOMIC_RELEASE);
    }
}

static void session_end_and_restore_on_main(void *fsm) {
    void *cam = NULL;
    uint32_t restore_pt = 0;
    int do_restore = 0;
    __atomic_store_n(&g_face_active, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&g_session_cam, NULL, __ATOMIC_RELEASE);
    __atomic_store_n(&g_afc_session_active, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&g_subj_af_active, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&g_tel_subj_af_id, 0u, __ATOMIC_RELAXED);
    __atomic_store_n(&g_motion_grid_valid, 0, __ATOMIC_RELEASE);
    /* Rev 27: Clear live bus ROI immediately when AF-C session ends so stock ROI takes over cleanly */
    {
        struct X2dAfXyState idle_xys;
        memset(&idle_xys, 0, sizeof(idle_xys));
        idle_xys.ts_us = now_us();
        idle_xys.track_state = X2D_TRK_IDLE;
        idle_xys.roi_valid = 0u;
        publish_xy_state(&idle_xys);
    }

    pthread_mutex_lock(&g_subj_trk_mtx);
    g_subj_trk.active_af_id = 0u;
    pthread_mutex_unlock(&g_subj_trk_mtx);

    pthread_mutex_lock(&g_session_mtx);
    if (__atomic_load_n(&g_track_active, __ATOMIC_ACQUIRE)) {
        __atomic_store_n(&g_track_active, 0, __ATOMIC_RELEASE);
        __atomic_add_fetch(&g_session_gen, 1, __ATOMIC_ACQ_REL);
        cam = g_active_cam;
        if (!cam && fsm) cam = *(void **)((uint8_t *)fsm + FSM_OFF_CAM_PTR);
        restore_pt = g_saved_initial_point;
        g_active_cam = NULL;
        g_event_in_flight = 0;
        do_restore = (cam != NULL);
    }
    pthread_mutex_unlock(&g_session_mtx);

    if (do_restore && fn_set_focus_point) {
        /* Restore exact initial AF point (Nikon 3D-Tracking release behavior) */
        fn_set_focus_point(cam, restore_pt);
        __atomic_add_fetch(&g_tel_resets, 1, __ATOMIC_RELAXED);
        __atomic_store_n(&g_tel_state, X2D_TRK_IDLE, __ATOMIC_RELAXED);
    }
}

static void *state_to_fsm(void *state) {
    if (!state || !fn_state_machine || !fn_meta_cast || !g_fsm_meta_obj) return NULL;
    void *m = fn_state_machine(state);
    if (!m) return NULL;
    return fn_meta_cast(g_fsm_meta_obj, m);
}

/* Real hardware state-machine hooks (covers physical shutter half-press, AF-ON, full-press) */
static void hook_st_afc_entry(void *state, void *ev) {
    __atomic_add_fetch(&g_tel_afc_entries, 1, __ATOMIC_RELAXED);
    void *fsm = state_to_fsm(state);
    if (fsm) session_begin_on_main(fsm);
    orig_st_afc_entry(state, ev);
}

static void hook_st_afc_exit(void *state, void *ev) {
    orig_st_afc_exit(state, ev);
    void *fsm = state_to_fsm(state);
    if (!fsm) return;
    uint8_t half_pressed = *((const uint8_t *)fsm + FSM_OFF_HALF_PRESS);
    int exposing = __atomic_load_n(&g_exposing, __ATOMIC_ACQUIRE) ||
                   (fn_exposure_status ? (fn_exposure_status(fsm) != 0) : 0);
    int in_sess = fn_in_session ? (fn_in_session(fsm) != 0) : 0;
    if (!half_pressed && !exposing && !in_sess) {
        session_end_and_restore_on_main(fsm);
    }
}

static void hook_st_sess_init(void *state, void *ev) {
    void *fsm = state_to_fsm(state);
    if (fsm) session_begin_on_main(fsm);
    orig_st_sess_init(state, ev);
}

static void hook_st_sess_end(void *state, void *ev) {
    orig_st_sess_end(state, ev);
    void *fsm = state_to_fsm(state);
    session_end_and_restore_on_main(fsm);
}

static void hook_st_exp_entry(void *state, void *ev) {
    __atomic_store_n(&g_exposing, 1, __ATOMIC_RELEASE);
    orig_st_exp_entry(state, ev);
}

static void hook_st_exp_exit(void *state, void *ev) {
    orig_st_exp_exit(state, ev);
    __atomic_store_n(&g_exposing, 0, __ATOMIC_RELEASE);
}

/* Qt main-thread hooks on X2DCameraStateMachine */
static void hook_start_session(void *fsm, int flags, const void *notif) {
    session_begin_on_main(fsm);
    orig_start_session(fsm, flags, notif);
}

static void hook_stop_session(void *fsm, const void *notif) {
    orig_stop_session(fsm, notif);
    session_end_and_restore_on_main(fsm);
}

static void hook_start_exposing(void *fsm, const void *notif) {
    __atomic_store_n(&g_exposing, 1, __ATOMIC_RELEASE);
    orig_start_exposing(fsm, notif);
}

static void hook_stop_exposing(void *fsm, const void *notif) {
    orig_stop_exposing(fsm, notif);
    __atomic_store_n(&g_exposing, 0, __ATOMIC_RELEASE);
}

static void hook_find_focus_start(void *fsm, const void *notif, int flags) {
    session_begin_on_main(fsm);
    orig_find_focus_start(fsm, notif, flags);
}

static void hook_find_focus_stop(void *fsm, const void *notif) {
    orig_find_focus_stop(fsm, notif);
    if (!fsm) return;
    uint8_t half_pressed = *((const uint8_t *)fsm + FSM_OFF_HALF_PRESS);
    int exposing = fn_exposure_status ? (fn_exposure_status(fsm) != 0) : 0;
    if (!half_pressed && !exposing) {
        session_end_and_restore_on_main(fsm);
    }
}

/* Qt main-thread delivery of tracked AF point on CameraObjectImpl */
static uint8_t hook_cam_event(void *cam, void *ev) {
    if (ev && *(const uint16_t *)((const uint8_t *)ev + 8) == X2D_TRACK_QEVENT_TYPE) {
        uint32_t pt = 0;
        int apply = 0;
        pthread_mutex_lock(&g_session_mtx);
        g_event_in_flight = 0;
        uint32_t cur_gen = __atomic_load_n(&g_session_gen, __ATOMIC_ACQUIRE);
        if (__atomic_load_n(&g_track_active, __ATOMIC_ACQUIRE) &&
            !__atomic_load_n(&g_exposing, __ATOMIC_ACQUIRE) &&
            cam == g_active_cam && g_pending_gen == cur_gen) {
            pt = g_pending_point;
            apply = 1;
        }
        pthread_mutex_unlock(&g_session_mtx);

        if (apply && cam_focus_mode(cam) == 2 && !cam_face_owns_roi(cam) && fn_set_focus_point) {
            int32_t nx = (int32_t)(pt & 0xffffu);
            int32_t ny = (int32_t)((pt >> 16) & 0xffffu);
            int32_t dx = nx - g_last_pushed_nx; if (dx < 0) dx = -dx;
            int32_t dy = ny - g_last_pushed_ny; if (dy < 0) dy = -dy;
            if (dx >= 90 || dy >= 90) {
                __atomic_store_n(&g_last_move_us, now_us(), __ATOMIC_RELEASE);
                g_last_pushed_nx = nx;
                g_last_pushed_ny = ny;
            }
            fn_set_focus_point(cam, pt);
            __atomic_store_n(&g_cur_roi_nx, nx, __ATOMIC_RELAXED);
            __atomic_store_n(&g_cur_roi_ny, ny, __ATOMIC_RELAXED);
            __atomic_add_fetch(&g_tel_updates_sent, 1, __ATOMIC_RELAXED);
            __atomic_store_n(&g_tel_out_x, nx, __ATOMIC_RELAXED);
            __atomic_store_n(&g_tel_out_y, ny, __ATOMIC_RELAXED);
        } else if (apply && cam_focus_mode(cam) != 2) {
            session_end_and_restore_on_main(NULL);
        }
        return 1;
    }
    if (cam) {
        /* Continuously observe stock Face/Eye mode on Qt main thread so turning Face/Eye ON
         * immediately shuts down ALL Pet/Vehicle object detection. */
        int fm = cam_face_mode_on(cam);
        __atomic_store_n(&g_face_mode_enabled, fm, __ATOMIC_RELEASE);
        if (!fm && __atomic_load_n(&g_subj_mask, __ATOMIC_RELAXED) != 0u &&
            !__atomic_load_n(&g_track_active, __ATOMIC_RELAXED)) {
            unsigned int pt = cam_focus_point(cam);
            int32_t ix = (int32_t)(pt & 0xffffu);
            int32_t iy = (int32_t)((pt >> 16) & 0xffffu);
            if (ix >= 0 && ix <= 10000 && iy >= 0 && iy <= 10000) {
                __atomic_store_n(&g_idle_af_x, ix, __ATOMIC_RELAXED);
                __atomic_store_n(&g_idle_af_y, iy, __ATOMIC_RELAXED);
            }
        }
    }
    return orig_cam_event(cam, ev);
}

/* Post tracked point to Qt main thread (coalesced so never floods Qt event queue) */
static void post_tracked_point(int32_t nx, int32_t ny, uint32_t gen) {
    if (!fn_post_event || !fn_qevent_ctor || !fn_operator_new) return;
    nx = x2d_trk_clampi(nx, 0, 10000);
    ny = x2d_trk_clampi(ny, 0, 10000);
    uint32_t packed = ((uint32_t)ny << 16) | (uint32_t)nx;

    pthread_mutex_lock(&g_session_mtx);
    uint32_t cur_gen = __atomic_load_n(&g_session_gen, __ATOMIC_ACQUIRE);
    if (!__atomic_load_n(&g_track_active, __ATOMIC_ACQUIRE) ||
        cur_gen != gen || !g_active_cam) {
        pthread_mutex_unlock(&g_session_mtx);
        return;
    }
    g_pending_point = packed;
    g_pending_gen = gen;
    if (!g_event_in_flight) {
        void *ev = fn_operator_new(24);
        if (ev) {
            fn_qevent_ctor(ev, X2D_TRACK_QEVENT_TYPE);
            g_event_in_flight = 1;
            fn_post_event(g_active_cam, ev, 0);
        }
    }
    pthread_mutex_unlock(&g_session_mtx);
}

/* Try to hand off an anti-aliased 320x240 NV12 (full-frame or zoomed ROI crop) to YOLO11n thread */
static void maybe_submit_subject_frame(const uint8_t *base_va, int y_offset, int y_stride,
                                       int uv_offset, int uv_stride, int w, int h,
                                       uint64_t ts, int afc_active) {
    uint64_t min_gap = afc_active ? 45000ULL : 75000ULL;
    uint64_t last_s = __atomic_load_n(&g_subj_last_grab_us, __ATOMIC_RELAXED);
    if (last_s != 0 && ts >= last_s && (ts - last_s) < min_gap) return;

    struct X2dSubjCropBox crop;
    pthread_mutex_lock(&g_subj_frame_mtx);
    crop = g_subj_next_crop;
    pthread_mutex_unlock(&g_subj_frame_mtx);

    /* Always grab from cached 640x480 liveview_ml (~0.2 ms) instead of uncached 1944x1248 display
     * LiveView (which took 53-125 ms due to uncached/WC DRAM reads and dropped Weston frames!).
     * A 44% crop of 640x480 is 282x211, matching YOLO11n's 288x216 / 256x192 input ~1:1! */
    if (__atomic_exchange_n(&g_subj_slot_busy, 1, __ATOMIC_ACQUIRE) != 0) return;

    if (!extract_nv12_crop_aa_320x240(base_va + y_offset, y_stride,
                                      base_va + uv_offset, uv_stride,
                                      w, h, &crop, g_subj_slot_y, g_subj_slot_uv)) {
        __atomic_store_n(&g_subj_slot_busy, 0, __ATOMIC_RELEASE);
        return;
    }
    __atomic_store_n(&g_subj_last_grab_us, ts, __ATOMIC_RELAXED);
    pthread_mutex_lock(&g_subj_frame_mtx);
    g_subj_slot_crop = crop;
    g_subj_slot_ready = 1;
    pthread_cond_signal(&g_subj_frame_cv);
    pthread_mutex_unlock(&g_subj_frame_mtx);
}

/* dcam_dequeue GOT hook: zero-overhead when idle, < 0.4ms NV12 subsample when tracking/detecting */
static int hook_dcam_dequeue(void *cam_handle, void *stream_handle, void **out_frame) {
    int rc = orig_dcam_dequeue(cam_handle, stream_handle, out_frame);
    if (rc != 0 || !out_frame || !*out_frame) return rc;

    /* Ultra-fast idle path: 6 atomic loads (~6 ns).
     * When stock Face/Eye mode is ON or MultiShot is busy, eff_subj_mask is forced to 0. */
    int trk_active = __atomic_load_n(&g_track_active, __ATOMIC_ACQUIRE);
    int afc_active = __atomic_load_n(&g_afc_session_active, __ATOMIC_ACQUIRE);
    uint32_t subj_mask = (__atomic_load_n(&g_face_mode_enabled, __ATOMIC_ACQUIRE) ||
                          __atomic_load_n(&g_multishot_busy, __ATOMIC_ACQUIRE))
                         ? 0u : __atomic_load_n(&g_subj_mask, __ATOMIC_ACQUIRE);
    if (!trk_active && !afc_active && subj_mask == 0u) return rc;
    if (__atomic_load_n(&g_exposing, __ATOMIC_ACQUIRE)) return rc;

    const uint8_t *fb = (const uint8_t *)(*out_frame);
    if ((fb[FB_OFF_FLAGS_BYTE] & 0x3fu) != 0) return rc;

    int32_t fmt = *(const int32_t *)(fb + FB_OFF_PIXEL_FORMAT);
    if (fmt != DUSS_PIXFMT_NV12) return rc;

    int32_t w = *(const int32_t *)(fb + FB_OFF_WIDTH);
    int32_t h = *(const int32_t *)(fb + FB_OFF_HEIGHT);
    if (w < 320 || w > 2560 || h < 240 || h > 1920) return rc;

    int32_t y_stride  = *(const int32_t *)(fb + FB_OFF_Y_STRIDE);
    int32_t y_offset  = *(const int32_t *)(fb + FB_OFF_Y_OFFSET);
    int32_t uv_stride = *(const int32_t *)(fb + FB_OFF_UV_STRIDE);
    int32_t uv_offset = *(const int32_t *)(fb + FB_OFF_UV_OFFSET);
    void *mem_handle  = *(void *const *)(fb + FB_OFF_MEM_HANDLE);
    if (!mem_handle || y_stride < w || y_stride > 8192 || uv_stride < w || uv_stride > 8192) return rc;
    if (y_offset < 0 || uv_offset < y_offset + y_stride * h || uv_offset > 64 * 1024 * 1024) return rc;

    uint64_t ts = now_us();

    /* Track active streams (640x480 liveview_ml AND 1944x1248 high-res main liveview) */
    if (w <= 800) {
        __atomic_store_n(&g_ml_stream, stream_handle, __ATOMIC_RELAXED);
        __atomic_store_n(&g_ml_last_us, ts, __ATOMIC_RELAXED);
    } else if (w >= 1000) {
        __atomic_store_n(&g_hires_last_us, ts, __ATOMIC_RELAXED);
    }

    /* Idle subject-detection-only path (no active AF-C session or 3D-Tracking).
     * NEVER touch uncached 1944x1248 main display LiveView (w > 800 -> return in ~6 ns!).
     * Always grab from the separate cached 640x480 liveview_ml stream (~0.2 ms total). */
    if (!trk_active && !afc_active) {
        if (w > 800) return rc;
        if (__atomic_load_n(&g_subj_slot_busy, __ATOMIC_ACQUIRE) != 0) return rc;
        uint64_t last_s = __atomic_load_n(&g_subj_last_grab_us, __ATOMIC_RELAXED);
        if (last_s != 0 && ts >= last_s && (ts - last_s) < 75000ULL) return rc;
        uint64_t grab_t0 = now_us();
        void *va = NULL;
        if (!fn_mem_map || !fn_mem_sync ||
            fn_mem_map(mem_handle, &va) != 0 || !va ||
            fn_mem_sync(mem_handle, 1) != 0) {
            return rc;
        }
        maybe_submit_subject_frame((const uint8_t *)va, y_offset, y_stride, uv_offset, uv_stride, w, h, ts, 0);
        uint32_t grab_us = (uint32_t)(now_us() - grab_t0);
        __atomic_store_n(&g_tel_subj_grab_us, grab_us, __ATOMIC_RELAXED);
        uint32_t prev_gm = __atomic_load_n(&g_tel_subj_grab_max_us, __ATOMIC_RELAXED);
        if (grab_us > prev_gm) __atomic_store_n(&g_tel_subj_grab_max_us, grab_us, __ATOMIC_RELAXED);
        return rc;
    }

    /* Passive ROI sharpness path when 3D-Tracking is inactive (e.g., Face/Eye AF active):
     * compute <0.12 ms native-res sharpness directly on high-res liveview (using live Face/Eye ROI). */
    if (!trk_active) {
        if (w < 1000) {
            uint64_t last_s = __atomic_load_n(&g_last_sharp_us, __ATOMIC_RELAXED);
            if (last_s != 0 && ts >= last_s && (ts - last_s) < 90000ULL) return rc;
        }
        uint64_t last_s = __atomic_load_n(&g_last_sharp_us, __ATOMIC_RELAXED);
        if (last_s != 0 && ts >= last_s && (ts - last_s) < 11000ULL) return rc;
        if (__atomic_load_n(&g_face_active, __ATOMIC_ACQUIRE)) {
            update_face_roi_from_cam(__atomic_load_n(&g_session_cam, __ATOMIC_ACQUIRE), ts);
        }
        void *va = NULL;
        if (!fn_mem_map || !fn_mem_sync ||
            fn_mem_map(mem_handle, &va) != 0 || !va ||
            fn_mem_sync(mem_handle, 1) != 0) {
            return rc;
        }
        compute_and_publish_sharpness((const uint8_t *)va + y_offset, y_stride, w, h, ts);
        return rc;
    }

    /* Stream deduplication: prefer 640x480 liveview_ml; fallback to main liveview NV12 */
    if (w > 800) {
        uint64_t ml_ts = __atomic_load_n(&g_ml_last_us, __ATOMIC_RELAXED);
        if (ml_ts != 0 && ts >= ml_ts && (ts - ml_ts) < 120000ULL) {
            /* Even when 3D-Tracking uses 640x480 ml stream, grab <0.12ms high-res ROI sharpness here! */
            if (!__atomic_load_n(&g_face_active, __ATOMIC_ACQUIRE)) {
                uint64_t last_s = __atomic_load_n(&g_last_sharp_us, __ATOMIC_RELAXED);
                if (last_s == 0 || ts < last_s || (ts - last_s) >= 12000ULL) {
                    void *va_hi = NULL;
                    if (fn_mem_map && fn_mem_sync &&
                        fn_mem_map(mem_handle, &va_hi) == 0 && va_hi &&
                        fn_mem_sync(mem_handle, 1) == 0) {
                        compute_and_publish_sharpness((const uint8_t *)va_hi + y_offset, y_stride, w, h, ts);
                    }
                }
            }
            return rc; /* liveview_ml is active; skip larger stream for 3D-Tracking */
        }
        void *lv = __atomic_load_n(&g_lv_stream, __ATOMIC_RELAXED);
        if (lv && lv != stream_handle) {
            uint64_t last_g = __atomic_load_n(&g_last_grab_us, __ATOMIC_RELAXED);
            if (last_g != 0 && ts >= last_g && (ts - last_g) < 150000ULL) {
                return rc; /* Already locked to another liveview stream */
            }
        }
        __atomic_store_n(&g_lv_stream, stream_handle, __ATOMIC_RELAXED);
    }

    /* Rev 15: Full native 60fps grab floor (min 11ms interval; was 20ms which halved 60fps->30fps!) */
    uint64_t last_g = __atomic_load_n(&g_last_grab_us, __ATOMIC_RELAXED);
    if (last_g != 0 && ts >= last_g && (ts - last_g) < 11000ULL) return rc;

    /* Non-blocking try-acquire of single handoff slot; if worker busy, drop frame immediately */
    if (__atomic_exchange_n(&g_slot_busy, 1, __ATOMIC_ACQUIRE) != 0) {
        __atomic_add_fetch(&g_tel_frames_drop, 1, __ATOMIC_RELAXED);
        return rc;
    }

    void *va = NULL;
    if (!fn_mem_map || !fn_mem_sync ||
        fn_mem_map(mem_handle, &va) != 0 || !va ||
        fn_mem_sync(mem_handle, 1) != 0) {
        __atomic_add_fetch(&g_tel_map_fail, 1, __ATOMIC_RELAXED);
        __atomic_store_n(&g_slot_busy, 0, __ATOMIC_RELEASE);
        return rc;
    }

    const uint8_t *base_va = (const uint8_t *)va;
    /* Feed active-session subject detector from already-mapped frame (zero extra mmap/sync) */
    if (subj_mask != 0u && !__atomic_load_n(&g_face_active, __ATOMIC_ACQUIRE)) {
        maybe_submit_subject_frame(base_va, y_offset, y_stride, uv_offset, uv_stride, w, h, ts, 1);
    }
    /* Compute zero-motion passive ROI sharpness on native Y-plane before downsampling */
    if (!__atomic_load_n(&g_face_active, __ATOMIC_ACQUIRE)) {
        uint64_t last_s = __atomic_load_n(&g_last_sharp_us, __ATOMIC_RELAXED);
        if (w >= 1000 || last_s == 0 || ts < last_s || (ts - last_s) >= 90000ULL) {
            compute_and_publish_sharpness(base_va + y_offset, y_stride, w, h, ts);
        }
    }
    int ok = afc_downsample_nv12(base_va + y_offset, y_stride,
                                 base_va + uv_offset, uv_stride,
                                 w, h, &g_slot_frame);
    if (!ok) {
        __atomic_store_n(&g_slot_busy, 0, __ATOMIC_RELEASE);
        return rc;
    }
    g_slot_frame.timestamp_us = ts;
    __atomic_store_n(&g_last_grab_us, ts, __ATOMIC_RELAXED);

    pthread_mutex_lock(&g_frame_mtx);
    g_slot_gen = __atomic_load_n(&g_session_gen, __ATOMIC_ACQUIRE);
    g_slot_ready = 1;
    pthread_cond_signal(&g_frame_cv);
    pthread_mutex_unlock(&g_frame_mtx);

    return rc;
}

/* Dedicated background 60Hz tracker worker thread: free to run on all 4 cores at nice 0
 * (never trapped on CPUs 0-1 behind camera-service main thread & QSGRenderThread!) */
static void *tracker_worker_thread(void *unused) {
    (void)unused;
    setpriority(PRIO_PROCESS, 0, 0);
    afc_tracker_reset(&g_tracker);

    for (;;) {
        uint32_t fgen = 0;
        pthread_mutex_lock(&g_frame_mtx);
        while (!g_slot_ready) {
            pthread_cond_wait(&g_frame_cv, &g_frame_mtx);
        }
        memcpy(&g_work_frame, &g_slot_frame, sizeof(g_work_frame));
        fgen = g_slot_gen;
        g_slot_ready = 0;
        pthread_mutex_unlock(&g_frame_mtx);

        /* Release handoff slot immediately so dcam_dequeue can fill next frame cleanly */
        __atomic_store_n(&g_slot_busy, 0, __ATOMIC_RELEASE);

        if (!__atomic_load_n(&g_track_active, __ATOMIC_ACQUIRE) ||
            __atomic_load_n(&g_exposing, __ATOMIC_ACQUIRE) ||
            fgen != __atomic_load_n(&g_session_gen, __ATOMIC_ACQUIRE)) {
            continue;
        }

        uint64_t t0 = now_us();
        int resp_mode = __atomic_load_n(&g_response_mode, __ATOMIC_ACQUIRE);
        if (g_worker_gen != fgen) {
            int32_t nx, ny, nw, nh;
            pthread_mutex_lock(&g_session_mtx);
            nx = g_init_nx; ny = g_init_ny; nw = g_init_nw; nh = g_init_nh;
            pthread_mutex_unlock(&g_session_mtx);
            afc_tracker_init(&g_tracker, &g_work_frame, nx, ny, nw, nh);
            afc_tracker_set_mode(&g_tracker, resp_mode);
            g_worker_gen = fgen;
            g_worker_reanchor_seq = __atomic_load_n(&g_subj_reanchor_seq, __ATOMIC_ACQUIRE);
            __atomic_store_n(&g_tel_state, X2D_TRK_LOCKED, __ATOMIC_RELAXED);
            __atomic_store_n(&g_tel_src_w, g_work_frame.src_w, __ATOMIC_RELAXED);
            __atomic_store_n(&g_tel_src_h, g_work_frame.src_h, __ATOMIC_RELAXED);
            __atomic_add_fetch(&g_tel_frames_ok, 1, __ATOMIC_RELAXED);
            {
                struct X2dAfXyState xys;
                memset(&xys, 0, sizeof(xys));
                xys.ts_us = t0;
                xys.target_switch_us = __atomic_load_n(&g_xy_target_switch_us, __ATOMIC_ACQUIRE);
                xys.box_scale_rate_milli = __atomic_load_n(&g_xy_scale_rate_milli, __ATOMIC_RELAXED);
                xys.roi_norm_x = nx;
                xys.roi_norm_y = ny;
                xys.roi_norm_w = __atomic_load_n(&g_cur_roi_nw, __ATOMIC_RELAXED);
                xys.roi_norm_h = __atomic_load_n(&g_cur_roi_nh, __ATOMIC_RELAXED);
                xys.track_state = X2D_TRK_LOCKED;
                xys.subj_active = (uint8_t)(__atomic_load_n(&g_subj_af_active, __ATOMIC_ACQUIRE) ? 1u : 0u);
                xys.roi_valid = 1u;
                publish_xy_state(&xys);
            }
        } else {
            afc_tracker_set_mode(&g_tracker, resp_mode);
            /* Rev 23: Read Z-axis state from libx2d_afc_phase.so to freeze template updates during
             * lens transit / optical defocus blur (eliminates blur->template-poison->background-drift). */
            int (*fn_z)(struct X2dAfZState *) = __atomic_load_n(&fn_phase_get_z_state, __ATOMIC_ACQUIRE);
            if (!fn_z) {
                void *sym = dlsym(RTLD_DEFAULT, "x2d_afc_phase_get_z_state");
                if (sym) {
                    fn_z = (int (*)(struct X2dAfZState *))sym;
                    __atomic_store_n(&fn_phase_get_z_state, fn_z, __ATOMIC_RELEASE);
                }
            }
            int freeze_tpl = 0;
            if (fn_z) {
                struct X2dAfZState zs;
                if (fn_z(&zs) && zs.ts_us != 0 && t0 >= zs.ts_us && (t0 - zs.ts_us) <= 180000ULL) {
                    freeze_tpl = zs.defocus_freeze_tpl ? 1 : 0;
                }
            }
            afc_tracker_set_defocus_freeze(&g_tracker, freeze_tpl);
            if (freeze_tpl) __atomic_add_fetch(&g_tel_tpl_freeze_frames, 1u, __ATOMIC_RELAXED);
            struct X2dTrackResult r = afc_tracker_update(&g_tracker, &g_work_frame);
            /* Fuse authoritative YOLO11n subject re-anchor into 60Hz tracker (mode-tuned agility) */
            uint32_t rseq = __atomic_load_n(&g_subj_reanchor_seq, __ATOMIC_ACQUIRE);
            if (__atomic_load_n(&g_subj_af_active, __ATOMIC_ACQUIRE) &&
                rseq != g_worker_reanchor_seq &&
                __atomic_load_n(&g_subj_reanchor_gen, __ATOMIC_ACQUIRE) == fgen) {
                g_worker_reanchor_seq = rseq;
                int32_t rx = __atomic_load_n(&g_subj_reanchor_x, __ATOMIC_RELAXED);
                int32_t ry = __atomic_load_n(&g_subj_reanchor_y, __ATOMIC_RELAXED);
                int32_t rw = __atomic_load_n(&g_subj_reanchor_w, __ATOMIC_RELAXED);
                int32_t rh = __atomic_load_n(&g_subj_reanchor_h, __ATOMIC_RELAXED);
                int32_t ex = rx - r.norm_x; if (ex < 0) ex = -ex;
                int32_t ey = ry - r.norm_y; if (ey < 0) ey = -ey;
                int32_t hard_thr = (resp_mode == 0) ? 380 : (resp_mode == 2 ? 560 : 460);
                int32_t soft_thr = (resp_mode == 0) ? 90  : (resp_mode == 2 ? 160 : 120);
                int32_t pull_pct = (resp_mode == 0) ? 42  : (resp_mode == 2 ? 20  : 30);
                static unsigned g_hard_diverge_streak = 0u;
                int hard_diverge = (ex > hard_thr || ey > hard_thr);
                if (hard_diverge) {
                    if (g_hard_diverge_streak < 10u) ++g_hard_diverge_streak;
                } else {
                    g_hard_diverge_streak = 0u;
                }
                if (r.state != X2D_TRK_LOCKED || (hard_diverge && g_hard_diverge_streak >= 2u)) {
                    /* Tracker lost OR 2 consecutive YOLO frames confirm target moved: hard re-anchor */
                    g_hard_diverge_streak = 0u;
                    afc_tracker_init(&g_tracker, &g_work_frame, rx, ry, rw, rh);
                    afc_tracker_set_mode(&g_tracker, resp_mode);
                    __atomic_store_n(&g_xy_target_switch_us, now_us(), __ATOMIC_RELEASE);
                    r.state = X2D_TRK_LOCKED;
                    r.norm_x = rx;
                    r.norm_y = ry;
                    r.moved = 1;
                } else if (ex > soft_thr || ey > soft_thr) {
                    /* Smooth mode-tuned pull toward YOLO11n center for zero-jitter drift correction */
                    float pull = (float)pull_pct * 0.01f;
                    float keep = 1.0f - pull;
                    float tx = ((float)rx / 10000.0f) * (float)(X2D_TRK_W - 1);
                    float ty = ((float)ry / 10000.0f) * (float)(X2D_TRK_H - 1);
                    g_tracker.cx = g_tracker.cx * keep + tx * pull;
                    g_tracker.cy = g_tracker.cy * keep + ty * pull;
                    g_tracker.filt_x = g_tracker.filt_x * keep + tx * pull;
                    g_tracker.filt_y = g_tracker.filt_y * keep + ty * pull;
                    r.norm_x = (r.norm_x * (100 - pull_pct) + rx * pull_pct) / 100;
                    r.norm_y = (r.norm_y * (100 - pull_pct) + ry * pull_pct) / 100;
                    r.moved = 1;
                }
            }
            uint64_t dt = now_us() - t0;
            uint32_t dt32 = dt > 1000000ULL ? 1000000u : (uint32_t)dt;
            __atomic_store_n(&g_tel_last_us, dt32, __ATOMIC_RELAXED);
            uint32_t prev_max = __atomic_load_n(&g_tel_max_us, __ATOMIC_RELAXED);
            if (dt32 > prev_max) __atomic_store_n(&g_tel_max_us, dt32, __ATOMIC_RELAXED);
            if (__atomic_load_n(&g_track_active, __ATOMIC_ACQUIRE) &&
                fgen == __atomic_load_n(&g_session_gen, __ATOMIC_ACQUIRE)) {
                __atomic_store_n(&g_tel_state, r.state, __ATOMIC_RELAXED);
                __atomic_store_n(&g_tel_score_milli, (int32_t)(r.score * 1000.0f), __ATOMIC_RELAXED);
                __atomic_store_n(&g_tel_psr_centi, (int32_t)(r.psr * 100.0f), __ATOMIC_RELAXED);
                if (r.pan_dx != 0 || r.pan_dy != 0) {
                    __atomic_add_fetch(&g_tel_pan_events, 1, __ATOMIC_RELAXED);
                }
                /* Publish XY -> Z snapshot onto unified X2dAfBus (Rev 27: includes zero-lag sub-pixel ROI) */
                int32_t live_nx = x2d_trk_clampi((int32_t)(g_tracker.filt_x * (10000.0f / (float)X2D_TRK_W) + 0.5f), 0, 10000);
                int32_t live_ny = x2d_trk_clampi((int32_t)(g_tracker.filt_y * (10000.0f / (float)X2D_TRK_H) + 0.5f), 0, 10000);
                uint8_t roi_ok_now = (r.state == X2D_TRK_LOCKED || r.state == X2D_TRK_COASTING) ? 1u : 0u;
                if (roi_ok_now) {
                    __atomic_store_n(&g_cur_roi_nx, live_nx, __ATOMIC_RELAXED);
                    __atomic_store_n(&g_cur_roi_ny, live_ny, __ATOMIC_RELAXED);
                }
                struct X2dAfXyState xys;
                memset(&xys, 0, sizeof(xys));
                xys.ts_us = t0;
                xys.target_switch_us = __atomic_load_n(&g_xy_target_switch_us, __ATOMIC_ACQUIRE);
                xys.box_scale_rate_milli = __atomic_load_n(&g_xy_scale_rate_milli, __ATOMIC_RELAXED);
                xys.track_vel_x_milli = (int32_t)(g_tracker.vx * 1000.0f);
                xys.track_vel_y_milli = (int32_t)(g_tracker.vy * 1000.0f);
                xys.roi_norm_x = live_nx;
                xys.roi_norm_y = live_ny;
                xys.roi_norm_w = __atomic_load_n(&g_cur_roi_nw, __ATOMIC_RELAXED);
                xys.roi_norm_h = __atomic_load_n(&g_cur_roi_nh, __ATOMIC_RELAXED);
                xys.track_state = (uint8_t)r.state;
                xys.pan_active = (r.pan_dx != 0 || r.pan_dy != 0) ? 1u : 0u;
                xys.subj_active = (uint8_t)(__atomic_load_n(&g_subj_af_active, __ATOMIC_ACQUIRE) ? 1u : 0u);
                xys.roi_valid = roi_ok_now;
                publish_xy_state(&xys);
                if (r.moved) {
                    post_tracked_point(r.norm_x, r.norm_y, fgen);
                }
            }
            __atomic_add_fetch(&g_tel_frames_ok, 1, __ATOMIC_RELAXED);
        }
    }
    return NULL;
}

/* Dedicated background YOLO11n FP16 Pet & Vehicle/Aircraft detector worker thread.
 * Runs single-threaded (num_threads=1, openmp_blocktime=0) under Linux SCHED_IDLE + nice +19 across
 * all 4 cores: zero OpenMP spin-barriers, half LPDDR bandwidth, and instant preemption by weston,
 * camera-gui, camera-service, and 60Hz tracker -> rock-solid 60 FPS LiveView! */
static void *subject_det_thread(void *unused) {
    (void)unused;
    set_subject_thread_idle_policy();

    void *det_lib = NULL;
    void *det_ctx = NULL;
    x2d_subdet_create_fn fn_create = NULL;
    x2d_subdet_destroy_fn fn_destroy = NULL;
    x2d_subdet_detect_nv12_fn fn_detect = NULL;
    int load_failed = 0;

    pthread_mutex_lock(&g_subj_trk_mtx);
    x2d_subj_tracker_reset(&g_subj_trk);
    pthread_mutex_unlock(&g_subj_trk_mtx);

    for (;;) {
        int do_frame = 0;
        int do_unload = 0;
        pthread_mutex_lock(&g_subj_frame_mtx);
        while (!g_subj_slot_ready && !g_subj_wake_unload) {
            pthread_cond_wait(&g_subj_frame_cv, &g_subj_frame_mtx);
        }
        if (g_subj_wake_unload) {
            g_subj_wake_unload = 0;
            do_unload = 1;
        }
        if (g_subj_slot_ready) {
            memcpy(g_subj_work_y, g_subj_slot_y, sizeof(g_subj_work_y));
            memcpy(g_subj_work_uv, g_subj_slot_uv, sizeof(g_subj_work_uv));
            g_subj_work_crop = g_subj_slot_crop;
            g_subj_slot_ready = 0;
            do_frame = 1;
        }
        pthread_mutex_unlock(&g_subj_frame_mtx);

        int face_mode = __atomic_load_n(&g_face_mode_enabled, __ATOMIC_ACQUIRE);
        int ms_busy = __atomic_load_n(&g_multishot_busy, __ATOMIC_ACQUIRE);
        uint32_t mask = (face_mode || ms_busy) ? 0u : __atomic_load_n(&g_subj_mask, __ATOMIC_ACQUIRE);
        if (mask == 0u || do_unload) {
            if (do_frame) {
                __atomic_store_n(&g_subj_slot_busy, 0, __ATOMIC_RELEASE);
            }
            if (det_ctx && fn_destroy) {
                fn_destroy(det_ctx);
                det_ctx = NULL;
            }
            load_failed = 0;
            __atomic_store_n(&g_tel_subj_ready, 0u, __ATOMIC_RELAXED);
            __atomic_store_n(&g_tel_subj_count, 0u, __ATOMIC_RELAXED);
            __atomic_store_n(&g_tel_subj_locked, 0u, __ATOMIC_RELAXED);
            __atomic_store_n(&g_tel_subj_zoom, 0u, __ATOMIC_RELAXED);
            pthread_mutex_lock(&g_subj_frame_mtx);
            g_subj_next_crop = x2d_subj_make_crop(5000, 5000, 10000);
            pthread_mutex_unlock(&g_subj_frame_mtx);
            pthread_mutex_lock(&g_subj_trk_mtx);
            x2d_subj_tracker_reset(&g_subj_trk);
            struct X2dSubjectBoxesMsg empty_msg;
            x2d_subj_tracker_export(&g_subj_trk, 5000, 5000, ++g_subj_pub_seq, 0u,
                                    now_us() / 1000ULL, face_mode ? 1u : 0u, 0u, 0u, &empty_msg);
            pthread_mutex_unlock(&g_subj_trk_mtx);
            publish_subject_boxes(&empty_msg);
            continue;
        }
        if (!do_frame || __atomic_load_n(&g_exposing, __ATOMIC_ACQUIRE)) {
            if (do_frame) {
                __atomic_store_n(&g_subj_slot_busy, 0, __ATOMIC_RELEASE);
            }
            continue;
        }

        /* Lazy-load libx2d_subject_det.so and YOLO11n model (1 thread: zero OpenMP spin/bus contention) */
        if (!det_ctx && !load_failed) {
            if (!det_lib) {
                det_lib = dlopen(X2D_SUBJ_DET_LIB, RTLD_LOCAL | RTLD_NOW);
                if (det_lib) {
                    fn_create  = (x2d_subdet_create_fn)dlsym(det_lib, "x2d_subdet_create");
                    fn_destroy = (x2d_subdet_destroy_fn)dlsym(det_lib, "x2d_subdet_destroy");
                    fn_detect  = (x2d_subdet_detect_nv12_fn)dlsym(det_lib, "x2d_subdet_detect_nv12");
                }
            }
            if (fn_create && fn_destroy && fn_detect) {
                det_ctx = fn_create(X2D_SUBJ_MODEL_PARAM, X2D_SUBJ_MODEL_BIN, 1);
            }
            if (!det_ctx) {
                load_failed = 1;
                __atomic_store_n(&g_tel_subj_ready, 0u, __ATOMIC_RELAXED);
                __atomic_store_n(&g_subj_slot_busy, 0, __ATOMIC_RELEASE);
                continue;
            }
            __atomic_store_n(&g_tel_subj_ready, 1u, __ATOMIC_RELAXED);
        }
        if (!det_ctx || !fn_detect) {
            __atomic_store_n(&g_subj_slot_busy, 0, __ATOMIC_RELEASE);
            continue;
        }

        /* Adaptive resolution: 288x288 while searching/idle (same 2.3x-2.8x SAHI-lite optical detail),
         * 256x256 during active AF-C tracking for lowest single-thread re-anchor latency. */
        int afc_now = __atomic_load_n(&g_afc_session_active, __ATOMIC_ACQUIRE);
        int resp_mode = __atomic_load_n(&g_response_mode, __ATOMIC_ACQUIRE);
        struct X2dSubjTuning stune = x2d_subj_tuning(resp_mode);
        int target_sz = afc_now ? 256 : 288;
        struct X2dSubjectDet dets[X2D_SUBJ_MAX_BOXES];
        uint64_t t0 = now_us();
        int ndets = fn_detect(det_ctx, g_subj_work_y, X2D_SUBJ_IN_W,
                              g_subj_work_uv, X2D_SUBJ_IN_W,
                              X2D_SUBJ_IN_W, X2D_SUBJ_IN_H,
                              target_sz, mask, stune.det_conf_milli, dets, X2D_SUBJ_MAX_BOXES);
        uint32_t infer_ms = (uint32_t)((now_us() - t0) / 1000ULL);
        if (ndets < 0) {
            __atomic_store_n(&g_subj_slot_busy, 0, __ATOMIC_RELEASE);
            continue;
        }

        /* Remap crop-relative boxes back to full-frame [0..10000] coordinates */
        x2d_subj_remap_dets_from_crop(dets, ndets, &g_subj_work_crop);

        int32_t ref_x = afc_now ? __atomic_load_n(&g_cur_roi_nx, __ATOMIC_RELAXED)
                                : __atomic_load_n(&g_idle_af_x, __ATOMIC_RELAXED);
        int32_t ref_y = afc_now ? __atomic_load_n(&g_cur_roi_ny, __ATOMIC_RELAXED)
                                : __atomic_load_n(&g_idle_af_y, __ATOMIC_RELAXED);
        uint32_t face_yield = (uint32_t)__atomic_load_n(&g_face_mode_enabled, __ATOMIC_ACQUIRE);

        struct X2dSubjectBoxesMsg msg;
        struct X2dSubjCropBox next_crop;
        int have_reanchor = 0;
        int32_t rx = 5000, ry = 5000, rw = 1000, rh = 1000;
        static uint32_t prev_scale_id = 0u;
        static uint64_t prev_scale_us = 0ULL;
        static float prev_scale_area = 0.0f;
        static float ema_scale_rate = 0.0f;

        pthread_mutex_lock(&g_subj_trk_mtx);
        x2d_subj_tracker_set_mode(&g_subj_trk, resp_mode);
        poll_subject_cmd_locked();
        x2d_subj_tracker_update_roi(&g_subj_trk, dets, ndets, mask, &g_subj_work_crop);
        next_crop = x2d_subj_plan_next_crop(&g_subj_trk, ref_x, ref_y, afc_now, ++g_subj_frame_idx);
        x2d_subj_tracker_export(&g_subj_trk, ref_x, ref_y, ++g_subj_pub_seq, mask,
                                now_us() / 1000ULL, face_yield, infer_ms, 1u, &msg);
        if (msg.count > 0u && msg.boxes[0].is_primary) {
            g_subj_trk.last_primary_id = msg.boxes[0].track_id;
        }
        if (afc_now && !face_yield && __atomic_load_n(&g_subj_af_active, __ATOMIC_ACQUIRE)) {
            uint32_t target_id = g_subj_trk.active_af_id;
            if (target_id == 0u && g_subj_trk.locked_id != 0u) target_id = g_subj_trk.locked_id;
            for (int s = 0; s < X2D_SUBJ_TRACK_SLOTS; ++s) {
                if (g_subj_trk.slots[s].active && g_subj_trk.slots[s].confirmed &&
                    g_subj_trk.slots[s].track_id == target_id &&
                    g_subj_trk.slots[s].miss_frames == 0) {
                    rx = g_subj_trk.slots[s].aim_x;
                    ry = g_subj_trk.slots[s].aim_y;
                    int32_t bw = g_subj_trk.slots[s].x2 - g_subj_trk.slots[s].x1;
                    int32_t bh = g_subj_trk.slots[s].y2 - g_subj_trk.slots[s].y1;
                    rw = x2d_trk_clampi(bw, 600, 3500);
                    rh = x2d_trk_clampi(bh, 600, 3500);
                    have_reanchor = 1;
                    uint64_t now_s = now_us();
                    float area = (float)(bw > 0 ? bw : 1) * (float)(bh > 0 ? bh : 1);
                    if (target_id != prev_scale_id) {
                        prev_scale_id = target_id;
                        prev_scale_us = now_s;
                        prev_scale_area = area;
                        ema_scale_rate = 0.0f;
                        __atomic_store_n(&g_xy_scale_rate_milli, 0, __ATOMIC_RELAXED);
                        __atomic_store_n(&g_xy_target_switch_us, now_s, __ATOMIC_RELEASE);
                    } else if (now_s > prev_scale_us && prev_scale_area > 100.0f) {
                        float dt_s = (float)(now_s - prev_scale_us) * 1e-6f;
                        if (dt_s >= 0.03f && dt_s <= 0.60f) {
                            float rate = ((area - prev_scale_area) / prev_scale_area) / dt_s;
                            if (rate > 1.5f) rate = 1.5f;
                            if (rate < -1.5f) rate = -1.5f;
                            ema_scale_rate = 0.65f * ema_scale_rate + 0.35f * rate;
                            __atomic_store_n(&g_xy_scale_rate_milli, (int32_t)(ema_scale_rate * 1000.0f), __ATOMIC_RELAXED);
                        }
                        prev_scale_us = now_s;
                        prev_scale_area = area;
                    }
                    break;
                }
            }
        } else {
            prev_scale_id = 0u;
            ema_scale_rate = 0.0f;
            __atomic_store_n(&g_xy_scale_rate_milli, 0, __ATOMIC_RELAXED);
        }
        uint32_t cur_locked = g_subj_trk.locked_id;
        pthread_mutex_unlock(&g_subj_trk_mtx);

        pthread_mutex_lock(&g_subj_frame_mtx);
        g_subj_next_crop = next_crop;
        pthread_mutex_unlock(&g_subj_frame_mtx);
        __atomic_store_n(&g_tel_subj_zoom, next_crop.is_zoomed ? 1u : 0u, __ATOMIC_RELAXED);

        if (have_reanchor) {
            uint32_t cur_gen = __atomic_load_n(&g_session_gen, __ATOMIC_ACQUIRE);
            __atomic_store_n(&g_subj_reanchor_x, rx, __ATOMIC_RELAXED);
            __atomic_store_n(&g_subj_reanchor_y, ry, __ATOMIC_RELAXED);
            __atomic_store_n(&g_subj_reanchor_w, rw, __ATOMIC_RELAXED);
            __atomic_store_n(&g_subj_reanchor_h, rh, __ATOMIC_RELAXED);
            __atomic_store_n(&g_subj_reanchor_gen, cur_gen, __ATOMIC_RELAXED);
            __atomic_add_fetch(&g_subj_reanchor_seq, 1u, __ATOMIC_RELEASE);
        }

        __atomic_add_fetch(&g_tel_subj_frames, 1u, __ATOMIC_RELAXED);
        __atomic_store_n(&g_tel_subj_count, msg.count, __ATOMIC_RELAXED);
        __atomic_store_n(&g_tel_subj_infer_ms, infer_ms, __ATOMIC_RELAXED);
        __atomic_store_n(&g_tel_subj_locked, cur_locked, __ATOMIC_RELAXED);
        publish_subject_boxes(&msg);

        /* Adaptive duty-cycle breath BEFORE releasing g_subj_slot_busy:
         * - Keeps hook_dcam_dequeue in its ~6ns fast path during inference + cooldown
         * - Guarantees every frame grabbed next is 0ms stale (fresh!)
         * - Combined with SCHED_IDLE + 1-thread + cached 640x480 only -> locked 60 FPS LiveView! */
        int breath_slices = afc_now ? 1 : 2; /* 10ms during AF-C, 20ms during idle search */
        for (int sl = 0; sl < breath_slices; ++sl) {
            if (__atomic_load_n(&g_face_mode_enabled, __ATOMIC_ACQUIRE) ||
                __atomic_load_n(&g_multishot_busy, __ATOMIC_ACQUIRE) ||
                __atomic_load_n(&g_subj_mask, __ATOMIC_ACQUIRE) == 0u ||
                (!afc_now && __atomic_load_n(&g_afc_session_active, __ATOMIC_ACQUIRE))) {
                break;
            }
            struct timespec bts = {0, 10000000L};
            nanosleep(&bts, NULL);
        }
        __atomic_store_n(&g_subj_slot_busy, 0, __ATOMIC_RELEASE);
    }
    return NULL;
}

/* Integrity & hooking helpers */
static int verify_bytes(U base, U off, const uint8_t expected[8]) {
    const uint8_t *p = (const uint8_t *)(base + off);
    return memcmp(p, expected, 8) == 0;
}

static int patch_ptr_slot(U addr, U expected_val, U replacement) {
    U *slot = (U *)addr;
    if (expected_val != 0 && *slot != expected_val) return 3;
    if (*slot == 0) return 3;
    U page = addr & ~(U)4095;
    if (mprotect((void *)page, 4096, PROT_READ | PROT_WRITE) != 0) return 4;
    __atomic_store_n(slot, replacement, __ATOMIC_RELEASE);
    if (mprotect((void *)page, 4096, PROT_READ) != 0) {
        if (expected_val) __atomic_store_n(slot, expected_val, __ATOMIC_RELEASE);
        mprotect((void *)page, 4096, PROT_READ);
        return 5;
    }
    return 0;
}

static void unpatch_ptr_slot(U addr, U orig_val) {
    if (!addr || !orig_val) return;
    U page = addr & ~(U)4095;
    if (mprotect((void *)page, 4096, PROT_READ | PROT_WRITE) == 0) {
        __atomic_store_n((U *)addr, orig_val, __ATOMIC_RELEASE);
        mprotect((void *)page, 4096, PROT_READ);
    }
}

static int find_modules_cb(struct dl_phdr_info *info, size_t size, void *data) {
    (void)size; (void)data;
    if (!info->dlpi_name || info->dlpi_name[0] == '\0' ||
        strcmp(info->dlpi_name, "/system/bin/camera-service") == 0) {
        if (!cs_base) cs_base = (U)info->dlpi_addr;
        return 0;
    }
    const char *base_name = strrchr(info->dlpi_name, '/');
    base_name = base_name ? base_name + 1 : info->dlpi_name;
    if (strcmp(base_name, "libdcam_frwk.so") == 0) {
        frwk_base = (U)info->dlpi_addr;
    }
    return 0;
}

static void publish_telemetry(int rc, int enabled) {
    char text[1024];
    struct X2dRoiSharpness sh;
    memset(&sh, 0, sizeof(sh));
    x2d_afc_track_get_sharpness(&sh);
    int bus_linked = (__atomic_load_n(&fn_phase_get_z_state, __ATOMIC_ACQUIRE) != NULL);
    int len = snprintf(text, sizeof(text),
        "{\"protocol\":1,\"ready\":%s,\"reason\":%d,\"pid\":%d,\"enabled\":%d,\"responseMode\":%d,"
        "\"active\":%d,\"state\":%d,\"sessions\":%u,\"afcEntries\":%u,\"resets\":%u,\"faceDefers\":%u,"
        "\"framesOk\":%u,\"framesDrop\":%u,\"mapFail\":%u,\"updatesSent\":%u,"
        "\"srcW\":%d,\"srcH\":%d,\"lastUs\":%u,\"maxUs\":%u,"
        "\"scoreMilli\":%d,\"psrCenti\":%d,\"outX\":%d,\"outY\":%d,"
        "\"roiHfLf\":%u,\"roiSml\":%u,\"roiLuma\":%u,\"roiValid\":%d,\"roiHiRes\":%d,"
        "\"roiAniso\":%u,\"roiMotion\":%u,\"panEvents\":%u,"
        "\"tplFreezeFrames\":%u,\"busLinked\":%s,"
        "\"faceMode\":%d,\"subjMask\":%u,\"subjReady\":%u,\"subjFrames\":%u,\"subjCount\":%u,"
        "\"subjInferMs\":%u,\"subjLocked\":%u,\"subjAfId\":%u,\"subjZoom\":%u,"
        "\"subjGrabUs\":%u,\"subjGrabMaxUs\":%u}\n",
        rc == 0 ? "true" : "false", rc, getpid(), enabled,
        __atomic_load_n(&g_response_mode, __ATOMIC_RELAXED),
        __atomic_load_n(&g_track_active, __ATOMIC_RELAXED),
        __atomic_load_n(&g_tel_state, __ATOMIC_RELAXED),
        __atomic_load_n(&g_tel_sessions, __ATOMIC_RELAXED),
        __atomic_load_n(&g_tel_afc_entries, __ATOMIC_RELAXED),
        __atomic_load_n(&g_tel_resets, __ATOMIC_RELAXED),
        __atomic_load_n(&g_tel_face_defers, __ATOMIC_RELAXED),
        __atomic_load_n(&g_tel_frames_ok, __ATOMIC_RELAXED),
        __atomic_load_n(&g_tel_frames_drop, __ATOMIC_RELAXED),
        __atomic_load_n(&g_tel_map_fail, __ATOMIC_RELAXED),
        __atomic_load_n(&g_tel_updates_sent, __ATOMIC_RELAXED),
        __atomic_load_n(&g_tel_src_w, __ATOMIC_RELAXED),
        __atomic_load_n(&g_tel_src_h, __ATOMIC_RELAXED),
        __atomic_load_n(&g_tel_last_us, __ATOMIC_RELAXED),
        __atomic_load_n(&g_tel_max_us, __ATOMIC_RELAXED),
        __atomic_load_n(&g_tel_score_milli, __ATOMIC_RELAXED),
        __atomic_load_n(&g_tel_psr_centi, __ATOMIC_RELAXED),
        __atomic_load_n(&g_tel_out_x, __ATOMIC_RELAXED),
        __atomic_load_n(&g_tel_out_y, __ATOMIC_RELAXED),
        sh.hf_lf_milli, sh.norm_sml_milli, sh.mean_luma, sh.valid, sh.high_res,
        sh.anisotropy_milli, sh.frame_motion_milli,
        __atomic_load_n(&g_tel_pan_events, __ATOMIC_RELAXED),
        __atomic_load_n(&g_tel_tpl_freeze_frames, __ATOMIC_RELAXED),
        bus_linked ? "true" : "false",
        __atomic_load_n(&g_face_mode_enabled, __ATOMIC_RELAXED),
        __atomic_load_n(&g_subj_mask, __ATOMIC_RELAXED),
        __atomic_load_n(&g_tel_subj_ready, __ATOMIC_RELAXED),
        __atomic_load_n(&g_tel_subj_frames, __ATOMIC_RELAXED),
        __atomic_load_n(&g_tel_subj_count, __ATOMIC_RELAXED),
        __atomic_load_n(&g_tel_subj_infer_ms, __ATOMIC_RELAXED),
        __atomic_load_n(&g_tel_subj_locked, __ATOMIC_RELAXED),
        __atomic_load_n(&g_tel_subj_af_id, __ATOMIC_RELAXED),
        __atomic_load_n(&g_tel_subj_zoom, __ATOMIC_RELAXED),
        __atomic_load_n(&g_tel_subj_grab_us, __ATOMIC_RELAXED),
        __atomic_load_n(&g_tel_subj_grab_max_us, __ATOMIC_RELAXED));
    if (len <= 0 || (size_t)len >= sizeof(text)) return;
    int fd = open("/tmp/x2d-afc-track.next", O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC | O_NOFOLLOW, 0644);
    if (fd >= 0) {
        ssize_t w = write(fd, text, (size_t)len);
        close(fd);
        if (w == len) rename("/tmp/x2d-afc-track.next", "/tmp/x2d-afc-track.json");
        else unlink("/tmp/x2d-afc-track.next");
    }
}

static int attach_all(void) {
    /* Strict 8-byte code prologue verification against X2D 4.2.0 camera-service */
    static const struct { U off; uint8_t b[8]; } checks[] = {
        { CS_FN_START_SESSION,    {0xff,0xc3,0x04,0xd1,0xfc,0x6f,0x0d,0xa9} },
        { CS_FN_STOP_SESSION,     {0xff,0x83,0x01,0xd1,0xf6,0x57,0x03,0xa9} },
        { CS_FN_START_EXPOSING,   {0xff,0x03,0x02,0xd1,0xf5,0x2b,0x00,0xf9} },
        { CS_FN_STOP_EXPOSING,    {0xff,0x83,0x01,0xd1,0xf5,0x1b,0x00,0xf9} },
        { CS_FN_FIND_FOCUS_START, {0xff,0xc3,0x04,0xd1,0xfc,0x6f,0x0d,0xa9} },
        { CS_FN_FIND_FOCUS_STOP,  {0xff,0x03,0x02,0xd1,0xf6,0x57,0x05,0xa9} },
        { CS_FN_ST_AFC_ENTRY,     {0xf4,0x4f,0xbe,0xa9,0xfd,0x7b,0x01,0xa9} },
        { CS_FN_ST_AFC_EXIT,      {0xf3,0x0f,0x1e,0xf8,0xfd,0x7b,0x01,0xa9} },
        { CS_FN_ST_SESS_INIT,     {0xff,0x83,0x03,0xd1,0xf8,0x5f,0x0a,0xa9} },
        { CS_FN_ST_SESS_END,      {0xff,0xc3,0x03,0xd1,0xfb,0x4b,0x00,0xf9} },
        { CS_FN_ST_EXP_ENTRY,     {0xff,0x43,0x01,0xd1,0xf5,0x13,0x00,0xf9} },
        { CS_FN_ST_EXP_EXIT,      {0xfd,0x7b,0xbf,0xa9,0xfd,0x03,0x00,0x91} },
        { CS_FN_STATE_MACHINE,    {0xf4,0x4f,0xbe,0xa9,0xfd,0x7b,0x01,0xa9} },
        { CS_FN_META_CAST,        {0xf4,0x4f,0xbe,0xa9,0xfd,0x7b,0x01,0xa9} },
        { CS_FN_QOBJECT_EVENT,    {0xff,0x43,0x04,0xd1,0xfc,0x5f,0x0d,0xa9} },
        { CS_FN_SET_FOCUS_POINT,  {0xff,0x03,0x03,0xd1,0xf7,0x43,0x00,0xf9} },
        { CS_FN_POST_EVENT,       {0xff,0x03,0x02,0xd1,0xfa,0x67,0x03,0xa9} },
        { CS_FN_QEVENT_CTOR,      {0x48,0x25,0x00,0xf0,0x01,0x10,0x00,0x79} },
        { CS_FN_EXPOSURE_STATUS,  {0x00,0x98,0x44,0xf9,0x67,0x85,0x02,0x14} },
        { CS_FN_IN_SESSION,       {0x00,0x98,0x44,0xf9,0x17,0x7c,0x02,0x14} },
    };
    for (unsigned i = 0; i < sizeof(checks) / sizeof(checks[0]); ++i) {
        if (!verify_bytes(cs_base, checks[i].off, checks[i].b)) return 20 + (int)i;
    }

    /* Read resolved GOT pointers from libdcam_frwk.so (BIND_NOW) */
    U p_map  = *(U *)(frwk_base + FRWK_GOT_MEM_MAP);
    U p_sync = *(U *)(frwk_base + FRWK_GOT_MEM_SYNC);
    U p_deq  = *(U *)(frwk_base + FRWK_GOT_DCAM_DEQUEUE);
    U p_new  = *(U *)(cs_base + CS_GOT_OPERATOR_NEW);
    U p_meta = *(U *)(cs_base + CS_GOT_FSM_METAOBJ);
    if (!p_map || !p_sync || !p_deq || !p_new || !p_meta) return 40;

    fn_mem_map         = (int (*)(void *, void **))p_map;
    fn_mem_sync        = (int (*)(void *, int))p_sync;
    orig_dcam_dequeue  = (int (*)(void *, void *, void **))p_deq;
    fn_operator_new    = (void *(*)(size_t))p_new;
    g_fsm_meta_obj     = (const void *)p_meta;

    orig_start_session    = (void (*)(void *, int, const void *))(cs_base + CS_FN_START_SESSION);
    orig_stop_session     = (void (*)(void *, const void *))(cs_base + CS_FN_STOP_SESSION);
    orig_start_exposing   = (void (*)(void *, const void *))(cs_base + CS_FN_START_EXPOSING);
    orig_stop_exposing    = (void (*)(void *, const void *))(cs_base + CS_FN_STOP_EXPOSING);
    orig_find_focus_start = (void (*)(void *, const void *, int))(cs_base + CS_FN_FIND_FOCUS_START);
    orig_find_focus_stop  = (void (*)(void *, const void *))(cs_base + CS_FN_FIND_FOCUS_STOP);
    orig_st_afc_entry     = (void (*)(void *, void *))(cs_base + CS_FN_ST_AFC_ENTRY);
    orig_st_afc_exit      = (void (*)(void *, void *))(cs_base + CS_FN_ST_AFC_EXIT);
    orig_st_sess_init     = (void (*)(void *, void *))(cs_base + CS_FN_ST_SESS_INIT);
    orig_st_sess_end      = (void (*)(void *, void *))(cs_base + CS_FN_ST_SESS_END);
    orig_st_exp_entry     = (void (*)(void *, void *))(cs_base + CS_FN_ST_EXP_ENTRY);
    orig_st_exp_exit      = (void (*)(void *, void *))(cs_base + CS_FN_ST_EXP_EXIT);
    fn_state_machine      = (void *(*)(const void *))(cs_base + CS_FN_STATE_MACHINE);
    fn_meta_cast          = (void *(*)(const void *, const void *))(cs_base + CS_FN_META_CAST);
    orig_cam_event        = (uint8_t (*)(void *, void *))(cs_base + CS_FN_QOBJECT_EVENT);
    fn_set_focus_point    = (void (*)(void *, unsigned int))(cs_base + CS_FN_SET_FOCUS_POINT);
    fn_post_event         = (void (*)(void *, void *, int))(cs_base + CS_FN_POST_EVENT);
    fn_qevent_ctor        = (void (*)(void *, int))(cs_base + CS_FN_QEVENT_CTOR);
    fn_exposure_status    = (int (*)(const void *))(cs_base + CS_FN_EXPOSURE_STATUS);
    fn_in_session         = (int (*)(const void *))(cs_base + CS_FN_IN_SESSION);

    /* Start dedicated tracker worker & subject detector worker BEFORE enabling hooks */
    pthread_t worker;
    if (pthread_create(&worker, NULL, tracker_worker_thread, NULL) != 0) return 41;
    pthread_detach(worker);

    pthread_t subj_worker;
    if (pthread_create(&subj_worker, NULL, subject_det_thread, NULL) != 0) return 42;
    pthread_detach(subj_worker);

    struct { U addr; U orig; U hook; } slots[] = {
        { cs_base + CS_SLOT_START_SESSION,    cs_base + CS_FN_START_SESSION,    (U)hook_start_session },
        { cs_base + CS_SLOT_STOP_SESSION,     cs_base + CS_FN_STOP_SESSION,     (U)hook_stop_session },
        { cs_base + CS_SLOT_START_EXPOSING,   cs_base + CS_FN_START_EXPOSING,   (U)hook_start_exposing },
        { cs_base + CS_SLOT_STOP_EXPOSING,    cs_base + CS_FN_STOP_EXPOSING,    (U)hook_stop_exposing },
        { cs_base + CS_SLOT_FIND_FOCUS_START, cs_base + CS_FN_FIND_FOCUS_START, (U)hook_find_focus_start },
        { cs_base + CS_SLOT_FIND_FOCUS_STOP,  cs_base + CS_FN_FIND_FOCUS_STOP,  (U)hook_find_focus_stop },
        { cs_base + CS_SLOT_ST_AFC_ENTRY,     cs_base + CS_FN_ST_AFC_ENTRY,     (U)hook_st_afc_entry },
        { cs_base + CS_SLOT_ST_AFC_EXIT,      cs_base + CS_FN_ST_AFC_EXIT,      (U)hook_st_afc_exit },
        { cs_base + CS_SLOT_ST_SESS_INIT,     cs_base + CS_FN_ST_SESS_INIT,     (U)hook_st_sess_init },
        { cs_base + CS_SLOT_ST_SESS_END,      cs_base + CS_FN_ST_SESS_END,      (U)hook_st_sess_end },
        { cs_base + CS_SLOT_ST_EXP_ENTRY,     cs_base + CS_FN_ST_EXP_ENTRY,     (U)hook_st_exp_entry },
        { cs_base + CS_SLOT_ST_EXP_EXIT,      cs_base + CS_FN_ST_EXP_EXIT,      (U)hook_st_exp_exit },
        { cs_base + CS_SLOT_CAM_EVENT,        cs_base + CS_FN_QOBJECT_EVENT,    (U)hook_cam_event },
        { frwk_base + FRWK_GOT_DCAM_DEQUEUE,  p_deq,                            (U)hook_dcam_dequeue },
    };
    unsigned nslots = (unsigned)(sizeof(slots) / sizeof(slots[0]));
    for (unsigned i = 0; i < nslots; ++i) {
        int rc = patch_ptr_slot(slots[i].addr, slots[i].orig, slots[i].hook);
        if (rc != 0) {
            for (unsigned k = 0; k < i; ++k) unpatch_ptr_slot(slots[k].addr, slots[k].orig);
            return 50 + (int)i;
        }
    }
    return 0;
}

static void *startup_thread(void *unused) {
    (void)unused;
    setpriority(PRIO_PROCESS, 0, 15);
    /* Wait briefly for all LD_PRELOAD constructors (e.g. face_lock) to complete */
    {
        struct timespec init_ts = {0, 150000000};
        nanosleep(&init_ts, NULL);
    }

    for (unsigned i = 0; i < 120 && (!cs_base || !frwk_base); ++i) {
        dl_iterate_phdr(find_modules_cb, NULL);
        if (!cs_base || !frwk_base) {
            struct timespec ts = {0, 250000000};
            nanosleep(&ts, NULL);
        }
    }

    int enabled = afc_track_read_direct();
    __atomic_store_n(&g_config_enabled, enabled, __ATOMIC_RELEASE);
    int resp_mode = afc_response_read_direct();
    __atomic_store_n(&g_response_mode, resp_mode, __ATOMIC_RELEASE);
    uint32_t subj_mask = x2d_subject_read_enabled_mask();
    __atomic_store_n(&g_subj_mask, subj_mask, __ATOMIC_RELEASE);

    int rc = (!cs_base || !frwk_base) ? 1 : attach_all();
    publish_telemetry(rc, enabled);
    if (rc != 0) return NULL;

    int last_enabled = enabled;
    int last_resp = resp_mode;
    uint32_t last_eff_subj = __atomic_load_n(&g_face_mode_enabled, __ATOMIC_ACQUIRE) ? 0u : subj_mask;
    uint32_t last_sig = 0;
    for (;;) {
        struct timespec ts = {0, 250000000};
        nanosleep(&ts, NULL);
        int latest = afc_track_read_direct();
        __atomic_store_n(&g_config_enabled, latest, __ATOMIC_RELEASE);
        int latest_resp = afc_response_read_direct();
        __atomic_store_n(&g_response_mode, latest_resp, __ATOMIC_RELEASE);
        uint32_t latest_subj = x2d_subject_read_enabled_mask();
        __atomic_store_n(&g_subj_mask, latest_subj, __ATOMIC_RELEASE);
        int latest_face_mode = __atomic_load_n(&g_face_mode_enabled, __ATOMIC_ACQUIRE);
        int latest_ms_busy = read_multishot_busy();
        __atomic_store_n(&g_multishot_busy, latest_ms_busy, __ATOMIC_RELEASE);
        uint32_t latest_eff = (latest_face_mode || latest_ms_busy) ? 0u : latest_subj;
        if (last_eff_subj != 0u && latest_eff == 0u) {
            pthread_mutex_lock(&g_subj_frame_mtx);
            g_subj_wake_unload = 1;
            pthread_cond_signal(&g_subj_frame_cv);
            pthread_mutex_unlock(&g_subj_frame_mtx);
        }

        uint32_t sig = __atomic_load_n(&g_tel_sessions, __ATOMIC_RELAXED) +
                       __atomic_load_n(&g_tel_afc_entries, __ATOMIC_RELAXED) +
                       __atomic_load_n(&g_tel_resets, __ATOMIC_RELAXED) +
                       __atomic_load_n(&g_tel_frames_ok, __ATOMIC_RELAXED) +
                       __atomic_load_n(&g_tel_updates_sent, __ATOMIC_RELAXED) +
                       __atomic_load_n(&g_tel_face_defers, __ATOMIC_RELAXED) +
                       __atomic_load_n(&g_tel_map_fail, __ATOMIC_RELAXED) +
                       __atomic_load_n(&g_tel_subj_frames, __ATOMIC_RELAXED) +
                       (uint32_t)latest_face_mode +
                       (__atomic_load_n(&g_sharp_seq, __ATOMIC_RELAXED) >> 1);
        if (latest != last_enabled || latest_resp != last_resp || latest_eff != last_eff_subj || sig != last_sig) {
            publish_telemetry(0, latest);
            last_enabled = latest;
            last_resp = latest_resp;
            last_eff_subj = latest_eff;
            last_sig = sig;
        }
    }
    return NULL;
}

static int g_installed = 0;

__attribute__((constructor)) static void install(void) {
    const char *on1 = getenv("X2D_AFC_TRACKING");
    const char *on2 = getenv("X2D_AFC_PHASE_PRIORITY");
    int allowed = (on1 && strcmp(on1, "1") == 0) || (on2 && strcmp(on2, "1") == 0);
    if (!allowed) return;
    char path[128];
    ssize_t n = readlink("/proc/self/exe", path, sizeof(path) - 1);
    if (n <= 0 || n >= (ssize_t)sizeof(path)) return;
    path[n] = '\0';
    if (strcmp(path, "/system/bin/camera-service") != 0) return;
    if (__atomic_exchange_n(&g_installed, 1, __ATOMIC_ACQ_REL) != 0) return;
    pthread_t th;
    if (pthread_create(&th, NULL, startup_thread, NULL) == 0) {
        pthread_detach(th);
    } else {
        publish_telemetry(7, X2D_AFC_TRACK_DEFAULT);
    }
}
