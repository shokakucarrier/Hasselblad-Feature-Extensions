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
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <time.h>
#include <unistd.h>

#include "afc_track_config.h"
#include "afc_tracker_core.h"
#include "afc_roi_sharpness.h"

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

static int cam_face_owns_roi(void *cam) {
    if (!cam) return 0;
    U *vt = *(U **)cam;
    int (*fn_fd)(const void *) = (int (*)(const void *))vt[CAM_VT_FACE_DETECTION / 8];
    if (!fn_fd) return 0;
    int fm = fn_fd(cam) & 0xff;
    if (fm != 1 && fm != 2) return 0;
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

    int face_owns = cam_face_owns_roi(cam);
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
    if (face_owns) {
        update_face_roi_from_cam(cam, 0);
    }
    __atomic_store_n(&g_afc_session_active, 1, __ATOMIC_RELEASE);

    if (!__atomic_load_n(&g_config_enabled, __ATOMIC_ACQUIRE)) return;

    if (face_owns) {
        __atomic_add_fetch(&g_tel_face_defers, 1, __ATOMIC_RELAXED);
        return;
    }

    pthread_mutex_lock(&g_session_mtx);
    if (!__atomic_load_n(&g_track_active, __ATOMIC_ACQUIRE)) {
        unsigned int pt = init_pt;
        int32_t nx = inx, ny = iny, nw = inw, nh = inh;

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
    }
    pthread_mutex_unlock(&g_session_mtx);
}

static void session_end_and_restore_on_main(void *fsm) {
    void *cam = NULL;
    uint32_t restore_pt = 0;
    int do_restore = 0;
    __atomic_store_n(&g_face_active, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&g_session_cam, NULL, __ATOMIC_RELEASE);
    __atomic_store_n(&g_afc_session_active, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&g_motion_grid_valid, 0, __ATOMIC_RELEASE);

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

/* dcam_dequeue GOT hook: zero-overhead when idle, < 0.4ms NV12 subsample when tracking */
static int hook_dcam_dequeue(void *cam_handle, void *stream_handle, void **out_frame) {
    int rc = orig_dcam_dequeue(cam_handle, stream_handle, out_frame);
    if (rc != 0 || !out_frame || !*out_frame) return rc;

    /* Ultra-fast idle path: 3 atomic loads (~3 ns) */
    int trk_active = __atomic_load_n(&g_track_active, __ATOMIC_ACQUIRE);
    int afc_active = __atomic_load_n(&g_afc_session_active, __ATOMIC_ACQUIRE);
    if (!trk_active && !afc_active) return rc;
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
    if (w <= 800) {
        __atomic_store_n(&g_ml_stream, stream_handle, __ATOMIC_RELAXED);
        __atomic_store_n(&g_ml_last_us, ts, __ATOMIC_RELAXED);
    } else {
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

/* Dedicated low-priority background tracker worker thread */
static void *tracker_worker_thread(void *unused) {
    (void)unused;
    setpriority(PRIO_PROCESS, 0, 5);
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
        if (g_worker_gen != fgen) {
            int32_t nx, ny, nw, nh;
            pthread_mutex_lock(&g_session_mtx);
            nx = g_init_nx; ny = g_init_ny; nw = g_init_nw; nh = g_init_nh;
            pthread_mutex_unlock(&g_session_mtx);
            afc_tracker_init(&g_tracker, &g_work_frame, nx, ny, nw, nh);
            g_worker_gen = fgen;
            __atomic_store_n(&g_tel_state, X2D_TRK_LOCKED, __ATOMIC_RELAXED);
            __atomic_store_n(&g_tel_src_w, g_work_frame.src_w, __ATOMIC_RELAXED);
            __atomic_store_n(&g_tel_src_h, g_work_frame.src_h, __ATOMIC_RELAXED);
            __atomic_add_fetch(&g_tel_frames_ok, 1, __ATOMIC_RELAXED);
        } else {
            struct X2dTrackResult r = afc_tracker_update(&g_tracker, &g_work_frame);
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
                if (r.moved) {
                    post_tracked_point(r.norm_x, r.norm_y, fgen);
                }
            }
            __atomic_add_fetch(&g_tel_frames_ok, 1, __ATOMIC_RELAXED);
        }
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
    char text[640];
    struct X2dRoiSharpness sh;
    memset(&sh, 0, sizeof(sh));
    x2d_afc_track_get_sharpness(&sh);
    int len = snprintf(text, sizeof(text),
        "{\"protocol\":1,\"ready\":%s,\"reason\":%d,\"pid\":%d,\"enabled\":%d,"
        "\"active\":%d,\"state\":%d,\"sessions\":%u,\"afcEntries\":%u,\"resets\":%u,\"faceDefers\":%u,"
        "\"framesOk\":%u,\"framesDrop\":%u,\"mapFail\":%u,\"updatesSent\":%u,"
        "\"srcW\":%d,\"srcH\":%d,\"lastUs\":%u,\"maxUs\":%u,"
        "\"scoreMilli\":%d,\"psrCenti\":%d,\"outX\":%d,\"outY\":%d,"
        "\"roiHfLf\":%u,\"roiSml\":%u,\"roiLuma\":%u,\"roiValid\":%d,\"roiHiRes\":%d,"
        "\"roiAniso\":%u,\"roiMotion\":%u,\"panEvents\":%u}\n",
        rc == 0 ? "true" : "false", rc, getpid(), enabled,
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
        __atomic_load_n(&g_tel_pan_events, __ATOMIC_RELAXED));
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

    /* Start dedicated tracker worker BEFORE enabling hooks */
    pthread_t worker;
    if (pthread_create(&worker, NULL, tracker_worker_thread, NULL) != 0) return 41;
    pthread_detach(worker);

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

    int rc = (!cs_base || !frwk_base) ? 1 : attach_all();
    publish_telemetry(rc, enabled);
    if (rc != 0) return NULL;

    int last_enabled = enabled;
    uint32_t last_sig = 0;
    for (;;) {
        struct timespec ts = {0, 250000000};
        nanosleep(&ts, NULL);
        int latest = afc_track_read_direct();
        __atomic_store_n(&g_config_enabled, latest, __ATOMIC_RELEASE);

        uint32_t sig = __atomic_load_n(&g_tel_sessions, __ATOMIC_RELAXED) +
                       __atomic_load_n(&g_tel_afc_entries, __ATOMIC_RELAXED) +
                       __atomic_load_n(&g_tel_resets, __ATOMIC_RELAXED) +
                       __atomic_load_n(&g_tel_frames_ok, __ATOMIC_RELAXED) +
                       __atomic_load_n(&g_tel_updates_sent, __ATOMIC_RELAXED) +
                       __atomic_load_n(&g_tel_face_defers, __ATOMIC_RELAXED) +
                       __atomic_load_n(&g_tel_map_fail, __ATOMIC_RELAXED) +
                       (__atomic_load_n(&g_sharp_seq, __ATOMIC_RELAXED) >> 1);
        if (latest != last_enabled || sig != last_sig) {
            publish_telemetry(0, latest);
            last_enabled = latest;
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
