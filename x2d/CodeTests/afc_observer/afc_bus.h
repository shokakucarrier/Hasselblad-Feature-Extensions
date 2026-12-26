/* X2D 4.2.0: Rev 28 Unified AF-C & 3D-Tracking Bidirectional Lock-Free Bus.
 *
 * Single Source of Truth shared across:
 *   - libx2d_afc_phase.so  (Z-axis Kalman servo, 5-state AF machine, PDAF/DFD/AE, direct bus ROI)
 *   - libx2d_afc_track.so  (XY 3D-Tracking, YOLO11n subject detection, ROI sharpness)
 *   - libx2d_afc_settle.so (dynamic AF-C stability wait gate)
 *
 * Pure freestanding C11 POD structs; zero heap allocation, zero mutexes on hot paths. */
#ifndef X2D_AFC_BUS_H
#define X2D_AFC_BUS_H

#include <stdint.h>

enum X2dAfModeState {
    X2D_AF_STATE_IDLE    = 0, /* No active AF-C session */
    X2D_AF_STATE_ACQUIRE = 1, /* Fresh AF-C press or subject switch -> 1-frame acquire */
    X2D_AF_STATE_LOCKED  = 2, /* Stationary sharp lock -> strict deadband & 5-frame settle */
    X2D_AF_STATE_PURSUIT = 3, /* Active Z-pursuit / panning / 3D-tracking -> 1-frame settle */
    X2D_AF_STATE_RESCUE  = 4, /* PDAF blind/periodic or CDAF rescue */
    X2D_AF_STATE_COAST   = 5  /* Brief 1-2 frame Lock-On coasting over transient occlusion */
};

/* Z -> XY & Settle snapshot published by libx2d_afc_phase.so on every 60Hz AF frame */
struct X2dAfZState {
    uint64_t ts_us;
    uint64_t cmd_ts_us;           /* Timestamp of last ABS motor command */
    uint32_t af_state;            /* enum X2dAfModeState */
    int32_t  lens_pos;            /* Current lens motor position */
    int32_t  target_pos;          /* Last commanded ABS motor target */
    int32_t  defocus_milli_fd;    /* |defocus| in milli-F-deltas (1000 = 1.0 F-delta) */
    uint32_t dfd_sigma2_milli;    /* Optical blur sigma^2 * 1000 from ROI sharpness/DFD */
    uint8_t  lens_moving;         /* 1 while motor is in-flight or within 55ms of >=10-step move */
    uint8_t  defocus_freeze_tpl;  /* 1 when defocus/motor blur should freeze 3D-Track template */
    uint8_t  pdaf_healthy;        /* 1 when rlt>=2, periodic==0, raw_conf>=15 */
    uint8_t  settle_fast;         /* 1 in ACQUIRE or PURSUIT -> 1-frame settle (~16ms) */
    int32_t  z_vel_fd_centi;      /* Rev 28: Kalman Z velocity in 0.01 F-delta/s */
};

/* XY -> Z snapshot published by libx2d_afc_track.so on every 60Hz tracking / YOLO frame */
struct X2dAfXyState {
    uint64_t ts_us;
    uint64_t target_switch_us;    /* Stamped on new session, subject ID switch, or hard re-anchor */
    int32_t  box_scale_rate_milli;/* Smoothed YOLO box area growth rate (permille/sec, +=approaching) */
    int32_t  track_vel_x_milli;   /* 2D tracker velocity X (milli-px per 33.3ms at 160x120) */
    int32_t  track_vel_y_milli;   /* 2D tracker velocity Y (milli-px per 33.3ms at 160x120) */
    int32_t  roi_norm_x;          /* Rev 27: Zero-lag live tracked ROI center X (0..10000) */
    int32_t  roi_norm_y;          /* Rev 27: Zero-lag live tracked ROI center Y (0..10000) */
    uint8_t  track_state;         /* 0=IDLE, 1=LOCKED, 2=COASTING, 3=LOST */
    uint8_t  pan_active;          /* 1 when 1D ego-motion projection detected camera pan */
    uint8_t  subj_active;         /* 1 when YOLO subject AF is driving the ROI */
    uint8_t  roi_valid;           /* Rev 27: 1 when roi_norm_x/y holds a valid live tracked target */
    int32_t  roi_norm_w;          /* Rev 28: Live tracked/YOLO box width (0..10000, 0 if unset) */
    int32_t  roi_norm_h;          /* Rev 28: Live tracked/YOLO box height (0..10000, 0 if unset) */
};

#endif
