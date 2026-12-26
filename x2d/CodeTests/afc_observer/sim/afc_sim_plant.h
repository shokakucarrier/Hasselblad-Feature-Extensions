/* X2D 4.2.0: Hardware-Calibrated Closed-Loop Virtual Focus Simulator Plant.
 *
 * Calibrated directly to empirical on-camera X2D 100C + XCD linear STM telemetry
 * extracted from /blackbox/camera/log/cam.log:
 *   - 60 Hz master frame clock (dt = 16,667 us), spf = 6.3168 steps/F-delta
 *   - XCD linear STM motor dynamics:
 *       * Startup deadtime ~36ms on new/reversed ABS moves (16ms on same-dir in-flight extension)
 *       * Max slew velocity = 144 steps/frame (8,640 steps/s)
 *       * Max acceleration = 75 steps/frame^2
 *       * Arrival stop_err = 2 steps
 *   - IMX461 Type-3 PDAF + Rolling-Shutter ISP pipeline:
 *       * 2-frame exposure pipeline ring buffer
 *       * 0.22-frame MCU-to-ISP lens-position skew during fast STM motion
 *       * Optional DJI un-averaged multi-depth peak_pos spike bug (e.g. TRACE A +19 steps @ conf=161)
 *       * Near-focus PSR confidence dip + deterministic Gaussian noise
 *       * ROI-area-dependent multi-depth background contamination
 *       * Lorentzian passive ISP cur_fv & 1944x1248 ROI HF/LF sharpness curve
 *   - Exact libaaa.so HAF state machine (IDLE -> DIR_STAGE -> GOTO_PEAK -> DONE)
 *     including CDAF coarse-scan penalty when peak_conf < 100 and range_conf >= 100.
 *
 * Pure C11 header for deterministic host verification & CSV trajectory export. */
#ifndef X2D_AFC_SIM_PLANT_H
#define X2D_AFC_SIM_PLANT_H

#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "afc_phase_policy.h"

#define AFC_SIM_DT_US        16667ULL
#define AFC_SIM_SPF          6.3168
#define AFC_SIM_INF_POS      0
#define AFC_SIM_NEAR_POS     3290
#define AFC_SIM_MAX_VEL      144.0   /* steps/frame @ 60Hz */
#define AFC_SIM_MAX_ACC      75.0    /* steps/frame^2 */
#define AFC_SIM_STOP_ERR     2.0
#define AFC_SIM_DEADTIME_NEW 36000ULL
#define AFC_SIM_DEADTIME_EXT 16000ULL
#define AFC_SIM_SLEW_SKEW    0.22    /* frames of MCU->ISP position lag */

static inline uint64_t afc_sim_rng(uint64_t *state) {
    uint64_t x = *state;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    *state = x;
    return x * 0x2545F4914F6CDD1DULL;
}

static inline double afc_sim_gauss(uint64_t *rng) {
    /* Irwin-Hall approx: sum of 12 uniforms - 6 (zero mean, unit variance) */
    double s = 0.0;
    for (int i = 0; i < 12; ++i) {
        s += (double)(afc_sim_rng(rng) & 0xFFFFFFULL) / (double)0x1000000ULL;
    }
    return s - 6.0;
}

enum AfcSimHafState {
    SIM_HAF_IDLE = 0,
    SIM_HAF_GOTO_PEAK = 5,
    SIM_HAF_CDAF_SCAN = 3
};

struct AfcSimMetrics {
    unsigned frames;
    unsigned eval_frames;
    double   sum_sq_err_fd;
    double   rmse_fd;
    double   max_err_fd;
    double   in_focus_pct;         /* |err| <= 2.0 F-delta */
    double   sharp_lock_pct;       /* |err| <= 1.2 F-delta */
    double   max_overshoot_fd;
    int      lock_time_ms;         /* -1 if never locked */
    unsigned cdaf_scans;
    unsigned motor_reversals;
    unsigned total_motor_steps;
    unsigned haf_runs;
    unsigned inflight_retargets;
    unsigned spike_clamped;
    unsigned range_blocks;
    unsigned bg_suppressed;
};

struct AfcSimScenario {
    const char *name;
    double      init_lens_pos;
    unsigned    total_frames;
    unsigned    eval_start_frame;
    uint64_t    seed;
    /* Optional noise & hardware defect knobs */
    double      pdaf_noise_fd;
    int         enable_slew_skew;
    int         enable_dji_peak_bug;
    int         dji_peak_bug_steps;
    int         dji_peak_bug_conf;
    int         imu_level;
    int         gmv_level;
    uint32_t    lv_shutter_us;
    int         base_raw_conf;
    int         periodic_every;      /* >0: inject 2-frame periodic dropout every N frames */
    int         bg_cliff_start;
    int         bg_cliff_frames;
    double      bg_cliff_offset_fd;
    int         bg_pan_active;
    int         force_legacy_roi;    /* 1: 4x inflated area multi-depth leakage */
    /* Subject trajectory callback */
    double (*target_fn)(unsigned f, const struct AfcSimScenario *sc);
    /* Optional custom per-frame overrides */
    double      p0, p1, p2;
    unsigned    f1, f2;
    double      lock_target_pos;
    double      lock_tol_fd;
    int         allow_post_stop_check;
    unsigned    stop_frame;
    /* Optional CSV dump file */
    FILE       *csv;
};

struct AfcSimPlant {
    struct AfcPhaseState policy;
    uint64_t rng;
    uint64_t now_us;
    uint64_t af_done_us;

    /* Physical motor state */
    double   lens_pos;
    double   lens_vel;             /* steps/frame */
    int      motor_dir;            /* -1, 0, +1 */
    int      cmd_pending;
    int32_t  cmd_target;
    uint64_t cmd_ready_us;
    int32_t  active_target;
    int      in_flight_dir;

    /* 2-frame optical exposure pipeline history */
    double   hist_lens[3];
    double   hist_subj[3];
    int      hist_valid;

    /* HAF state machine */
    int      haf_state;
    unsigned cdaf_rem_frames;
    int32_t  cdaf_land_pos;
    int      prev_move_dir;

    /* Peak overshoot tracking */
    double   max_err_after_stop;
};

static inline void afc_sim_motor_issue(struct AfcSimPlant *p, int32_t target, int is_ext) {
    if (target < AFC_SIM_INF_POS) target = AFC_SIM_INF_POS;
    if (target > AFC_SIM_NEAR_POS) target = AFC_SIM_NEAR_POS;
    p->cmd_target = target;
    p->cmd_pending = 1;
    uint64_t dt = is_ext ? AFC_SIM_DEADTIME_EXT : AFC_SIM_DEADTIME_NEW;
    p->cmd_ready_us = p->now_us + dt;
}

static inline void afc_sim_motor_tick(struct AfcSimPlant *p, struct AfcSimMetrics *m, int count_move) {
    if (p->cmd_pending && p->now_us >= p->cmd_ready_us) {
        p->active_target = p->cmd_target;
        p->cmd_pending = 0;
    }
    if (p->haf_state == SIM_HAF_CDAF_SCAN) {
        if (p->cdaf_rem_frames > 0u) {
            --p->cdaf_rem_frames;
            /* Sweep +/-81 steps/frame during coarse scan */
            double step = (p->cdaf_rem_frames & 1u) ? 81.0 : -81.0;
            double old = p->lens_pos;
            p->lens_pos += step;
            if (p->lens_pos < AFC_SIM_INF_POS) p->lens_pos = AFC_SIM_INF_POS;
            if (p->lens_pos > AFC_SIM_NEAR_POS) p->lens_pos = AFC_SIM_NEAR_POS;
            p->lens_vel = p->lens_pos - old;
            if (count_move) m->total_motor_steps += (unsigned)fabs(p->lens_vel);
            if (p->cdaf_rem_frames == 0u) {
                p->lens_pos = (double)p->cdaf_land_pos;
                p->lens_vel = 0.0;
                p->haf_state = SIM_HAF_IDLE;
                p->af_done_us = p->now_us;
            }
        }
        return;
    }
    if (p->haf_state != SIM_HAF_GOTO_PEAK) {
        p->lens_vel = 0.0;
        return;
    }

    double err = (double)p->active_target - p->lens_pos;
    double abs_err = fabs(err);
    if (abs_err <= AFC_SIM_STOP_ERR && !p->cmd_pending) {
        p->lens_pos = (double)p->active_target;
        p->lens_vel = 0.0;
        p->haf_state = SIM_HAF_IDLE;
        p->af_done_us = p->now_us;
        return;
    }

    double sgn = err >= 0.0 ? 1.0 : -1.0;
    /* Braking distance v^2 / (2*a) */
    double v_max_brake = sqrt(2.0 * AFC_SIM_MAX_ACC * (abs_err > 0.0 ? abs_err : 0.0));
    double v_des = v_max_brake < AFC_SIM_MAX_VEL ? v_max_brake : AFC_SIM_MAX_VEL;
    v_des *= sgn;

    double dv = v_des - p->lens_vel;
    if (dv > AFC_SIM_MAX_ACC) dv = AFC_SIM_MAX_ACC;
    if (dv < -AFC_SIM_MAX_ACC) dv = -AFC_SIM_MAX_ACC;
    double v_new = p->lens_vel + dv;
    if (fabs(v_new) > abs_err && (v_new * err) > 0.0) {
        v_new = err;
    }
    double old_pos = p->lens_pos;
    p->lens_pos += v_new;
    if (p->lens_pos < AFC_SIM_INF_POS) p->lens_pos = AFC_SIM_INF_POS;
    if (p->lens_pos > AFC_SIM_NEAR_POS) p->lens_pos = AFC_SIM_NEAR_POS;
    p->lens_vel = p->lens_pos - old_pos;

    int cur_dir = p->lens_vel > 1.5 ? 1 : (p->lens_vel < -1.5 ? -1 : 0);
    if (count_move) {
        m->total_motor_steps += (unsigned)(fabs(p->lens_vel) + 0.5);
        if (cur_dir != 0 && p->prev_move_dir != 0 && cur_dir != p->prev_move_dir) {
            ++m->motor_reversals;
        }
    }
    if (cur_dir != 0) p->prev_move_dir = cur_dir;

    if (fabs((double)p->active_target - p->lens_pos) <= AFC_SIM_STOP_ERR && !p->cmd_pending) {
        p->lens_pos = (double)p->active_target;
        p->lens_vel = 0.0;
        p->haf_state = SIM_HAF_IDLE;
        p->af_done_us = p->now_us;
    }
}

static inline struct AfcSimMetrics afc_sim_run(const struct AfcSimScenario *sc) {
    struct AfcSimPlant p;
    struct AfcSimMetrics m;
    memset(&p, 0, sizeof(p));
    memset(&m, 0, sizeof(m));

    p.rng = sc->seed ? sc->seed : 0x9E3779B97F4A7C15ULL;
    p.now_us = 1000000ULL;
    p.af_done_us = 0ULL;
    p.lens_pos = sc->init_lens_pos;
    p.active_target = (int32_t)sc->init_lens_pos;
    p.policy.pdaf_trust = 70;
    p.policy.pdaf_trust_initialized = 1;
    p.policy.prev_haf_idle = 1;

    double init_subj = sc->target_fn(0u, sc);
    for (int i = 0; i < 3; ++i) {
        p.hist_lens[i] = p.lens_pos;
        p.hist_subj[i] = init_subj;
    }
    if (sc->csv) {
        fprintf(sc->csv, "frame,t_ms,subj_pos,lens_pos,err_fd,haf_state,defocus,raw_conf,peak_out,af_state,pan,cdaf_scans\n");
    }

    int locked_once = 0;
    double ref_lock_pos = sc->lock_target_pos;
    for (unsigned f = 0; f < sc->total_frames; ++f) {
        p.now_us += AFC_SIM_DT_US;
        double subj_true = sc->target_fn(f, sc);

        /* Advance motor */
        afc_sim_motor_tick(&p, &m, f >= sc->eval_start_frame);

        /* Check lock latency */
        double err_fd = fabs(subj_true - p.lens_pos) / AFC_SIM_SPF;
        if (!locked_once && sc->lock_tol_fd > 0.0 && f >= sc->eval_start_frame) {
            double chk_pos = (ref_lock_pos > 0.0) ? ref_lock_pos : subj_true;
            if (fabs(chk_pos - p.lens_pos) / AFC_SIM_SPF <= sc->lock_tol_fd) {
                locked_once = 1;
                m.lock_time_ms = (int)((f - sc->eval_start_frame) * 16.667);
            }
        }
        if (sc->allow_post_stop_check && f >= sc->stop_frame) {
            double ov = fabs(p.lens_pos - subj_true) / AFC_SIM_SPF;
            if (ov > m.max_overshoot_fd) m.max_overshoot_fd = ov;
        }

        /* 2-frame exposure pipeline delay */
        p.hist_lens[2] = p.hist_lens[1]; p.hist_lens[1] = p.hist_lens[0]; p.hist_lens[0] = p.lens_pos;
        p.hist_subj[2] = p.hist_subj[1]; p.hist_subj[1] = p.hist_subj[0]; p.hist_subj[0] = subj_true;
        double exp_lens = p.hist_lens[1];
        double exp_subj = p.hist_subj[1];

        /* Optional background cliff (panning over distant edge) */
        int in_cliff = (sc->bg_cliff_frames > 0 &&
                        (int)f >= sc->bg_cliff_start &&
                        (int)f < sc->bg_cliff_start + sc->bg_cliff_frames);
        double meas_subj = exp_subj;
        int is_multi_depth = 0;
        if (in_cliff) {
            meas_subj = exp_subj + sc->bg_cliff_offset_fd * AFC_SIM_SPF;
            is_multi_depth = sc->force_legacy_roi ? 1 : 0;
        } else if (sc->force_legacy_roi) {
            /* Legacy 4x ROI leaks background edge every frame */
            meas_subj = exp_subj - 10.0 * AFC_SIM_SPF;
            is_multi_depth = 1;
        }

        /* IMX461 PDAF measurement with slew timestamp skew & near-focus PSR dip */
        double true_def_steps = meas_subj - p.lens_pos;
        if (sc->enable_slew_skew) {
            true_def_steps += AFC_SIM_SLEW_SKEW * p.lens_vel;
        }
        double noise_steps = sc->pdaf_noise_fd * AFC_SIM_SPF * afc_sim_gauss(&p.rng);
        int32_t defocus = (int32_t)llround(true_def_steps + noise_steps);
        double fdelta = fabs((double)defocus) / AFC_SIM_SPF;

        /* Near-focus PSR confidence dip */
        int base_conf = sc->base_raw_conf > 0 ? sc->base_raw_conf : 52;
        int raw_conf = base_conf;
        if (fdelta < 1.2) {
            raw_conf = (raw_conf * 55) / 100;
        }
        if (raw_conf < 8) raw_conf = 8;

        int periodic_flag = 0;
        uint32_t conf_level = 2u;
        if (sc->periodic_every > 0 && ((int)f % sc->periodic_every == 0 || (int)f % sc->periodic_every == 1) && f > 5) {
            periodic_flag = 1;
            raw_conf = 9;
            conf_level = 1u;
        }

        /* Lorentzian passive ISP cur_fv + ROI sharpness */
        double true_err_fd = (exp_subj - exp_lens) / AFC_SIM_SPF;
        double blur_pen = (sc->imu_level >= 1 || sc->gmv_level >= 1 || fabs(p.lens_vel) > 10.0) ? 0.85 : 1.0;
        uint64_t cur_fv = (uint64_t)(10000.0 * blur_pen / (1.0 + (true_err_fd * true_err_fd) / 16.0));
        if (cur_fv < 100ULL) cur_fv = 100ULL;
        uint32_t hflf = (uint32_t)(280.0 * blur_pen / (1.0 + (true_err_fd * true_err_fd) / 20.0));
        struct X2dRoiSharpness sh;
        memset(&sh, 0, sizeof(sh));
        sh.timestamp_us = p.now_us;
        sh.hf_lf_milli = hflf;
        sh.hflf_best_milli = hflf;
        sh.norm_sml_milli = (hflf * 72u) / 100u;
        sh.mean_luma = 120u;
        sh.src_w = 1944u;
        sh.valid = 1u;
        sh.high_res = 1u;
        sh.anisotropy_milli = (sc->gmv_level >= 1) ? 1600u : 1000u;
        sh.frame_motion_milli = sc->bg_pan_active && in_cliff ? 120u : (uint32_t)(sc->gmv_level * 25);

        /* XY->Z bus snapshot */
        struct X2dAfXyState xy;
        memset(&xy, 0, sizeof(xy));
        xy.ts_us = p.now_us;
        xy.track_state = 1u;
        xy.pan_active = (uint8_t)((sc->bg_pan_active && in_cliff) ? 1u : 0u);
        xy.roi_norm_x = 5000;
        xy.roi_norm_y = 5000;
        xy.roi_norm_w = sc->force_legacy_roi ? 2400 : 900;
        xy.roi_norm_h = sc->force_legacy_roi ? 2400 : 1100;
        xy.roi_valid = 1u;
        afc_phase_on_xy_state(&p.policy, &xy, p.now_us);
        afc_phase_update_motion_blur(&p.policy, sc->imu_level, sc->gmv_level,
                                     sc->lv_shutter_us ? sc->lv_shutter_us : 4000u,
                                     0, &sh);

        int haf_idle = (p.haf_state == SIM_HAF_IDLE);
        int32_t cur_pos_i = (int32_t)llround(p.lens_pos);
        afc_phase_on_pdaf(&p.policy, 0, p.now_us, defocus, conf_level, raw_conf,
                          periodic_flag, is_multi_depth, (float)fdelta,
                          sc->imu_level >= 1, haf_idle, cur_fv, cur_pos_i,
                          AFC_SIM_INF_POS, AFC_SIM_NEAR_POS, 0, &sh);

        int32_t peak_logged = cur_pos_i;
        uint32_t elapsed_ms = (uint32_t)((p.now_us - p.af_done_us) / 1000ULL);
        if (haf_idle) {
            int ready = afc_phase_filter_ready(&p.policy, 0, 1, p.now_us, elapsed_ms, 0);
            int score1 = ready ? afc_phase_filter_score(&p.policy, 0, 1, 0, p.now_us, elapsed_ms, 0) : 0;
            int score0 = ready ? afc_phase_filter_score(&p.policy, 0, 0, 0, p.now_us, elapsed_ms, 0) : 0;
            if (score1 >= 6 || score0 >= 5) {
                ++m.haf_runs;
                /* Enter dir_stage */
                int32_t raw_peak = cur_pos_i + defocus;
                uint8_t orig_conf = (uint8_t)(raw_conf > 125 ? 125 : raw_conf);
                if (sc->enable_dji_peak_bug && f == sc->eval_start_frame) {
                    raw_peak = cur_pos_i + defocus + sc->dji_peak_bug_steps;
                    orig_conf = (uint8_t)sc->dji_peak_bug_conf;
                }
                int32_t peak_io = raw_peak;
                uint8_t eff_conf = afc_phase_filter_peak_conf(
                    &p.policy, 0, &peak_io, cur_pos_i, AFC_SIM_INF_POS, AFC_SIM_NEAR_POS,
                    orig_conf, 100, 120, 100, 80,
                    conf_level, raw_conf, periodic_flag, is_multi_depth,
                    defocus, 0, AFC_SIM_SPF, p.now_us);
                int32_t left = cur_pos_i - 148, right = cur_pos_i + 148;
                uint8_t range_conf = afc_phase_filter_peak_range(&p.policy, &left, &right, 100u, p.now_us);

                if (eff_conf >= 100u) {
                    uint32_t d_t = 1u, g_t = 1u, d_p = 0u, g_p = 0u;
                    int32_t d_pos = cur_pos_i + 148, g_pos = peak_io;
                    afc_phase_sanitize_dir_peak_cmds(
                        &p.policy, &peak_io, AFC_SIM_INF_POS, AFC_SIM_NEAR_POS,
                        &d_t, &d_pos, &d_p, &g_t, &g_pos, &g_p);
                    p.haf_state = SIM_HAF_GOTO_PEAK;
                    p.in_flight_dir = (peak_io > cur_pos_i) ? 1 : (peak_io < cur_pos_i ? -1 : 0);
                    peak_logged = peak_io;
                    afc_sim_motor_issue(&p, peak_io, 0);
                } else if (range_conf >= 100u) {
                    /* Fell into 200-267ms CDAF coarse scan! */
                    ++m.cdaf_scans;
                    p.haf_state = SIM_HAF_CDAF_SCAN;
                    p.cdaf_rem_frames = 14u;
                    p.cdaf_land_pos = (int32_t)llround(exp_subj);
                    peak_logged = p.cdaf_land_pos;
                } else {
                    /* Range firewall blocked coarse scan — stay cleanly at cur_pos_i */
                    p.af_done_us = p.now_us;
                }
            }
        } else if (p.haf_state == SIM_HAF_GOTO_PEAK) {
            int32_t new_pk = p.active_target;
            if (afc_phase_in_flight_retarget(
                    &p.policy, 0, 1u, p.active_target, cur_pos_i,
                    AFC_SIM_INF_POS, AFC_SIM_NEAR_POS,
                    defocus, conf_level, raw_conf, periodic_flag, is_multi_depth,
                    AFC_SIM_SPF, p.now_us, &new_pk)) {
                int new_dir = (new_pk > cur_pos_i) ? 1 : (new_pk < cur_pos_i ? -1 : 0);
                int is_ext = (p.in_flight_dir != 0 && new_dir == p.in_flight_dir);
                p.in_flight_dir = new_dir;
                peak_logged = new_pk;
                afc_sim_motor_issue(&p, new_pk, is_ext);
            }
        }

        if (f >= sc->eval_start_frame) {
            ++m.eval_frames;
            m.sum_sq_err_fd += err_fd * err_fd;
            if (err_fd > m.max_err_fd) m.max_err_fd = err_fd;
            if (err_fd <= 2.0) m.in_focus_pct += 1.0;
            if (err_fd <= 1.2) m.sharp_lock_pct += 1.0;
        }
        if (sc->csv) {
            fprintf(sc->csv, "%u,%.1f,%.2f,%.2f,%.3f,%d,%d,%d,%d,%u,%d,%u\n",
                    f, (double)f * 16.667, subj_true, p.lens_pos, err_fd,
                    p.haf_state, defocus, raw_conf, peak_logged,
                    p.policy.af_state, afc_phase_pan_recent(&p.policy, p.now_us),
                    m.cdaf_scans);
        }
    }

    m.frames = sc->total_frames;
    if (m.eval_frames > 0u) {
        m.rmse_fd = sqrt(m.sum_sq_err_fd / (double)m.eval_frames);
        m.in_focus_pct = (m.in_focus_pct * 100.0) / (double)m.eval_frames;
        m.sharp_lock_pct = (m.sharp_lock_pct * 100.0) / (double)m.eval_frames;
    }
    if (!locked_once && sc->lock_tol_fd > 0.0) m.lock_time_ms = -1;
    m.max_overshoot_fd = m.max_overshoot_fd;
    m.inflight_retargets = p.policy.pdaf_inflight_retargets;
    m.spike_clamped = p.policy.pdaf_spike_clamped;
    m.range_blocks = p.policy.cdaf_range_firewall_blocks;
    m.bg_suppressed = p.policy.pdaf_bg_jump_suppressed;
    return m;
}

#endif
