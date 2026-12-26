/* X2D 4.2.0: Rev 28 Closed-Loop Virtual Focus Simulator Verification Suite.
 *
 * Tests the real afc_phase_policy.h + afc_kalman_z.h + afc_spatial_roi.h + afc_servo_gate.h
 * headers inside a hardware-calibrated 60 Hz XCD linear STM + IMX461 PDAF Type-3 plant
 * across 8 canonical & cam.log-replayed scenarios. */
#define X2D_AFC_HOST_ONLY 1
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "afc_sim_plant.h"

static double traj_const_vel(unsigned f, const struct AfcSimScenario *sc) {
    /* Start at p0, move at p1 F-delta/s */
    double dt_s = (double)f * 0.016667;
    return sc->p0 + sc->p1 * AFC_SIM_SPF * dt_s;
}

static double traj_stop_and_go(unsigned f, const struct AfcSimScenario *sc) {
    unsigned eff = f <= sc->stop_frame ? f : sc->stop_frame;
    return sc->p0 + sc->p1 * AFC_SIM_SPF * ((double)eff * 0.016667);
}

static double traj_static(unsigned f, const struct AfcSimScenario *sc) {
    (void)f;
    return sc->p0;
}

static double traj_reversal(unsigned f, const struct AfcSimScenario *sc) {
    if (f < sc->f1) {
        return sc->p0 + sc->p1 * AFC_SIM_SPF * ((double)f * 0.016667);
    }
    double peak = sc->p0 + sc->p1 * AFC_SIM_SPF * ((double)sc->f1 * 0.016667);
    return peak + sc->p2 * AFC_SIM_SPF * ((double)(f - sc->f1) * 0.016667);
}

static void print_row(const char *id, const struct AfcSimMetrics *m) {
    printf("SIM | %-28s | rmse=%5.2f fd | in_foc=%5.1f%% | sharp=%5.1f%% | lock=%4dms | cdaf=%u | rev=%u | ret=%u | steps=%u\n",
           id, m->rmse_fd, m->in_focus_pct, m->sharp_lock_pct, m->lock_time_ms,
           m->cdaf_scans, m->motor_reversals, m->inflight_retargets, m->total_motor_steps);
}

int main(int argc, char **argv) {
    int dump_csv = (argc > 1 && strcmp(argv[1], "--csv") == 0);
    (void)dump_csv;

    /* Scenario 1: Constant-velocity approaching subject (+45 F-delta/s, 3.0s) */
    {
        struct AfcSimScenario sc = {
            .name = "1_approach_45fds",
            .init_lens_pos = 500.0,
            .total_frames = 180,
            .eval_start_frame = 20,
            .seed = 0x101ULL,
            .pdaf_noise_fd = 0.25,
            .enable_slew_skew = 1,
            .lv_shutter_us = 2500u,
            .base_raw_conf = 58,
            .p0 = 500.0,
            .p1 = 45.0,
            .lock_tol_fd = 2.0,
            .target_fn = traj_const_vel,
        };
        struct AfcSimMetrics m = afc_sim_run(&sc);
        print_row(sc.name, &m);
        assert(m.rmse_fd < 1.8);
        assert(m.in_focus_pct >= 82.0);
        assert(m.cdaf_scans == 0u);
        assert(m.motor_reversals == 0u);
    }

    /* Scenario 2: Stop-and-go runner (+55 F-delta/s -> abrupt stop at frame 60) */
    {
        struct AfcSimScenario sc = {
            .name = "2_stop_and_go_55fds",
            .init_lens_pos = 400.0,
            .total_frames = 150,
            .eval_start_frame = 18,
            .seed = 0x202ULL,
            .pdaf_noise_fd = 0.25,
            .enable_slew_skew = 1,
            .lv_shutter_us = 2500u,
            .base_raw_conf = 58,
            .p0 = 400.0,
            .p1 = 55.0,
            .stop_frame = 60,
            .allow_post_stop_check = 1,
            .lock_tol_fd = 1.5,
            .target_fn = traj_stop_and_go,
        };
        struct AfcSimMetrics m = afc_sim_run(&sc);
        print_row(sc.name, &m);
        assert(m.max_overshoot_fd < 2.2);
        assert(m.cdaf_scans == 0u);
        assert(m.motor_reversals <= 1u);
    }

    /* Scenario 3: Replay of cam.log TRACE A (cur=264, defocus=+12, unblended peak=295 @ conf=161) */
    {
        struct AfcSimScenario sc = {
            .name = "3_trace_a_spike_161",
            .init_lens_pos = 264.0,
            .total_frames = 45,
            .eval_start_frame = 0,
            .seed = 0x303ULL,
            .pdaf_noise_fd = 0.20,
            .enable_slew_skew = 1,
            .enable_dji_peak_bug = 1,
            .dji_peak_bug_steps = 19,
            .dji_peak_bug_conf = 161,
            .base_raw_conf = 85,
            .p0 = 276.0,
            .lock_target_pos = 276.0,
            .lock_tol_fd = 1.0,
            .target_fn = traj_static,
        };
        struct AfcSimMetrics m = afc_sim_run(&sc);
        print_row(sc.name, &m);
        assert(m.motor_reversals == 0u);
        assert(m.cdaf_scans == 0u);
        assert(m.lock_time_ms >= 0 && m.lock_time_ms <= 85);
    }

    /* Scenario 4: Replay of cam.log TRACE B (approach -> reversal with mild motion blur) */
    {
        struct AfcSimScenario sc = {
            .name = "4_trace_b_reversal_nocdaf",
            .init_lens_pos = 280.0,
            .total_frames = 140,
            .eval_start_frame = 10,
            .seed = 0x404ULL,
            .pdaf_noise_fd = 0.30,
            .enable_slew_skew = 1,
            .imu_level = 1,
            .gmv_level = 1,
            .lv_shutter_us = 6000u,
            .base_raw_conf = 48,
            .p0 = 280.0,
            .p1 = 30.0,
            .p2 = -30.0,
            .f1 = 55,
            .lock_tol_fd = 2.0,
            .target_fn = traj_reversal,
        };
        struct AfcSimMetrics m = afc_sim_run(&sc);
        print_row(sc.name, &m);
        assert(m.cdaf_scans == 0u);
        assert(m.in_focus_pct >= 80.0);
    }

    /* Scenario 5a: Replay of cam.log TRACE C (handheld imu_level=1, mis-locked at 358 vs subject at 258) */
    {
        struct AfcSimScenario sc = {
            .name = "5a_trace_c_handheld_recover",
            .init_lens_pos = 358.0,
            .total_frames = 60,
            .eval_start_frame = 0,
            .seed = 0x505ULL,
            .pdaf_noise_fd = 0.25,
            .enable_slew_skew = 1,
            .imu_level = 1,
            .gmv_level = 0,
            .lv_shutter_us = 6000u,
            .base_raw_conf = 58,
            .p0 = 258.0,
            .lock_target_pos = 258.0,
            .lock_tol_fd = 1.2,
            .target_fn = traj_static,
        };
        struct AfcSimMetrics m = afc_sim_run(&sc);
        print_row(sc.name, &m);
        assert(m.lock_time_ms >= 0 && m.lock_time_ms <= 110);
        assert(m.cdaf_scans == 0u);
    }

    /* Scenario 5b: Whip-pan 3-frame -35 F-delta background cliff MUST be rejected */
    {
        struct AfcSimScenario sc = {
            .name = "5b_whip_pan_bg_reject",
            .init_lens_pos = 500.0,
            .total_frames = 80,
            .eval_start_frame = 10,
            .seed = 0x506ULL,
            .pdaf_noise_fd = 0.20,
            .enable_slew_skew = 1,
            .imu_level = 2,
            .gmv_level = 2,
            .lv_shutter_us = 4000u,
            .base_raw_conf = 55,
            .bg_cliff_start = 25,
            .bg_cliff_frames = 3,
            .bg_cliff_offset_fd = -35.0,
            .bg_pan_active = 1,
            .p0 = 500.0,
            .target_fn = traj_static,
        };
        struct AfcSimMetrics m = afc_sim_run(&sc);
        print_row(sc.name, &m);
        assert(m.max_err_fd < 0.8);
        assert(m.total_motor_steps == 0u);
    }

    /* Scenario 6: Spatial ROI sizing comparison (4x inflated legacy vs Rev 28 compact core) */
    {
        struct X2dAfXyState xy;
        memset(&xy, 0, sizeof(xy));
        xy.ts_us = 1000000ULL;
        xy.track_state = 1u;
        xy.roi_norm_x = 5000;
        xy.roi_norm_y = 5000;
        xy.roi_norm_w = 1800;
        xy.roi_norm_h = 2000;
        xy.roi_valid = 1u;
        xy.subj_active = 0u;
        float ox = 0, oy = 0, ow = 0, oh = 0;
        int lead = 0;
        /* Legacy 200% inflated 0.24x0.26 box gets hard-capped to 0.11x0.13 (area reduced >75%!) */
        int bus = afc_phase_compute_direct_pdaf_roi(
            0.38f, 0.37f, 0.24f, 0.26f, &xy, 1010000ULL, 0, 0, &ox, &oy, &ow, &oh, &lead);
        assert(bus == 1);
        float old_area = 0.24f * 0.26f;
        float new_area = ow * oh;
        assert(new_area < old_area * 0.28f);
        printf("SIM | %-28s | area_drop=%.1f%% (%.3fx%.3f -> %.3fx%.3f)\n",
               "6_spatial_roi_cap", (1.0f - new_area / old_area) * 100.0f, 0.24f, 0.26f, ow, oh);
    }

    /* Scenario 7: Dim indoor low-SNR (1/100s shutter, raw_conf=16, 2-frame periodic dropouts) */
    {
        struct AfcSimScenario sc = {
            .name = "7_dim_indoor_low_snr",
            .init_lens_pos = 600.0,
            .total_frames = 150,
            .eval_start_frame = 20,
            .seed = 0x707ULL,
            .pdaf_noise_fd = 0.35,
            .enable_slew_skew = 1,
            .lv_shutter_us = 10000u,
            .base_raw_conf = 20,
            .periodic_every = 24,
            .p0 = 600.0,
            .p1 = 18.0,
            .lock_tol_fd = 2.0,
            .target_fn = traj_const_vel,
        };
        struct AfcSimMetrics m = afc_sim_run(&sc);
        print_row(sc.name, &m);
        assert(m.cdaf_scans == 0u);
        assert(m.rmse_fd < 2.2);
    }

    /* Scenario 8: Stationary sharp lock under handheld tremor (3.0s, imu_level=1, +/-0.8 fd noise) */
    {
        struct AfcSimScenario sc = {
            .name = "8_stationary_sharp_hold",
            .init_lens_pos = 800.0,
            .total_frames = 180,
            .eval_start_frame = 10,
            .seed = 0x808ULL,
            .pdaf_noise_fd = 0.35, /* 3-sigma ~ +/-1.05 fd */
            .enable_slew_skew = 1,
            .imu_level = 1,
            .gmv_level = 0,
            .lv_shutter_us = 4000u,
            .base_raw_conf = 55,
            .p0 = 800.0,
            .target_fn = traj_static,
        };
        struct AfcSimMetrics m = afc_sim_run(&sc);
        print_row(sc.name, &m);
        assert(m.total_motor_steps == 0u);
        assert(m.cdaf_scans == 0u);
    }

    printf("AFC_SIM_BENCHMARK_PASS\n");
    return 0;
}
