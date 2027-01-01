/* X2D 4.2.0: Rev 28 Servo Gate & Hard CDAF Coarse-Scan Firewall.
 *
 * Isolates stock libaaa.so command-level safety guards:
 *   1. CDAF Coarse-Scan Firewall (alg_set_peak_range): suppresses _dir_stage_get_peak_range
 *      hijacking AF-C into +/-157-step safe_range_start_pos + SetFocusScan(32767/32768)
 *      whenever genuine CDAF rescue is NOT explicitly armed.
 *   2. Rev 9+11 dir_stage ABS command sanitizer & backtrack eliminator.
 *
 * Pure freestanding C11 header (zero libm, zero heap). */
#ifndef X2D_AFC_SERVO_GATE_H
#define X2D_AFC_SERVO_GATE_H

#include <stdint.h>

/* Hard firewall for alg_set_peak_range(ch, alg=1, left, right, range_conf).
 * Returns 0 to block _dir_stage_get_peak_range fallback into 200-499ms CDAF coarse scan,
 * or original range_conf when explicit CDAF rescue is active. */
static inline uint8_t afc_servo_filter_peak_range(int cdaf_rescue_active,
                                                  uint8_t orig_range_conf,
                                                  uint32_t *blocks_counter) {
    if (orig_range_conf == 0u) return 0u;
    if (!cdaf_rescue_active) {
        if (blocks_counter) ++(*blocks_counter);
        return 0u;
    }
    return orig_range_conf;
}

/* Rev 9 + Rev 11: Sanitize _dir_stage_get_peak outputs when PDAF (alg==1) wins in AF-C.
 * Always overwrites BOTH dir_cmd & goto_cmd to {CMD_ABS=1, clamped_peak, 0} so Frame 1
 * drives straight to peak with zero backtrack whip and zero leaked CMD_SCAN(3). */
static inline int afc_servo_sanitize_dir_peak_cmds(int32_t *peak_pos_io,
                                                   int32_t inf_pos, int32_t near_pos,
                                                   uint32_t *dir_cmd_type, int32_t *dir_cmd_pos,
                                                   uint32_t *dir_cmd_param,
                                                   uint32_t *goto_cmd_type, int32_t *goto_cmd_pos,
                                                   uint32_t *goto_cmd_param,
                                                   uint32_t *scan_sanitized_cnt,
                                                   uint32_t *backtrack_elim_cnt) {
    if (!peak_pos_io || !dir_cmd_type || !dir_cmd_pos || !dir_cmd_param ||
        !goto_cmd_type || !goto_cmd_pos || !goto_cmd_param) {
        return 0;
    }
    int32_t peak = *peak_pos_io;
    if (inf_pos < near_pos) {
        if (peak < inf_pos) peak = inf_pos;
        if (peak > near_pos) peak = near_pos;
        *peak_pos_io = peak;
    }
    int bad_type = (*goto_cmd_type != 1u || *dir_cmd_type != 1u);
    int bad_pos  = (*dir_cmd_pos != peak || *goto_cmd_pos != peak);
    if (bad_type || bad_pos) {
        *dir_cmd_type = 1u;
        *dir_cmd_pos = peak;
        *dir_cmd_param = 0u;
        *goto_cmd_type = 1u;
        *goto_cmd_pos = peak;
        *goto_cmd_param = 0u;
        if (bad_type && scan_sanitized_cnt) ++(*scan_sanitized_cnt);
        if (bad_pos && backtrack_elim_cnt) ++(*backtrack_elim_cnt);
        return 1;
    }
    return 0;
}

#endif
