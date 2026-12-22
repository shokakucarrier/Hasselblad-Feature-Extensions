#ifndef X2D_GODOX_TTL_POLICY_H
#define X2D_GODOX_TTL_POLICY_H

#include <stdint.h>

/*
 * X2D 100C 4.2.0 librcam.so nikonflash protocol routing policy for Nikon CLS
 * wireless TTL triggers (Godox X2T-N / XPro-N / XProII-N / X3-N / X1T-N /
 * V1-N TX Master).
 *
 * Stock librcam.so sets is_profoto = (cmd_a1[8] == 0x00):
 *   - is_profoto == 0 -> single-flash Nikon protocol (0xD7 preflash, 0xD3 2-byte power)
 *   - is_profoto == 1 -> wireless/multi-group protocol (0xDA preflash, 0xD4 6-byte power)
 *
 * Classification rules (strictly isolating Profoto and on-camera single flashes):
 *   1. Profoto Air Remote TTL-N: cmd_a1[0] == 0xA1 && cmd_a1[8] == 0x00
 *      -> x2d_godox_is_cls_wireless_trigger() == 0 (100% stock Profoto path, untouched).
 *   2. Nikon CLS Wireless Commander (Godox X2T-N / XPro-N / XProII-N / X3-N / X1T-N /
 *      V1-N TX): cmd_a1[0] == 0xA1 && cmd_a1[8] != 0x00 &&
 *                cmd_a0[0] == 0xA0 && cmd_a0[6] == 0x80
 *      -> x2d_godox_is_cls_wireless_trigger() == 1 (route to wireless 0xD9 + 0xDA/DB/DC + 0xD4).
 *   3. Standard on-camera flash (Godox V1-N / V100-N / iT30Pro-N / Nikon SB):
 *      cmd_a1[8] != 0x00 && cmd_a0[6] != 0x80
 *      -> x2d_godox_is_cls_wireless_trigger() == 0 (100% stock single-flash 0xD7 / 0xD3 path).
 */
static inline int x2d_godox_is_cls_wireless_trigger(const uint8_t *cmd_a1, const uint8_t *cmd_a0) {
    if (!cmd_a1 || !cmd_a0) return 0;
    return (cmd_a1[0] == 0xA1U && cmd_a1[8] != 0x00U &&
            cmd_a0[0] == 0xA0U && cmd_a0[6] == 0x80U) ? 1 : 0;
}

static inline int x2d_godox_should_use_wireless_ttl(const uint8_t *cmd_a1, const uint8_t *cmd_a0) {
    if (!cmd_a1 || !cmd_a0) return 0;
    if (cmd_a1[0] == 0xA1U && cmd_a1[8] == 0x00U) {
        return 1; /* Stock Profoto */
    }
    return x2d_godox_is_cls_wireless_trigger(cmd_a1, cmd_a0);
}

/*
 * Select Nikon CLS wireless group preflash 1 opcode from 0xA0 FLASH_SETTINGS:
 *   - cmd_a0[0x15] low nibble == 1 or 2 -> Group A TTL -> 0xDA
 *   - cmd_a0[0x16] high nibble == 1 or 2 -> Group B TTL -> 0xDB
 *   - cmd_a0[0x16] low nibble == 1 or 2 -> Group C TTL -> 0xDC
 * Default fallback: 0xDA (Group A).
 */
static inline uint8_t x2d_godox_select_preflash_cmd(const uint8_t *cmd_a0) {
    if (!cmd_a0 || cmd_a0[0] != 0xA0U || cmd_a0[6] != 0x80U) {
        return 0xDAU;
    }
    uint8_t grp_a = (uint8_t)(cmd_a0[0x15] & 0x0fU);
    uint8_t grp_b = (uint8_t)((cmd_a0[0x16] >> 4) & 0x0fU);
    uint8_t grp_c = (uint8_t)(cmd_a0[0x16] & 0x0fU);
    if (grp_a == 1U || grp_a == 2U) return 0xDAU;
    if (grp_b == 1U || grp_b == 2U) return 0xDBU;
    if (grp_c == 1U || grp_c == 2U) return 0xDCU;
    return 0xDAU;
}

/* True if Nikon CLS Master group (high nibble of cmd_a0[0x15]) is set to TTL (1 or 2). */
static inline int x2d_godox_cls_master_ttl(const uint8_t *cmd_a0) {
    if (!cmd_a0 || cmd_a0[0] != 0xA0U || cmd_a0[6] != 0x80U) {
        return 0;
    }
    uint8_t master = (uint8_t)((cmd_a0[0x15] >> 4) & 0x0fU);
    return (master == 1U || master == 2U) ? 1 : 0;
}

/*
 * Populate Nikon CLS 0xD4 6-byte wireless TTL power payload at d4[5..9]:
 *   d4[5] = 0x00 (normal sync flags; top 2 bits must not be 0b11)
 *   d4[6] = Master power (pwr if on-camera Master is TTL, else 0x00 for pure triggers)
 *   d4[7] = Group A power
 *   d4[8] = Group B power
 *   d4[9] = Group C power
 * (d4[10] = 0x24 is written natively by stock librcam.so.)
 */
static inline void x2d_godox_fill_d4_payload(uint8_t *d4, const uint8_t *cmd_a0, uint8_t pwr) {
    if (!d4) return;
    d4[5] = 0x00U;
    d4[6] = x2d_godox_cls_master_ttl(cmd_a0) ? pwr : 0x00U;
    d4[7] = pwr;
    d4[8] = pwr;
    d4[9] = pwr;
}

#endif
