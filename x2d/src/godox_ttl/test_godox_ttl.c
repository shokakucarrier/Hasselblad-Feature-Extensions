#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "godox_ttl_policy.h"

int main(void) {
    uint8_t a1[22], a0[25], d4[12];

    /* 1. Live Godox X2T-N capture: a1[8]=0x01, a0[6]=0x80, a0[0x15]=0x01 -> CLS wireless */
    memset(a1, 0, sizeof(a1));
    memset(a0, 0, sizeof(a0));
    a1[0] = 0xA1; a1[8] = 0x01;
    a0[0] = 0xA0; a0[5] = 0x01; a0[6] = 0x80; a0[0x15] = 0x01;
    assert(x2d_godox_is_cls_wireless_trigger(a1, a0) == 1);
    assert(x2d_godox_should_use_wireless_ttl(a1, a0) == 1);
    assert(x2d_godox_cls_master_ttl(a0) == 0);
    assert(x2d_godox_select_preflash_cmd(a0) == 0xDA);

    /* 2. Other Godox Nikon triggers (XPro-N / XProII-N / X3-N / X1T-N with non-0x01 a1[8]) */
    a1[8] = 0x02;
    assert(x2d_godox_is_cls_wireless_trigger(a1, a0) == 1);
    assert(x2d_godox_should_use_wireless_ttl(a1, a0) == 1);

    /* 3. Pure wireless trigger 0xD4 payload: flags=0x00, Master=0x00, A/B/C=pwr, tail untouched */
    memset(d4, 0xFF, sizeof(d4));
    d4[10] = 0x24;
    x2d_godox_fill_d4_payload(d4, a0, 97);
    assert(d4[5] == 0x00 && d4[6] == 0x00 && d4[7] == 97 && d4[8] == 97 && d4[9] == 97 && d4[10] == 0x24);

    /* 4. On-camera Wireless Master TX (e.g. V1-N TX Master=TTL + Group A=TTL -> a0[0x15]=0x11) */
    a0[0x15] = 0x11;
    assert(x2d_godox_is_cls_wireless_trigger(a1, a0) == 1);
    assert(x2d_godox_cls_master_ttl(a0) == 1);
    assert(x2d_godox_select_preflash_cmd(a0) == 0xDA);
    x2d_godox_fill_d4_payload(d4, a0, 81);
    assert(d4[5] == 0x00 && d4[6] == 81 && d4[7] == 81 && d4[8] == 81 && d4[9] == 81);

    /* 5. On-camera single flash (Godox V1-N / V100-N / iT30Pro-N / Nikon SB): 100% stock */
    a1[8] = 0x01;
    a0[6] = 0x01; /* i-TTL */
    assert(x2d_godox_is_cls_wireless_trigger(a1, a0) == 0);
    assert(x2d_godox_should_use_wireless_ttl(a1, a0) == 0);
    a0[6] = 0x02; /* i-TTL BL */
    assert(x2d_godox_is_cls_wireless_trigger(a1, a0) == 0);
    assert(x2d_godox_should_use_wireless_ttl(a1, a0) == 0);
    a0[6] = 0x04; /* Manual */
    assert(x2d_godox_is_cls_wireless_trigger(a1, a0) == 0);
    assert(x2d_godox_should_use_wireless_ttl(a1, a0) == 0);

    /* 6. Stock Profoto Air Remote TTL-N (a1[8]==0x00): NEVER classified as Godox CLS! */
    a1[8] = 0x00; a0[6] = 0x80; a0[0x15] = 0x01;
    assert(x2d_godox_is_cls_wireless_trigger(a1, a0) == 0);
    assert(x2d_godox_should_use_wireless_ttl(a1, a0) == 1);
    a0[6] = 0x01;
    assert(x2d_godox_is_cls_wireless_trigger(a1, a0) == 0);
    assert(x2d_godox_should_use_wireless_ttl(a1, a0) == 1);

    /* 7. Group A / B / C preflash opcode selection */
    memset(a0, 0, sizeof(a0));
    a0[0] = 0xA0; a0[6] = 0x80; a0[0x15] = 0x01; a0[0x16] = 0x00;
    assert(x2d_godox_select_preflash_cmd(a0) == 0xDA);
    a0[0x15] = 0x00; a0[0x16] = 0x10;
    assert(x2d_godox_select_preflash_cmd(a0) == 0xDB);
    a0[0x15] = 0x00; a0[0x16] = 0x01;
    assert(x2d_godox_select_preflash_cmd(a0) == 0xDC);
    a0[0x15] = 0x00; a0[0x16] = 0x00;
    assert(x2d_godox_select_preflash_cmd(a0) == 0xDA); /* Default fallback */

    /* 8. Null / invalid buffer guards */
    assert(x2d_godox_is_cls_wireless_trigger(NULL, a0) == 0);
    assert(x2d_godox_is_cls_wireless_trigger(a1, NULL) == 0);
    assert(x2d_godox_select_preflash_cmd(NULL) == 0xDA);
    assert(x2d_godox_cls_master_ttl(NULL) == 0);

    printf("GODOX_TTL_POLICY_PASS\n");
    return 0;
}
