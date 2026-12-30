/* X2D 100C (4.2.0): Minimal LD_PRELOAD safety shim for stock /system/bin/bsa_server.
 *
 * Stock Broadcom bsa_server (bsa_sv_bta_ble_cl_evt_hdlr @ 0x98320) copies GATT
 * characteristic read values into a fixed 102-byte BSA_BLE_CL_READ_EVT buffer
 * via __memcpy_chk(dst, src, val_len, 102) without clamping val_len first.
 * Modern MTA receivers (ColorOS/OPPO/OnePlus/vivo/Honor) return >102B JSON
 * (including ECDH public keys) on CHAR_STATUS (0x9954), which aborts stock
 * bsa_server with SIGABRT under Bionic FORTIFY.
 *
 * This shim leaves /system/bin/bsa_server 100% unmodified on disk and clamps
 * only the exact 102-byte FORTIFY copy so GATT reads succeed cleanly. */
#include <stddef.h>
#include <string.h>

void *__memcpy_chk(void *dst, const void *src, size_t n, size_t dstlen) {
    if (dstlen == 102u && n > 102u) {
        n = 102u;
    }
    return memcpy(dst, src, n);
}
