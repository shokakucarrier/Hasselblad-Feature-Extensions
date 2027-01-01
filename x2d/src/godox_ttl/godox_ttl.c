/* X2D 100C 4.2.0: Nikon CLS / Godox wireless TTL trigger adapter (libx2d_godox_ttl.so).
 *
 * Implements standard Nikon CLS wireless preflash and main-flash power choreography
 * for Godox Nikon-mount triggers (X2T-N / XPro-N / XProII-N / X3-N / X1T-N / V1-N TX)
 * while leaving stock Profoto Air Remote TTL-N and on-camera flashes (e.g. V1-N /
 * V100-N / iT30Pro-N / Nikon SB) 100% untouched:
 *   1. Routes Nikon CLS wireless commanders (cmd_a1[8] != 0x00 && cmd_a0[6] == 0x80)
 *      to X2D's wireless path (is_profoto = 1), and reverts cleanly on hot-swap.
 *   2. Resets stock librcam.so's stale Preflash-2 flag ([flash_ctx + 0xc] = 0) at the
 *      start of each metering cycle so every consecutive shot fires Preflash 1.
 *   3. Immediately before Preflash 1 (FSM state 5, cmd 3), transmits the mandatory
 *      Nikon CLS 0xD9 session-arm command (1B TX 0xD9 + 85 us + 1B fixed echo 0xD9)
 *      followed by a 7.5 ms RF arm settle so wireless receivers arm for preflash, then
 *      lets stock librcam.so transmit 0xDA (Group A) / 0xDB (B) / 0xDC (C).
 *   4. On 0xD4 power dispatch, populates flags=0x00, optional Master TTL byte, and
 *      Group A/B/C power bytes (d4[5..9]); stock writes d4[10]=0x24 and sends 0xD4.
 */
#define _GNU_SOURCE
#include <link.h>
#include <pthread.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>
#include "godox_ttl_policy.h"

/* Stock X2D 100C 4.2.0 librcam.so offsets (SHA-256 72ebc8de...) */
#define RCAM_GOT_LOG_MGR_CHECK    0x29f140UL
#define RCAM_GOT_ENTER_PF_METER   0x29fa30UL
#define RCAM_OFF_TAG              0x2ce52cUL
#define RCAM_OFF_CMD_A1           0x2ce5fcUL
#define RCAM_OFF_CMD_A0           0x2ce654UL
#define RCAM_OFF_CMD_DA           0x2ce674UL
#define RCAM_OFF_CMD_D4           0x2ce686UL

#define RCAM_RET_SET_PF_PWR       0xcf344UL
#define RCAM_RET_FSM_TICK         0xd0368UL
#define RCAM_RET_INIT_DECIDE      0xd08d0UL
#define RCAM_RET_EXEC_POWER       0xd17c8UL

/* Exact AArch64 instruction words at the 4 return sites (runtime firmware guard) */
#define RCAM_INSN_SET_PF_PWR      0x36000300U
#define RCAM_INSN_FSM_TICK        0x360005a0U
#define RCAM_INSN_INIT_DECIDE     0x34002b33U
#define RCAM_INSN_EXEC_POWER      0x36000300U

/* Stock librcam.so LENC hotshoe driver offsets (X2D 100C 4.2.0) */
#define RCAM_FN_HOTSHOE_SET_CLK   0xe2ce8UL
#define RCAM_FN_HOTSHOE_SET_DATA  0xe2db8UL
#define RCAM_FN_HOTSHOE_WAKE      0xe2e50UL
#define RCAM_FN_HOTSHOE_WAIT_LINE 0xe3090UL
#define RCAM_FN_HOTSHOE_TX_START  0xe3270UL
#define RCAM_FN_HOTSHOE_TX_WAIT   0xe3758UL
#define RCAM_FN_HOTSHOE_RX_PREP   0xe38c8UL
#define RCAM_FN_HOTSHOE_RX_WAIT   0xe3b38UL

extern int x2d_godox_log_mgr_trampoline(void *tag, int level, void *mod);

__attribute__((visibility("hidden"))) uintptr_t g_nikonflash_tag = 0;
__attribute__((visibility("hidden"))) void *g_orig_log_mgr_check = NULL;

typedef int (*enter_pf_fn)(int handle);
typedef void (*hs_set_fn)(int val);
typedef void (*hs_wake_fn)(int line, int dur_us);
typedef int (*hs_wait_fn)(int level, int timeout_us);
typedef void (*hs_tx_start_fn)(const uint8_t *buf, size_t len);
typedef int (*hs_tx_wait_fn)(uint32_t timeout_ms);
typedef void (*hs_rx_prep_fn)(size_t len);
typedef int (*hs_rx_wait_fn)(uint8_t *buf, size_t len, uint32_t timeout_ms);

static uintptr_t g_rcam_bias = 0;
static volatile uintptr_t g_flash_ctx = 0;
static volatile uint32_t g_pf_stage = 0;
static enter_pf_fn g_orig_enter_pf = NULL;
static int g_installed = 0;

/* Execute Nikon CLS 0xD9 (1B TX 0xD9 + 85 us + 1B RX fixed echo 0xD9) on flash_unit_task.
 * Returns 1 on valid 0xD9 echo, negative on error. Always releases bus HIGH before returning. */
static int send_nikon_cls_d9(void) {
    if (!g_rcam_bias) return -10;

    hs_set_fn fn_set_clk   = (hs_set_fn)(g_rcam_bias + RCAM_FN_HOTSHOE_SET_CLK);
    hs_set_fn fn_set_data  = (hs_set_fn)(g_rcam_bias + RCAM_FN_HOTSHOE_SET_DATA);
    hs_wake_fn fn_wake     = (hs_wake_fn)(g_rcam_bias + RCAM_FN_HOTSHOE_WAKE);
    hs_wait_fn fn_wait     = (hs_wait_fn)(g_rcam_bias + RCAM_FN_HOTSHOE_WAIT_LINE);
    hs_tx_start_fn fn_tx   = (hs_tx_start_fn)(g_rcam_bias + RCAM_FN_HOTSHOE_TX_START);
    hs_tx_wait_fn fn_txw   = (hs_tx_wait_fn)(g_rcam_bias + RCAM_FN_HOTSHOE_TX_WAIT);
    hs_rx_prep_fn fn_rxp   = (hs_rx_prep_fn)(g_rcam_bias + RCAM_FN_HOTSHOE_RX_PREP);
    hs_rx_wait_fn fn_rxw   = (hs_rx_wait_fn)(g_rcam_bias + RCAM_FN_HOTSHOE_RX_WAIT);

    fn_set_data(1);
    fn_set_clk(1);

    int high = 0;
    for (int i = 0; i < 50; i++) {
        if (fn_wait(1, 400) & 1) {
            high = 1;
            break;
        }
        usleep(100);
    }
    if (!high) {
        fn_set_data(1);
        return -1;
    }

    int rc = -2;
    uint8_t echo = 0;
    for (int attempt = 0; attempt < 2; attempt++) {
        fn_wake(0, 370);
        if (!(fn_wait(0, 300) & 1)) {
            rc = -2;
        } else {
            uint8_t cmd = 0xD9U;
            fn_tx(&cmd, 1);
            if (!(fn_txw(3) & 1)) {
                rc = -3;
            } else {
                usleep(85);
                fn_rxp(1);
                echo = 0;
                if (!(fn_rxw(&echo, 1, 2) & 1)) {
                    rc = -4;
                } else {
                    rc = (echo == 0xD9U) ? 1 : -5;
                    break;
                }
            }
        }
        fn_set_data(1);
        fn_set_clk(1);
        usleep(3000);
    }

    /* Release bus HIGH so trigger exits 0xD9 framing and broadcasts 2.4 GHz RF arm packet. */
    fn_set_data(1);
    fn_set_clk(1);

    if (rc == 1) {
        /* Allow trigger RF(0x50,0xC0,0x02) + RF(grp,0xB1,0) + RF(0x50,0xB4,0x08) arm settle. */
        usleep(7500);
    }
    return rc;
}

static int hook_enter_pf_meter(int handle) {
    g_pf_stage = 0;
    if (g_rcam_bias) {
        const uint8_t *a1 = (const uint8_t *)(g_rcam_bias + RCAM_OFF_CMD_A1);
        const uint8_t *a0 = (const uint8_t *)(g_rcam_bias + RCAM_OFF_CMD_A0);
        uint8_t *cmd_da = (uint8_t *)(g_rcam_bias + RCAM_OFF_CMD_DA);
        if (x2d_godox_is_cls_wireless_trigger(a1, a0)) {
            cmd_da[0] = x2d_godox_select_preflash_cmd(a0);
            /* Always start each shot with Preflash 1 (cmd=3: 0xD9 + 0xDA/DB/DC).
             * Stock librcam.so leaves [flash_ctx+0xc]=0x18 after Profoto set_preflash_power(0),
             * which would otherwise force subsequent shots to skip Preflash 1 and send 0xDD. */
            if (g_flash_ctx) {
                *(uint8_t *)(g_flash_ctx + 0xc) = 0;
            }
        } else if (cmd_da[0] != 0xDAU) {
            cmd_da[0] = 0xDAU; /* Restore stock Profoto 0xDA on hot-swap */
        }
    }
    return g_orig_enter_pf ? g_orig_enter_pf(handle) : 0;
}

__attribute__((visibility("hidden")))
int x2d_godox_on_nikonflash_log(uintptr_t ret_lr, uintptr_t r_x19, uintptr_t r_x20, uintptr_t r_x21,
                                uintptr_t r_x22, uintptr_t r_x28) {
    if (!g_rcam_bias) return 0;
    uintptr_t off = ret_lr - g_rcam_bias;
    const uint8_t *a1 = (const uint8_t *)(g_rcam_bias + RCAM_OFF_CMD_A1);
    const uint8_t *a0 = (const uint8_t *)(g_rcam_bias + RCAM_OFF_CMD_A0);
    int is_cls = x2d_godox_is_cls_wireless_trigger(a1, a0);

    if (off == RCAM_RET_FSM_TICK) {
        if (!g_flash_ctx && r_x28 > 0x10000UL) {
            g_flash_ctx = r_x28 - 8UL;
        }
        /* Strictly leave Profoto (a1[8] == 0x00) untouched; only manage non-Profoto hotshoe devices. */
        if (g_flash_ctx && a1[0] == 0xA1U && a1[8] != 0x00U) {
            uint8_t *pf = (uint8_t *)(g_flash_ctx + 0xe);
            uint8_t target = is_cls ? 1U : 0U;
            if (*pf != target) {
                *pf = target;
            }
        }
        if (is_cls && g_flash_ctx) {
            uint32_t st = *(const uint32_t *)(g_flash_ctx + 8);
            uint32_t cmd = (uint32_t)(r_x22 & 0xffU);
            if (st == 5U && cmd == 3U) {
                uint8_t *cmd_da = (uint8_t *)(g_rcam_bias + RCAM_OFF_CMD_DA);
                cmd_da[0] = x2d_godox_select_preflash_cmd(a0);
                g_pf_stage = 1;
                (void)send_nikon_cls_d9();
            }
        }
        return 0;
    }

    if (off == RCAM_RET_SET_PF_PWR && r_x20 > 0x10000UL) {
        g_flash_ctx = r_x20;
        if (is_cls && g_pf_stage == 0U) {
            *(uint8_t *)(r_x20 + 0xc) = 0;
        }
        return 0;
    }

    if (off == RCAM_RET_INIT_DECIDE && r_x21 > 0x10000UL) {
        g_flash_ctx = r_x21;
        /* Returning 1 zeroes w19 so stock cbz w19 sets is_profoto=1 for CLS wireless triggers.
         * For Profoto, w19 is already 0; for on-camera flashes, returns 0 leaving w19 intact. */
        return is_cls ? 1 : 0;
    }

    if (off == RCAM_RET_EXEC_POWER && r_x20 > 0x10000UL) {
        g_flash_ctx = r_x20 - 8UL;
        if (is_cls) {
            uint8_t pwr = (uint8_t)(r_x19 & 0xffU);
            uint8_t *d4 = (uint8_t *)(g_rcam_bias + RCAM_OFF_CMD_D4);
            x2d_godox_fill_d4_payload(d4, a0, pwr);
        }
        return 0;
    }

    return 0;
}

static int find_rcam_cb(struct dl_phdr_info *info, size_t size, void *data) {
    (void)size; (void)data;
    if (info->dlpi_name && strstr(info->dlpi_name, "librcam.so")) {
        g_rcam_bias = (uintptr_t)info->dlpi_addr;
        return 1;
    }
    return 0;
}

static int verify_rcam_420_fingerprint(uintptr_t bias) {
    if (*(const uint32_t *)(bias + RCAM_RET_SET_PF_PWR) != RCAM_INSN_SET_PF_PWR) return 0;
    if (*(const uint32_t *)(bias + RCAM_RET_FSM_TICK) != RCAM_INSN_FSM_TICK) return 0;
    if (*(const uint32_t *)(bias + RCAM_RET_INIT_DECIDE) != RCAM_INSN_INIT_DECIDE) return 0;
    if (*(const uint32_t *)(bias + RCAM_RET_EXEC_POWER) != RCAM_INSN_EXEC_POWER) return 0;
    return 1;
}

static int patch_got(uintptr_t slot_addr, void *replacement, void **orig_out) {
    long ps = sysconf(_SC_PAGESIZE);
    if (ps <= 0) ps = 4096;
    uintptr_t page = slot_addr & ~(uintptr_t)(ps - 1);
    if (mprotect((void *)page, (size_t)ps, PROT_READ | PROT_WRITE) != 0) return -1;
    void **slot = (void **)slot_addr;
    *orig_out = *slot;
    *slot = replacement;
    return 0;
}

static void *startup_thread(void *arg) {
    (void)arg;
    for (int i = 0; i < 300; i++) {
        dl_iterate_phdr(find_rcam_cb, NULL);
        if (g_rcam_bias) break;
        usleep(100000);
    }
    if (!g_rcam_bias || !verify_rcam_420_fingerprint(g_rcam_bias)) {
        return NULL;
    }
    g_nikonflash_tag = g_rcam_bias + RCAM_OFF_TAG;
    if (patch_got(g_rcam_bias + RCAM_GOT_LOG_MGR_CHECK,
                  (void *)x2d_godox_log_mgr_trampoline, &g_orig_log_mgr_check) != 0) {
        return NULL;
    }
    void *orig_enter = NULL;
    if (patch_got(g_rcam_bias + RCAM_GOT_ENTER_PF_METER,
                  (void *)hook_enter_pf_meter, &orig_enter) == 0) {
        g_orig_enter_pf = (enter_pf_fn)orig_enter;
    }
    return NULL;
}

__attribute__((constructor)) static void install(void) {
    const char *env = getenv("X2D_GODOX_TTL");
    if (env && strcmp(env, "0") == 0) return;

    char path[128];
    ssize_t n = readlink("/proc/self/exe", path, sizeof(path) - 1);
    if (n <= 0 || n >= (ssize_t)sizeof(path)) return;
    path[n] = '\0';
    if (strcmp(path, "/system/bin/camera-service") != 0) return;
    if (__atomic_exchange_n(&g_installed, 1, __ATOMIC_ACQ_REL) != 0) return;

    pthread_t th;
    if (pthread_create(&th, NULL, startup_thread, NULL) == 0) {
        pthread_detach(th);
    }
}
