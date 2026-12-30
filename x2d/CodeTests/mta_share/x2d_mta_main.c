/* X2D 100C (4.2.0): Phase 1 Mutual Transmission Alliance (互传联盟 / MTA) CLI Sender.
 *
 * Subcommands:
 *   x2d-mta scan  [--sec 6] [--all] [--socket PATH]
 *   x2d-mta serve <file1> [file2 ...] [--port 8443] [--plain] [--timeout 90]
 *   x2d-mta send  <file1> [file2 ...] [--target AA:BB:CC:DD:EE:FF] [--sec 5]
 *                 [--port 8443] [--ssid SSID] [--psk PSK] [--freq MHz] [--plain] [--timeout 60]
 *   x2d-mta --from-file <cmd_file> [--log <log_file>]
 *
 * Runs as an Android init oneshot service with `seclabel u:r:shell:s0`
 * (co-resident with bsa_server on /data/misc/bluetooth/bt-daemon-socket). */
#define _POSIX_C_SOURCE 200809L
#include <dirent.h>
#include <errno.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include "x2d_bsa_ble.h"
#include "x2d_mta_proto.h"
#include "x2d_mta_server.h"

/* Verified MTA GATT 16-bit UUIDs (under Bluetooth SIG base 0000XXXX-0000-1000-8000-00805f9b34fb) */
#define X2D_MTA_GATT_SVC_UUID16    0x9955u
#define X2D_MTA_CHAR_STATUS_UUID16 0x9954u
#define X2D_MTA_CHAR_P2P_UUID16    0x9953u

static volatile sig_atomic_t g_stop = 0;
static volatile int g_srv_stop = 0;
static void on_sig(int sig) { (void)sig; g_stop = 1; g_srv_stop = 1; }

static void sleep_ms(long ms) {
    struct timespec ts;
    ts.tv_sec = ms / 1000L;
    ts.tv_nsec = (ms % 1000L) * 1000000L;
    nanosleep(&ts, NULL);
}

static int bsa_write_all(int fd, const uint8_t *buf, size_t len) {
    size_t off = 0;
    while (off < len) {
        ssize_t n = write(fd, buf + off, len - off);
        if (n < 0) {
            if (errno == EINTR) continue;
            return -1;
        }
        off += (size_t)n;
    }
    return 0;
}

static int bsa_send_cmd(int fd, uint16_t op, const uint8_t *payload, uint16_t plen) {
    uint8_t frame[X2D_BSA_MAX_PAYLOAD + 4u];
    int n = x2d_bsa_encode_frame(op, payload, plen, frame, sizeof(frame));
    if (n < 0) return -1;
    return bsa_write_all(fd, frame, (size_t)n);
}

static int bsa_connect(const char *sock_path) {
    int fd = socket(AF_UNIX, SOCK_STREAM, 0);
    if (fd < 0) return -1;
    struct sockaddr_un addr;
    memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    snprintf(addr.sun_path, sizeof(addr.sun_path), "%s", sock_path);
    if (connect(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        close(fd);
        return -1;
    }
    return fd;
}

/* Persistent BSA stream rx buffer so multi-frame reads never drop subsequent events */
static uint8_t g_bsa_rx[16384];
static size_t  g_bsa_rx_len = 0;

/* Wait for a specific BSA msg_id (CFM or EVT) with timeout in ms. */
static int bsa_wait_msg(int fd, uint16_t expect_id, uint8_t *out_payload,
                        uint16_t out_cap, uint16_t *out_len, int timeout_ms) {
    int elapsed = 0;
    while (!g_stop && elapsed < timeout_ms) {
        size_t consumed = 0;
        while (consumed < g_bsa_rx_len) {
            uint16_t mid = 0, plen = 0;
            const uint8_t *pl = NULL;
            int fr = x2d_bsa_decode_frame(g_bsa_rx + consumed, g_bsa_rx_len - consumed,
                                          &mid, &pl, &plen);
            if (fr < 0) { g_bsa_rx_len = 0; return -1; }
            if (fr == 0) break;
            consumed += (size_t)fr;
            if (mid == expect_id) {
                if (out_payload && plen <= out_cap) memcpy(out_payload, pl, plen);
                if (out_len) *out_len = plen;
                if (consumed > 0) {
                    memmove(g_bsa_rx, g_bsa_rx + consumed, g_bsa_rx_len - consumed);
                    g_bsa_rx_len -= consumed;
                }
                return 0;
            }
        }
        if (consumed > 0) {
            memmove(g_bsa_rx, g_bsa_rx + consumed, g_bsa_rx_len - consumed);
            g_bsa_rx_len -= consumed;
        }

        struct pollfd pfd = { .fd = fd, .events = POLLIN };
        int pr = poll(&pfd, 1, 100);
        if (pr < 0) {
            if (errno == EINTR) continue;
            return -1;
        }
        if (pr == 0) {
            elapsed += 100;
            continue;
        }
        if (g_bsa_rx_len >= sizeof(g_bsa_rx)) g_bsa_rx_len = 0;
        ssize_t n = read(fd, g_bsa_rx + g_bsa_rx_len, sizeof(g_bsa_rx) - g_bsa_rx_len);
        if (n <= 0) return -1;
        g_bsa_rx_len += (size_t)n;
    }
    return -1;
}

static int parse_bd_addr(const char *s, uint8_t out[6]) {
    unsigned b[6];
    if (!s || sscanf(s, "%x:%x:%x:%x:%x:%x", &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]) != 6) {
        return -1;
    }
    for (int i = 0; i < 6; ++i) out[i] = (uint8_t)b[i];
    return 0;
}

/* Scan BLE via bsa_server; returns number of MTA hits seen and populates strongest `best_out`. */
static int bsa_scan_mta(int fd, int sec, int show_all, const uint8_t *want_bda,
                        struct X2dMtaPeer *best_out) {
    uint8_t disc_req[X2D_BSA_DISC_START_PAYLOAD_LEN];
    uint8_t units = (uint8_t)((sec * 100 + 127) / 128);
    if (units < 2) units = 2;
    if (units > 24) units = 24;
    x2d_bsa_build_disc_start_ble(disc_req, units);

    if (bsa_send_cmd(fd, X2D_BSA_OP_BLE_ENABLE, NULL, 0u) < 0 ||
        bsa_send_cmd(fd, X2D_BSA_OP_DISC_START, disc_req, sizeof(disc_req)) < 0) {
        return -1;
    }

    uint8_t rx[8192];
    size_t rx_len = 0;
    int elapsed = 0, max_ms = (sec + 2) * 1000;
    int mta_count = 0;
    int have_best = 0;

    while (!g_stop && elapsed < max_ms) {
        struct pollfd pfd = { .fd = fd, .events = POLLIN };
        int pr = poll(&pfd, 1, 200);
        if (pr < 0) { if (errno == EINTR) continue; break; }
        if (pr == 0) { elapsed += 200; continue; }
        if (rx_len >= sizeof(rx)) rx_len = 0;
        ssize_t n = read(fd, rx + rx_len, sizeof(rx) - rx_len);
        if (n <= 0) break;
        rx_len += (size_t)n;

        size_t consumed = 0;
        while (consumed < rx_len) {
            uint16_t mid = 0, plen = 0;
            const uint8_t *pl = NULL;
            int fr = x2d_bsa_decode_frame(rx + consumed, rx_len - consumed, &mid, &pl, &plen);
            if (fr < 0) { consumed = rx_len; break; }
            if (fr == 0) break;
            consumed += (size_t)fr;

            if (mid == X2D_BSA_EVT_DISC_NEW) {
                struct X2dBsaDiscEvent ev;
                if (x2d_bsa_parse_disc_new_evt(pl, plen, &ev) == 0) {
                    struct X2dMtaPeer peer;
                    memset(&peer, 0, sizeof(peer));
                    memcpy(peer.bd_addr, ev.bd_addr, 6);
                    peer.rssi = ev.rssi;
                    int is_mta = ev.eir_present
                        ? x2d_mta_parse_ble_ad(ev.eir_data, sizeof(ev.eir_data), &peer) : 0;
                    if (is_mta) {
                        ++mta_count;
                        if (show_all || !have_best || memcmp(best_out->bd_addr, peer.bd_addr, 6) != 0) {
                            printf("  [MTA] %02X:%02X:%02X:%02X:%02X:%02X  brand=%-8s  5GHz=%d  id=0x%04X  rssi=%4d  name=\"%s\"\n",
                                   peer.bd_addr[0], peer.bd_addr[1], peer.bd_addr[2],
                                   peer.bd_addr[3], peer.bd_addr[4], peer.bd_addr[5],
                                   x2d_mta_brand_name(peer.brand_id), peer.supports_5ghz,
                                   (unsigned)peer.sender_id, (int)peer.rssi, peer.device_name);
                            fflush(stdout);
                        }
                        if (want_bda && memcmp(want_bda, peer.bd_addr, 6) == 0) {
                            if (best_out) *best_out = peer;
                            have_best = 1;
                            elapsed = max_ms;
                            break;
                        }
                        if (!want_bda && (!have_best || peer.rssi > best_out->rssi)) {
                            if (best_out) *best_out = peer;
                            have_best = 1;
                        }
                    } else if (show_all) {
                        printf("  [BLE] %02X:%02X:%02X:%02X:%02X:%02X  type=0x%02X  rssi=%4d  name=\"%s\"\n",
                               ev.bd_addr[0], ev.bd_addr[1], ev.bd_addr[2],
                               ev.bd_addr[3], ev.bd_addr[4], ev.bd_addr[5],
                               (unsigned)ev.device_type, (int)ev.rssi, peer.device_name);
                    }
                }
            } else if (mid == X2D_BSA_EVT_DISC_CMPL) {
                elapsed = max_ms;
                break;
            }
        }
        if (consumed > 0) {
            memmove(rx, rx + consumed, rx_len - consumed);
            rx_len -= consumed;
        }
    }
    (void)bsa_send_cmd(fd, X2D_BSA_OP_DISC_ABORT, NULL, 0u);
    sleep_ms(300);
    return have_best ? mta_count : 0;
}

/* BLE GATT handshake: REGISTER -> OPEN -> CACHE_LOAD(0x06B1) -> CFG_MTU(247) -> SEARCH ->
 * WRITE CHAR_P2P (0x9955/0x9953) -> CLOSE -> DEREG.
 * Note: Never call READ on >102B characteristics with MTU=247 because stock X2D bsa_server
 * has a 102-byte __memcpy_chk cap on BSA_BLE_CL_READ_EVT (0x98320). */
static int bsa_gatt_write_p2p(int fd, const uint8_t bd_addr[6], const char *p2p_json,
                              int *paused_bt_app_out) {
    g_bsa_rx_len = 0;
    uint8_t reg_req[X2D_BSA_BLE_CL_REG_LEN];
    x2d_bsa_build_ble_cl_register(reg_req, 0x5242u);
    if (bsa_send_cmd(fd, X2D_BSA_OP_BLE_CL_REGISTER, reg_req, sizeof(reg_req)) < 0) return -1;

    uint8_t cfm[64];
    uint16_t clen = 0;
    if (bsa_wait_msg(fd, (uint16_t)(X2D_BSA_CFM_FLAG | X2D_BSA_OP_BLE_CL_REGISTER),
                     cfm, sizeof(cfm), &clen, 4000) < 0 || clen < 3u) {
        fprintf(stderr, "[x2d-mta] BSA_BLE_CL_REGISTER failed\n");
        return -1;
    }
    uint16_t reg_status = x2d_bsa_get16(cfm);
    if (reg_status == 205u) {
        /* bsa_server allows one BLE client owner at a time; pause stock bt_bsa_app briefly */
        (void)system("kill $(pidof bt_bsa_app) 2>/dev/null; true");
        if (paused_bt_app_out) *paused_bt_app_out = 1;
        sleep_ms(500);
        if (bsa_send_cmd(fd, X2D_BSA_OP_BLE_ENABLE, NULL, 0u) < 0) return -1;
        (void)bsa_wait_msg(fd, (uint16_t)(X2D_BSA_CFM_FLAG | X2D_BSA_OP_BLE_ENABLE),
                           cfm, sizeof(cfm), &clen, 3000);
        if (bsa_send_cmd(fd, X2D_BSA_OP_BLE_CL_REGISTER, reg_req, sizeof(reg_req)) < 0 ||
            bsa_wait_msg(fd, (uint16_t)(X2D_BSA_CFM_FLAG | X2D_BSA_OP_BLE_CL_REGISTER),
                         cfm, sizeof(cfm), &clen, 4000) < 0 || clen < 3u) {
            fprintf(stderr, "[x2d-mta] BSA_BLE_CL_REGISTER retry failed\n");
            return -1;
        }
        reg_status = x2d_bsa_get16(cfm);
    }
    if (reg_status != 0u) {
        fprintf(stderr, "[x2d-mta] BSA_BLE_CL_REGISTER status=%u\n", (unsigned)reg_status);
        return -1;
    }
    uint8_t client_if = cfm[2];

    uint8_t open_req[X2D_BSA_BLE_CL_OPEN_LEN];
    x2d_bsa_build_ble_cl_open(open_req, client_if, bd_addr, 1u);
    uint8_t evt_buf[256];
    uint16_t elen = 0;
    struct X2dBsaBleOpenEvt oev;
    memset(&oev, 0, sizeof(oev));
    int connected = 0;
    for (int attempt = 0; attempt < 2; ++attempt) {
        if (bsa_send_cmd(fd, X2D_BSA_OP_BLE_CL_OPEN, open_req, sizeof(open_req)) < 0) break;
        if (bsa_wait_msg(fd, X2D_BSA_EVT_BLE_CL_OPEN, evt_buf, sizeof(evt_buf), &elen, 8000) == 0 &&
            x2d_bsa_parse_ble_open_evt(evt_buf, elen, &oev) == 0 && oev.status == 0u) {
            connected = 1;
            break;
        }
        sleep_ms(500);
        if (attempt == 0) {
            (void)bsa_send_cmd(fd, X2D_BSA_OP_BLE_ENABLE, NULL, 0u);
            (void)bsa_wait_msg(fd, (uint16_t)(X2D_BSA_CFM_FLAG | X2D_BSA_OP_BLE_ENABLE),
                               cfm, sizeof(cfm), &clen, 2000);
        }
    }
    if (!connected) {
        fprintf(stderr, "[x2d-mta] BLE GATT connect failed (status=%u)\n", (unsigned)oev.status);
        uint8_t dereg[X2D_BSA_BLE_CL_DEREG_LEN];
        x2d_bsa_build_ble_cl_dereg(dereg, client_if);
        (void)bsa_send_cmd(fd, X2D_BSA_OP_BLE_CL_DEREG, dereg, sizeof(dereg));
        sleep_ms(150);
        return -1;
    }

    /* Reply to 0x46C8 (CACHE_LOAD_EVT) with 0 cached attrs to unblock Bluedroid discovery */
    (void)bsa_wait_msg(fd, X2D_BSA_EVT_BLE_CL_CACHE_LD, evt_buf, sizeof(evt_buf), &elen, 1500);
    uint8_t cload_req[X2D_BSA_BLE_CL_CACHE_LOAD_LEN];
    x2d_bsa_build_ble_cl_cache_load(cload_req, oev.conn_id, oev.bd_addr);
    (void)bsa_send_cmd(fd, X2D_BSA_OP_BLE_CL_CACHE_LOAD, cload_req, sizeof(cload_req));
    (void)bsa_wait_msg(fd, (uint16_t)(X2D_BSA_CFM_FLAG | X2D_BSA_OP_BLE_CL_CACHE_LOAD),
                       evt_buf, sizeof(evt_buf), &elen, 2000);

    /* Negotiate MTU=247 (0x46C9 arrives after GATT cache discovery completes) */
    uint8_t mtu_req[X2D_BSA_BLE_CL_MTU_LEN];
    x2d_bsa_build_ble_cl_cfg_mtu(mtu_req, oev.conn_id, 247u);
    (void)bsa_send_cmd(fd, X2D_BSA_OP_BLE_CL_CFG_MTU, mtu_req, sizeof(mtu_req));
    (void)bsa_wait_msg(fd, X2D_BSA_EVT_BLE_CL_CFG_MTU, evt_buf, sizeof(evt_buf), &elen, 10000);

    /* Populate Bluedroid GATT service cache before writing CHAR_P2P */
    uint8_t srch_req[X2D_BSA_BLE_CL_SEARCH_LEN];
    x2d_bsa_build_ble_cl_search(srch_req, oev.conn_id, 0u);
    (void)bsa_send_cmd(fd, X2D_BSA_OP_BLE_CL_SEARCH, srch_req, sizeof(srch_req));
    (void)bsa_wait_msg(fd, X2D_BSA_EVT_BLE_CL_SRCH_CMP, evt_buf, sizeof(evt_buf), &elen, 4000);

    uint8_t wr_req[X2D_BSA_BLE_CL_WRITE_LEN];
    size_t jlen = strlen(p2p_json);
    int wr_ok = 0;
    if (jlen <= 255u &&
        x2d_bsa_build_ble_cl_write(wr_req, oev.conn_id, X2D_MTA_GATT_SVC_UUID16,
                                   X2D_MTA_CHAR_P2P_UUID16,
                                   (const uint8_t *)p2p_json, (uint16_t)jlen, 2u) == 0 &&
        bsa_send_cmd(fd, X2D_BSA_OP_BLE_CL_WRITE, wr_req, sizeof(wr_req)) == 0) {
        int wr_rc = bsa_wait_msg(fd, X2D_BSA_EVT_BLE_CL_WRITE, evt_buf, sizeof(evt_buf), &elen, 5000);
        uint16_t wr_status = (wr_rc == 0 && elen >= 4u) ? x2d_bsa_get16(evt_buf + 2) : 999u;
        wr_ok = (wr_rc == 0 && wr_status == 0u);
        if (!wr_ok) {
            fprintf(stderr, "[x2d-mta] CHAR_P2P write failed (rc=%d status=%u)\n",
                    wr_rc, (unsigned)wr_status);
        }
    }

    uint8_t cl_req[X2D_BSA_BLE_CL_CLOSE_LEN];
    x2d_bsa_build_ble_cl_close(cl_req, oev.conn_id);
    (void)bsa_send_cmd(fd, X2D_BSA_OP_BLE_CL_CLOSE, cl_req, sizeof(cl_req));
    sleep_ms(100);

    uint8_t dereg[X2D_BSA_BLE_CL_DEREG_LEN];
    x2d_bsa_build_ble_cl_dereg(dereg, client_if);
    (void)bsa_send_cmd(fd, X2D_BSA_OP_BLE_CL_DEREG, dereg, sizeof(dereg));
    sleep_ms(150);
    return wr_ok ? 0 : -1;
}

/* ---- Stock X2D 5GHz hostapd Wi-Fi Direct GO Helper ---- */

static int read_wlan0_mac(char out_mac[24]) {
    FILE *fp = fopen("/sys/class/net/wlan0/address", "r");
    if (!fp) {
        snprintf(out_mac, 24, "02:00:00:00:00:01");
        return -1;
    }
    if (!fgets(out_mac, 24, fp)) {
        fclose(fp);
        snprintf(out_mac, 24, "02:00:00:00:00:01");
        return -1;
    }
    fclose(fp);
    size_t n = strlen(out_mac);
    while (n > 0 && (out_mac[n - 1] == '\n' || out_mac[n - 1] == '\r')) out_mac[--n] = '\0';
    return 0;
}

static int read_stock_hostapd_creds(char ssid_out[64], char psk_out[64]) {
    int ch = 0;
    FILE *fp = fopen("/data/misc/wifi/hostapd.conf", "r");
    if (!fp) return 0;
    char ln[256];
    while (fgets(ln, sizeof(ln), fp)) {
        size_t n = strlen(ln);
        while (n > 0 && (ln[n - 1] == '\n' || ln[n - 1] == '\r')) ln[--n] = '\0';
        if (strncmp(ln, "ssid=", 5) == 0 && ln[5] != '\0') {
            snprintf(ssid_out, 64, "%.63s", ln + 5);
        } else if (strncmp(ln, "wpa_passphrase=", 15) == 0 && ln[15] != '\0') {
            snprintf(psk_out, 64, "%.63s", ln + 15);
        } else if (strncmp(ln, "channel=", 8) == 0) {
            ch = atoi(ln + 8);
        }
    }
    fclose(fp);
    return ch;
}

static int ch_to_freq_mhz(int ch) {
    if (ch >= 36 && ch <= 177) return 5000 + ch * 5;
    if (ch >= 1 && ch <= 13) return 2407 + ch * 5;
    return 0;
}

static int restart_hostapd_with_recovery(void) {
    /* bcmdhd requires hostapd restart (not SIGHUP) to update beacon SSID + P2P IE */
    (void)system("kill $(pidof hostapd) 2>/dev/null; true");
    sleep_ms(500);
    (void)system("/system/bin/hostapd -B /data/misc/wifi/hostapd.conf </dev/null >/dev/null 2>&1");
    sleep_ms(800);
    if (system("pidof hostapd >/dev/null 2>&1") != 0) {
        /* If bcmdhd was stuck in stale AP state, bounce wlan0 and retry once */
        (void)system("ifconfig wlan0 down 2>/dev/null; sleep 1; ifconfig wlan0 192.168.2.1 netmask 255.255.255.0 up 2>/dev/null");
        sleep_ms(300);
        (void)system("/system/bin/hostapd -B /data/misc/wifi/hostapd.conf </dev/null >/dev/null 2>&1");
        sleep_ms(800);
        if (system("pidof hostapd >/dev/null 2>&1") != 0) {
            return 0;
        }
    }
    return 1;
}

/* Temporarily switch stock hostapd to a DIRECT-XX- SSID + WFA P2P GO vendor_elements IE
 * (required by Android WifiP2pConfig fast-join). Restored automatically via restore_stock_ap(). */
static int switch_stock_ap_to_direct(const char *direct_ssid, const char *mac_str) {
    FILE *in = fopen("/data/misc/wifi/hostapd.conf", "r");
    if (!in) return 0;
    static char orig[4096], mod[4096];
    size_t n = fread(orig, 1, sizeof(orig) - 1u, in);
    fclose(in);
    orig[n] = '\0';

    /* Only save original stock hostapd.conf if not already switched to DIRECT- */
    if (strstr(orig, "ssid=DIRECT-") == NULL) {
        FILE *bk = fopen("/tmp/x2d_hostapd_orig.conf", "w");
        if (bk) { fwrite(orig, 1, n, bk); fclose(bk); }
    }

    char mac_hex[16] = "481cb97011d9";
    if (mac_str) {
        size_t w = 0;
        for (const char *m = mac_str; *m && w < 12u; ++m) {
            if (*m != ':') mac_hex[w++] = *m;
        }
        if (w == 12u) mac_hex[12] = '\0';
    }

    size_t out_pos = 0;
    const char *p = orig;
    while (*p && out_pos + 160u < sizeof(mod)) {
        const char *nl = strchr(p, '\n');
        size_t llen = nl ? (size_t)(nl - p) : strlen(p);
        if (llen > 5u && strncmp(p, "ssid=", 5) == 0) {
            out_pos += (size_t)snprintf(mod + out_pos, sizeof(mod) - out_pos,
                                        "ssid=%s\n", direct_ssid);
        } else if (llen > 16u && strncmp(p, "vendor_elements=", 16) == 0) {
            /* drop stale vendor_elements */
        } else if (out_pos + llen + 2u < sizeof(mod)) {
            memcpy(mod + out_pos, p, llen);
            out_pos += llen;
            mod[out_pos++] = '\n';
        }
        p = nl ? (nl + 1) : (p + llen);
    }
    /* Append WFA P2P GO IE: dd12 506f9a09 020200 2501 030600 <mac6> */
    out_pos += (size_t)snprintf(mod + out_pos, sizeof(mod) - out_pos,
                                "vendor_elements=dd12506f9a090202002501030600%s\n", mac_hex);
    mod[out_pos] = '\0';

    FILE *out = fopen("/data/misc/wifi/hostapd.conf", "w");
    if (!out) return 0;
    fwrite(mod, 1, out_pos, out);
    fclose(out);

    return restart_hostapd_with_recovery();
}

static void restore_stock_ap(void) {
    FILE *bk = fopen("/tmp/x2d_hostapd_orig.conf", "r");
    if (!bk) return;
    static char orig[4096];
    size_t n = fread(orig, 1, sizeof(orig) - 1u, bk);
    fclose(bk);
    FILE *out = fopen("/data/misc/wifi/hostapd.conf", "w");
    if (out) {
        fwrite(orig, 1, n, out);
        fclose(out);
        (void)restart_hostapd_with_recovery();
    }
    unlink("/tmp/x2d_hostapd_orig.conf");
}

static void restore_bt_bsa_app(void) {
    if (system("pidof bt_bsa_app >/dev/null 2>&1") != 0) {
        (void)system("/system/bin/bt_bsa_app </dev/null >/dev/null 2>&1 &");
    }
}

struct ServerThreadArgs {
    struct X2dMtaServerCfg cfg;
    int                    rc;
};

static void *server_thread_fn(void *arg) {
    struct ServerThreadArgs *a = (struct ServerThreadArgs *)arg;
    a->rc = x2d_mta_run_server(&a->cfg);
    return NULL;
}

/* Find the newest matching photo under root_dir (depth <= 2, e.g. /mnt/media_rw/ssd/DCIM/100HASBL). */
static void scan_newest_ext(const char *dir_path, int depth, const char *ext_up, const char *ext_lo,
                            char best_path[512], time_t *best_mtime) {
    if (depth > 2) return;
    DIR *d = opendir(dir_path);
    if (!d) return;
    size_t elen = strlen(ext_up);
    struct dirent *de;
    while ((de = readdir(d)) != NULL) {
        if (de->d_name[0] == '.') continue;
        char full[512];
        int n = snprintf(full, sizeof(full), "%s/%s", dir_path, de->d_name);
        if (n <= 0 || (size_t)n >= sizeof(full)) continue;
        struct stat st;
        if (stat(full, &st) != 0) continue;
        if (S_ISDIR(st.st_mode)) {
            scan_newest_ext(full, depth + 1, ext_up, ext_lo, best_path, best_mtime);
        } else if (S_ISREG(st.st_mode) && st.st_size > 1024) {
            size_t len = strlen(de->d_name);
            if (len >= elen &&
                (strcmp(de->d_name + len - elen, ext_up) == 0 ||
                 strcmp(de->d_name + len - elen, ext_lo) == 0)) {
                if (best_path[0] == '\0' || st.st_mtime > *best_mtime) {
                    snprintf(best_path, 512, "%s", full);
                    *best_mtime = st.st_mtime;
                }
            }
        }
    }
    closedir(d);
}

static int find_latest_x2d_photo(char out_path[512], const char *ext_up, const char *ext_lo) {
    out_path[0] = '\0';
    time_t best_mt = 0;
    const char *roots[] = { "/mnt/media_rw/ssd/DCIM", "/mnt/media_rw/emulated/DCIM",
                            "/mnt/media_rw/ssd", "/mnt/media_rw/emulated" };
    for (size_t i = 0; i < sizeof(roots) / sizeof(roots[0]); ++i) {
        scan_newest_ext(roots[i], 0, ext_up, ext_lo, out_path, &best_mt);
        if (out_path[0] != '\0') return 0;
    }
    return -1;
}

static void usage(const char *prog) {
    fprintf(stderr,
            "Usage:\n"
            "  %s scan  [--sec 6] [--all] [--socket PATH]\n"
            "  %s serve <file1> [file2 ...] [--port 8443] [--plain] [--timeout 90]\n"
            "  %s send  <file1> [file2 ...] [--target AA:BB:CC:DD:EE:FF] [--sec 5]\n"
            "           [--port 8443] [--ssid SSID] [--psk PSK] [--freq MHz] [--plain] [--timeout 60]\n"
            "  %s --from-file <cmd_file> [--log <log_file>]\n",
            prog, prog, prog, prog);
}

static int run_cli(int argc, char **argv) {
    if (argc < 2) { usage(argv[0]); return 1; }
    const char *cmd = argv[1];
    const char *sock_path = X2D_BSA_SOCKET_PATH;
    int sec = 5, show_all = 0, use_tls = 1, custom_freq = 0, timeout_s = 60, pick_latest = 0;
    const char *latest_ext_up = ".JPG";
    const char *latest_ext_lo = ".jpg";
    uint16_t port = 8443u;
    const char *target_str = NULL;
    const char *custom_ssid = NULL;
    const char *custom_psk = NULL;
    const char *files[X2D_ZIP_MAX_FILES];
    static char latest_buf[512];
    unsigned file_count = 0;

    for (int i = 2; i < argc; ++i) {
        if (strcmp(argv[i], "--all") == 0) show_all = 1;
        else if (strcmp(argv[i], "--plain") == 0) use_tls = 0;
        else if (strcmp(argv[i], "--latest") == 0) { pick_latest = 1; latest_ext_up = ".JPG"; latest_ext_lo = ".jpg"; }
        else if (strcmp(argv[i], "--latest-3fr") == 0) { pick_latest = 1; latest_ext_up = ".3FR"; latest_ext_lo = ".3fr"; }
        else if (strcmp(argv[i], "--no-wifi") == 0) { /* default behavior, kept for CLI compat */ }
        else if (strcmp(argv[i], "--sec") == 0 && i + 1 < argc) sec = atoi(argv[++i]);
        else if (strcmp(argv[i], "--port") == 0 && i + 1 < argc) port = (uint16_t)atoi(argv[++i]);
        else if (strcmp(argv[i], "--freq") == 0 && i + 1 < argc) custom_freq = atoi(argv[++i]);
        else if (strcmp(argv[i], "--timeout") == 0 && i + 1 < argc) timeout_s = atoi(argv[++i]);
        else if (strcmp(argv[i], "--socket") == 0 && i + 1 < argc) sock_path = argv[++i];
        else if (strcmp(argv[i], "--target") == 0 && i + 1 < argc) target_str = argv[++i];
        else if (strcmp(argv[i], "--ssid") == 0 && i + 1 < argc) custom_ssid = argv[++i];
        else if (strcmp(argv[i], "--psk") == 0 && i + 1 < argc) custom_psk = argv[++i];
        else if (argv[i][0] != '-' && file_count < X2D_ZIP_MAX_FILES) files[file_count++] = argv[i];
    }

    if (strcmp(cmd, "scan") == 0) {
        int fd = bsa_connect(sock_path);
        if (fd < 0) { fprintf(stderr, "connect(%s): %s\n", sock_path, strerror(errno)); return 1; }
        struct X2dMtaPeer best;
        memset(&best, 0, sizeof(best));
        int n = bsa_scan_mta(fd, sec, show_all, NULL, &best);
        close(fd);
        printf("[x2d-mta] Scan finished (mta_hits=%d)\n", n);
        fflush(stdout);
        return n >= 0 ? 0 : 1;
    }

    if (strcmp(cmd, "serve") == 0) {
        if (file_count == 0) { usage(argv[0]); return 1; }
        struct X2dMtaServerCfg scfg;
        memset(&scfg, 0, sizeof(scfg));
        scfg.port = port;
        scfg.use_tls = use_tls;
        scfg.task_id = "1880647605";
        scfg.sender_id = "x2d1";
        scfg.sender_name = "Hasselblad X2D";
        scfg.timeout_sec = timeout_s;
        for (unsigned i = 0; i < file_count; ++i) scfg.file_paths[i] = files[i];
        scfg.file_count = file_count;
        return x2d_mta_run_server(&scfg) == 0 ? 0 : 1;
    }

    if (strcmp(cmd, "send") == 0) {
        if (pick_latest && file_count == 0) {
            if (find_latest_x2d_photo(latest_buf, latest_ext_up, latest_ext_lo) != 0) {
                fprintf(stderr, "[x2d-mta] No %s found on X2D SSD/CFexpress\n", latest_ext_up);
                return 1;
            }
            printf("[x2d-mta] Latest photo: %s\n", latest_buf);
            fflush(stdout);
            files[file_count++] = latest_buf;
        }
        if (file_count == 0) { usage(argv[0]); return 1; }
        uint8_t want_bda[6];
        int has_want = (target_str && parse_bd_addr(target_str, want_bda) == 0);

        char mac[24];
        read_wlan0_mac(mac);

        char auto_ssid[64] = "DIRECT-X2-Hasselblad";
        char auto_psk[64] = "X2DMta88";
        int stock_ch = 0;
        int restored_ap = 0;
        if (!custom_ssid && !custom_psk) {
            stock_ch = read_stock_hostapd_creds(auto_ssid, auto_psk);
            if (switch_stock_ap_to_direct("DIRECT-X2-Hasselblad", mac)) {
                snprintf(auto_ssid, sizeof(auto_ssid), "DIRECT-X2-Hasselblad");
                restored_ap = 1;
            }
        }
        const char *ssid = custom_ssid ? custom_ssid : auto_ssid;
        const char *psk = custom_psk ? custom_psk : auto_psk;
        int ap_freq = (custom_freq > 0) ? custom_freq : ch_to_freq_mhz(stock_ch > 0 ? stock_ch : 149);

        struct ServerThreadArgs sargs;
        memset(&sargs, 0, sizeof(sargs));
        sargs.cfg.port = port;
        sargs.cfg.use_tls = use_tls;
        sargs.cfg.task_id = "1880647605";
        sargs.cfg.sender_id = "x2d1";
        sargs.cfg.sender_name = "Hasselblad X2D";
        g_srv_stop = 0;
        sargs.cfg.timeout_sec = timeout_s;
        sargs.cfg.stop_flag = &g_srv_stop;
        for (unsigned i = 0; i < file_count; ++i) sargs.cfg.file_paths[i] = files[i];
        sargs.cfg.file_count = file_count;
        sargs.rc = -1;

        pthread_t sth;
        if (pthread_create(&sth, NULL, server_thread_fn, &sargs) != 0) {
            if (restored_ap) restore_stock_ap();
            return 1;
        }
        sleep_ms(150);

        int fd = bsa_connect(sock_path);
        if (fd < 0) {
            fprintf(stderr, "connect(%s): %s\n", sock_path, strerror(errno));
            g_srv_stop = 1;
            pthread_join(sth, NULL);
            if (restored_ap) restore_stock_ap();
            return 1;
        }

        struct X2dMtaPeer peer;
        memset(&peer, 0, sizeof(peer));
        if (has_want) {
            memcpy(peer.bd_addr, want_bda, 6);
            peer.is_mta = 1;
        } else {
            printf("[x2d-mta] Scanning for nearby MTA phone (%ds)...\n", sec);
            fflush(stdout);
            if (bsa_scan_mta(fd, sec, show_all, NULL, &peer) <= 0 || !peer.is_mta) {
                fprintf(stderr, "[x2d-mta] No MTA peer found nearby.\n");
                close(fd);
                g_srv_stop = 1;
                pthread_join(sth, NULL);
                if (restored_ap) restore_stock_ap();
                return 1;
            }
        }
        printf("[x2d-mta] Target: %s \"%s\" (%02X:%02X:%02X:%02X:%02X:%02X)\n",
               x2d_mta_brand_name(peer.brand_id), peer.device_name,
               peer.bd_addr[0], peer.bd_addr[1], peer.bd_addr[2],
               peer.bd_addr[3], peer.bd_addr[4], peer.bd_addr[5]);
        fflush(stdout);

        char p2p_json[512];
        x2d_mta_build_p2p_json_freq(p2p_json, sizeof(p2p_json), "x2d1", ssid, psk, mac, port, ap_freq);
        int paused_bt_app = 0;
        int gatt_rc = bsa_gatt_write_p2p(fd, peer.bd_addr, p2p_json, &paused_bt_app);
        close(fd);

        if (gatt_rc != 0) {
            fprintf(stderr, "[x2d-mta] BLE GATT CHAR_P2P handshake failed\n");
            g_srv_stop = 1;
        } else {
            printf("[x2d-mta] Pushed 5GHz P2P credentials (%s @ %d MHz); waiting for receiver...\n",
                   ssid, ap_freq);
            fflush(stdout);
        }
        pthread_join(sth, NULL);
        if (restored_ap) restore_stock_ap();
        if (paused_bt_app) restore_bt_bsa_app();
        return (gatt_rc == 0 && sargs.rc == 0) ? 0 : 1;
    }

    usage(argv[0]);
    return 1;
}

int main(int argc, char **argv) {
    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    signal(SIGPIPE, SIG_IGN);

    if (argc >= 3 && strcmp(argv[1], "--from-file") == 0) {
        const char *cmd_path = argv[2];
        const char *log_path = "/tmp/x2d-mta.log";
        if (argc >= 5 && strcmp(argv[3], "--log") == 0) log_path = argv[4];
        if (log_path && log_path[0]) {
            (void)freopen(log_path, "w", stdout);
            (void)freopen(log_path, "a", stderr);
            setvbuf(stdout, NULL, _IOLBF, 0);
            setvbuf(stderr, NULL, _IOLBF, 0);
        }
        static char line[4096];
        line[0] = '\0';
        FILE *fp = fopen(cmd_path, "r");
        if (!fp) fp = fopen("/data/local/tmp/x2d-mta.cmd", "r");
        if (fp) {
            (void)fgets(line, sizeof(line), fp);
            fclose(fp);
        }
        if (line[0] == '\0' || line[0] == '\n' || line[0] == '\r') {
            FILE *pp = popen("getprop debug.x2d.mta.cmd", "r");
            if (pp) {
                (void)fgets(line, sizeof(line), pp);
                pclose(pp);
            }
        }
        if (line[0] == '\0' || line[0] == '\n' || line[0] == '\r') {
            fprintf(stderr, "[x2d-mta] no command in %s or debug.x2d.mta.cmd\n", cmd_path);
            return 1;
        }
        char *fargv[64];
        int fargc = 0;
        fargv[fargc++] = argv[0];
        char *p = line;
        while (*p && fargc < 63) {
            while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') ++p;
            if (!*p) break;
            fargv[fargc++] = p;
            while (*p && *p != ' ' && *p != '\t' && *p != '\r' && *p != '\n') ++p;
            if (*p) *p++ = '\0';
        }
        int rc = run_cli(fargc, fargv);
        printf("[x2d-mta] DONE rc=%d\n", rc);
        fflush(stdout);
        return rc;
    }

    return run_cli(argc, argv);
}
