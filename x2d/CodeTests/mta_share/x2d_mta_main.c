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
#define _GNU_SOURCE
#include <dirent.h>
#include <errno.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include "x2d_bsa_ble.h"
#include "x2d_mta_ipc.h"
#include "x2d_mta_proto.h"
#include "x2d_mta_server.h"
#include "../airdrop_share/x2d_airdrop_engine.h"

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
    uint8_t cfm[64];
    uint16_t clen = 0;

    /* BSA_BLE_ENABLE is scoped per BSA IPC socket connection; enable it on this fd first */
    if (bsa_send_cmd(fd, X2D_BSA_OP_BLE_ENABLE, NULL, 0u) < 0) return -1;
    (void)bsa_wait_msg(fd, (uint16_t)(X2D_BSA_CFM_FLAG | X2D_BSA_OP_BLE_ENABLE),
                       cfm, sizeof(cfm), &clen, 3000);

    uint8_t reg_req[X2D_BSA_BLE_CL_REG_LEN];
    x2d_bsa_build_ble_cl_register(reg_req, 0x5242u);
    if (bsa_send_cmd(fd, X2D_BSA_OP_BLE_CL_REGISTER, reg_req, sizeof(reg_req)) < 0) return -1;

    if (bsa_wait_msg(fd, (uint16_t)(X2D_BSA_CFM_FLAG | X2D_BSA_OP_BLE_CL_REGISTER),
                     cfm, sizeof(cfm), &clen, 4000) < 0 || clen < 3u) {
        fprintf(stderr, "[x2d-mta] BSA_BLE_CL_REGISTER failed\n");
        return -1;
    }
    uint16_t reg_status = x2d_bsa_get16(cfm);
    if (reg_status == 205u || reg_status == 1601u) {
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
        fprintf(stderr, "[x2d-mta] BLE OPEN attempt %d failed (status=%u), refreshing scan...\n",
                attempt, (unsigned)oev.status);
        sleep_ms(300);
        if (attempt == 0) {
            struct X2dMtaPeer tmp_peer;
            memset(&tmp_peer, 0, sizeof(tmp_peer));
            (void)bsa_scan_mta(fd, 2, 0, bd_addr, &tmp_peer);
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

    /* Negotiate MTU=247 first (waits for Bluedroid's initial GATT cache discovery, which
     * takes ~10s on 100+ handle ColorOS/OnePlus phones, and avoids ATT READ_BLOB bugs). */
    uint8_t mtu_req[X2D_BSA_BLE_CL_MTU_LEN];
    x2d_bsa_build_ble_cl_cfg_mtu(mtu_req, oev.conn_id, 247u);
    (void)bsa_send_cmd(fd, X2D_BSA_OP_BLE_CL_CFG_MTU, mtu_req, sizeof(mtu_req));
    int mtu_rc = bsa_wait_msg(fd, X2D_BSA_EVT_BLE_CL_CFG_MTU, evt_buf, sizeof(evt_buf), &elen, 15000);

    /* Populate Bluedroid GATT service cache before READ/WRITE */
    uint8_t srch_req[X2D_BSA_BLE_CL_SEARCH_LEN];
    x2d_bsa_build_ble_cl_search(srch_req, oev.conn_id, 0u);
    (void)bsa_send_cmd(fd, X2D_BSA_OP_BLE_CL_SEARCH, srch_req, sizeof(srch_req));
    int srch_rc = bsa_wait_msg(fd, X2D_BSA_EVT_BLE_CL_SRCH_CMP, evt_buf, sizeof(evt_buf), &elen, 5000);

    /* Read CHAR_STATUS (0x9954) before writing CHAR_P2P (0x9953):
     * Required by official MTA spec & ColorOS OShare_BleServer to initialize per-peer deviceinfo. */
    uint8_t rd_req[X2D_BSA_BLE_CL_READ_LEN];
    x2d_bsa_build_ble_cl_read(rd_req, oev.conn_id, X2D_MTA_GATT_SVC_UUID16,
                              X2D_MTA_CHAR_STATUS_UUID16);
    int rd_rc = -1;
    uint16_t rd_status = 999u, rd_len = 0u;
    if (bsa_send_cmd(fd, X2D_BSA_OP_BLE_CL_READ, rd_req, sizeof(rd_req)) == 0) {
        rd_rc = bsa_wait_msg(fd, X2D_BSA_EVT_BLE_CL_READ, evt_buf, sizeof(evt_buf), &elen, 4000);
        if (rd_rc == 0 && elen >= 0x52u) {
            rd_status = x2d_bsa_get16(evt_buf + 2);
            rd_len = x2d_bsa_get16(evt_buf + 0x50);
        }
    }
    printf("[x2d-mta] GATT prep: mtu_rc=%d search_rc=%d read9954_rc=%d(st=%u len=%u)\n",
           mtu_rc, srch_rc, rd_rc, (unsigned)rd_status, (unsigned)rd_len);
    fflush(stdout);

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

static void restore_stock_ap_ex(int restart_daemon) {
    FILE *bk = fopen("/tmp/x2d_hostapd_orig.conf", "r");
    if (!bk) {
        if (!restart_daemon) (void)system("kill $(pidof hostapd) 2>/dev/null; true");
        return;
    }
    static char orig[4096];
    size_t n = fread(orig, 1, sizeof(orig) - 1u, bk);
    fclose(bk);
    FILE *out = fopen("/data/misc/wifi/hostapd.conf", "w");
    if (out) {
        fwrite(orig, 1, n, out);
        fclose(out);
    }
    unlink("/tmp/x2d_hostapd_orig.conf");
    if (restart_daemon) {
        (void)restart_hostapd_with_recovery();
    } else {
        (void)system("kill $(pidof hostapd) 2>/dev/null; true");
    }
}

static void restore_stock_ap(void) {
    restore_stock_ap_ex(1);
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

static int run_daemon(void);

static int run_cli(int argc, char **argv) {
    if (argc < 2) { usage(argv[0]); return 1; }
    const char *cmd = argv[1];
    if (strcmp(cmd, "daemon") == 0) return run_daemon();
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

/* ---- Phase 2 Background Daemon Mode (Loopback UDP IPC on 127.0.0.1:48443) ---- */

static uint64_t mono_ms(void) {
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) return 0ULL;
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)ts.tv_nsec / 1000000ULL;
}

static int ci_contains(const char *hay, const char *needle) {
    if (!hay || !needle || !*needle) return 0;
    size_t nlen = strlen(needle);
    for (const char *p = hay; *p; ++p) {
        size_t i = 0;
        while (i < nlen && p[i]) {
            char a = p[i], b = needle[i];
            if (a >= 'A' && a <= 'Z') a = (char)(a + 32);
            if (b >= 'A' && b <= 'Z') b = (char)(b + 32);
            if (a != b) break;
            ++i;
        }
        if (i == nlen) return 1;
    }
    return 0;
}

static uint8_t classify_device_kind(const char *name) {
    if (!name || !*name) return X2D_MTA_DEV_PHONE;
    if (ci_contains(name, "pad") || ci_contains(name, "tab") ||
        strstr(name, "\xE5\xB9\xB3\xE6\x9D\xBF") != NULL) return X2D_MTA_DEV_TABLET;
    if (ci_contains(name, "book") || ci_contains(name, "laptop") ||
        ci_contains(name, "pc") || ci_contains(name, "mac") ||
        ci_contains(name, "win") || ci_contains(name, "think") ||
        strstr(name, "\xE7\x94\xB5\xE8\x84\x91") != NULL) return X2D_MTA_DEV_LAPTOP;
    return X2D_MTA_DEV_PHONE;
}

static int regular_file_exists(const char *path) {
    struct stat st;
    return (path && path[0] && stat(path, &st) == 0 && S_ISREG(st.st_mode) && st.st_size > 1024);
}

static int probe_with_exts(const char *stem, int prefer_raw, char out[512]) {
    /* Strip known image extension so prefer_raw switches cleanly; if only one format
     * (JPG/HEIF-only or 3FR-only) exists on disk, fall back to whichever file exists. */
    char base[512];
    snprintf(base, sizeof(base), "%s", stem);
    static const char *known_exts[] = {
        ".HEIF", ".heif", ".HEIC", ".heic",
        ".JPG", ".jpg", ".HIF", ".hif", ".3FR", ".3fr"
    };
    size_t blen = strlen(base);
    for (size_t i = 0; i < sizeof(known_exts) / sizeof(known_exts[0]); ++i) {
        size_t elen = strlen(known_exts[i]);
        if (blen > elen && strcmp(base + blen - elen, known_exts[i]) == 0) {
            base[blen - elen] = '\0';
            break;
        }
    }
    static const char *raw_first[] = {
        ".3FR", ".3fr", ".JPG", ".jpg", ".HIF", ".hif", ".HEIF", ".heif", ".HEIC", ".heic"
    };
    static const char *std_first[] = {
        ".JPG", ".jpg", ".HIF", ".hif", ".HEIF", ".heif", ".HEIC", ".heic", ".3FR", ".3fr"
    };
    const char *const *order = prefer_raw ? raw_first : std_first;
    size_t count = prefer_raw ? (sizeof(raw_first) / sizeof(raw_first[0]))
                              : (sizeof(std_first) / sizeof(std_first[0]));
    for (size_t i = 0; i < count; ++i) {
        snprintf(out, 512, "%s%s", base, order[i]);
        if (regular_file_exists(out)) return 0;
    }
    if (regular_file_exists(stem)) {
        snprintf(out, 512, "%s", stem);
        return 0;
    }
    return -1;
}

/* Scan a single /mnt/media_rw/<vol> root (DCIM/<sub-dir>/<stem> or DCIM/<rel>) */
static int probe_volume_root(const char *vol_path, const char *rel, const char *stem,
                             int prefer_raw, char out[512]) {
    char cand[512];
    if (rel && rel[0]) {
        snprintf(cand, sizeof(cand), "%s/DCIM/%s", vol_path, rel);
        if (probe_with_exts(cand, prefer_raw, out) == 0) return 0;
        snprintf(cand, sizeof(cand), "%s/%s", vol_path, rel);
        if (probe_with_exts(cand, prefer_raw, out) == 0) return 0;
    }
    if (!stem || !stem[0]) return -1;
    char dcim[512];
    snprintf(dcim, sizeof(dcim), "%s/DCIM", vol_path);
    DIR *d = opendir(dcim);
    if (!d) return -1;
    struct dirent *de;
    while ((de = readdir(d)) != NULL) {
        if (de->d_name[0] == '.') continue;
        snprintf(cand, sizeof(cand), "%s/%s/%s", dcim, de->d_name, stem);
        if (probe_with_exts(cand, prefer_raw, out) == 0) {
            closedir(d);
            return 0;
        }
    }
    closedir(d);
    return -1;
}

/* Dynamically scan all mounted volumes under /mnt/media_rw (SSD + any CFexpress UUID/label).
 * prefer_cfe: 1 = check non-ssd volumes (CFexpress) first; 0 = check ssd first. */
static int scan_all_media_volumes(const char *rel, const char *stem, int prefer_cfe,
                                  int prefer_raw, char out[512]) {
    if (!prefer_cfe) {
        if (probe_volume_root("/mnt/media_rw/ssd", rel, stem, prefer_raw, out) == 0) return 0;
    }
    DIR *m = opendir("/mnt/media_rw");
    if (m) {
        struct dirent *ve;
        while ((ve = readdir(m)) != NULL) {
            if (ve->d_name[0] == '.') continue;
            if (strcmp(ve->d_name, "ssd") == 0) continue;
            char vpath[256];
            snprintf(vpath, sizeof(vpath), "/mnt/media_rw/%s", ve->d_name);
            if (probe_volume_root(vpath, rel, stem, prefer_raw, out) == 0) {
                closedir(m);
                return 0;
            }
        }
        closedir(m);
    }
    if (prefer_cfe) {
        if (probe_volume_root("/mnt/media_rw/ssd", rel, stem, prefer_raw, out) == 0) return 0;
    }
    return -1;
}

/* Resolve playback reference (SSD or CFexpress) to a real file, respecting prefer_raw. */
static int resolve_photo_path(const char *ref_in, int prefer_raw, char out[512]) {
    out[0] = '\0';
    if (!ref_in || !ref_in[0]) {
        if (prefer_raw) {
            if (find_latest_x2d_photo(out, ".3FR", ".3fr") == 0) return 0;
            if (find_latest_x2d_photo(out, ".JPG", ".jpg") == 0) return 0;
            return find_latest_x2d_photo(out, ".HIF", ".hif");
        }
        if (find_latest_x2d_photo(out, ".JPG", ".jpg") == 0) return 0;
        if (find_latest_x2d_photo(out, ".HIF", ".hif") == 0) return 0;
        return find_latest_x2d_photo(out, ".3FR", ".3fr");
    }

    /* Copy and strip any ?query, #fragment, or @tile suffix */
    char clean[512];
    snprintf(clean, sizeof(clean), "%s", ref_in);
    for (char *q = clean; *q; ++q) {
        if (*q == '?' || *q == '#' || *q == '@') { *q = '\0'; break; }
    }
    const char *p = clean;
    if (strncmp(p, "file://", 7) == 0) p += 7;
    if (p[0] == '/' && probe_with_exts(p, prefer_raw, out) == 0) return 0;

    /* Strip Qt image provider prefixes: image://imagestorefull/ or image://imagestore/ */
    if (strncmp(p, "image://", 8) == 0) {
        p += 8;
        const char *sl = strchr(p, '/');
        if (sl) p = sl + 1;
    }
    while (*p == '/') ++p;

    int prefer_cfe = 0;
    const char *rel = p;
    if (strncmp(p, "ssd/", 4) == 0 || strncmp(p, "internal/", 9) == 0) {
        prefer_cfe = 0;
        rel = strchr(p, '/') + 1;
    } else if (strncmp(p, "cfe/", 4) == 0 || strncmp(p, "cfexpress/", 10) == 0 ||
               strncmp(p, "emulated/", 9) == 0 || strncmp(p, "external/", 9) == 0 ||
               strncmp(p, "card/", 5) == 0) {
        prefer_cfe = 1;
        rel = strchr(p, '/') + 1;
    }
    if (strncmp(rel, "DCIM/", 5) == 0) rel += 5;

    const char *stem = strrchr(rel, '/');
    stem = stem ? (stem + 1) : rel;
    return scan_all_media_volumes(rel, stem, prefer_cfe, prefer_raw, out);
}

static void backup_stock_hostapd_once(void) {
    if (access("/tmp/x2d_hostapd_orig.conf", R_OK) == 0) return;
    FILE *in = fopen("/data/misc/wifi/hostapd.conf", "r");
    if (!in) return;
    static char orig[4096];
    size_t n = fread(orig, 1, sizeof(orig) - 1u, in);
    fclose(in);
    orig[n] = '\0';
    if (strstr(orig, "ssid=DIRECT-") == NULL && n > 0) {
        FILE *bk = fopen("/tmp/x2d_hostapd_orig.conf", "w");
        if (bk) { fwrite(orig, 1, n, bk); fclose(bk); }
    }
}

static int wlan0_iface_ready_up(void) {
    FILE *fp = fopen("/sys/class/net/wlan0/flags", "r");
    if (!fp) return 0;
    unsigned fl = 0;
    int up = (fscanf(fp, "%x", &fl) == 1 && (fl & 1u) != 0u);
    fclose(fp);
    if (!up) return 0;
    char mac[24] = "";
    if (read_wlan0_mac(mac) != 0) return 0;
    /* Before camera-system powers on WL_REG_ON, bcmdhd exposes placeholder MAC 00:90:4c:11:22:33 */
    if (strncmp(mac, "00:90:4c:11:22:33", 17) == 0) return 0;
    return 1;
}

static int wlan0_ap_ready(void) {
    char s[64] = "", p[64] = "";
    int ch = read_stock_hostapd_creds(s, p);
    if (ch <= 0 || !p[0]) return 0;
    FILE *fp = fopen("/sys/class/net/wlan0/flags", "r");
    if (!fp) return 0;
    unsigned fl = 0;
    int ok = (fscanf(fp, "%x", &fl) == 1 && (fl & 1u) != 0u);
    fclose(fp);
    return ok;
}

enum DaemonRadioMode {
    RADIO_STOCK = 0,
    RADIO_MTA   = 1,
    RADIO_AWDL  = 2
};

struct DaemonPeerEntry {
    struct X2dMtaIpcPeer peer;
    uint64_t             last_seen_ms;
    int                  used;
};

struct DaemonState {
    pthread_mutex_t        mu;
    int                    active_session;
    int                    want_scan;
    uint8_t                want_proto;   /* enum X2dShareProto requested by UI */
    uint8_t                active_proto; /* enum X2dShareProto currently running in worker */
    uint8_t                req_proto;
    int                    send_pending;
    int                    req_prefer_raw;
    int                    stop_requested;
    int                    restore_ap_on_stop;
    uint64_t               last_heartbeat_ms;
    uint8_t                transfer_state;
    uint8_t                progress_pct;
    uint8_t                last_err;
    uint8_t                active_bda[6];
    uint8_t                req_bda[6];
    char                   req_photo_ref[256];
    char                   resolved_name[64];
    struct DaemonPeerEntry peers[16];
};

static struct DaemonState g_daemon;

static void daemon_on_progress(void *ctx, uint8_t stage, uint8_t pct) {
    struct DaemonState *st = (struct DaemonState *)ctx;
    pthread_mutex_lock(&st->mu);
    st->transfer_state = stage;
    st->progress_pct = pct;
    pthread_mutex_unlock(&st->mu);
}

static void daemon_upsert_peer(struct DaemonState *st, const struct X2dMtaPeer *p, uint64_t now) {
    pthread_mutex_lock(&st->mu);
    if (st->want_proto != X2D_SHARE_PROTO_MTA) {
        pthread_mutex_unlock(&st->mu);
        return;
    }
    int idx = -1, empty = -1;
    uint64_t oldest_t = UINT64_MAX;
    int oldest_i = 0;
    for (int i = 0; i < 16; ++i) {
        if (st->peers[i].used && memcmp(st->peers[i].peer.bd_addr, p->bd_addr, 6) == 0) {
            idx = i;
            break;
        }
        /* Deduplicate BLE RPA rotations: same brand + sender_id (or same non-empty name) */
        if (st->peers[i].used && idx < 0 &&
            ((p->sender_id != 0u && st->peers[i].peer.sender_id == p->sender_id &&
              st->peers[i].peer.brand_id == p->brand_id) ||
             (p->device_name[0] != '\0' && strcmp(st->peers[i].peer.name, p->device_name) == 0))) {
            idx = i;
        }
        if (!st->peers[i].used && empty < 0) empty = i;
        if (st->peers[i].used && st->peers[i].last_seen_ms < oldest_t) {
            oldest_t = st->peers[i].last_seen_ms;
            oldest_i = i;
        }
    }
    if (idx < 0) idx = (empty >= 0) ? empty : oldest_i;
    struct DaemonPeerEntry *e = &st->peers[idx];
    int is_new = !e->used || memcmp(e->peer.bd_addr, p->bd_addr, 6) != 0;
    if (is_new) memset(e, 0, sizeof(*e));
    e->used = 1;
    e->last_seen_ms = now;
    memcpy(e->peer.bd_addr, p->bd_addr, 6);
    if (p->brand_id != 0u || is_new) e->peer.brand_id = p->brand_id;
    e->peer.rssi = p->rssi;
    e->peer.supports_5ghz = (uint8_t)(p->supports_5ghz ? 1u : 0u);
    if (p->sender_id != 0u || is_new) e->peer.sender_id = p->sender_id;
    if (p->device_name[0] != '\0') {
        snprintf(e->peer.name, sizeof(e->peer.name), "%s", p->device_name);
    } else if (e->peer.name[0] == '\0') {
        snprintf(e->peer.name, sizeof(e->peer.name), "%s", x2d_mta_brand_name(e->peer.brand_id));
    }
    if (p->device_kind != 0u) {
        e->peer.device_kind = p->device_kind;
    } else {
        e->peer.device_kind = classify_device_kind(e->peer.name);
    }
    pthread_mutex_unlock(&st->mu);
}

static void daemon_sync_airdrop_peers(struct DaemonState *st, const x2d_ad_engine_t *eng) {
    pthread_mutex_lock(&st->mu);
    if (st->want_proto != X2D_SHARE_PROTO_AIRDROP) {
        pthread_mutex_unlock(&st->mu);
        return;
    }
    memset(st->peers, 0, sizeof(st->peers));
    int w = 0;
    for (unsigned i = 0; i < X2D_AD_ENG_MAX_PEERS && w < 16; ++i) {
        const x2d_ad_eng_peer_t *ap = &eng->peers[i];
        /* Exclude Contacts-Only / unresolved Apple (xxxx) peers that did not return a real name */
        if (!ap->used || !ap->name_resolved) continue;
        struct DaemonPeerEntry *e = &st->peers[w++];
        e->used = 1;
        e->last_seen_ms = ap->last_seen_ms;
        memcpy(e->peer.bd_addr, ap->mac, 6);
        e->peer.brand_id = 0u;
        e->peer.device_kind = ap->device_kind;
        e->peer.rssi = ap->rssi;
        e->peer.supports_5ghz = 1u;
        e->peer.sender_id = ap->port;
        snprintf(e->peer.name, sizeof(e->peer.name), "%s", ap->name);
    }
    pthread_mutex_unlock(&st->mu);
}

static void daemon_prune_peers(struct DaemonState *st, uint64_t now) {
    pthread_mutex_lock(&st->mu);
    for (int i = 0; i < 16; ++i) {
        if (st->peers[i].used && now > st->peers[i].last_seen_ms + 15000ULL) {
            st->peers[i].used = 0;
        }
    }
    pthread_mutex_unlock(&st->mu);
}

static int daemon_scan_cycle(struct DaemonState *st, const char *sock_path, int max_ms) {
    int fd = bsa_connect(sock_path);
    if (fd < 0) return -1;
    uint8_t req[X2D_BSA_DISC_START_PAYLOAD_LEN];
    x2d_bsa_build_disc_start_ble(req, 3u);
    if (bsa_send_cmd(fd, X2D_BSA_OP_DISC_START, req, sizeof(req)) < 0) {
        close(fd);
        return -1;
    }
    uint8_t rx[4096];
    size_t rx_len = 0;
    int elapsed = 0;
    while (!g_stop && elapsed < max_ms) {
        pthread_mutex_lock(&st->mu);
        int abort_now = (!st->want_scan || st->want_proto != X2D_SHARE_PROTO_MTA ||
                         st->send_pending || st->stop_requested);
        pthread_mutex_unlock(&st->mu);
        if (abort_now) break;

        struct pollfd pfd = { .fd = fd, .events = POLLIN };
        int pr = poll(&pfd, 1, 150);
        if (pr < 0) break;
        if (pr == 0) { elapsed += 150; continue; }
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
                if (x2d_bsa_parse_disc_new_evt(pl, plen, &ev) == 0 && ev.eir_present) {
                    struct X2dMtaPeer peer;
                    memset(&peer, 0, sizeof(peer));
                    memcpy(peer.bd_addr, ev.bd_addr, 6);
                    peer.rssi = ev.rssi;
                    if (x2d_mta_parse_ble_ad(ev.eir_data, sizeof(ev.eir_data), &peer)) {
                        daemon_upsert_peer(st, &peer, mono_ms());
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
    sleep_ms(180);
    close(fd);
    return 0;
}

static int daemon_ensure_ble_owner(int *paused_bt_out) {
    if (paused_bt_out && *paused_bt_out) return 0;
    if (system("pidof bt_bsa_app >/dev/null 2>&1") == 0) {
        printf("[x2d-mta-d] Yielding bt_bsa_app for Share session\n");
        fflush(stdout);
        (void)system("kill $(pidof bt_bsa_app) 2>/dev/null; true");
        sleep_ms(500);
    }
    if (paused_bt_out) *paused_bt_out = 1;
    int fd = bsa_connect(X2D_BSA_SOCKET_PATH);
    if (fd >= 0) {
        uint8_t cfm[64];
        uint16_t clen = 0;
        g_bsa_rx_len = 0;
        (void)bsa_send_cmd(fd, X2D_BSA_OP_BLE_ENABLE, NULL, 0u);
        (void)bsa_wait_msg(fd, (uint16_t)(X2D_BSA_CFM_FLAG | X2D_BSA_OP_BLE_ENABLE),
                           cfm, sizeof(cfm), &clen, 3000);
        close(fd);
    }
    return 0;
}

/* Unified radio/BLE transition state machine (RADIO_STOCK <-> RADIO_MTA <-> RADIO_AWDL).
 * Guarantees strict mutual exclusion between hostapd/MTA BLE scan and AWDL/AirDrop BLE wake. */
static int daemon_transition_radio(struct DaemonState *st,
                                   enum DaemonRadioMode *cur_mode,
                                   x2d_ad_engine_t *ad_eng,
                                   int *ap_switched,
                                   int *paused_bt,
                                   int *wifi_seen_ready,
                                   enum DaemonRadioMode target_mode,
                                   int restore_ap_on_stock) {
    if (*cur_mode == target_mode) return 0;

    printf("[x2d-mta-d] Radio transition: %d -> %d (restore_ap=%d)\n",
           (int)*cur_mode, (int)target_mode, restore_ap_on_stock);
    fflush(stdout);

    /* Step 1: Cleanly leave previous radio mode */
    if (*cur_mode == RADIO_AWDL) {
        x2d_ad_engine_leave(ad_eng);
        *cur_mode = RADIO_STOCK;
    }

    if (target_mode == RADIO_STOCK) {
        if (*ap_switched) {
            restore_stock_ap_ex(restore_ap_on_stock);
            *ap_switched = 0;
        } else if (restore_ap_on_stock) {
            /* Coming from RADIO_AWDL: cleanly reset wlan0 with AP IP before restoring stock hostapd */
            (void)x2d_ad_eng_reset_wlan0_clean("wlan0", 1);
            if (access("/tmp/x2d_hostapd_orig.conf", R_OK) == 0) {
                restore_stock_ap_ex(1);
            } else {
                (void)restart_hostapd_with_recovery();
            }
        } else {
            x2d_ad_eng_stop_hostapd_sync();
        }
        *wifi_seen_ready = 0;
        if (*paused_bt) {
            restore_bt_bsa_app();
            *paused_bt = 0;
        }
        *cur_mode = RADIO_STOCK;
        return 0;
    }

    /* Step 2: Wait passively (pure sysfs, zero wl/ip ioctls!) for camera-system to finish
     * powering on WL_REG_ON, booting bcmdhd, and launching hostapd whenever Wi-Fi was OFF.
     * Touching wlan0 concurrently with camera-system's dhd_open/hostapd init panics bcmdhd. */
    if (!wlan0_iface_ready_up()) {
        printf("[x2d-mta-d] Waiting for camera-system to power on wlan0...\n");
        fflush(stdout);
        for (int w = 0; w < 50 && !g_stop; ++w) {
            pthread_mutex_lock(&st->mu);
            int abort_w = st->stop_requested;
            pthread_mutex_unlock(&st->mu);
            if (abort_w) return -1;
            sleep_ms(200);
            if (wlan0_iface_ready_up()) break;
        }
        if (!wlan0_iface_ready_up()) return -2;
        /* Wait for camera-system to finish starting hostapd (up to 3.6s) so it never
         * overwrites our AWDL chanspec or races bcmdhd after we take over wlan0. */
        for (int w = 0; w < 18 && !g_stop; ++w) {
            pthread_mutex_lock(&st->mu);
            int abort_w = st->stop_requested;
            pthread_mutex_unlock(&st->mu);
            if (abort_w) return -1;
            if (system("pidof hostapd >/dev/null 2>&1") == 0) break;
            sleep_ms(200);
        }
        sleep_ms(400);
        printf("[x2d-mta-d] wlan0 ready and camera-system Wi-Fi init settled\n");
        fflush(stdout);
    }

    backup_stock_hostapd_once();
    daemon_ensure_ble_owner(paused_bt);

    /* Step 3: Enter target radio mode (each entry path starts from a clean wlan0 reset) */
    if (target_mode == RADIO_MTA) {
        if (!*ap_switched) {
            (void)x2d_ad_eng_reset_wlan0_clean("wlan0", 1);
            char mac[24];
            read_wlan0_mac(mac);
            if (switch_stock_ap_to_direct("DIRECT-X2-Hasselblad", mac)) {
                *ap_switched = 1;
                printf("[x2d-mta-d] Switched hostapd to DIRECT-X2-Hasselblad\n");
                fflush(stdout);
            }
        }
        *cur_mode = RADIO_MTA;
        return 0;
    }

    if (target_mode == RADIO_AWDL) {
        if (*ap_switched) {
            /* Keep /tmp/x2d_hostapd_orig.conf intact for final exit restore */
            *ap_switched = 0;
        }
        /* Re-assert BLE_ENABLE cleanly when switching from MTA (especially after a GATT transfer) */
        if (*cur_mode == RADIO_MTA) {
            int bfd = bsa_connect(X2D_BSA_SOCKET_PATH);
            if (bfd >= 0) {
                uint8_t cfm[64];
                uint16_t clen = 0;
                g_bsa_rx_len = 0;
                (void)bsa_send_cmd(bfd, X2D_BSA_OP_BLE_ENABLE, NULL, 0u);
                (void)bsa_wait_msg(bfd, (uint16_t)(X2D_BSA_CFM_FLAG | X2D_BSA_OP_BLE_ENABLE),
                                   cfm, sizeof(cfm), &clen, 2000);
                close(bfd);
            }
        }
        /* x2d_ad_engine_enter() performs x2d_ad_eng_reset_wlan0_clean("wlan0", 0) internally */
        int rc = x2d_ad_engine_enter(ad_eng, "wlan0", X2D_AD_ENG_DEFAULT_CH);
        if (rc != 0) {
            fprintf(stderr, "[x2d-mta-d] x2d_ad_engine_enter failed (rc=%d)\n", rc);
            return -3;
        }
        *cur_mode = RADIO_AWDL;
        return 0;
    }

    return 0;
}

/* Keep the ~620 KB AirDrop engine (TCP ring buffers + AWDL state) in BSS,
 * never on the 1 MB Android Bionic pthread stack, to prevent SIGSEGV stack overflow. */
static x2d_ad_engine_t g_ad_eng;

static void *daemon_worker_fn(void *arg) {
    (void)arg;
    struct DaemonState *st = &g_daemon;
    enum DaemonRadioMode radio_mode = RADIO_STOCK;
    x2d_ad_engine_t *ad_eng_ptr = &g_ad_eng;
    memset(ad_eng_ptr, 0, sizeof(*ad_eng_ptr));
    int ap_switched = 0;
    int paused_bt = 0;
    int wifi_seen_ready = 0;

    while (!g_stop) {
        pthread_mutex_lock(&st->mu);
        int do_stop = st->stop_requested;
        int restore_ap = st->restore_ap_on_stop;
        int do_send = st->send_pending;
        int prefer_raw = st->req_prefer_raw;
        int do_scan = st->want_scan;
        uint8_t want_proto = st->want_proto;
        uint8_t req_proto = st->req_proto;
        int active = st->active_session;
        uint64_t hb = st->last_heartbeat_ms;
        uint8_t target_bda[6];
        char photo_ref[256];
        memcpy(target_bda, st->req_bda, 6);
        snprintf(photo_ref, sizeof(photo_ref), "%s", st->req_photo_ref);
        if (do_send) {
            st->send_pending = 0;
            memcpy(st->active_bda, target_bda, 6);
            st->transfer_state = X2D_MTA_ST_PREPARING;
            st->progress_pct = 0u;
            st->last_err = X2D_SHARE_ERR_NONE;
        }
        pthread_mutex_unlock(&st->mu);

        /* Safety watchdog: if GUI stops sending heartbeats for 10s, cleanly tear down */
        if (active && !do_stop && hb > 0ULL && mono_ms() > hb + 10000ULL) {
            do_stop = 1;
            restore_ap = 1;
        }

        if (do_stop) {
            (void)daemon_transition_radio(st, &radio_mode, ad_eng_ptr, &ap_switched,
                                          &paused_bt, &wifi_seen_ready,
                                          RADIO_STOCK, restore_ap);
            pthread_mutex_lock(&st->mu);
            st->active_session = 0;
            st->want_scan = 0;
            st->want_proto = X2D_SHARE_PROTO_NONE;
            st->active_proto = X2D_SHARE_PROTO_NONE;
            st->send_pending = 0;
            st->stop_requested = 0;
            st->transfer_state = X2D_MTA_ST_IDLE;
            st->progress_pct = 0u;
            memset(st->peers, 0, sizeof(st->peers));
            pthread_mutex_unlock(&st->mu);
            continue;
        }

        if (do_send) {
            uint8_t send_proto = (req_proto != X2D_SHARE_PROTO_NONE) ? req_proto : want_proto;
            if (send_proto == X2D_SHARE_PROTO_NONE) send_proto = X2D_SHARE_PROTO_MTA;

            char resolved[512];
            printf("[x2d-mta-d] SEND proto=%u ref=\"%s\" raw=%d target=%02X:%02X:%02X:%02X:%02X:%02X\n",
                   (unsigned)send_proto, photo_ref, prefer_raw, target_bda[0], target_bda[1],
                   target_bda[2], target_bda[3], target_bda[4], target_bda[5]);
            fflush(stdout);
            if (resolve_photo_path(photo_ref, prefer_raw, resolved) != 0) {
                fprintf(stderr, "[x2d-mta-d] resolve_photo_path failed for \"%s\" (raw=%d)\n",
                        photo_ref, prefer_raw);
                pthread_mutex_lock(&st->mu);
                st->transfer_state = X2D_MTA_ST_ERROR;
                st->last_err = prefer_raw ? X2D_SHARE_ERR_NO_RAW : X2D_SHARE_ERR_NO_PHOTO;
                pthread_mutex_unlock(&st->mu);
                continue;
            }
            const char *bname = x2d_basename(resolved);
            printf("[x2d-mta-d] Resolved photo: %s\n", resolved);
            fflush(stdout);
            pthread_mutex_lock(&st->mu);
            snprintf(st->resolved_name, sizeof(st->resolved_name), "%s", bname);
            pthread_mutex_unlock(&st->mu);

            /* ---- AirDrop Send Path (Route B Hardware A-MPDU) ---- */
            if (send_proto == X2D_SHARE_PROTO_AIRDROP) {
                int trc = daemon_transition_radio(st, &radio_mode, ad_eng_ptr, &ap_switched,
                                                  &paused_bt, &wifi_seen_ready, RADIO_AWDL, 0);
                if (trc != 0) {
                    pthread_mutex_lock(&st->mu);
                    st->transfer_state = X2D_MTA_ST_ERROR;
                    st->last_err = (trc == -2) ? X2D_SHARE_ERR_WIFI_NOT_READY
                                               : X2D_SHARE_ERR_RADIO_SWITCH;
                    pthread_mutex_unlock(&st->mu);
                    continue;
                }
                pthread_mutex_lock(&st->mu);
                st->active_proto = X2D_SHARE_PROTO_AIRDROP;
                pthread_mutex_unlock(&st->mu);

                g_srv_stop = 0;
                int ad_rc = x2d_ad_engine_send_file(ad_eng_ptr, target_bda, resolved,
                                                    daemon_on_progress, st, &g_srv_stop);
                daemon_sync_airdrop_peers(st, ad_eng_ptr);
                pthread_mutex_lock(&st->mu);
                if (ad_rc == 0) {
                    st->transfer_state = X2D_MTA_ST_DONE;
                    st->progress_pct = 100u;
                    st->last_err = X2D_SHARE_ERR_NONE;
                } else if (!st->stop_requested) {
                    st->transfer_state = X2D_MTA_ST_ERROR;
                    if (ad_rc == X2D_AD_ERR_REJECTED) {
                        st->last_err = X2D_SHARE_ERR_REJECTED;
                    } else if (ad_rc == -13 || ad_rc == -14 || ad_rc == -17) {
                        st->last_err = X2D_SHARE_ERR_HANDSHAKE;
                    } else {
                        st->last_err = X2D_SHARE_ERR_TRANSFER;
                    }
                }
                pthread_mutex_unlock(&st->mu);
                continue;
            }

            /* ---- MTA Send Path (5GHz DIRECT-X2 AP + BLE GATT) ---- */
            if (radio_mode != RADIO_MTA) {
                /* Wait up to 8s for stock Wi-Fi AP to come up if just enabled by UI */
                int wifi_ok = wlan0_ap_ready();
                int waited_wifi = 0;
                for (int w = 0; !wifi_ok && w < 40 && !g_stop; ++w) {
                    pthread_mutex_lock(&st->mu);
                    int abort_w = st->stop_requested;
                    pthread_mutex_unlock(&st->mu);
                    if (abort_w) break;
                    waited_wifi = 1;
                    sleep_ms(200);
                    wifi_ok = wlan0_ap_ready();
                }
                if (wifi_ok && waited_wifi) sleep_ms(500);
                if (!wifi_ok && radio_mode == RADIO_STOCK) {
                    fprintf(stderr, "[x2d-mta-d] Wi-Fi AP not ready after wait\n");
                    pthread_mutex_lock(&st->mu);
                    st->transfer_state = X2D_MTA_ST_ERROR;
                    st->last_err = X2D_SHARE_ERR_WIFI_NOT_READY;
                    pthread_mutex_unlock(&st->mu);
                    continue;
                }
                if (daemon_transition_radio(st, &radio_mode, ad_eng_ptr, &ap_switched,
                                            &paused_bt, &wifi_seen_ready, RADIO_MTA, 0) != 0) {
                    pthread_mutex_lock(&st->mu);
                    st->transfer_state = X2D_MTA_ST_ERROR;
                    st->last_err = X2D_SHARE_ERR_RADIO_SWITCH;
                    pthread_mutex_unlock(&st->mu);
                    continue;
                }
            }
            pthread_mutex_lock(&st->mu);
            st->active_proto = X2D_SHARE_PROTO_MTA;
            pthread_mutex_unlock(&st->mu);

            char mac[24];
            read_wlan0_mac(mac);
            char auto_ssid[64] = "DIRECT-X2-Hasselblad";
            char auto_psk[64] = "";
            int stock_ch = read_stock_hostapd_creds(auto_ssid, auto_psk);
            int ap_freq = ch_to_freq_mhz(stock_ch > 0 ? stock_ch : 149);
            if (!ap_switched) {
                if (!switch_stock_ap_to_direct("DIRECT-X2-Hasselblad", mac)) {
                    fprintf(stderr, "[x2d-mta-d] switch_stock_ap_to_direct failed\n");
                    pthread_mutex_lock(&st->mu);
                    st->transfer_state = X2D_MTA_ST_ERROR;
                    st->last_err = X2D_SHARE_ERR_RADIO_SWITCH;
                    pthread_mutex_unlock(&st->mu);
                    continue;
                }
                ap_switched = 1;
            }
            daemon_ensure_ble_owner(&paused_bt);

            struct ServerThreadArgs sargs;
            memset(&sargs, 0, sizeof(sargs));
            g_srv_stop = 0;
            sargs.cfg.port = 8443u;
            sargs.cfg.use_tls = 1;
            sargs.cfg.task_id = "1880647605";
            sargs.cfg.sender_id = "x2d1";
            sargs.cfg.sender_name = "Hasselblad X2D";
            sargs.cfg.file_paths[0] = resolved;
            sargs.cfg.file_count = 1u;
            sargs.cfg.timeout_sec = 75;
            sargs.cfg.stop_flag = &g_srv_stop;
            sargs.cfg.on_progress = daemon_on_progress;
            sargs.cfg.progress_ctx = st;
            sargs.rc = -1;

            pthread_t sth;
            if (pthread_create(&sth, NULL, server_thread_fn, &sargs) != 0) {
                pthread_mutex_lock(&st->mu);
                st->transfer_state = X2D_MTA_ST_ERROR;
                st->last_err = X2D_SHARE_ERR_INTERNAL;
                pthread_mutex_unlock(&st->mu);
                continue;
            }
            sleep_ms(150);

            pthread_mutex_lock(&st->mu);
            st->transfer_state = X2D_MTA_ST_CONNECTING;
            pthread_mutex_unlock(&st->mu);

            int fd = bsa_connect(X2D_BSA_SOCKET_PATH);
            int gatt_rc = -1;
            if (fd >= 0) {
                char p2p_json[512];
                x2d_mta_build_p2p_json_freq(p2p_json, sizeof(p2p_json), "x2d1",
                                            "DIRECT-X2-Hasselblad", auto_psk, mac, 8443u, ap_freq);
                int pbt = 0;
                gatt_rc = bsa_gatt_write_p2p(fd, target_bda, p2p_json, &pbt);
                if (pbt) paused_bt = 1;
                close(fd);
            }
            if (gatt_rc != 0) {
                g_srv_stop = 1;
                pthread_join(sth, NULL);
                pthread_mutex_lock(&st->mu);
                st->transfer_state = X2D_MTA_ST_ERROR;
                st->last_err = X2D_SHARE_ERR_HANDSHAKE;
                pthread_mutex_unlock(&st->mu);
                continue;
            }
            pthread_join(sth, NULL);
            pthread_mutex_lock(&st->mu);
            if (sargs.rc == 0) {
                st->transfer_state = X2D_MTA_ST_DONE;
                st->progress_pct = 100u;
                st->last_err = X2D_SHARE_ERR_NONE;
            } else if (!st->stop_requested) {
                st->transfer_state = X2D_MTA_ST_ERROR;
                st->last_err = X2D_SHARE_ERR_TRANSFER;
            }
            pthread_mutex_unlock(&st->mu);
            continue;
        }

        if (do_scan && want_proto == X2D_SHARE_PROTO_AIRDROP) {
            int trc = daemon_transition_radio(st, &radio_mode, ad_eng_ptr, &ap_switched,
                                              &paused_bt, &wifi_seen_ready, RADIO_AWDL, 0);
            if (trc != 0) {
                pthread_mutex_lock(&st->mu);
                st->active_proto = X2D_SHARE_PROTO_AIRDROP;
                st->transfer_state = X2D_MTA_ST_ERROR;
                st->last_err = (trc == -2) ? X2D_SHARE_ERR_WIFI_NOT_READY
                                           : X2D_SHARE_ERR_RADIO_SWITCH;
                pthread_mutex_unlock(&st->mu);
                sleep_ms(2500);
                continue;
            }
            pthread_mutex_lock(&st->mu);
            st->active_proto = X2D_SHARE_PROTO_AIRDROP;
            if (st->transfer_state == X2D_MTA_ST_ERROR &&
                (st->last_err == X2D_SHARE_ERR_RADIO_SWITCH ||
                 st->last_err == X2D_SHARE_ERR_WIFI_NOT_READY)) {
                st->transfer_state = X2D_MTA_ST_IDLE;
                st->last_err = X2D_SHARE_ERR_NONE;
            }
            pthread_mutex_unlock(&st->mu);

            volatile int scan_abort = 0;
            pthread_mutex_lock(&st->mu);
            if (!st->want_scan || st->want_proto != X2D_SHARE_PROTO_AIRDROP ||
                st->send_pending || st->stop_requested) {
                scan_abort = 1;
            }
            pthread_mutex_unlock(&st->mu);
            if (!scan_abort) {
                x2d_ad_engine_scan_step(ad_eng_ptr, 450, &scan_abort);
                daemon_sync_airdrop_peers(st, ad_eng_ptr);
            }
            continue;
        }

        if (do_scan && want_proto == X2D_SHARE_PROTO_MTA) {
            /* Prepare BLE owner + DIRECT-X2 AP ONCE when entering MTA mode */
            if (radio_mode == RADIO_AWDL) {
                (void)daemon_transition_radio(st, &radio_mode, ad_eng_ptr, &ap_switched,
                                              &paused_bt, &wifi_seen_ready, RADIO_MTA, 0);
            } else {
                daemon_ensure_ble_owner(&paused_bt);
                if (!ap_switched && wlan0_ap_ready()) {
                    if (!wifi_seen_ready) {
                        wifi_seen_ready = 1;
                        sleep_ms(600);
                    }
                    char mac[24];
                    read_wlan0_mac(mac);
                    if (switch_stock_ap_to_direct("DIRECT-X2-Hasselblad", mac)) {
                        ap_switched = 1;
                        radio_mode = RADIO_MTA;
                        printf("[x2d-mta-d] Pre-switched hostapd to DIRECT-X2-Hasselblad\n");
                        fflush(stdout);
                    }
                } else if (ap_switched) {
                    radio_mode = RADIO_MTA;
                }
            }
            pthread_mutex_lock(&st->mu);
            st->active_proto = X2D_SHARE_PROTO_MTA;
            pthread_mutex_unlock(&st->mu);

            daemon_prune_peers(st, mono_ms());
            daemon_scan_cycle(st, X2D_BSA_SOCKET_PATH, 2000);
            daemon_prune_peers(st, mono_ms());
            continue;
        }

        sleep_ms(100);
    }

    (void)daemon_transition_radio(st, &radio_mode, ad_eng_ptr, &ap_switched,
                                  &paused_bt, &wifi_seen_ready, RADIO_STOCK, 1);
    return NULL;
}

static void daemon_fill_resp(struct DaemonState *st, uint32_t seq, struct X2dMtaIpcResp *resp) {
    memset(resp, 0, sizeof(*resp));
    resp->magic = X2D_MTA_IPC_MAGIC;
    resp->seq = seq;

    pthread_mutex_lock(&st->mu);
    resp->scanning = (uint8_t)(st->want_scan ? 1u : 0u);
    resp->active_proto = st->active_proto;
    resp->transfer_state = st->transfer_state;
    resp->progress_pct = st->progress_pct;
    resp->last_err = st->last_err;
    resp->wifi_ready = (st->active_proto == X2D_SHARE_PROTO_AIRDROP)
        ? (uint8_t)(wlan0_iface_ready_up() ? 1u : 0u)
        : (uint8_t)(wlan0_ap_ready() ? 1u : 0u);
    memcpy(resp->active_bda, st->active_bda, 6);
    snprintf(resp->resolved_name, sizeof(resp->resolved_name), "%s", st->resolved_name);

    /* Collect and sort peers (strongest RSSI first; named devices get +12 dB bonus) */
    struct X2dMtaIpcPeer tmp[16];
    int scores[16];
    unsigned cnt = 0;
    for (int i = 0; i < 16; ++i) {
        if (!st->peers[i].used) continue;
        tmp[cnt] = st->peers[i].peer;
        int named = (strcmp(tmp[cnt].name, "MTA-Device") != 0 && tmp[cnt].name[0] != '\0') ? 12 : 0;
        scores[cnt] = (int)tmp[cnt].rssi + named;
        ++cnt;
    }
    pthread_mutex_unlock(&st->mu);

    for (unsigned i = 0; i < cnt; ++i) {
        for (unsigned j = i + 1u; j < cnt; ++j) {
            if (scores[j] > scores[i]) {
                int ts = scores[i]; scores[i] = scores[j]; scores[j] = ts;
                struct X2dMtaIpcPeer tp = tmp[i]; tmp[i] = tmp[j]; tmp[j] = tp;
            }
        }
    }
    if (cnt > X2D_MTA_IPC_MAX_PEERS) cnt = X2D_MTA_IPC_MAX_PEERS;
    resp->peer_count = (uint8_t)cnt;
    for (unsigned i = 0; i < cnt; ++i) resp->peers[i] = tmp[i];
}

static int run_daemon(void) {
    FILE *lf = freopen("/tmp/x2d-mta.log", "w", stdout);
    if (lf) {
        (void)dup2(fileno(lf), STDERR_FILENO);
        setvbuf(stdout, NULL, _IOLBF, 0);
        setvbuf(stderr, NULL, _IOLBF, 0);
    }
    printf("[x2d-mta-d] unified share daemon (MTA + AirDrop) starting on 127.0.0.1:%u\n",
           (unsigned)X2D_MTA_IPC_PORT);
    fflush(stdout);
    /* Recover stock hostapd.conf if a previous daemon exited unexpectedly mid-session */
    if (access("/tmp/x2d_hostapd_orig.conf", R_OK) == 0) {
        restore_stock_ap_ex(0);
    }
    memset(&g_daemon, 0, sizeof(g_daemon));
    pthread_mutex_init(&g_daemon.mu, NULL);

    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) { perror("socket"); return 1; }
    int one = 1;
    setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    struct sockaddr_in sa;
    memset(&sa, 0, sizeof(sa));
    sa.sin_family = AF_INET;
    sa.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    sa.sin_port = htons(X2D_MTA_IPC_PORT);
    if (bind(sock, (struct sockaddr *)&sa, sizeof(sa)) < 0) {
        perror("bind(127.0.0.1:48443)");
        close(sock);
        return 1;
    }

    pthread_t wth;
    pthread_attr_t wattr;
    pthread_attr_init(&wattr);
    (void)pthread_attr_setstacksize(&wattr, 2u * 1024u * 1024u);
    int wrc = pthread_create(&wth, &wattr, daemon_worker_fn, NULL);
    pthread_attr_destroy(&wattr);
    if (wrc != 0) {
        close(sock);
        return 1;
    }

    while (!g_stop) {
        struct pollfd pfd = { .fd = sock, .events = POLLIN };
        int pr = poll(&pfd, 1, 500);
        if (pr <= 0) continue;

        struct X2dMtaIpcReq req;
        struct sockaddr_in peer_sa;
        socklen_t peer_len = sizeof(peer_sa);
        ssize_t n = recvfrom(sock, &req, sizeof(req), 0, (struct sockaddr *)&peer_sa, &peer_len);
        if (n < (ssize_t)sizeof(req) || req.magic != X2D_MTA_IPC_MAGIC) continue;

        uint64_t now = mono_ms();
        pthread_mutex_lock(&g_daemon.mu);
        int busy = (g_daemon.transfer_state == X2D_MTA_ST_PREPARING ||
                    g_daemon.transfer_state == X2D_MTA_ST_CONNECTING ||
                    g_daemon.transfer_state == X2D_MTA_ST_WAITING_ACCEPT ||
                    g_daemon.transfer_state == X2D_MTA_ST_TRANSFERRING);

        if (req.cmd == X2D_MTA_CMD_STATUS) {
            if (g_daemon.active_session) g_daemon.last_heartbeat_ms = now;
        } else if (req.cmd == X2D_MTA_CMD_START_SCAN) {
            uint8_t want_p = (req.proto == X2D_SHARE_PROTO_AIRDROP)
                ? X2D_SHARE_PROTO_AIRDROP : X2D_SHARE_PROTO_MTA;
            if (!busy) {
                if (g_daemon.want_proto != want_p) {
                    /* Protocol switch: clear stale peer list & transfer state immediately */
                    memset(g_daemon.peers, 0, sizeof(g_daemon.peers));
                    g_daemon.transfer_state = X2D_MTA_ST_IDLE;
                    g_daemon.progress_pct = 0u;
                    g_daemon.last_err = X2D_SHARE_ERR_NONE;
                    g_daemon.want_proto = want_p;
                    g_srv_stop = 1; /* interrupt any ongoing scan step cleanly */
                }
                g_daemon.active_session = 1;
                g_daemon.want_scan = 1;
                g_daemon.stop_requested = 0;
                g_daemon.last_heartbeat_ms = now;
                g_srv_stop = 0;
                if (req.photo_ref[0]) {
                    snprintf(g_daemon.req_photo_ref, sizeof(g_daemon.req_photo_ref), "%.255s", req.photo_ref);
                }
            }
        } else if (req.cmd == X2D_MTA_CMD_SEND) {
            /* Single-shot: ignore if already transferring */
            if (!busy) {
                uint8_t p = (req.proto == X2D_SHARE_PROTO_AIRDROP) ? X2D_SHARE_PROTO_AIRDROP
                          : (req.proto == X2D_SHARE_PROTO_MTA) ? X2D_SHARE_PROTO_MTA
                          : (g_daemon.want_proto != X2D_SHARE_PROTO_NONE ? g_daemon.want_proto : X2D_SHARE_PROTO_MTA);
                g_daemon.active_session = 1;
                g_daemon.want_scan = 1;
                g_daemon.want_proto = p;
                g_daemon.req_proto = p;
                g_daemon.stop_requested = 0;
                g_daemon.last_heartbeat_ms = now;
                memcpy(g_daemon.req_bda, req.target_bda, 6);
                if (req.photo_ref[0]) {
                    snprintf(g_daemon.req_photo_ref, sizeof(g_daemon.req_photo_ref), "%.255s", req.photo_ref);
                }
                g_daemon.req_prefer_raw = (req.flags & X2D_MTA_SEND_PREFER_RAW) ? 1 : 0;
                g_daemon.send_pending = 1;
            }
        } else if (req.cmd == X2D_MTA_CMD_STOP) {
            g_daemon.want_scan = 0;
            g_daemon.send_pending = 0;
            g_daemon.restore_ap_on_stop = (req.flags & X2D_MTA_STOP_RESTORE_AP) ? 1 : 0;
            g_daemon.stop_requested = 1;
            g_srv_stop = 1;
        }
        pthread_mutex_unlock(&g_daemon.mu);

        struct X2dMtaIpcResp resp;
        daemon_fill_resp(&g_daemon, req.seq, &resp);
        (void)sendto(sock, &resp, sizeof(resp), 0, (struct sockaddr *)&peer_sa, peer_len);
    }

    g_srv_stop = 1;
    pthread_join(wth, NULL);
    close(sock);
    return 0;
}

static int run_ipc_cli(int argc, char **argv) {
    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) { perror("socket"); return 1; }
    struct sockaddr_in sa;
    memset(&sa, 0, sizeof(sa));
    sa.sin_family = AF_INET;
    sa.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    sa.sin_port = htons(X2D_MTA_IPC_PORT);

    struct X2dMtaIpcReq req;
    struct X2dMtaIpcResp resp;
    uint32_t seq = 1u;

    uint8_t proto = X2D_SHARE_PROTO_MTA;
    int prefer_raw = 0;
    for (int a = 2; a < argc; ++a) {
        if (strcmp(argv[a], "--airdrop") == 0) proto = X2D_SHARE_PROTO_AIRDROP;
        else if (strcmp(argv[a], "--raw") == 0) prefer_raw = 1;
    }

    if (strcmp(argv[1], "ipc-scan") == 0) {
        int sec = 5;
        if (argc >= 3 && argv[2][0] != '-') sec = atoi(argv[2]);
        if (sec < 1) sec = 1;
        if (sec > 20) sec = 20;
        memset(&req, 0, sizeof(req));
        req.magic = X2D_MTA_IPC_MAGIC;
        req.seq = seq++;
        req.cmd = X2D_MTA_CMD_START_SCAN;
        req.proto = proto;
        (void)sendto(sock, &req, sizeof(req), 0, (struct sockaddr *)&sa, sizeof(sa));
        struct pollfd pfd = { .fd = sock, .events = POLLIN };
        if (poll(&pfd, 1, 1000) > 0) (void)recv(sock, &resp, sizeof(resp), 0);

        for (int i = 0; i < sec * 2; ++i) {
            sleep_ms(500);
            memset(&req, 0, sizeof(req));
            req.magic = X2D_MTA_IPC_MAGIC;
            req.seq = seq++;
            req.cmd = X2D_MTA_CMD_STATUS;
            req.proto = proto;
            (void)sendto(sock, &req, sizeof(req), 0, (struct sockaddr *)&sa, sizeof(sa));
            if (poll(&pfd, 1, 1000) > 0 && recv(sock, &resp, sizeof(resp), 0) == (ssize_t)sizeof(resp)) {
                printf("[ipc] t=%dms proto=%u peers=%u wifi=%u st=%u err=%u\n", (i + 1) * 500,
                       (unsigned)resp.active_proto, (unsigned)resp.peer_count,
                       (unsigned)resp.wifi_ready, (unsigned)resp.transfer_state, (unsigned)resp.last_err);
                for (unsigned k = 0; k < resp.peer_count; ++k) {
                    const struct X2dMtaIpcPeer *p = &resp.peers[k];
                    printf("  #%u %02X:%02X:%02X:%02X:%02X:%02X kind=%u id=%u rssi=%d name=\"%s\"\n",
                           k, p->bd_addr[0], p->bd_addr[1], p->bd_addr[2],
                           p->bd_addr[3], p->bd_addr[4], p->bd_addr[5],
                           (unsigned)p->device_kind, (unsigned)p->sender_id, (int)p->rssi, p->name);
                }
                fflush(stdout);
            }
        }
        memset(&req, 0, sizeof(req));
        req.magic = X2D_MTA_IPC_MAGIC;
        req.seq = seq++;
        req.cmd = X2D_MTA_CMD_STOP;
        req.flags = X2D_MTA_STOP_RESTORE_AP;
        (void)sendto(sock, &req, sizeof(req), 0, (struct sockaddr *)&sa, sizeof(sa));
        if (poll(&pfd, 1, 1000) > 0) (void)recv(sock, &resp, sizeof(resp), 0);
        close(sock);
        return 0;
    }

    if (strcmp(argv[1], "ipc-send") == 0 && argc >= 3) {
        uint8_t bda[6];
        if (parse_bd_addr(argv[2], bda) != 0) {
            fprintf(stderr, "Bad BDA: %s\n", argv[2]);
            close(sock);
            return 1;
        }
        const char *ref = (argc >= 4 && argv[3][0] != '-') ? argv[3] : "";
        memset(&req, 0, sizeof(req));
        req.magic = X2D_MTA_IPC_MAGIC;
        req.seq = seq++;
        req.cmd = X2D_MTA_CMD_SEND;
        req.proto = proto;
        if (prefer_raw) req.flags = X2D_MTA_SEND_PREFER_RAW;
        memcpy(req.target_bda, bda, 6);
        snprintf(req.photo_ref, sizeof(req.photo_ref), "%s", ref);
        (void)sendto(sock, &req, sizeof(req), 0, (struct sockaddr *)&sa, sizeof(sa));
        struct pollfd pfd = { .fd = sock, .events = POLLIN };
        if (poll(&pfd, 1, 1000) > 0) (void)recv(sock, &resp, sizeof(resp), 0);

        for (int i = 0; i < 120; ++i) {
            sleep_ms(500);
            memset(&req, 0, sizeof(req));
            req.magic = X2D_MTA_IPC_MAGIC;
            req.seq = seq++;
            req.cmd = X2D_MTA_CMD_STATUS;
            req.proto = proto;
            (void)sendto(sock, &req, sizeof(req), 0, (struct sockaddr *)&sa, sizeof(sa));
            if (poll(&pfd, 1, 1000) > 0 && recv(sock, &resp, sizeof(resp), 0) == (ssize_t)sizeof(resp)) {
                printf("[ipc-send] proto=%u st=%u pct=%u err=%u file=\"%s\"\n",
                       (unsigned)resp.active_proto, (unsigned)resp.transfer_state,
                       (unsigned)resp.progress_pct, (unsigned)resp.last_err, resp.resolved_name);
                fflush(stdout);
                if (resp.transfer_state == X2D_MTA_ST_DONE ||
                    resp.transfer_state == X2D_MTA_ST_ERROR) {
                    break;
                }
            }
        }
        memset(&req, 0, sizeof(req));
        req.magic = X2D_MTA_IPC_MAGIC;
        req.seq = seq++;
        req.cmd = X2D_MTA_CMD_STOP;
        req.flags = X2D_MTA_STOP_RESTORE_AP;
        (void)sendto(sock, &req, sizeof(req), 0, (struct sockaddr *)&sa, sizeof(sa));
        if (poll(&pfd, 1, 1000) > 0) (void)recv(sock, &resp, sizeof(resp), 0);
        close(sock);
        return (resp.transfer_state == X2D_MTA_ST_DONE) ? 0 : 1;
    }

    close(sock);
    return 1;
}

int main(int argc, char **argv) {
    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    signal(SIGPIPE, SIG_IGN);

    if (argc >= 2 && strcmp(argv[1], "daemon") == 0) {
        return run_daemon();
    }
    if (argc >= 2 && (strcmp(argv[1], "ipc-scan") == 0 || strcmp(argv[1], "ipc-send") == 0)) {
        return run_ipc_cli(argc, argv);
    }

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
