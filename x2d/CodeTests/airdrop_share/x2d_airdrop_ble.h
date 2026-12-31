/* X2D 100C (4.2.0): Broadcom BSA UIPC Apple AirDrop BLE Wake Beacon.
 *
 * Calibrated directly against X2D 4.2.0 /system/bin/bsa_server (unstripped):
 *   - Opcode 0x0065: BSA_DM_SET_CONFIG (bsa_sv_dm_hdlr 0x93310 -> bsa_sv_dm_set_config_hdlr 0x92eb8
 *     -> bsa_sv_dm_set_config 0x925dc), confirmation opcode 0x8065 ([u16 status]).
 *   - Verified struct offsets in tBSA_DM_SET_CONFIG (total payload 864 B / 0x360):
 *       +0x000 (u32): config_mask
 *           bit 13 (0x00002000): BLE visibility (BTA_DmSetVisibility)
 *           bit 15 (0x00008000): BLE adv config (BTA_DmBleSetAdvConfig)
 *           bit 16 (0x00010000): BLE adv params (BTA_DmSetBleAdvParams)
 *       +0x208 (u8):  ble_discoverable (0 or 1, used when config_mask bit 13 set)
 *       +0x209 (u8):  ble_connectable  (0 or 1, used when config_mask bit 13 set)
 *       +0x220 (u8):  adv_config.len   (Manufacturer Specific Data length, copied at 0x92b14..0x92b40)
 *       +0x221 (u8):  adv_config.flag  (AD Flags, e.g. 0x06, used when adv_data_mask bit 1 set)
 *       +0x222 (u8[]): adv_config.p_val (Manufacturer Specific Data payload, up to 29 B)
 *       +0x244 (u32): adv_config.adv_data_mask
 *           bit 1 (0x00000002): BTA_BLE_AD_MASK_FLAGS
 *           bit 2 (0x00000004): BTA_BLE_AD_MASK_MANU
 *       +0x28F (u8):  adv_config.is_scan_rsp (0 = adv data, 1 = scan response)
 *       +0x33D (u8):  adv_config.inst_id (0 = legacy default adv instance)
 *       +0x340 (u16): adv_param.adv_int_min (0.625 ms units)
 *       +0x342 (u16): adv_param.adv_int_max (0.625 ms units)
 *       +0x344 (7 B): adv_param.dir_bda (all zeros -> undirected adv)
 *       +0x34F (u8):  adv_param.inst_id (0 = legacy default adv instance)
 *
 * Pure freestanding C11 header (zero BlueZ / D-Bus dependency). */
#ifndef X2D_AIRDROP_BLE_H
#define X2D_AIRDROP_BLE_H

#include <errno.h>
#include <poll.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#define X2D_AIRDROP_BSA_SOCKET_PATH         "/data/misc/bluetooth/bt-daemon-socket"
#define X2D_AIRDROP_BSA_OP_DM_SET_CONFIG    0x0065u
#define X2D_AIRDROP_BSA_CFM_FLAG            0x8000u
#define X2D_AIRDROP_BSA_DM_SET_CONFIG_LEN   0x360u  /* 864 bytes */

/* config_mask bits verified at bsa_sv_dm_set_config (0x925dc..0x928b0) */
#define X2D_BSA_DM_MASK_BLE_VISIBILITY      (1u << 13)
#define X2D_BSA_DM_MASK_BLE_ADV_CONFIG      (1u << 15)
#define X2D_BSA_DM_MASK_BLE_ADV_PARAM       (1u << 16)
#define X2D_BSA_DM_MASK_BLE_LOCAL_PRIVACY   (1u << 17)

/* adv_data_mask bits verified at bsa_sv_dm_set_config (0x928f4..0x92b44) */
#define X2D_BSA_BLE_AD_MASK_FLAGS           (1u << 1)
#define X2D_BSA_BLE_AD_MASK_MANU            (1u << 2)

/* Apple Continuity Manufacturer Specific Data (Company ID 0x004C LE):
 *   AirDrop Wake Beacon (Type 0x05, Len 0x12 = 18 B):
 *     [0x4C, 0x00]                       Apple Company ID (little-endian)
 *     [0x05, 0x12]                       Type = AirDrop (0x05), Length = 18
 *     [0x00 * 8]                         Zero padding
 *     [0x01]                             Version / Subtype = 1
 *     [h0, h1, h2, h3, h4, h5, h6, h7]   4 x 2-byte truncated SHA-256 identity hashes (0 for Everyone)
 *     [0x00]                             Trailing zero
 * Total Manufacturer Specific Data length = 22 bytes (fits in 31-byte legacy BLE ADV packet with 3-byte Flags). */
#define X2D_APPLE_AIRDROP_MANU_LEN 22u

static inline size_t x2d_airdrop_build_apple_wake_manu(uint8_t out[X2D_APPLE_AIRDROP_MANU_LEN],
                                                       const uint8_t contact_hashes[8]) {
    memset(out, 0, X2D_APPLE_AIRDROP_MANU_LEN);
    out[0] = 0x4Cu; /* Apple Inc. Company ID LSB */
    out[1] = 0x00u; /* Apple Inc. Company ID MSB */
    out[2] = 0x05u; /* Apple Continuity Type: AirDrop */
    out[3] = 0x12u; /* Payload length: 18 bytes */
    /* out[4..11] = 8 bytes zero */
    out[12] = 0x01u; /* AirDrop version 1 */
    if (contact_hashes) {
        memcpy(out + 13, contact_hashes, 8);
    } else {
        /* Non-zero placeholder hashes required by iOS 18+/iPadOS 26 sharingd */
        static const uint8_t default_hashes[8] = { 0xA1u, 0xB2u, 0xC3u, 0xD4u, 0xE5u, 0xF6u, 0x17u, 0x28u };
        memcpy(out + 13, default_hashes, 8);
    }
    /* out[21] = 0x00 */
    return X2D_APPLE_AIRDROP_MANU_LEN;
}

/* Optional Apple NearbyInfo / AWDL wake beacon (Type 0x10, Len 0x05) used alongside AirDrop
 * on newer iOS 17+/18+ & macOS 15+ devices. Total = 9 bytes. */
#define X2D_APPLE_NEARBY_MANU_LEN 9u

static inline size_t x2d_airdrop_build_apple_nearby_manu(uint8_t out[X2D_APPLE_NEARBY_MANU_LEN]) {
    out[0] = 0x4Cu;
    out[1] = 0x00u;
    out[2] = 0x10u; /* Apple Continuity Type: Nearby Info */
    out[3] = 0x05u; /* Payload length: 5 bytes */
    out[4] = 0x01u; /* Activity level / status */
    out[5] = 0x18u; /* Data flags (Wi-Fi on, AirDrop capable) */
    out[6] = 0x00u;
    out[7] = 0x00u;
    out[8] = 0x00u;
    return X2D_APPLE_NEARBY_MANU_LEN;
}

static inline void x2d_ad_put16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static inline void x2d_ad_put32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

/* Build a BSA_DM_SET_CONFIG (0x0065) payload to configure & enable BLE advertising
 * with Manufacturer Specific Data (e.g., Apple AirDrop wake beacon). */
static inline int x2d_airdrop_bsa_build_adv_start(
    uint8_t out[X2D_AIRDROP_BSA_DM_SET_CONFIG_LEN],
    const uint8_t *manu_data, size_t manu_len,
    uint16_t adv_int_min_units, uint16_t adv_int_max_units) {
    if (!out || !manu_data || manu_len == 0u || manu_len > 27u) return -1;
    memset(out, 0, X2D_AIRDROP_BSA_DM_SET_CONFIG_LEN);

    uint32_t cfg_mask = X2D_BSA_DM_MASK_BLE_VISIBILITY |
                        X2D_BSA_DM_MASK_BLE_ADV_CONFIG |
                        X2D_BSA_DM_MASK_BLE_ADV_PARAM |
                        X2D_BSA_DM_MASK_BLE_LOCAL_PRIVACY;
    x2d_ad_put32(out + 0x000, cfg_mask);
    out[0x004] = 1u; /* enable = TRUE (0 calls BTA_DisableBluetooth!) */

    /* BLE visibility: discoverable=1, connectable=0 (non-connectable wake beacon) */
    out[0x208] = 1u;
    out[0x209] = 0u;
    out[0x20A] = 1u; /* local_privacy = 1 (Random BLE address for Apple Continuity) */

    /* BLE adv config at +0x220 */
    out[0x220] = (uint8_t)manu_len;
    out[0x221] = 0x06u; /* LE General Discoverable | BR/EDR Not Supported */
    memcpy(out + 0x222, manu_data, manu_len);
    x2d_ad_put32(out + 0x244, X2D_BSA_BLE_AD_MASK_FLAGS | X2D_BSA_BLE_AD_MASK_MANU);
    out[0x28F] = 0u; /* is_scan_rsp = 0 (advertising data) */
    out[0x33D] = 0u; /* inst_id = 0 (legacy default adv) */

    /* BLE adv params at +0x340 (default ~30ms..60ms for snappy wake) */
    uint16_t imin = adv_int_min_units ? adv_int_min_units : 0x0030u;
    uint16_t imax = adv_int_max_units ? adv_int_max_units : 0x0060u;
    x2d_ad_put16(out + 0x340, imin);
    x2d_ad_put16(out + 0x342, imax);
    /* +0x344..+0x34A zeroed -> undirected advertising */
    out[0x34F] = 0u; /* inst_id = 0 */
    return 0;
}

/* Build a BSA_DM_SET_CONFIG (0x0065) payload to stop BLE advertising cleanly. */
static inline void x2d_airdrop_bsa_build_adv_stop(uint8_t out[X2D_AIRDROP_BSA_DM_SET_CONFIG_LEN]) {
    memset(out, 0, X2D_AIRDROP_BSA_DM_SET_CONFIG_LEN);
    x2d_ad_put32(out + 0x000, X2D_BSA_DM_MASK_BLE_VISIBILITY);
    out[0x004] = 1u; /* enable = TRUE (keep BT stack enabled!) */
    out[0x208] = 0u; /* ble_discoverable = 0 */
    out[0x209] = 0u; /* ble_connectable = 0 */
    out[0x33D] = 0u;
}

/* Connect to X2D bsa_server Unix socket and send a single BSA UIPC request,
 * waiting up to timeout_ms for its synchronous confirmation (msg_id | 0x8000).
 * Returns 0 on BSA_SUCCESS, >0 for BSA error status, or <0 on socket/I/O error. */
static inline int x2d_airdrop_bsa_rpc(const char *sock_path, uint16_t msg_id,
                                      const uint8_t *payload, uint16_t payload_len,
                                      int timeout_ms) {
    if (!sock_path) sock_path = X2D_AIRDROP_BSA_SOCKET_PATH;
    int fd = socket(AF_UNIX, SOCK_STREAM, 0);
    if (fd < 0) return -1;

    struct sockaddr_un sun;
    memset(&sun, 0, sizeof(sun));
    sun.sun_family = AF_UNIX;
    snprintf(sun.sun_path, sizeof(sun.sun_path), "%s", sock_path);
    if (connect(fd, (struct sockaddr *)&sun, sizeof(sun)) < 0) {
        close(fd);
        return -2;
    }

    uint8_t frame[4u + X2D_AIRDROP_BSA_DM_SET_CONFIG_LEN];
    if (payload_len > X2D_AIRDROP_BSA_DM_SET_CONFIG_LEN) {
        close(fd);
        return -3;
    }
    uint16_t wire_len = (uint16_t)(payload_len + 2u);
    x2d_ad_put16(frame + 0, wire_len);
    x2d_ad_put16(frame + 2, msg_id);
    if (payload && payload_len > 0u) memcpy(frame + 4, payload, payload_len);

    size_t total = (size_t)payload_len + 4u;
    size_t sent = 0;
    while (sent < total) {
        ssize_t w = send(fd, frame + sent, total - sent, MSG_NOSIGNAL);
        if (w <= 0) {
            close(fd);
            return -4;
        }
        sent += (size_t)w;
    }

    uint16_t want_cfm = (uint16_t)(msg_id | X2D_AIRDROP_BSA_CFM_FLAG);
    uint8_t rx[512];
    size_t rx_len = 0;
    int ret = -5;

    for (int iter = 0; iter < 16; ++iter) {
        struct pollfd pfd;
        pfd.fd = fd;
        pfd.events = POLLIN;
        pfd.revents = 0;
        int pr = poll(&pfd, 1, timeout_ms > 0 ? timeout_ms : 2000);
        if (pr <= 0) break;
        ssize_t r = recv(fd, rx + rx_len, sizeof(rx) - rx_len, 0);
        if (r <= 0) break;
        rx_len += (size_t)r;

        while (rx_len >= 4u) {
            uint16_t wlen = (uint16_t)rx[0] | ((uint16_t)rx[1] << 8);
            if (wlen < 2u || (size_t)wlen + 2u > sizeof(rx)) {
                ret = -6;
                goto out;
            }
            size_t flen = (size_t)wlen + 2u;
            if (rx_len < flen) break;
            uint16_t rx_id = (uint16_t)rx[2] | ((uint16_t)rx[3] << 8);
            if (rx_id == want_cfm) {
                uint16_t status = (wlen >= 4u) ? (uint16_t)((uint16_t)rx[4] | ((uint16_t)rx[5] << 8)) : 0u;
                ret = (int)status;
                goto out;
            }
            memmove(rx, rx + flen, rx_len - flen);
            rx_len -= flen;
        }
    }

out:
    close(fd);
    return ret;
}

static inline int x2d_airdrop_ble_start_wake(const char *sock_path, int use_nearby) {
    uint8_t manu[X2D_APPLE_AIRDROP_MANU_LEN];
    size_t mlen = use_nearby
        ? x2d_airdrop_build_apple_nearby_manu(manu)
        : x2d_airdrop_build_apple_wake_manu(manu, NULL);
    uint8_t cfg[X2D_AIRDROP_BSA_DM_SET_CONFIG_LEN];
    if (x2d_airdrop_bsa_build_adv_start(cfg, manu, mlen, 0x0030u, 0x0060u) != 0) return -1;
    return x2d_airdrop_bsa_rpc(sock_path, X2D_AIRDROP_BSA_OP_DM_SET_CONFIG,
                               cfg, X2D_AIRDROP_BSA_DM_SET_CONFIG_LEN, 2000);
}

static inline int x2d_airdrop_ble_stop_wake(const char *sock_path) {
    uint8_t cfg[X2D_AIRDROP_BSA_DM_SET_CONFIG_LEN];
    x2d_airdrop_bsa_build_adv_stop(cfg);
    return x2d_airdrop_bsa_rpc(sock_path, X2D_AIRDROP_BSA_OP_DM_SET_CONFIG,
                               cfg, X2D_AIRDROP_BSA_DM_SET_CONFIG_LEN, 2000);
}

#endif /* X2D_AIRDROP_BLE_H */
