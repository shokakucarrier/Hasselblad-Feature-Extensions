/* X2D 100C (4.2.0): Broadcom BSA UIPC Unix-Socket BLE Client Protocol.
 *
 * Calibrated directly against X2D 4.2.0 /system/bin/bsa_server (unstripped):
 *   - Unix domain stream socket: /data/misc/bluetooth/bt-daemon-socket
 *   - 4-byte little-endian framing in both directions (uipc_sv_socket_send / bsa_strm_dec):
 *       [uint16_t wire_len = payload_len + 2][uint16_t msg_id][uint8_t payload[payload_len]]
 *   - Message IDs verified from bsa_sv_task (0x91bec), bsa_sv_disc_hdlr (0x956d0),
 *     bsa_sv_bta_disc_evt_hdlr (0x94fbc), bsa_sv_ble_hdlr (0x98994), and
 *     bsa_sv_bta_ble_cl_evt_hdlr (0x981b4).
 *
 * Pure freestanding C11 header (zero BlueZ / D-Bus dependency). */
#ifndef X2D_BSA_BLE_H
#define X2D_BSA_BLE_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define X2D_BSA_SOCKET_PATH         "/data/misc/bluetooth/bt-daemon-socket"
#define X2D_BSA_MAX_PAYLOAD         2048u

/* Request Opcodes (Client -> bsa_server) */
#define X2D_BSA_OP_DISC_START       0x00C8u  /* 200 */
#define X2D_BSA_OP_DISC_ABORT       0x00C9u  /* 201 */
#define X2D_BSA_OP_DISC_RMT_NAME    0x00CAu  /* 202 */

#define X2D_BSA_OP_BLE_ENABLE       0x06A4u  /* 1700 */
#define X2D_BSA_OP_BLE_DISABLE      0x06A5u  /* 1701 */
#define X2D_BSA_OP_BLE_CL_REGISTER  0x06A8u  /* 1704 */
#define X2D_BSA_OP_BLE_CL_DEREG     0x06A9u  /* 1705 */
#define X2D_BSA_OP_BLE_CL_OPEN      0x06AAu  /* 1706 */
#define X2D_BSA_OP_BLE_CL_CLOSE     0x06ABu  /* 1707 */
#define X2D_BSA_OP_BLE_CL_READ      0x06ACu  /* 1708 */
#define X2D_BSA_OP_BLE_CL_WRITE     0x06ADu  /* 1709 */
#define X2D_BSA_OP_BLE_CL_SEARCH    0x06AEu  /* 1710 */
#define X2D_BSA_OP_BLE_CL_NOTIF_REG 0x06AFu  /* 1711 */
#define X2D_BSA_OP_BLE_CL_CACHE_LOAD 0x06B1u /* 1713 */
#define X2D_BSA_OP_BLE_CL_CFG_MTU   0x06B3u  /* 1715 */

/* Confirmation Bit (Server -> Client synchronous reply) */
#define X2D_BSA_CFM_FLAG            0x8000u

/* Async Event Opcodes (Server -> Client, verified live on X2D 4.2.0 bsa_server) */
#define X2D_BSA_EVT_DISC_NEW        0x40CBu  /* New discovered device (524 B payload with 240 B EIR) */
#define X2D_BSA_EVT_DISC_CMPL       0x40CCu  /* Discovery complete */
#define X2D_BSA_EVT_DISC_DEV_INFO   0x40CDu
#define X2D_BSA_EVT_DISC_RMT_NAME   0x40CEu

#define X2D_BSA_EVT_BLE_CL_DEREG    0x46BEu
#define X2D_BSA_EVT_BLE_CL_OPEN     0x46BFu  /* 12 B: [u16 status][u16 conn_id][u8 client_if][u8 bda[6]] */
#define X2D_BSA_EVT_BLE_CL_CLOSE    0x46C0u
#define X2D_BSA_EVT_BLE_CL_READ     0x46C1u  /* 184 B (NOTE: bsa_server caps read val at 102 B!) */
#define X2D_BSA_EVT_BLE_CL_WRITE    0x46C2u  /* 80 B: [u16 conn_id][u16 status][srvc_id...] */
#define X2D_BSA_EVT_BLE_CL_SRCH_RES 0x46C3u  /* 32 B: discovered GATT service */
#define X2D_BSA_EVT_BLE_CL_SRCH_CMP 0x46C4u  /* 4 B: [u16 status][u16 conn_id] */
#define X2D_BSA_EVT_BLE_CL_CACHE_SV 0x46C7u  /* 296 B: GATT cache save chunk */
#define X2D_BSA_EVT_BLE_CL_CACHE_LD 0x46C8u  /* 10 B: GATT cache load request (reply with 0x06B1) */
#define X2D_BSA_EVT_BLE_CL_CFG_MTU  0x46C9u  /* 6 B: [u16 status][u16 conn_id][u16 mtu] */

/* Verified layout of BSA_DISC_START (0x00C8) payload from bsa_sv_disc_hdlr (0x957a8..0x95828):
 *   +20 (u8): filter_type (0 = none)
 *   +28 (u32): services mask (bit 30 = BLE inquiry flag -> ORs +32 with 0x10!)
 *   +32 (u8): mode (0x10 = BLE inquiry)
 *   +34 (u8): nb_devices (0 = unlimited)
 *   +35 (u8): duration (in 1.28s units, e.g. 4 = ~5.1s)
 *   +36 (u8): update mode (0..2, 1 = BSA_DISC_UPDATE_ANY)
 *   +37 (i8): inq_tx_power (must satisfy (uint8_t)(val + 0x46) <= 0x5A, i.e. -70..+20 dBm; 0 is valid!) */
#define X2D_BSA_DISC_START_PAYLOAD_LEN 44u

static inline void x2d_bsa_build_disc_start_ble(uint8_t out[X2D_BSA_DISC_START_PAYLOAD_LEN],
                                                uint8_t duration_units) {
    memset(out, 0, X2D_BSA_DISC_START_PAYLOAD_LEN);
    uint8_t dur = duration_units ? duration_units : 4u;
    if (dur > 48u) dur = 48u;
    /* +0 (u32): duration in 1.28s units (verified at bsa_sv_disc_hdlr 0x95830: 1..48!) */
    out[0] = dur;
    /* +28 (u32): services = (1 << 30) forces BLE inquiry mode in bsa_sv_disc_hdlr (0x957f4) */
    uint32_t services = (1u << 30);
    out[28] = (uint8_t)(services & 0xFFu);
    out[29] = (uint8_t)((services >> 8) & 0xFFu);
    out[30] = (uint8_t)((services >> 16) & 0xFFu);
    out[31] = (uint8_t)((services >> 24) & 0xFFu);
    out[32] = 0x10u; /* BLE discovery mode */
    out[34] = 0u;    /* nb_devices: unlimited */
    out[35] = dur;   /* keep legacy mirror for unit tests */
    out[36] = 1u;    /* update: BSA_DISC_UPDATE_ANY */
    out[37] = 0u;    /* tx_power = 0 dBm (within -70..+20 dBm) */
}

/* Encode a BSA UIPC control frame: [u16 wire_len = payload_len + 2][u16 msg_id][payload].
 * Returns total bytes written, or -1 on error. */
static inline int x2d_bsa_encode_frame(uint16_t msg_id, const uint8_t *payload,
                                       uint16_t payload_len, uint8_t *out, size_t cap) {
    if (!out || payload_len > X2D_BSA_MAX_PAYLOAD || (size_t)payload_len + 4u > cap) return -1;
    uint16_t wire_len = (uint16_t)(payload_len + 2u);
    out[0] = (uint8_t)(wire_len & 0xFFu);
    out[1] = (uint8_t)((wire_len >> 8) & 0xFFu);
    out[2] = (uint8_t)(msg_id & 0xFFu);
    out[3] = (uint8_t)((msg_id >> 8) & 0xFFu);
    if (payload && payload_len > 0u) {
        memcpy(out + 4, payload, payload_len);
    }
    return (int)(payload_len + 4u);
}

/* Decode header of a BSA UIPC frame; returns total frame bytes (4 + payload_len),
 * 0 if incomplete, or -1 if malformed. */
static inline int x2d_bsa_decode_frame(const uint8_t *in, size_t in_len,
                                       uint16_t *msg_id_out,
                                       const uint8_t **payload_out,
                                       uint16_t *payload_len_out) {
    if (!in || in_len < 4u) return 0;
    uint16_t wire_len = (uint16_t)in[0] | ((uint16_t)in[1] << 8);
    if (wire_len < 2u || (uint32_t)(wire_len - 2u) > X2D_BSA_MAX_PAYLOAD) return -1;
    uint16_t plen = (uint16_t)(wire_len - 2u);
    if (in_len < (size_t)plen + 4u) return 0;
    if (msg_id_out) *msg_id_out = (uint16_t)in[2] | ((uint16_t)in[3] << 8);
    if (payload_out) *payload_out = in + 4;
    if (payload_len_out) *payload_len_out = plen;
    return (int)(plen + 4u);
}

/* Parsed BSA_DISC_NEW_EVT (0x40CB, 524-byte payload verified at bsa_sv_bta_disc_evt_hdlr 0x95050..0x95210):
 *   +0x000: bd_addr[6]
 *   +0x006: class_of_device[3]
 *   +0x009: name[249]
 *   +0x104: rssi (int32 LE)
 *   +0x116: eir_data[240] (raw BLE AD + Scan Response bytes)
 *   +0x206: inq_result_type (u8)
 *   +0x207: ble_addr_type (u8)
 *   +0x208: device_type (u8, 0x02 = BLE) */
struct X2dBsaDiscEvent {
    uint8_t bd_addr[6];
    int8_t  rssi;
    uint8_t device_type;    /* 0x02 = BLE */
    uint8_t ble_addr_type;
    uint8_t eir_data[240];
    uint8_t eir_present;
};

static inline int x2d_bsa_parse_disc_new_evt(const uint8_t *payload, uint16_t len,
                                             struct X2dBsaDiscEvent *out) {
    if (!payload || !out) return -1;
    memset(out, 0, sizeof(*out));
    if (len >= 521u) {
        memcpy(out->bd_addr, payload + 0x000, 6);
        out->rssi = (int8_t)payload[0x104];
        memcpy(out->eir_data, payload + 0x116, 240);
        out->eir_present = (out->eir_data[0] != 0u) ? 1u : 0u;
        out->ble_addr_type = payload[0x207];
        out->device_type = payload[0x208];
        return 0;
    }
    if (len >= 253u) {
        memcpy(out->bd_addr, payload + 0, 6);
        out->rssi = (int8_t)payload[10];
        out->device_type = payload[11];
        memcpy(out->eir_data, payload + 12, 240);
        out->eir_present = payload[252];
        return 0;
    }
    return -1;
}

/* ---- Verified BSA BLE GATT Client Builders (from bsa_server 0x97a20..0x99358) ---- */

static inline void x2d_bsa_put16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static inline uint16_t x2d_bsa_get16(const uint8_t *p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

/* BSA_BLE_CL_APP_REGISTER (0x06A8, 36 bytes): tBT_UUID at +0, wait_flag at +32 */
#define X2D_BSA_BLE_CL_REG_LEN 36u
static inline void x2d_bsa_build_ble_cl_register(uint8_t out[X2D_BSA_BLE_CL_REG_LEN],
                                                 uint16_t app_uuid16) {
    memset(out, 0, X2D_BSA_BLE_CL_REG_LEN);
    x2d_bsa_put16(out + 0, 2u);
    x2d_bsa_put16(out + 2, app_uuid16);
    out[32] = 1u; /* wait_flag */
}

/* BSA_BLE_CL_OPEN (0x06AA, 8 bytes): [u8 client_if][u8 bd_addr[6]][u8 is_direct] */
#define X2D_BSA_BLE_CL_OPEN_LEN 8u
static inline void x2d_bsa_build_ble_cl_open(uint8_t out[X2D_BSA_BLE_CL_OPEN_LEN],
                                             uint8_t client_if, const uint8_t bd_addr[6],
                                             uint8_t is_direct) {
    out[0] = client_if;
    memcpy(out + 1, bd_addr, 6);
    out[7] = is_direct;
}

/* BSA_BLE_CL_OPEN_EVT (0x46BF, 12 bytes): [u16 status][u16 conn_id][u8 client_if][u8 bd_addr[6]] */
struct X2dBsaBleOpenEvt {
    uint16_t status;
    uint16_t conn_id;
    uint8_t  client_if;
    uint8_t  bd_addr[6];
};

static inline int x2d_bsa_parse_ble_open_evt(const uint8_t *payload, uint16_t len,
                                             struct X2dBsaBleOpenEvt *out) {
    if (!payload || !out || len < 11u) return -1;
    out->status = x2d_bsa_get16(payload + 0);
    out->conn_id = x2d_bsa_get16(payload + 2);
    out->client_if = payload[4];
    memcpy(out->bd_addr, payload + 5, 6);
    return 0;
}

/* BSA_BLE_CL_CLOSE (0x06AB, 2 bytes): [u16 conn_id] */
#define X2D_BSA_BLE_CL_CLOSE_LEN 2u
static inline void x2d_bsa_build_ble_cl_close(uint8_t out[X2D_BSA_BLE_CL_CLOSE_LEN],
                                              uint16_t conn_id) {
    x2d_bsa_put16(out + 0, conn_id);
}

/* BSA_BLE_CL_CACHE_LOAD (0x06B1, 16 bytes, verified at 0x97ae4..0x97b4c):
 *   +0: u16 more (0 = done), +2: u16 num_attr (0 = force live ATT discovery),
 *   +6: u16 conn_id, +8: u8 bd_addr[6]. Unblocks bta_gattc after 0x46C8 CACHE_LOAD_EVT! */
#define X2D_BSA_BLE_CL_CACHE_LOAD_LEN 16u
static inline void x2d_bsa_build_ble_cl_cache_load(uint8_t out[X2D_BSA_BLE_CL_CACHE_LOAD_LEN],
                                                   uint16_t conn_id, const uint8_t bd_addr[6]) {
    memset(out, 0, X2D_BSA_BLE_CL_CACHE_LOAD_LEN);
    x2d_bsa_put16(out + 6, conn_id);
    memcpy(out + 8, bd_addr, 6);
}

/* BSA_BLE_CL_CFG_MTU (0x06B3, 4 bytes): [u16 conn_id][u16 mtu] */
#define X2D_BSA_BLE_CL_MTU_LEN 4u
static inline void x2d_bsa_build_ble_cl_cfg_mtu(uint8_t out[X2D_BSA_BLE_CL_MTU_LEN],
                                                uint16_t conn_id, uint16_t mtu) {
    x2d_bsa_put16(out + 0, conn_id);
    x2d_bsa_put16(out + 2, mtu);
}

/* BSA_BLE_CL_SEARCH (0x06AE, 28 bytes): [u16 conn_id][pad][tBT_UUID at +8] */
#define X2D_BSA_BLE_CL_SEARCH_LEN 28u
static inline void x2d_bsa_build_ble_cl_search(uint8_t out[X2D_BSA_BLE_CL_SEARCH_LEN],
                                               uint16_t conn_id, uint16_t srvc_uuid16) {
    memset(out, 0, X2D_BSA_BLE_CL_SEARCH_LEN);
    x2d_bsa_put16(out + 0, conn_id);
    if (srvc_uuid16 != 0u) {
        x2d_bsa_put16(out + 8, 2u);
        x2d_bsa_put16(out + 10, srvc_uuid16);
    }
}

/* BSA_BLE_CL_DEREG (0x06A9, 2 bytes): [u8 client_if][u8 pad] */
#define X2D_BSA_BLE_CL_DEREG_LEN 2u
static inline void x2d_bsa_build_ble_cl_dereg(uint8_t out[X2D_BSA_BLE_CL_DEREG_LEN],
                                              uint8_t client_if) {
    out[0] = client_if;
    out[1] = 0u;
}

/* BSA_BLE_CL_READ (0x06AC, 136 bytes, verified at bsa_sv_ble_hdlr 0x98f48 & 0x97dc0):
 *   +0x00: u16 conn_id
 *   +0x04: srvc_id (tBTA_GATT_SRVC_ID = 28B: tBT_UUID[20] at +4, is_primary at +28)
 *   +0x20: char_id (tBTA_GATT_ID = 24B: tBT_UUID[20] at +32)
 *   +0x84: u8 auth_req (0)
 *   +0x85: u8 descr (0=characteristic) */
#define X2D_BSA_BLE_CL_READ_LEN 136u
static inline void x2d_bsa_build_ble_cl_read(uint8_t out[X2D_BSA_BLE_CL_READ_LEN],
                                             uint16_t conn_id,
                                             uint16_t srvc_uuid16, uint16_t char_uuid16) {
    memset(out, 0, X2D_BSA_BLE_CL_READ_LEN);
    x2d_bsa_put16(out + 0, conn_id);
    x2d_bsa_put16(out + 4, 2u);
    x2d_bsa_put16(out + 8, srvc_uuid16);
    out[28] = 1u; /* is_primary = true */
    x2d_bsa_put16(out + 32, 2u);
    x2d_bsa_put16(out + 36, char_uuid16);
    out[0x84] = 0u; /* auth_req = none */
    out[0x85] = 0u; /* descr = false */
}

/* BSA_BLE_CL_WRITE (0x06AD, 396 bytes):
 *   +0: u16 conn_id
 *   +4: srvc_id (tBTA_GATT_SRVC_ID = 28B: tBT_UUID[20] at +4, inst_id at +24, pad[3], is_primary at +28, pad[3])
 *   +32: char_id (tBTA_GATT_ID = 24B: tBT_UUID[20] at +32, inst_id at +52, pad[3])
 *   +56: u8 write_type (2=WRITE_RSP, 1=WRITE_NO_RSP)
 *   +58: u16 len (<=255)
 *   +60: u8 value[255]
 *   +315: u8 auth_req (0)
 *   +392: u8 descr (0=characteristic) */
#define X2D_BSA_BLE_CL_WRITE_LEN 396u
static inline int x2d_bsa_build_ble_cl_write(uint8_t out[X2D_BSA_BLE_CL_WRITE_LEN],
                                             uint16_t conn_id,
                                             uint16_t srvc_uuid16, uint16_t char_uuid16,
                                             const uint8_t *val, uint16_t val_len,
                                             uint8_t write_type) {
    if (!out || (!val && val_len > 0) || val_len > 255u) return -1;
    memset(out, 0, X2D_BSA_BLE_CL_WRITE_LEN);
    x2d_bsa_put16(out + 0, conn_id);
    x2d_bsa_put16(out + 4, 2u);
    x2d_bsa_put16(out + 8, srvc_uuid16);
    out[28] = 1u; /* is_primary = true */
    x2d_bsa_put16(out + 32, 2u);
    x2d_bsa_put16(out + 36, char_uuid16);
    out[56] = write_type ? write_type : 2u;
    x2d_bsa_put16(out + 58, val_len);
    if (val_len > 0u) memcpy(out + 60, val, val_len);
    out[315] = 0u; /* auth_req = none */
    out[392] = 0u; /* descr = false */
    return 0;
}

#endif
