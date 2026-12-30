/* X2D 100C: Loopback UDP IPC contract between camera-gui (libx2d_native_menu.so)
 * and x2d-mta daemon (u:r:shell:s0).
 *
 * Pure freestanding C11 header (zero external deps, fixed-size wire structs). */
#ifndef X2D_MTA_IPC_H
#define X2D_MTA_IPC_H

#include <stdint.h>

#define X2D_MTA_IPC_PORT        48443u
#define X2D_MTA_IPC_MAGIC       0x4D544132u /* "MTA2" */
#define X2D_MTA_IPC_MAX_PEERS   6u

enum X2dMtaIpcCmd {
    X2D_MTA_CMD_STATUS     = 0u,
    X2D_MTA_CMD_START_SCAN = 1u,
    X2D_MTA_CMD_SEND       = 2u,
    X2D_MTA_CMD_STOP       = 3u
};

/* Flags for X2D_MTA_CMD_STOP / X2D_MTA_CMD_SEND */
#define X2D_MTA_STOP_RESTORE_AP (1u << 0)
#define X2D_MTA_SEND_PREFER_RAW (1u << 1)

enum X2dMtaTransferState {
    X2D_MTA_ST_IDLE           = 0u,
    X2D_MTA_ST_PREPARING      = 1u,
    X2D_MTA_ST_CONNECTING     = 2u,
    X2D_MTA_ST_WAITING_ACCEPT = 3u,
    X2D_MTA_ST_TRANSFERRING   = 4u,
    X2D_MTA_ST_DONE           = 5u,
    X2D_MTA_ST_ERROR          = 6u
};

enum X2dMtaDeviceKind {
    X2D_MTA_DEV_PHONE  = 0u,
    X2D_MTA_DEV_TABLET = 1u,
    X2D_MTA_DEV_LAPTOP = 2u
};

struct X2dMtaIpcPeer {
    uint8_t  bd_addr[6];
    uint8_t  brand_id;
    uint8_t  device_kind;
    int8_t   rssi;
    uint8_t  supports_5ghz;
    uint16_t sender_id;
    char     name[48];
};

struct X2dMtaIpcReq {
    uint32_t magic;
    uint32_t seq;
    uint32_t cmd;
    uint32_t flags;
    uint8_t  target_bda[6];
    uint8_t  reserved[2];
    char     photo_ref[256];
};

struct X2dMtaIpcResp {
    uint32_t magic;
    uint32_t seq;
    uint8_t  scanning;
    uint8_t  transfer_state;
    uint8_t  progress_pct;
    uint8_t  peer_count;
    uint8_t  active_bda[6];
    uint8_t  wifi_ready;
    uint8_t  last_err;
    struct X2dMtaIpcPeer peers[X2D_MTA_IPC_MAX_PEERS];
    char     resolved_name[64];
};

#endif
