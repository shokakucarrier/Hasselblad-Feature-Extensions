/* X2D 100C: Unified Loopback UDP IPC contract between camera-gui (libx2d_native_menu.so)
 * and x2d-mta share daemon (u:r:shell:s0), supporting both MTA (互传联盟) and Apple AirDrop.
 *
 * Pure freestanding C11 header (zero external deps, fixed-size wire structs). */
#ifndef X2D_MTA_IPC_H
#define X2D_MTA_IPC_H

#include <stdint.h>

#define X2D_MTA_IPC_PORT        48443u
#define X2D_MTA_IPC_MAGIC       0x4D544133u /* "MTA3" (unified MTA + AirDrop) */
#define X2D_MTA_IPC_MAX_PEERS   12u

enum X2dShareProto {
    X2D_SHARE_PROTO_NONE    = 0u,
    X2D_SHARE_PROTO_MTA     = 1u,
    X2D_SHARE_PROTO_AIRDROP = 2u
};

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

enum X2dShareErr {
    X2D_SHARE_ERR_NONE           = 0u,
    X2D_SHARE_ERR_NO_PHOTO       = 1u,
    X2D_SHARE_ERR_WIFI_NOT_READY = 2u,
    X2D_SHARE_ERR_RADIO_SWITCH   = 3u,
    X2D_SHARE_ERR_INTERNAL       = 4u,
    X2D_SHARE_ERR_HANDSHAKE      = 5u,
    X2D_SHARE_ERR_TRANSFER       = 6u,
    X2D_SHARE_ERR_NO_RAW         = 7u,
    X2D_SHARE_ERR_REJECTED       = 8u
};

enum X2dMtaDeviceKind {
    X2D_MTA_DEV_PHONE  = 0u,
    X2D_MTA_DEV_TABLET = 1u,
    X2D_MTA_DEV_LAPTOP = 2u
};

struct X2dMtaIpcPeer {
    uint8_t  bd_addr[6];    /* BLE BDA for MTA; AWDL MAC for AirDrop */
    uint8_t  brand_id;      /* MTA brand ID (0 for AirDrop) */
    uint8_t  device_kind;   /* enum X2dMtaDeviceKind */
    int8_t   rssi;
    uint8_t  supports_5ghz;
    uint16_t sender_id;     /* MTA sender_id or AirDrop TCP port */
    char     name[48];
};

struct X2dMtaIpcReq {
    uint32_t magic;
    uint32_t seq;
    uint32_t cmd;
    uint32_t flags;
    uint8_t  target_bda[6];
    uint8_t  proto;         /* enum X2dShareProto */
    uint8_t  reserved;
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
    uint8_t  last_err;      /* enum X2dShareErr */
    uint8_t  active_proto;  /* enum X2dShareProto currently active in daemon */
    uint8_t  pad[3];
    struct X2dMtaIpcPeer peers[X2D_MTA_IPC_MAX_PEERS];
    char     resolved_name[64];
};

#endif
