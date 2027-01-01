/*
 * x2d_airdrop_awdl.h — Pure-C11 Apple AWDL (Apple Wireless Direct Link) L2 Engine
 * for Hasselblad X2D 100C (BCM43752A2 patched firmware via EtherType 0x88B5 + AD2X ioctl)
 *
 * Implements:
 *   - BCM43752A2 AD2X ioctl control (GET_TSF_STATS, SET_MONITOR, TX_RAW_80211)
 *   - EtherType 0x88B5 RX frame unpacking (hardware TSF + flags + raw 802.11)
 *   - Apple AWDL Action frame (PSF / MIF) TLV parser & builder (OUI 00:17:F2, type 0x08)
 *   - Apple AWDL Data frame (BSSID 00:25:00:FF:94:73, LLC/SNAP 00:17:F2 08:00, EtherType 0x86DD)
 *     encapsulation & decapsulation for userspace IPv6 transport
 *   - Peer clock synchronization (TSF offset, AW period, channel schedule)
 */
#ifndef X2D_AIRDROP_AWDL_H
#define X2D_AIRDROP_AWDL_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <string.h>

#ifdef __linux__
#include <errno.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <net/if.h>
#endif

#define X2D_AWDL_ETHERTYPE      0x88B5U
#define X2D_AWDL_TX_ETHERTYPE   0x88B6U
#define X2D_AWDL_FLAG_MGMT      1U
#define X2D_AWDL_FLAG_DATA      2U

#define X2D_AD2X_MAGIC          0x58324441U /* "AD2X" */
#define X2D_AD2X_GET_STATS      1U
#define X2D_AD2X_SET_MONITOR    2U
#define X2D_AD2X_TX_RAW_80211   3U
#define X2D_AD2X_TX_RAW_RATE    4U
#define X2D_AD2X_TX_BATCH       5U
#define X2D_AD2X_AMPDU_CTRL     6U

#define X2D_AMPDU_OP_TEARDOWN   0U
#define X2D_AMPDU_OP_SETUP      1U
#define X2D_AMPDU_OP_QUERY      2U

#define X2D_TX88B6_FLAG_AMPDU   0x0001U /* Route B: TX via awdl_peer_scb + TID 0 */
#define X2D_TX88B6_FLAG_MORE    0x0002U /* Batch hint: more frames follow before wlc_send_q */

/* Broadcom D11 wl_ratespec_t v2 values (5 GHz) */
#define X2D_AWDL_RSPEC_6M       0x0001000CU /* Legacy OFDM 6 Mbps 20MHz */
#define X2D_AWDL_RSPEC_12M      0x00010018U /* Legacy OFDM 12 Mbps 20MHz */
#define X2D_AWDL_RSPEC_24M      0x00010030U /* Legacy OFDM 24 Mbps 20MHz */
#define X2D_AWDL_RSPEC_36M      0x00010048U /* Legacy OFDM 36 Mbps 20MHz */
#define X2D_AWDL_RSPEC_54M      0x0001006CU /* Legacy OFDM 54 Mbps 20MHz */
#define X2D_AWDL_RSPEC_HT_MCS7  0x01010007U /* 802.11n HT MCS7 1SS 20MHz 65 Mbps */
#define X2D_AWDL_RSPEC_HT_MCS15 0x0101000FU /* 802.11n HT MCS15 2SS 20MHz 130 Mbps */
#define X2D_AWDL_RSPEC_VHT_MCS7 0x02010017U /* 802.11ac VHT MCS7 1SS 20MHz 65 Mbps */
#define X2D_AWDL_RSPEC_VHT_2S8  0x02010028U /* 802.11ac VHT MCS8 2SS 20MHz 173 Mbps */
#define X2D_AWDL_RSPEC_VHT80_2S3 0x02030023U /* 802.11ac VHT MCS3 2SS 80MHz 234 Mbps */
#define X2D_AWDL_RSPEC_VHT80_2S4 0x02030024U /* 802.11ac VHT MCS4 2SS 80MHz 351 Mbps */
#define X2D_AWDL_RSPEC_VHT80_2S5 0x02030025U /* 802.11ac VHT MCS5 2SS 80MHz 468 Mbps */
#define X2D_AWDL_RSPEC_VHT80_2S6 0x02030026U /* 802.11ac VHT MCS6 2SS 80MHz 526.5 Mbps */
#define X2D_AWDL_RSPEC_VHT80_2S7 0x02030027U /* 802.11ac VHT MCS7 2SS 80MHz 585 Mbps */
#define X2D_AWDL_RSPEC_VHT80_2S8 0x02030028U /* 802.11ac VHT MCS8 2SS 80MHz 702 Mbps */
#define X2D_AWDL_RSPEC_VHT80_2S9 0x02030029U /* 802.11ac VHT MCS9 2SS 80MHz 780 Mbps */
#define X2D_AWDL_RSPEC_VHT80_2S9_SGI 0x02130029U /* 802.11ac VHT MCS9 2SS 80MHz SGI 866.7 Mbps */

#define X2D_AWDL_SUBTYPE_PSF    0x00U
#define X2D_AWDL_SUBTYPE_MIF    0x03U

#define X2D_AWDL_TLV_SVC_REQ    1U
#define X2D_AWDL_TLV_SVC_RESP   2U
#define X2D_AWDL_TLV_CHANSEQ    2U /* legacy alias; real ChanSeq v2 is TLV 18 */
#define X2D_AWDL_TLV_SYNCPARAMS 4U
#define X2D_AWDL_TLV_ELECTION   5U
#define X2D_AWDL_TLV_SVC_PARAMS 6U
#define X2D_AWDL_TLV_HT_CAPS    7U
#define X2D_AWDL_TLV_DATAPATH   12U
#define X2D_AWDL_TLV_ARPA       16U
#define X2D_AWDL_TLV_VHT_CAPS   17U
#define X2D_AWDL_TLV_CHANSEQ2   18U
#define X2D_AWDL_TLV_SYNCTREE   20U
#define X2D_AWDL_TLV_VERSION    21U
#define X2D_AWDL_TLV_ELECTION2  24U

static const uint8_t X2D_AWDL_BSSID[6]     = { 0x00, 0x25, 0x00, 0xFF, 0x94, 0x73 };
static const uint8_t X2D_AWDL_APPLE_OUI[3] = { 0x00, 0x17, 0xF2 };
static const uint8_t X2D_AWDL_BCAST_MAC[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
static const uint8_t X2D_AWDL_MDNS_MAC[6]  = { 0x33, 0x33, 0x00, 0x00, 0x00, 0xFB };
static const uint8_t X2D_AWDL_SNAP_HDR[8]  = { 0xAA, 0xAA, 0x03, 0x00, 0x17, 0xF2, 0x08, 0x00 };

typedef struct {
    uint32_t tsf_low;
    uint32_t tsf_high;
    uint32_t maccontrol;
    uint32_t mode;
    uint16_t rx_total;
    uint16_t rx_awdl;
    int32_t  tx_rc;
} x2d_ad2x_stats_t;

typedef struct {
    uint64_t rx_tsf;
    uint16_t flags;
    uint16_t dot11_len;
    const uint8_t *dot11;
} x2d_awdl_rx_meta_t;

typedef struct {
    uint8_t  mac[6];
    uint8_t  top_master[6];
    uint32_t election_metric;
    uint32_t master_counter;
    uint8_t  version;
    uint8_t  dev_class;
    uint8_t  next_ch;
    uint8_t  master_ch;
    uint16_t aw_period;
    uint16_t ext_len;
    uint16_t aw_remain;
    uint16_t tx_ctr;
    uint16_t next_aw_seq;
    uint32_t last_phy_tx;
    uint64_t last_rx_tsf;
    int64_t  tsf_offset; /* peer_phy_tx - (int64_t)(rx_tsf & 0xFFFFFFFFULL) */
    uint16_t datapath_flags;
    uint8_t  chanseq_slots[16]; /* parsed 16-slot channel numbers */
    uint8_t  chanseq_step;      /* step_count from TLV 18 (typically 3 -> 64 TU/slot) */
    char     hostname[64];
    bool     has_airdrop_svc;
    uint16_t airdrop_port;
    uint32_t airdrop_flags;
    char     airdrop_instance[128];
    bool     valid;
} x2d_awdl_peer_t;

typedef struct {
    uint8_t  self_mac[6];
    char     hostname[64];
    uint8_t  social_ch;       /* 6 or 149 */
    uint16_t dot11_seq;
    uint16_t awdl_data_seq;
    uint16_t aw_tx_ctr;
    uint8_t  profile;         /* 0=default (v4.3/20MHz), 1=modern (v9.3/HT40+VHT80), 2=no-poll-mgmt */
    x2d_awdl_peer_t peer;
} x2d_awdl_ctx_t;

static inline uint16_t x2d_awdl_rd16(const uint8_t *p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static inline uint32_t x2d_awdl_rd32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline void x2d_awdl_wr16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
}

static inline void x2d_awdl_wr32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
    p[2] = (uint8_t)((v >> 16) & 0xFF);
    p[3] = (uint8_t)((v >> 24) & 0xFF);
}

static inline void x2d_awdl_init(x2d_awdl_ctx_t *ctx, const uint8_t self_mac[6], const char *hostname) {
    memset(ctx, 0, sizeof(*ctx));
    memcpy(ctx->self_mac, self_mac, 6);
    if (hostname && hostname[0]) {
        strncpy(ctx->hostname, hostname, sizeof(ctx->hostname) - 1);
    } else {
        strcpy(ctx->hostname, "Hasselblad-X2D");
    }
    ctx->social_ch = 6;
    ctx->profile = 1; /* default: modern HT40/VHT80/v9.3 TLVs for iPadOS 27 / macOS 15 / iOS 16+ */
}

/* Unpack an incoming EtherType 0x88B5 packet from AF_PACKET */
static inline bool x2d_awdl_unpack_eth88b5(const uint8_t *eth, size_t eth_len, x2d_awdl_rx_meta_t *out) {
    if (!eth || eth_len < 26) return false;
    uint16_t et = ((uint16_t)eth[12] << 8) | eth[13];
    if (et != X2D_AWDL_ETHERTYPE) return false;
    uint32_t tsf_lo = x2d_awdl_rd32(eth + 14);
    uint32_t tsf_hi = x2d_awdl_rd32(eth + 18);
    uint16_t flags  = x2d_awdl_rd16(eth + 22);
    uint16_t flen   = x2d_awdl_rd16(eth + 24);
    if (26U + flen > eth_len) return false;
    out->rx_tsf    = ((uint64_t)tsf_hi << 32) | tsf_lo;
    out->flags     = flags;
    out->dot11_len = flen;
    out->dot11     = eth + 26;
    return true;
}

/* Pack a raw 802.11 frame into an outgoing EtherType 0x88B6 Data-Plane TX frame:
 *   [0..5]   dst = FF:FF:FF:FF:FF:FF (broadcast so bcmdhd forwards with 0 STAs)
 *   [6..11]  src = self_mac
 *   [12..13] EtherType = 0x88B6
 *   [14..15] reserved/flags = 0
 *   [16..19] uint32_t rspec (little-endian)
 *   [20..]   raw 802.11 frame (24..1494 bytes)
 */
static inline size_t x2d_awdl_pack_tx88b6_flags(const uint8_t self_mac[6], uint16_t flags,
                                                uint32_t rspec, const uint8_t *dot11,
                                                size_t dot11_len, uint8_t *out, size_t out_cap) {
    if (!self_mac || !dot11 || !out || dot11_len < 24U || dot11_len > 1494U) return 0;
    if (out_cap < 20U + dot11_len) return 0;
    memset(out, 0xFF, 6);
    memcpy(out + 6, self_mac, 6);
    out[12] = (uint8_t)((X2D_AWDL_TX_ETHERTYPE >> 8) & 0xFFU);
    out[13] = (uint8_t)(X2D_AWDL_TX_ETHERTYPE & 0xFFU);
    x2d_awdl_wr16(out + 14, flags);
    x2d_awdl_wr32(out + 16, rspec);
    memcpy(out + 20, dot11, dot11_len);
    return 20U + dot11_len;
}

static inline size_t x2d_awdl_pack_tx88b6(const uint8_t self_mac[6], uint32_t rspec,
                                          const uint8_t *dot11, size_t dot11_len,
                                          uint8_t *out, size_t out_cap) {
    return x2d_awdl_pack_tx88b6_flags(self_mac, 0U, rspec, dot11, dot11_len, out, out_cap);
}

/* Parse an Apple AWDL Action frame (PSF / MIF) and update peer sync state */
static inline bool x2d_awdl_parse_action(x2d_awdl_ctx_t *ctx, uint64_t rx_tsf,
                                         const uint8_t *dot11, size_t flen,
                                         uint8_t *out_subtype) {
    if (!ctx || !dot11 || flen < 40) return false;
    if (dot11[0] != 0xD0) return false;
    if (dot11[24] != 0x7F || memcmp(dot11 + 25, X2D_AWDL_APPLE_OUI, 3) != 0) return false;
    if (dot11[28] != 0x08 || dot11[29] != 0x10) return false; /* Apple AWDL type=0x08 ver=0x10 */

    uint8_t subtype = dot11[30];
    if (out_subtype) *out_subtype = subtype;

    x2d_awdl_peer_t *p = &ctx->peer;
    memcpy(p->mac, dot11 + 10, 6);
    p->last_phy_tx = x2d_awdl_rd32(dot11 + 32);
    p->last_rx_tsf = rx_tsf;
    p->tsf_offset  = (int64_t)p->last_phy_tx - (int64_t)(rx_tsf & 0xFFFFFFFFULL);
    p->valid       = true;

    size_t pos = 40;
    while (pos + 3 <= flen) {
        uint8_t t  = dot11[pos];
        uint16_t l = x2d_awdl_rd16(dot11 + pos + 1);
        pos += 3;
        if (pos + l > flen) break;
        const uint8_t *v = dot11 + pos;
        switch (t) {
        case X2D_AWDL_TLV_SVC_RESP: {
            if (l >= 6) {
                uint16_t nlen = x2d_awdl_rd16(v);
                if (2U + nlen + 4U <= l) {
                    const uint8_t *name_p = v + 2;
                    uint8_t rr_type = v[2U + nlen];
                    uint16_t rlen = x2d_awdl_rd16(v + 2U + nlen + 2U);
                    const uint8_t *rdata = v + 2U + nlen + 4U;
                    if (2U + nlen + 4U + rlen <= l) {
                        bool is_airdrop = false;
                        for (size_t k = 0; k + 8U <= nlen; ++k) {
                            if (memcmp(name_p + k, "_airdrop", 8) == 0) { is_airdrop = true; break; }
                        }
                        if (is_airdrop) {
                            p->has_airdrop_svc = true;
                            if (rr_type == 33U && rlen >= 6U) { /* SRV */
                                p->airdrop_port = (uint16_t)(((uint16_t)rdata[4] << 8) | rdata[5]);
                                if (nlen > 1 && name_p[0] > 0 && (size_t)name_p[0] + 1U <= nlen) {
                                    size_t ilen = name_p[0];
                                    if (ilen >= sizeof(p->airdrop_instance)) ilen = sizeof(p->airdrop_instance) - 1;
                                    memcpy(p->airdrop_instance, name_p + 1, ilen);
                                    p->airdrop_instance[ilen] = '\0';
                                }
                            } else if (rr_type == 16U && rlen > 0U) { /* TXT */
                                size_t off = 0;
                                while (off < rlen) {
                                    uint8_t tlen = rdata[off++];
                                    if (off + tlen > rlen) break;
                                    if (tlen > 6 && memcmp(rdata + off, "flags=", 6) == 0) {
                                        uint32_t fl = 0;
                                        for (size_t j = 6; j < tlen; ++j) {
                                            if (rdata[off + j] >= '0' && rdata[off + j] <= '9') {
                                                fl = fl * 10U + (uint32_t)(rdata[off + j] - '0');
                                            }
                                        }
                                        p->airdrop_flags = fl;
                                    }
                                    off += tlen;
                                }
                            } else if (rr_type == 12U && rlen > 1U) { /* PTR */
                                uint8_t ilen = rdata[0];
                                if (1U + ilen <= rlen) {
                                    size_t cp = ilen < sizeof(p->airdrop_instance) - 1 ? ilen : sizeof(p->airdrop_instance) - 1;
                                    memcpy(p->airdrop_instance, rdata + 1, cp);
                                    p->airdrop_instance[cp] = '\0';
                                }
                            }
                        }
                    }
                }
            }
            break;
        }
        case X2D_AWDL_TLV_SYNCPARAMS:
            if (l >= 31) {
                p->next_ch     = v[0];
                p->tx_ctr      = x2d_awdl_rd16(v + 1);
                p->master_ch   = v[3];
                p->aw_period   = x2d_awdl_rd16(v + 5);
                p->ext_len     = x2d_awdl_rd16(v + 7);
                p->aw_remain   = x2d_awdl_rd16(v + 15);
                p->next_aw_seq = x2d_awdl_rd16(v + 29);
                if (l >= 37 && p->chanseq_step == 0) p->chanseq_step = v[36];
            }
            break;
        case X2D_AWDL_TLV_ELECTION:
            if (l >= 19) {
                memcpy(p->top_master, v + 5, 6);
                p->election_metric = x2d_awdl_rd32(v + 11);
            }
            break;
        case X2D_AWDL_TLV_ELECTION2:
            if (l >= 28) {
                memcpy(p->top_master, v + 0, 6);
                p->master_counter  = x2d_awdl_rd32(v + 12);
                p->election_metric = x2d_awdl_rd32(v + 20);
            }
            break;
        case X2D_AWDL_TLV_CHANSEQ2:
            if (l >= 6 + 32 && v[1] == 3) {
                p->chanseq_step = v[3];
                for (int i = 0; i < 16; i++) p->chanseq_slots[i] = v[6 + i * 2];
            }
            break;
        case X2D_AWDL_TLV_DATAPATH:
            if (l >= 2) p->datapath_flags = x2d_awdl_rd16(v);
            break;
        case X2D_AWDL_TLV_VERSION:
            if (l >= 2) {
                p->version   = v[0];
                p->dev_class = v[1];
            }
            break;
        case X2D_AWDL_TLV_ARPA:
            if (l >= 2) {
                uint8_t nlen = v[1];
                if (2U + nlen <= l) {
                    size_t cp = nlen < sizeof(p->hostname) - 1 ? nlen : sizeof(p->hostname) - 1;
                    memcpy(p->hostname, v + 2, cp);
                    p->hostname[cp] = '\0';
                }
            }
            break;
        default:
            break;
        }
        pos += l;
    }
    return true;
}

/*
 * EAW 64-TU Slot Scheduler (per arXiv:1808.03156v1 Eq. 1 & 2):
 *   AW = aw_period * 1024 us (16 TU = 16384 us)
 *   Slot = (step + 1) * AW   (step=3 -> 64 TU = 65536 us)
 *   Cycle = 16 slots = 1,048,576 us
 */
static inline uint8_t x2d_awdl_calc_slot(const x2d_awdl_peer_t *p, uint64_t local_tsf,
                                         uint8_t target_ch, uint8_t *out_slot,
                                         uint32_t *out_us_to_target) {
    if (!p || !p->valid) {
        if (out_slot) *out_slot = 0;
        if (out_us_to_target) *out_us_to_target = 0;
        return 0;
    }
    uint32_t aw_us = (uint32_t)(p->aw_period ? p->aw_period : 16U) * 1024U;
    uint32_t step = (uint32_t)(p->chanseq_step ? p->chanseq_step : 3U) + 1U;
    uint32_t slot_us = aw_us * step;

    int64_t elapsed = (int64_t)local_tsf - (int64_t)p->last_rx_tsf;
    if (elapsed < 0) elapsed = 0;

    int64_t to_next_aw = (int64_t)p->tx_ctr * 1024LL;
    int64_t cur_aw_idx;
    uint32_t us_into_aw;
    if (elapsed < to_next_aw) {
        cur_aw_idx = (int64_t)p->next_aw_seq - 1;
        us_into_aw = (uint32_t)(aw_us - (uint32_t)((to_next_aw - elapsed) % aw_us));
    } else {
        int64_t after_next = elapsed - to_next_aw;
        cur_aw_idx = (int64_t)p->next_aw_seq + (after_next / (int64_t)aw_us);
        us_into_aw = (uint32_t)(after_next % (int64_t)aw_us);
    }
    int64_t cycle_aws = (int64_t)(16U * step);
    uint32_t aw_mod = (uint32_t)((cur_aw_idx % cycle_aws + cycle_aws) % cycle_aws);
    uint8_t slot = (uint8_t)(aw_mod / step);
    uint32_t sub_aw = aw_mod % step;
    uint32_t us_into_slot = sub_aw * aw_us + us_into_aw;
    if (out_slot) *out_slot = slot;

    uint8_t active_ch = p->chanseq_slots[slot];
    if (out_us_to_target) {
        if (target_ch != 0 && active_ch == target_ch) {
            *out_us_to_target = 0;
        } else {
            uint32_t wait_us = 0xFFFFFFFFU;
            for (uint8_t d = 1; d <= 16; ++d) {
                uint8_t s = (uint8_t)((slot + d) & 15U);
                if (p->chanseq_slots[s] == target_ch) {
                    wait_us = d * slot_us - us_into_slot;
                    break;
                }
            }
            *out_us_to_target = wait_us;
        }
    }
    return active_ch;
}

static inline size_t x2d_awdl_append_tlv(uint8_t *buf, size_t cap, size_t pos,
                                         uint8_t type, const void *val, uint16_t len) {
    if (pos + 3U + len > cap) return pos;
    buf[pos] = type;
    x2d_awdl_wr16(buf + pos + 1, len);
    if (len > 0 && val) memcpy(buf + pos + 3, val, len);
    return pos + 3U + len;
}

/* Build an outbound Apple AWDL Action frame (PSF or MIF) matching macOS wire format */
static inline size_t x2d_awdl_build_action(x2d_awdl_ctx_t *ctx, uint8_t subtype,
                                           uint32_t phy_tx_us, uint8_t *out, size_t cap) {
    if (!ctx || !out || cap < 300) return 0;

    /* 24-byte 802.11 Action Frame MAC Header */
    memset(out, 0, 40);
    out[0] = 0xD0; /* Type=Mgmt(0), Subtype=Action(13) */
    out[1] = 0x00;
    memcpy(out + 4,  X2D_AWDL_BCAST_MAC, 6); /* DA = broadcast */
    memcpy(out + 10, ctx->self_mac, 6);      /* SA = our MAC */
    memcpy(out + 16, X2D_AWDL_BSSID, 6);     /* BSSID = 00:25:00:FF:94:73 */
    uint16_t seq = (uint16_t)((ctx->dot11_seq++ & 0x0FFFU) << 4);
    x2d_awdl_wr16(out + 22, seq);

    /* Apple Vendor-Specific AWDL Action Header (16 bytes: offset 24..39) */
    out[24] = 0x7F; /* Vendor Specific Category */
    memcpy(out + 25, X2D_AWDL_APPLE_OUI, 3);
    out[28] = 0x08;    /* AWDL OUI type */
    out[29] = 0x10;    /* AWDL version 1.0 */
    out[30] = subtype; /* 0x00 = PSF, 0x03 = MIF */
    out[31] = 0x00;    /* Reserved */
    x2d_awdl_wr32(out + 32, phy_tx_us);
    x2d_awdl_wr32(out + 36, phy_tx_us);

    size_t pos = 40;
    const uint8_t *master_mac = ctx->peer.valid ? ctx->peer.top_master : ctx->self_mac;
    if (ctx->peer.valid && memcmp(master_mac, "\0\0\0\0\0\0", 6) == 0) master_mac = ctx->peer.mac;
    uint32_t master_metric = (ctx->peer.valid && ctx->peer.election_metric) ? ctx->peer.election_metric : 510U;
    uint8_t ch = ctx->social_ch ? ctx->social_ch : 6;
    uint8_t opclass = (ch <= 14) ? 0x51U : 0x80U;
    uint16_t leg_ch = (ch <= 14) ? (uint16_t)(0x062BU) : (uint16_t)(0x971DU);

    /* TLV 4: Synchronization Parameters (73 bytes, matching macOS exact layout) */
    uint8_t sp[73];
    memset(sp, 0, sizeof(sp));
    sp[0] = ch; /* next_aw_channel */
    x2d_awdl_wr16(sp + 1, ctx->peer.valid ? ctx->peer.tx_ctr : ctx->aw_tx_ctr++);
    sp[3] = ch; /* master_channel */
    sp[4] = 0;  /* guard_time */
    x2d_awdl_wr16(sp + 5, 16);     /* aw_period = 16 TU */
    x2d_awdl_wr16(sp + 7, 110);    /* af_period = 110 TU */
    x2d_awdl_wr16(sp + 9, 0x1800); /* flags */
    x2d_awdl_wr16(sp + 11, 16);    /* aw_ext_len */
    x2d_awdl_wr16(sp + 13, 16);    /* aw_com_len */
    x2d_awdl_wr16(sp + 15, 0);     /* remain_aw_len */
    sp[17] = 3; sp[18] = 3; sp[19] = 3; sp[20] = 3;
    memcpy(sp + 21, master_mac, 6);
    sp[27] = 4; /* presence_mode = 4 */
    x2d_awdl_wr16(sp + 29, ctx->peer.valid ? ctx->peer.next_aw_seq : ctx->aw_tx_ctr);
    /* Embedded 40-byte ChanSeq inside SyncParams (v[33..72]) */
    sp[33] = 15; /* 16 slots */
    sp[34] = 1;  /* legacy 2-byte encoding */
    sp[35] = 0;
    sp[36] = 3;  /* step_count = 3 */
    x2d_awdl_wr16(sp + 37, 0xFFFF);
    for (int i = 0; i < 16; i++) x2d_awdl_wr16(sp + 39 + i * 2, leg_ch);
    pos = x2d_awdl_append_tlv(out, cap, pos, X2D_AWDL_TLV_SYNCPARAMS, sp, sizeof(sp));

    /* TLV 5: Election Parameters v1 (21 bytes) — low self metric (60) so Apple peer stays master */
    uint8_t ep[21];
    memset(ep, 0, sizeof(ep));
    ep[2] = ctx->peer.valid ? 1 : 0; /* distance to master */
    memcpy(ep + 5, master_mac, 6);
    x2d_awdl_wr32(ep + 11, master_metric);
    x2d_awdl_wr32(ep + 15, 60U); /* self_metric */
    pos = x2d_awdl_append_tlv(out, cap, pos, X2D_AWDL_TLV_ELECTION, ep, sizeof(ep));

    /* TLV 18 (0x12): Channel Sequence v2 (41 bytes, OpClass encoding = 3) */
    uint8_t cs2[41];
    memset(cs2, 0, sizeof(cs2));
    cs2[0] = 15; /* 16 slots */
    cs2[1] = 3;  /* OpClass encoding */
    cs2[2] = 0;
    cs2[3] = 3;  /* step_count = 3 */
    x2d_awdl_wr16(cs2 + 4, 0xFFFF);
    for (int i = 0; i < 16; i++) {
        cs2[6 + i * 2]     = ch;
        cs2[6 + i * 2 + 1] = opclass;
    }
    pos = x2d_awdl_append_tlv(out, cap, pos, X2D_AWDL_TLV_CHANSEQ2, cs2, sizeof(cs2));

    /* TLV 24 (0x18): Election Parameters v2 (40 bytes) */
    uint8_t ep2[40];
    memset(ep2, 0, sizeof(ep2));
    memcpy(ep2 + 0, master_mac, 6);
    memcpy(ep2 + 6, ctx->peer.valid ? ctx->peer.mac : ctx->self_mac, 6);
    x2d_awdl_wr32(ep2 + 12, ctx->peer.valid ? ctx->peer.master_counter : 1U);
    x2d_awdl_wr32(ep2 + 16, ctx->peer.valid ? 1U : 0U); /* distance to master */
    x2d_awdl_wr32(ep2 + 20, master_metric);
    x2d_awdl_wr32(ep2 + 24, 60U); /* self_metric */
    x2d_awdl_wr32(ep2 + 36, 1U);  /* self_counter */
    pos = x2d_awdl_append_tlv(out, cap, pos, X2D_AWDL_TLV_ELECTION2, ep2, sizeof(ep2));

    /* TLV 6 (0x06): Service Parameters (9 bytes, matching macOS) */
    static const uint8_t svcp[9] = { 0x00, 0x00, 0x00, 0x10, 0x01, 0x00, 0x00, 0x00, 0x00 };
    pos = x2d_awdl_append_tlv(out, cap, pos, 6U, svcp, sizeof(svcp));

    /* TLV 12 (0x0C): Data Path State (7 bytes: bit8=country_code | bit9=channel_map = 0x0300) */
    uint8_t dp[7];
    x2d_awdl_wr16(dp + 0, 0x0300U);
    dp[2] = 'C'; dp[3] = 'N'; dp[4] = 0;
    x2d_awdl_wr16(dp + 5, (ctx->profile == 1) ? 0x0007U : ((ch <= 14) ? 0x0001U : 0x0004U));
    pos = x2d_awdl_append_tlv(out, cap, pos, X2D_AWDL_TLV_DATAPATH, dp, sizeof(dp));

    if (ctx->profile == 1) {
        /* Modern 40/80 MHz 2x2 HT + VHT Caps + v9.3 Version (matching macOS 15 / iPadOS 27) */
        static const uint8_t ht_caps_2ss[9] = {
            0x00, 0x00, 0x6F, 0x00, 0x1F, 0xFF, 0xFF, 0x00, 0x00
        };
        static const uint8_t vht_caps_80[14] = {
            0xBF, 0x0C, 0x32, 0x00, 0x80, 0x03, 0xFA, 0xFF, 0x00, 0x00, 0xFA, 0xFF, 0x00, 0x00
        };
        pos = x2d_awdl_append_tlv(out, cap, pos, X2D_AWDL_TLV_HT_CAPS, ht_caps_2ss, sizeof(ht_caps_2ss));
        pos = x2d_awdl_append_tlv(out, cap, pos, X2D_AWDL_TLV_VHT_CAPS, vht_caps_80, sizeof(vht_caps_80));
        uint8_t ver[2] = { 0x93, 0x01 };
        pos = x2d_awdl_append_tlv(out, cap, pos, X2D_AWDL_TLV_VERSION, ver, sizeof(ver));
    } else {
        /* TLV 7 (0x07): HT Capabilities (9 bytes) — 20 MHz 1x1 only (bit1=0, MCS0-7) so
         * Apple peers do not ramp TX ACKs up to 40/80 MHz VHT that 20 MHz monitor mode cannot hear. */
        static const uint8_t ht_caps[9] = {
            0x00, 0x00, 0x2D, 0x00, 0x1F, 0xFF, 0x00, 0x00, 0x00
        };
        pos = x2d_awdl_append_tlv(out, cap, pos, X2D_AWDL_TLV_HT_CAPS, ht_caps, sizeof(ht_caps));

        /* TLV 21 (0x15): Version (2 bytes: v4.3, class=1 macOS) */
        uint8_t ver[2] = { 0x43, 0x01 };
        pos = x2d_awdl_append_tlv(out, cap, pos, X2D_AWDL_TLV_VERSION, ver, sizeof(ver));
    }

    /* TLV 20 (0x14): Synchronization Tree (6-byte MAC list: [master_mac] or [master_mac, self_mac]) */
    uint8_t stree[12];
    memcpy(stree, master_mac, 6);
    if (ctx->peer.valid && memcmp(master_mac, ctx->self_mac, 6) != 0) {
        memcpy(stree + 6, ctx->self_mac, 6);
        pos = x2d_awdl_append_tlv(out, cap, pos, 20U, stree, 12);
    } else {
        pos = x2d_awdl_append_tlv(out, cap, pos, 20U, stree, 6);
    }

    /* TLV 16 (0x10): Arpa / Hostname (1B flags=0x03 + DNS label + 0xC0 0x06 ".local") */
    size_t hlen = strlen(ctx->hostname);
    if (hlen > 56) hlen = 56;
    uint8_t arpa[64];
    arpa[0] = 0x03; /* flags */
    arpa[1] = (uint8_t)hlen;
    memcpy(arpa + 2, ctx->hostname, hlen);
    arpa[2 + hlen] = 0x00;
    pos = x2d_awdl_append_tlv(out, cap, pos, 16U, arpa, (uint16_t)(3 + hlen));

    return pos;
}

/*
 * Encapsulate an IPv6 packet into an Apple AWDL 802.11 QoS Data frame:
 *   [0..25]  802.11 QoS Data Header (fc=0x0088, ToDS=0/FromDS=0, DA, SA, BSSID=00:25:00:FF:94:73, QoS=0)
 *   [26..33] LLC/SNAP (AA AA 03 00 17 F2 08 00)
 *   [34..41] AWDL Data Header (0x03 0x04 seq_le16 0x00 0x00 0x86 0xDD)
 *   [42..]   IPv6 packet
 */
static inline size_t x2d_awdl_encap_ipv6(x2d_awdl_ctx_t *ctx, const uint8_t dst_mac[6],
                                         const uint8_t *ipv6, size_t ipv6_len,
                                         uint8_t *out, size_t cap) {
    if (!ctx || !dst_mac || !ipv6 || ipv6_len < 40) return 0;
    if (42U + ipv6_len > cap) return 0;

    memset(out, 0, 26);
    out[0] = 0x88; /* Type=Data(2), Subtype=QoS Data(8) */
    out[1] = 0x00; /* ToDS=0, FromDS=0 (IBSS/AWDL) */
    memcpy(out + 4,  dst_mac, 6);
    memcpy(out + 10, ctx->self_mac, 6);
    memcpy(out + 16, X2D_AWDL_BSSID, 6);
    uint16_t seq = (uint16_t)((ctx->dot11_seq++ & 0x0FFFU) << 4);
    x2d_awdl_wr16(out + 22, seq);
    /* out[24..25] = QoS Control = 0x0000 */

    memcpy(out + 26, X2D_AWDL_SNAP_HDR, 8);

    /* 8-byte Apple AWDL Data Header */
    out[34] = 0x03;
    out[35] = 0x04;
    x2d_awdl_wr16(out + 36, ctx->awdl_data_seq++);
    out[38] = 0x00;
    out[39] = 0x00;
    out[40] = 0x86; /* EtherType IPv6 (0x86DD) */
    out[41] = 0xDD;

    memcpy(out + 42, ipv6, ipv6_len);
    return 42U + ipv6_len;
}

/*
 * Decapsulate an incoming 802.11 AWDL Data frame -> extract src_mac & IPv6 payload.
 * Handles both standard Data (fc[0]==0x08, 24B hdr) and QoS Data (fc[0]==0x88, 26B hdr).
 */
/*
 * Iterative IPv6 decapsulation from an 802.11 Data / QoS Data / QoS A-MSDU frame.
 * Initialize *cursor = 0 before the first call; returns true for each IPv6 payload
 * (1 for normal MSDU, 1..N for A-MSDU subframes) and false when no more remain.
 */
static inline bool x2d_awdl_decap_ipv6_next(const uint8_t *dot11, size_t flen,
                                            size_t *cursor,
                                            uint8_t out_src_mac[6],
                                            const uint8_t **out_ipv6, size_t *out_ipv6_len) {
    if (!dot11 || !cursor || flen < 40) return false;
    uint8_t fc0 = dot11[0];
    if ((fc0 & 0x0CU) != 0x08U) return false; /* must be Data frame */
    if (memcmp(dot11 + 16, X2D_AWDL_BSSID, 6) != 0) return false;

    bool is_qos = (fc0 & 0x80U) != 0;
    size_t hdr_len = is_qos ? 26U : 24U;
    if (is_qos && (dot11[24] & 0x80U)) {
        /* 802.11 A-MSDU: sequence of [DA(6)][SA(6)][LenBE(2)][LLC+AWDL+IPv6][0..3 pad] */
        size_t off = (*cursor == 0U) ? hdr_len : *cursor;
        while (off + 14U <= flen) {
            size_t sub_len = ((size_t)dot11[off + 12] << 8) | (size_t)dot11[off + 13];
            if (sub_len == 0U || off + 14U + sub_len > flen) {
                *cursor = flen;
                return false;
            }
            size_t next_off = off + ((14U + sub_len + 3U) & ~3U);
            const uint8_t *pl = dot11 + off + 14U;
            *cursor = (next_off > flen) ? flen : next_off;
            if (sub_len >= 16U &&
                memcmp(pl, X2D_AWDL_SNAP_HDR, 8) == 0 &&
                pl[14] == 0x86 && pl[15] == 0xDD) {
                if (out_src_mac) memcpy(out_src_mac, dot11 + off + 6U, 6);
                if (out_ipv6) *out_ipv6 = pl + 16U;
                if (out_ipv6_len) *out_ipv6_len = sub_len - 16U;
                return true;
            }
            off = *cursor;
        }
        *cursor = flen;
        return false;
    }

    if (*cursor != 0U) return false;
    *cursor = flen;
    if (hdr_len + 16U > flen) return false;
    if (memcmp(dot11 + hdr_len, X2D_AWDL_SNAP_HDR, 8) != 0) return false;
    const uint8_t *awdl_hdr = dot11 + hdr_len + 8;
    if (awdl_hdr[6] != 0x86 || awdl_hdr[7] != 0xDD) return false; /* must be IPv6 */

    if (out_src_mac) memcpy(out_src_mac, dot11 + 10, 6);
    const uint8_t *ip6 = dot11 + hdr_len + 16;
    size_t avail = flen - (hdr_len + 16);
    if (avail >= 40U && (ip6[0] >> 4) == 6U) {
        size_t ip6_exact = 40U + (((size_t)ip6[4] << 8) | (size_t)ip6[5]);
        if (ip6_exact <= avail) avail = ip6_exact;
    }
    if (out_ipv6) *out_ipv6 = ip6;
    if (out_ipv6_len) *out_ipv6_len = avail;
    return true;
}

static inline bool x2d_awdl_decap_ipv6(const uint8_t *dot11, size_t flen,
                                       uint8_t out_src_mac[6],
                                       const uint8_t **out_ipv6, size_t *out_ipv6_len) {
    size_t cursor = 0;
    return x2d_awdl_decap_ipv6_next(dot11, flen, &cursor, out_src_mac, out_ipv6, out_ipv6_len);
}

/*
 * Route B: Build an IEEE 802.11 BlockAck ADDBA Request Action frame with AWDL BSSID.
 *   [0..23]  802.11 Action Header (fc=0x00D0, DA=dst_mac, SA=self_mac, BSSID=00:25:00:FF:94:73)
 *   [24..32] ADDBA Request Body (cat=3, act=0, token, param_set, timeout=0, ssn)
 */
static inline size_t x2d_awdl_build_addba_req(x2d_awdl_ctx_t *ctx, const uint8_t dst_mac[6],
                                              uint8_t dialog_token, uint8_t tid,
                                              uint16_t win_size, uint16_t start_seq,
                                              uint8_t *out, size_t cap) {
    if (!ctx || !dst_mac || !out || cap < 33U) return 0;
    memset(out, 0, 33U);
    out[0] = 0xD0; /* Mgmt / Action */
    out[1] = 0x00;
    memcpy(out + 4,  dst_mac, 6);
    memcpy(out + 10, ctx->self_mac, 6);
    memcpy(out + 16, X2D_AWDL_BSSID, 6);
    uint16_t seq = (uint16_t)((ctx->dot11_seq++ & 0x0FFFU) << 4);
    x2d_awdl_wr16(out + 22, seq);

    out[24] = 0x03; /* Category: BlockAck */
    out[25] = 0x00; /* Action: ADDBA Request */
    out[26] = dialog_token ? dialog_token : 1U;
    /* BA Parameter Set: A-MSDU=0, BA Policy=1 (Immediate), TID, Buffer Size */
    uint16_t param = (uint16_t)(0x0002U | (((uint16_t)(tid & 0x0FU)) << 2) |
                                (((uint16_t)(win_size & 0x03FFU)) << 6));
    x2d_awdl_wr16(out + 27, param);
    x2d_awdl_wr16(out + 29, 0U); /* BA Timeout = 0 (disabled) */
    x2d_awdl_wr16(out + 31, (uint16_t)((start_seq & 0x0FFFU) << 4));
    return 33U;
}

/*
 * Route B: Parse an incoming 802.11 BlockAck ADDBA Response carrying AWDL BSSID.
 */
static inline bool x2d_awdl_parse_addba_resp(const uint8_t *dot11, size_t flen,
                                             uint8_t out_src_mac[6],
                                             uint16_t *out_status, uint8_t *out_tid,
                                             uint16_t *out_win_size) {
    if (!dot11 || flen < 33U) return false;
    if (dot11[0] != 0xD0) return false;
    if (memcmp(dot11 + 16, X2D_AWDL_BSSID, 6) != 0) return false;
    if (dot11[24] != 0x03 || dot11[25] != 0x01) return false;
    uint16_t status = x2d_awdl_rd16(dot11 + 27);
    uint16_t param  = x2d_awdl_rd16(dot11 + 29);
    if (out_src_mac)  memcpy(out_src_mac, dot11 + 10, 6);
    if (out_status)   *out_status   = status;
    if (out_tid)      *out_tid      = (uint8_t)((param >> 2) & 0x0FU);
    if (out_win_size) *out_win_size = (uint16_t)((param >> 6) & 0x03FFU);
    return true;
}

/*
 * Route B: Build a 20-byte IEEE 802.11 Compressed Block Ack Request (BAR) Control frame.
 * Advances peer RX BA reordering window SSN immediately after hardware txlost.
 */
static inline size_t x2d_awdl_build_bar(const x2d_awdl_ctx_t *ctx, const uint8_t dst_mac[6],
                                        uint8_t tid, uint16_t start_seq,
                                        uint8_t *out, size_t cap) {
    if (!ctx || !dst_mac || !out || cap < 20U) return 0;
    memset(out, 0, 20U);
    out[0] = 0x84; /* Control / BlockAckReq (type=1, subtype=8) */
    out[1] = 0x00;
    memcpy(out + 4,  dst_mac, 6);       /* RA */
    memcpy(out + 10, ctx->self_mac, 6); /* TA */
    uint16_t bar_ctrl = (uint16_t)(0x0004U | (((uint16_t)(tid & 0x0FU)) << 12));
    x2d_awdl_wr16(out + 16, bar_ctrl);
    x2d_awdl_wr16(out + 18, (uint16_t)((start_seq & 0x0FFFU) << 4));
    return 20U;
}

#ifdef __linux__
typedef struct {
    uint32_t cmd;
    void    *buf;
    uint32_t len;
    uint8_t  set;
    uint32_t used;
    uint32_t needed;
} x2d_wl_ioctl_t;

static inline int x2d_ad2x_ioctl(int fd, const char *ifname, uint32_t subcmd,
                                 uint32_t arg0, const uint8_t *extra, size_t extra_len,
                                 x2d_ad2x_stats_t *out) {
    uint8_t buf[8192];
    if (28U + extra_len > sizeof(buf)) return -EINVAL;
    size_t req_len = 28U + extra_len;
    if (req_len < 1600U) req_len = 1600U;
    memset(buf, 0, 64U);
    memcpy(buf, "chan_info_list", 15);
    buf[15] = 0;
    x2d_awdl_wr32(buf + 16, X2D_AD2X_MAGIC);
    x2d_awdl_wr32(buf + 20, subcmd);
    x2d_awdl_wr32(buf + 24, arg0);
    if (extra && extra_len > 0) {
        memcpy(buf + 28, extra, extra_len);
    }

    x2d_wl_ioctl_t ioc;
    memset(&ioc, 0, sizeof(ioc));
    ioc.cmd = 262U; /* WLC_GET_VAR */
    ioc.buf = buf;
    ioc.len = (uint32_t)req_len;
    ioc.set = 0;

    struct ifreq ifr;
    memset(&ifr, 0, sizeof(ifr));
    strncpy(ifr.ifr_name, ifname, IFNAMSIZ - 1);
    ifr.ifr_data = (void *)&ioc;

    if (ioctl(fd, 0x89F0 /* SIOCDEVPRIVATE */, &ifr) < 0) {
        return -errno;
    }
    if (out) {
        out->tsf_low    = x2d_awdl_rd32(buf + 0);
        out->tsf_high   = x2d_awdl_rd32(buf + 4);
        out->maccontrol = x2d_awdl_rd32(buf + 8);
        out->mode       = x2d_awdl_rd32(buf + 12);
        out->rx_total   = x2d_awdl_rd16(buf + 16);
        out->rx_awdl    = x2d_awdl_rd16(buf + 18);
        out->tx_rc      = (int32_t)x2d_awdl_rd32(buf + 20);
    }
    return 0;
}

static inline int x2d_awdl_tx_raw(int fd, const char *ifname, const uint8_t *dot11,
                                  size_t flen, x2d_ad2x_stats_t *out) {
    if (flen < 20 || flen > 1560) return -EINVAL;
    return x2d_ad2x_ioctl(fd, ifname, X2D_AD2X_TX_RAW_80211, (uint32_t)flen, dot11, flen, out);
}

static inline int x2d_awdl_tx_raw_rate(int fd, const char *ifname, const uint8_t *dot11,
                                       size_t flen, uint32_t rspec, x2d_ad2x_stats_t *out) {
    if (flen < 20 || flen > 1560) return -EINVAL;
    if (rspec == 0U || rspec == X2D_AWDL_RSPEC_6M) {
        return x2d_awdl_tx_raw(fd, ifname, dot11, flen, out);
    }
    rspec &= 0x7FFFFFFFU;
    uint8_t tmp[4 + 1560];
    x2d_awdl_wr32(tmp, rspec);
    memcpy(tmp + 4, dot11, flen);
    return x2d_ad2x_ioctl(fd, ifname, X2D_AD2X_TX_RAW_RATE, (uint32_t)flen, tmp, 4U + flen, out);
}

static inline int x2d_awdl_tx_batch(int fd, const char *ifname, uint32_t rspec,
                                    uint32_t count, const uint8_t *packed, size_t packed_len,
                                    x2d_ad2x_stats_t *out) {
    if (count == 0 || count > 16 || packed_len < 26 || 32U + packed_len > 8192U) return -EINVAL;
    uint8_t tmp[8160];
    x2d_awdl_wr32(tmp, rspec & 0x7FFFFFFFU);
    memcpy(tmp + 4, packed, packed_len);
    return x2d_ad2x_ioctl(fd, ifname, X2D_AD2X_TX_BATCH, count, tmp, 4U + packed_len, out);
}

static inline int x2d_awdl_ampdu_setup(int fd, const char *ifname, const uint8_t peer_mac[6],
                                       x2d_ad2x_stats_t *out) {
    if (!peer_mac) return -EINVAL;
    return x2d_ad2x_ioctl(fd, ifname, X2D_AD2X_AMPDU_CTRL, X2D_AMPDU_OP_SETUP, peer_mac, 6U, out);
}

static inline int x2d_awdl_ampdu_teardown(int fd, const char *ifname, x2d_ad2x_stats_t *out) {
    return x2d_ad2x_ioctl(fd, ifname, X2D_AD2X_AMPDU_CTRL, X2D_AMPDU_OP_TEARDOWN, NULL, 0U, out);
}

static inline int x2d_awdl_ampdu_query(int fd, const char *ifname, x2d_ad2x_stats_t *out) {
    return x2d_ad2x_ioctl(fd, ifname, X2D_AD2X_AMPDU_CTRL, X2D_AMPDU_OP_QUERY, NULL, 0U, out);
}
#endif /* __linux__ */

#endif /* X2D_AIRDROP_AWDL_H */
