/* X2D 100C: Reusable Apple AirDrop AWDL + Route B Hardware A-MPDU + BLE Wake Engine.
 *
 * Shared by the unified x2d-mta share daemon so AirDrop and MTA share a single radio
 * state machine, photo resolver, and UDP IPC protocol without cross-protocol interference.
 *
 * Baseline verified on X2D 4.2.0 (commit 1452f94):
 *   - Route B BCM43752 hardware A-MPDU (ADDBA win=64, VHT80 2SS MCS5 default + auto-rate)
 *   - Direct BSA UIPC Apple Continuity Type 0x05 BLE wake beacon
 *   - AWDL PSF/MIF sync + mDNS _airdrop._tcp.local discovery + zero-prompt /Discover
 *     peer name & Apple model classification (Mac/iPad/iPhone -> Laptop/Tablet/Phone)
 *   - Streaming DVZip /Upload with live progress callback & abort support. */
#ifndef X2D_AIRDROP_ENGINE_H
#define X2D_AIRDROP_ENGINE_H

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/if_packet.h>
#include <net/if.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "x2d_airdrop_awdl.h"
#include "x2d_airdrop_ble.h"
#include "x2d_airdrop_client.h"
#include "x2d_airdrop_mdns.h"
#include "x2d_airdrop_net6.h"
#include "x2d_airdrop_tls6.h"

#define X2D_AD_ENG_MAX_PEERS      12u
#define X2D_AD_ENG_DEFAULT_CH     149u
#define X2D_AD_ENG_DEFAULT_PORT   8770u
#define X2D_AD_ENG_DEFAULT_HOST   "Hasselblad-X2D"
#define X2D_AD_ENG_SENDER_NAME    "Hasselblad X2D"
#define X2D_AD_ENG_DEV_PHONE      0u
#define X2D_AD_ENG_DEV_TABLET     1u
#define X2D_AD_ENG_DEV_LAPTOP     2u

static const uint32_t X2D_AD_ENG_RATE_LADDER[] = {
    X2D_AWDL_RSPEC_VHT80_2S7, /* 585 Mbps */
    X2D_AWDL_RSPEC_VHT80_2S5, /* 468 Mbps (default sweet spot) */
    X2D_AWDL_RSPEC_VHT80_2S4, /* 351 Mbps */
    X2D_AWDL_RSPEC_VHT80_2S3, /* 234 Mbps */
    X2D_AWDL_RSPEC_HT_MCS15,  /* 130 Mbps */
    X2D_AWDL_RSPEC_HT_MCS7    /*  65 Mbps */
};

typedef struct {
    int      used;
    uint8_t  mac[6];
    uint8_t  ipv6[16];
    uint16_t port;
    int8_t   rssi;
    uint8_t  device_kind;
    uint8_t  name_resolved;
    uint8_t  discover_tries;
    uint64_t last_seen_ms;
    uint64_t last_discover_ms;
    char     instance[64];
    char     name[64];
    char     model[64];
} x2d_ad_eng_peer_t;

typedef struct {
    int      active;
    int      ctl_fd;
    int      pfd;
    int      ifindex;
    int      mon_on;
    int      ble_on;
    int      tls_loaded;
    uint8_t  channel;
    char     ifname[32];
    uint8_t  self_mac[6];
    uint64_t last_ble_refresh_ms;
    uint64_t last_mdns_ms;

    x2d_awdl_ctx_t   awdl;
    x2d_net6_t       n6;
    x2d_tls6_api_t   tls_api;

    /* Route B hardware A-MPDU & data-plane state */
    uint32_t data_rspec;
    uint8_t  rate_idx;
    uint32_t stall_una;
    uint32_t stall_rtx_base;
    uint64_t stall_since_ms;
    uint32_t rate_good_una;
    uint64_t rate_win_ms;
    uint32_t rate_win_tx;
    uint32_t rate_win_rtx;
    uint8_t  rate_clean_wins;
    uint8_t  batch_buf[7900];
    size_t   batch_len;
    uint32_t batch_cnt;
    uint32_t batch_max;
    uint8_t  dp_pend_eth[1520];
    size_t   dp_pend_len;
    uint32_t dp_hold_cnt;
    int      ampdu_active;
    int      scb_allocated;
    uint16_t ampdu_start_seq;
    uint8_t  addba_resp_ok;
    uint16_t addba_win_size;
    uint64_t last_bar_ms;
    uint32_t bar_tx_cnt;
    uint64_t last_mgmt_reply_ms;
    uint16_t rx_seq_ring[16];
    uint8_t  rx_seq_pos;
    uint8_t  rx_seq_cnt;
    unsigned tx_data_cnt;
    unsigned tx_err_cnt;

    /* Discovered AirDrop peers (deduplicated by AWDL MAC) */
    x2d_ad_eng_peer_t peers[X2D_AD_ENG_MAX_PEERS];
    /* Scratch mDNS parser table */
    struct X2dAirDropPeer mdns_tmp[8];
    size_t                mdns_tmp_cnt;
} x2d_ad_engine_t;

static inline uint8_t x2d_ad_classify_apple_kind(const char *model, const char *name) {
    const char *s = (model && model[0]) ? model : (name ? name : "");
    if (!s[0]) return X2D_AD_ENG_DEV_PHONE;
    if (strncasecmp(s, "iPad", 4) == 0 || strcasestr(s, "iPad") != NULL) {
        return X2D_AD_ENG_DEV_TABLET;
    }
    if (strncasecmp(s, "Mac", 3) == 0 || strncasecmp(s, "iMac", 4) == 0 ||
        strcasestr(s, "MacBook") != NULL || strcasestr(s, "Mac Studio") != NULL ||
        strcasestr(s, "Mac mini") != NULL || strcasestr(s, "Mac Pro") != NULL ||
        strcasestr(s, "iMac") != NULL) {
        return X2D_AD_ENG_DEV_LAPTOP;
    }
    if (name && name[0]) {
        if (strcasestr(name, "iPad") != NULL) return X2D_AD_ENG_DEV_TABLET;
        if (strcasestr(name, "Mac") != NULL) return X2D_AD_ENG_DEV_LAPTOP;
    }
    return X2D_AD_ENG_DEV_PHONE;
}

static inline int x2d_ad_eng_open_af_packet(const char *ifname) {
    int pfd = socket(AF_PACKET, SOCK_RAW, htons(X2D_AWDL_ETHERTYPE));
    if (pfd < 0) return -1;
    struct ifreq ifr;
    memset(&ifr, 0, sizeof(ifr));
    snprintf(ifr.ifr_name, sizeof(ifr.ifr_name), "%s", ifname);
    if (ioctl(pfd, SIOCGIFINDEX, &ifr) < 0) {
        close(pfd);
        return -1;
    }
    struct sockaddr_ll sll;
    memset(&sll, 0, sizeof(sll));
    sll.sll_family = AF_PACKET;
    sll.sll_protocol = htons(X2D_AWDL_ETHERTYPE);
    sll.sll_ifindex = ifr.ifr_ifindex;
    if (bind(pfd, (struct sockaddr *)&sll, sizeof(sll)) < 0) {
        close(pfd);
        return -1;
    }
    int buf_sz = 524288;
    setsockopt(pfd, SOL_SOCKET, SO_RCVBUF, &buf_sz, sizeof(buf_sz));
    setsockopt(pfd, SOL_SOCKET, SO_SNDBUF, &buf_sz, sizeof(buf_sz));
    return pfd;
}

static inline void x2d_ad_eng_get_self_mac(int ctl_fd, const char *ifname, uint8_t mac[6]) {
    struct ifreq ifr;
    memset(&ifr, 0, sizeof(ifr));
    snprintf(ifr.ifr_name, sizeof(ifr.ifr_name), "%s", ifname);
    if (ioctl(ctl_fd, SIOCGIFHWADDR, &ifr) == 0) {
        memcpy(mac, ifr.ifr_hwaddr.sa_data, 6);
        return;
    }
    uint8_t def[6] = { 0x48, 0x1C, 0xB9, 0x70, 0x11, 0xD9 };
    memcpy(mac, def, 6);
}

static inline ssize_t x2d_ad_eng_dp_send_eth(x2d_ad_engine_t *e, const uint8_t *eth, size_t elen) {
    struct sockaddr_ll sll;
    memset(&sll, 0, sizeof(sll));
    sll.sll_family = AF_PACKET;
    sll.sll_protocol = htons(X2D_AWDL_TX_ETHERTYPE);
    sll.sll_ifindex = e->ifindex;
    sll.sll_halen = 6;
    ssize_t w = sendto(e->pfd, eth, elen, MSG_DONTWAIT, (struct sockaddr *)&sll, sizeof(sll));
    if (w < 0 && (errno == EAGAIN || errno == ENOBUFS)) {
        usleep(400);
        w = sendto(e->pfd, eth, elen, MSG_DONTWAIT, (struct sockaddr *)&sll, sizeof(sll));
    }
    return w;
}

static inline void x2d_ad_eng_net6_flush(void *user) {
    x2d_ad_engine_t *e = (x2d_ad_engine_t *)user;
    if (e->dp_pend_len > 0) {
        e->dp_pend_eth[14] &= (uint8_t)~X2D_TX88B6_FLAG_MORE;
        ssize_t w = x2d_ad_eng_dp_send_eth(e, e->dp_pend_eth, e->dp_pend_len);
        if (w < 0) e->tx_err_cnt++;
        e->dp_pend_len = 0;
        e->dp_hold_cnt = 0;
    }
}

static inline void x2d_ad_eng_net6_pre_rtx(void *user) {
    x2d_ad_engine_t *e = (x2d_ad_engine_t *)user;
    x2d_ad_eng_net6_flush(user);
    if (!e->ampdu_active || !e->awdl.peer.valid) return;
    uint64_t now_ms = x2d_tls6_now_ms();
    if (now_ms >= e->last_bar_ms && (now_ms - e->last_bar_ms) < 10ULL) return;
    e->last_bar_ms = now_ms;
    uint8_t bar[24];
    size_t blen = x2d_awdl_build_bar(&e->awdl, e->awdl.peer.mac, 0u, e->ampdu_start_seq,
                                     bar, sizeof(bar));
    if (blen > 0 && x2d_awdl_tx_raw(e->ctl_fd, e->ifname, bar, blen, NULL) == 0) {
        e->bar_tx_cnt++;
    }
}

static inline int x2d_ad_eng_route_b_setup(x2d_ad_engine_t *e, const uint8_t peer_mac[6],
                                           volatile int *stop_flag) {
    e->ampdu_active = 0;
    e->scb_allocated = 0;
    e->addba_resp_ok = 0;
    e->addba_win_size = 0;
    e->last_bar_ms = 0;
    e->bar_tx_cnt = 0;

    x2d_ad2x_stats_t ast;
    memset(&ast, 0, sizeof(ast));
    int arc = x2d_awdl_ampdu_setup(e->ctl_fd, e->ifname, peer_mac, &ast);
    if (arc != 0 || ast.tx_rc < 0) {
        printf("[x2d-ad-eng] Route B SCB setup failed (rc=%d tx_rc=%d), using Route A\n",
               arc, ast.tx_rc);
        return -1;
    }
    e->scb_allocated = 1;
    e->ampdu_start_seq = (uint16_t)(((uint32_t)ast.tx_rc >> 16) & 0x0FFFU);

    uint8_t mif[512];
    size_t mlen = x2d_awdl_build_action(&e->awdl, X2D_AWDL_SUBTYPE_MIF,
                                        e->awdl.peer.last_phy_tx + 500U, mif, sizeof(mif));
    if (mlen > 0) (void)x2d_awdl_tx_raw(e->ctl_fd, e->ifname, mif, mlen, NULL);

    uint8_t addba_req[48];
    uint8_t dtok = 1U;
    size_t alen = x2d_awdl_build_addba_req(&e->awdl, peer_mac, dtok, 0U, 64U,
                                           e->ampdu_start_seq, addba_req, sizeof(addba_req));
    if (alen > 0) (void)x2d_awdl_tx_raw(e->ctl_fd, e->ifname, addba_req, alen, NULL);

    uint64_t w0 = x2d_tls6_now_ms();
    uint64_t last_tx = w0;
    while (!(stop_flag && *stop_flag) && (x2d_tls6_now_ms() - w0) < 1200ULL) {
        uint64_t now = x2d_tls6_now_ms();
        if (now - last_tx >= 180ULL) {
            last_tx = now;
            mlen = x2d_awdl_build_action(&e->awdl, X2D_AWDL_SUBTYPE_MIF,
                                         e->awdl.peer.last_phy_tx + 500U, mif, sizeof(mif));
            if (mlen > 0) (void)x2d_awdl_tx_raw(e->ctl_fd, e->ifname, mif, mlen, NULL);
            dtok = (uint8_t)((dtok % 63U) + 1U);
            alen = x2d_awdl_build_addba_req(&e->awdl, peer_mac, dtok, 0U, 64U,
                                            e->ampdu_start_seq, addba_req, sizeof(addba_req));
            if (alen > 0) (void)x2d_awdl_tx_raw(e->ctl_fd, e->ifname, addba_req, alen, NULL);
        }
        if (x2d_awdl_ampdu_query(e->ctl_fd, e->ifname, &ast) == 0 &&
            (((uint32_t)ast.tx_rc) & 0xFFU) == 1U) {
            e->ampdu_active = 1;
            e->addba_resp_ok = 1;
            e->addba_win_size = (uint16_t)(((uint32_t)ast.tx_rc >> 8) & 0xFFU);
            break;
        }
        usleep(12000);
    }
    printf("[x2d-ad-eng] Route B SCB: active=%d start_seq=%u win=%u tries=%u\n",
           e->ampdu_active, (unsigned)e->ampdu_start_seq,
           (unsigned)e->addba_win_size, (unsigned)dtok);
    fflush(stdout);
    return e->ampdu_active ? 1 : 0;
}

static inline void x2d_ad_eng_route_b_teardown(x2d_ad_engine_t *e) {
    if (!e || !e->scb_allocated) return;
    x2d_ad_eng_net6_flush(e);
    usleep(60000); /* Drain in-flight hardware TX FIFO before freeing temporary SCB */
    x2d_ad2x_stats_t qst;
    memset(&qst, 0, sizeof(qst));
    (void)x2d_awdl_ampdu_teardown(e->ctl_fd, e->ifname, &qst);
    e->scb_allocated = 0;
    e->ampdu_active = 0;
}

static inline int x2d_ad_eng_net6_tx(void *user, const uint8_t dst_mac[6],
                                     const uint8_t *ipv6_pkt, size_t ipv6_len) {
    x2d_ad_engine_t *e = (x2d_ad_engine_t *)user;
    uint8_t dot11[1600];
    size_t flen = x2d_awdl_encap_ipv6(&e->awdl, dst_mac, ipv6_pkt, ipv6_len, dot11, sizeof(dot11));
    if (flen == 0) return -1;

    int is_bulk = (!(dst_mac[0] & 1U) && ipv6_len > 72U);
    uint32_t rspec = is_bulk ? e->data_rspec : X2D_AWDL_RSPEC_6M;
    uint16_t tx_flags = (is_bulk && e->ampdu_active) ? X2D_TX88B6_FLAG_AMPDU : 0U;

    if (e->ampdu_active) {
        if (tx_flags & X2D_TX88B6_FLAG_AMPDU) {
            uint16_t aseq = (uint16_t)((e->ampdu_start_seq++ & 0x0FFFU) << 4);
            x2d_awdl_wr16(dot11 + 22, aseq);
        } else if (!(dst_mac[0] & 1U)) {
            dot11[24] = 1U; /* non-BA TID 1 for small control/ACK frames */
        }
    }

    uint8_t eth[1520];
    size_t elen = x2d_awdl_pack_tx88b6_flags(e->awdl.self_mac, tx_flags, rspec,
                                             dot11, flen, eth, sizeof(eth));
    if (elen == 0) { e->tx_err_cnt++; return -1; }

    if ((tx_flags & X2D_TX88B6_FLAG_AMPDU) && e->batch_max > 1U) {
        ssize_t n = (ssize_t)elen;
        if (e->dp_pend_len > 0) {
            if (e->dp_hold_cnt + 1U < e->batch_max) {
                e->dp_pend_eth[14] |= (uint8_t)X2D_TX88B6_FLAG_MORE;
                e->dp_hold_cnt++;
            } else {
                e->dp_pend_eth[14] &= (uint8_t)~X2D_TX88B6_FLAG_MORE;
                e->dp_hold_cnt = 0;
            }
            n = x2d_ad_eng_dp_send_eth(e, e->dp_pend_eth, e->dp_pend_len);
        }
        memcpy(e->dp_pend_eth, eth, elen);
        e->dp_pend_len = elen;
        e->tx_data_cnt++;
        return n >= 0 ? (int)ipv6_len : -1;
    }

    if (e->dp_pend_len > 0) x2d_ad_eng_net6_flush(e);
    ssize_t n = x2d_ad_eng_dp_send_eth(e, eth, elen);
    e->tx_data_cnt++;
    if (n < 0) e->tx_err_cnt++;
    return n >= 0 ? (int)ipv6_len : -1;
}

static inline x2d_ad_eng_peer_t *x2d_ad_eng_upsert_peer(x2d_ad_engine_t *e,
                                                        const uint8_t mac[6],
                                                        const uint8_t ipv6_opt[16],
                                                        uint16_t port,
                                                        int8_t rssi,
                                                        const char *instance_opt,
                                                        uint64_t now_ms) {
    int idx = -1, empty = -1, oldest_i = 0;
    uint64_t oldest_t = UINT64_MAX;
    for (unsigned i = 0; i < X2D_AD_ENG_MAX_PEERS; ++i) {
        if (e->peers[i].used && memcmp(e->peers[i].mac, mac, 6) == 0) {
            idx = (int)i;
            break;
        }
        if (!e->peers[i].used && empty < 0) empty = (int)i;
        if (e->peers[i].used && e->peers[i].last_seen_ms < oldest_t) {
            oldest_t = e->peers[i].last_seen_ms;
            oldest_i = (int)i;
        }
    }
    if (idx < 0) idx = (empty >= 0) ? empty : oldest_i;
    x2d_ad_eng_peer_t *p = &e->peers[idx];
    int is_new = (!p->used || memcmp(p->mac, mac, 6) != 0);
    if (is_new) {
        memset(p, 0, sizeof(*p));
        p->used = 1;
        memcpy(p->mac, mac, 6);
        x2d_net6_mac_to_ll(mac, p->ipv6);
        p->rssi = -55;
        p->device_kind = X2D_AD_ENG_DEV_PHONE;
    }
    p->last_seen_ms = now_ms;
    if (ipv6_opt) memcpy(p->ipv6, ipv6_opt, 16);
    if (port > 0) p->port = port;
    if (rssi < 0) p->rssi = rssi;
    if (instance_opt && instance_opt[0] && !p->instance[0]) {
        snprintf(p->instance, sizeof(p->instance), "%s", instance_opt);
    }
    if (!p->name[0]) {
        if (p->instance[0]) snprintf(p->name, sizeof(p->name), "Apple (%s)", p->instance);
        else snprintf(p->name, sizeof(p->name), "Apple %02X:%02X", mac[4], mac[5]);
    }
    return p;
}

static inline void x2d_ad_eng_udp_rx(void *user, const uint8_t src_ip[16], uint16_t sport,
                                     uint16_t dport, const uint8_t *payload, size_t len) {
    (void)src_ip;
    x2d_ad_engine_t *e = (x2d_ad_engine_t *)user;
    if (sport != 5353u && dport != 5353u) return;
    e->mdns_tmp_cnt = 0;
    (void)x2d_airdrop_mdns_parse_packet(payload, len, e->mdns_tmp, &e->mdns_tmp_cnt, 8);
}

static inline void x2d_ad_eng_poll_rx_cb(void *user, int timeout_ms) {
    x2d_ad_engine_t *e = (x2d_ad_engine_t *)user;
    if (!e || e->pfd < 0) return;

    uint8_t buf[2048];
    struct pollfd p = { .fd = e->pfd, .events = POLLIN };
    if (poll(&p, 1, timeout_ms) > 0 && (p.revents & POLLIN)) {
        for (int burst = 0; burst < 64; ++burst) {
            ssize_t n = recv(e->pfd, buf, sizeof(buf), MSG_DONTWAIT);
            if (n < 26) break;
            x2d_awdl_rx_meta_t meta;
            if (!x2d_awdl_unpack_eth88b5(buf, (size_t)n, &meta)) continue;

            if (meta.flags == X2D_AWDL_FLAG_MGMT) {
                /* Multi-peer isolation: ignore AWDL action frames from unrelated Apple devices */
                if (meta.dot11_len < 16 || memcmp(meta.dot11 + 10, e->n6.tcp.peer_mac, 6) != 0) {
                    continue;
                }
                e->n6.tcp.last_peer_rx_ms = x2d_tls6_now_ms();
                uint8_t stype = 0xFF;
                if (x2d_awdl_parse_action(&e->awdl, meta.rx_tsf, meta.dot11, meta.dot11_len, &stype)) {
                    uint64_t mnow = x2d_tls6_now_ms();
                    uint64_t m_int = (e->n6.tcp.state == X2D_TCP_ESTABLISHED && e->n6.tcp.tx_len > 0)
                                     ? 200ULL : 40ULL;
                    if (mnow - e->last_mgmt_reply_ms >= m_int) {
                        e->last_mgmt_reply_ms = mnow;
                        uint32_t phy_tx = e->awdl.peer.last_phy_tx + 500U;
                        uint8_t act[512];
                        if (e->n6.tcp.state != X2D_TCP_ESTABLISHED || e->n6.tcp.tx_len == 0) {
                            size_t plen = x2d_awdl_build_action(&e->awdl, X2D_AWDL_SUBTYPE_PSF,
                                                                phy_tx, act, sizeof(act));
                            if (plen > 0) (void)x2d_awdl_tx_raw(e->ctl_fd, e->ifname, act, plen, NULL);
                        }
                        size_t mlen = x2d_awdl_build_action(&e->awdl, X2D_AWDL_SUBTYPE_MIF,
                                                            phy_tx + 300U, act, sizeof(act));
                        if (mlen > 0) (void)x2d_awdl_tx_raw(e->ctl_fd, e->ifname, act, mlen, NULL);
                    }
                    /* Fire pending TCP SYN or stalled unacked window immediately inside peer AW */
                    if (e->n6.tcp.state == X2D_TCP_SYN_SENT) {
                        (void)x2d_net6_tcp_send_raw_seq(&e->n6, e->n6.tcp.snd_una, X2D_TCP_SYN, NULL, 0);
                    } else if (e->n6.tcp.state == X2D_TCP_ESTABLISHED && e->n6.tcp.tx_len > 0) {
                        if (e->n6.tcp.snd_una == e->stall_una &&
                            e->stall_since_ms > 0ULL &&
                            (mnow - e->stall_since_ms) >= 20ULL &&
                            (mnow - e->n6.tcp.last_rtx_ms) >= 20ULL) {
                            (void)x2d_net6_tcp_retransmit_n(&e->n6, 16U);
                            e->n6.tcp.last_rtx_ms = mnow;
                            e->n6.tcp.last_rtx_una = e->n6.tcp.snd_una;
                        }
                    }
                }
            } else if (meta.flags == X2D_AWDL_FLAG_DATA) {
                uint8_t smac[6];
                const uint8_t *ip6 = NULL;
                size_t ip6_len = 0;
                size_t decap_cur = 0;
                int l2_checked = 0;
                while (x2d_awdl_decap_ipv6_next(meta.dot11, meta.dot11_len, &decap_cur, smac, &ip6, &ip6_len)) {
                    if (memcmp(smac, e->n6.tcp.peer_mac, 6) != 0) continue;
                    e->n6.tcp.last_peer_rx_ms = x2d_tls6_now_ms();
                    if (!l2_checked) {
                        l2_checked = 1;
                        if (meta.dot11_len >= 24u) {
                            uint16_t dseq = (uint16_t)((meta.dot11[22] | ((uint16_t)meta.dot11[23] << 8)) >> 4);
                            int is_dup = 0;
                            for (uint8_t k = 0; k < e->rx_seq_cnt; ++k) {
                                if (e->rx_seq_ring[k] == dseq) { is_dup = 1; break; }
                            }
                            if (is_dup) break;
                            e->rx_seq_ring[e->rx_seq_pos] = dseq;
                            e->rx_seq_pos = (uint8_t)((e->rx_seq_pos + 1u) & 15u);
                            if (e->rx_seq_cnt < 16u) e->rx_seq_cnt++;
                        }
                    }
                    x2d_net6_input(&e->n6, smac, ip6, ip6_len);
                }
            }
        }
    }

    /* Adaptive MCS rate controller (100% aligned with verified 5+ MB/s x2d_awdl_ctl baseline): */
    uint64_t now_s = x2d_tls6_now_ms();
    if (e->n6.tcp.state == X2D_TCP_ESTABLISHED && e->n6.tcp.tx_len > 0) {
        size_t n_rates = sizeof(X2D_AD_ENG_RATE_LADDER) / sizeof(X2D_AD_ENG_RATE_LADDER[0]);
        if (e->rate_win_ms == 0ULL) {
            e->rate_win_ms = now_s;
            e->rate_win_tx = e->tx_data_cnt;
            e->rate_win_rtx = e->n6.tcp.rtx_cnt;
        }
        if (e->n6.tcp.snd_una != e->stall_una || e->stall_since_ms == 0ULL) {
            e->stall_una = e->n6.tcp.snd_una;
            e->stall_rtx_base = e->n6.tcp.rtx_cnt;
            e->stall_since_ms = now_s;
        }
        int step_down = 0;
        int hard_stall = ((now_s - e->stall_since_ms) >= 2000ULL &&
                          (e->n6.tcp.rtx_cnt - e->stall_rtx_base) >= 80U &&
                          (now_s - e->n6.tcp.last_peer_rx_ms) < 250ULL);
        if (hard_stall) {
            step_down = 1;
        } else if ((now_s - e->rate_win_ms) >= 800ULL) {
            uint32_t d_tx  = e->tx_data_cnt - e->rate_win_tx;
            uint32_t d_rtx = e->n6.tcp.rtx_cnt - e->rate_win_rtx;
            if (d_tx >= 128U) {
                if (d_rtx * 100U >= d_tx * 20U && e->rate_idx < 3U) {
                    step_down = 1;
                    e->rate_clean_wins = 0;
                } else if (d_rtx * 100U <= d_tx * 2U && d_tx >= 300U) {
                    if (++e->rate_clean_wins >= 2U && e->rate_idx > 0u) {
                        e->rate_idx--;
                        e->data_rspec = X2D_AD_ENG_RATE_LADDER[e->rate_idx];
                        e->rate_clean_wins = 0;
                        printf("[x2d-ad-eng] [RATE-UP] rtx=%u/%u -> rspec=0x%08x (idx=%u)\n",
                               d_rtx, d_tx, e->data_rspec, (unsigned)e->rate_idx);
                        fflush(stdout);
                    }
                } else {
                    e->rate_clean_wins = 0;
                }
                e->rate_win_ms  = now_s;
                e->rate_win_tx  = e->tx_data_cnt;
                e->rate_win_rtx = e->n6.tcp.rtx_cnt;
            }
        }
        if (step_down && (size_t)e->rate_idx + 1U < n_rates) {
            e->rate_idx++;
            e->data_rspec = X2D_AD_ENG_RATE_LADDER[e->rate_idx];
            e->stall_since_ms = now_s;
            e->stall_rtx_base = e->n6.tcp.rtx_cnt;
            e->rate_win_ms = now_s;
            e->rate_win_tx = e->tx_data_cnt;
            e->rate_win_rtx = e->n6.tcp.rtx_cnt;
            printf("[x2d-ad-eng] [RATE-DOWN] %s -> rspec=0x%08x (idx=%u)\n",
                   hard_stall ? "hard-stall" : "high-rtx", e->data_rspec, (unsigned)e->rate_idx);
            fflush(stdout);
        }
    }
}

#ifndef X2D_AD_ENG_ROUTE2_FW_PATH
#define X2D_AD_ENG_ROUTE2_FW_PATH "/data/misc/wifi/fw_bcm43752a2_ag.bin"
#endif
#ifndef X2D_AD_ENG_FW_PARAM_PATH
#define X2D_AD_ENG_FW_PARAM_PATH  "/sys/module/bcmdhd/parameters/firmware_path"
#endif

static inline int x2d_ad_eng_is_route2_fw_loaded(void) {
    int fd = open(X2D_AD_ENG_FW_PARAM_PATH, O_RDONLY);
    if (fd < 0) return 0;
    char buf[160];
    ssize_t n = read(fd, buf, sizeof(buf) - 1u);
    close(fd);
    if (n <= 0) return 0;
    buf[n] = '\0';
    return strstr(buf, X2D_AD_ENG_ROUTE2_FW_PATH) != NULL;
}

static inline void x2d_ad_eng_stop_hostapd_sync(void) {
    if (system("pidof hostapd >/dev/null 2>&1") != 0) return;
    (void)system("kill $(pidof hostapd) 2>/dev/null; true");
    for (int i = 0; i < 15; ++i) {
        usleep(100000);
        if (system("pidof hostapd >/dev/null 2>&1") != 0) break;
    }
    if (system("pidof hostapd >/dev/null 2>&1") == 0) {
        (void)system("kill -9 $(pidof hostapd) 2>/dev/null; true");
        usleep(150000);
    }
}

/* Single canonical wlan0 reset used on every radio-mode boundary (hostapd <-> AWDL).
 * Stops hostapd synchronously, bounces wlan0 to clear any residual cfg80211/wl state in
 * bcmdhd, hot-loads Route 2 Wi-Fi firmware ONCE per boot (never unloaded until reboot),
 * and waits passively for firmware init without ever hammering wl ioctls. */
static inline int x2d_ad_eng_reset_wlan0_clean(const char *ifname, int set_ap_ip) {
    x2d_ad_eng_stop_hostapd_sync();

    char cmd[192];
    snprintf(cmd, sizeof(cmd), "ip link set %s down 2>/dev/null", ifname);
    (void)system(cmd);
    usleep(250000);

    if (!x2d_ad_eng_is_route2_fw_loaded()) {
        if (access(X2D_AD_ENG_ROUTE2_FW_PATH, R_OK) != 0) {
            fprintf(stderr, "[x2d-ad-eng] Route 2 FW missing at %s\n", X2D_AD_ENG_ROUTE2_FW_PATH);
        } else {
            int fd = open(X2D_AD_ENG_FW_PARAM_PATH, O_WRONLY);
            if (fd < 0) {
                fprintf(stderr, "[x2d-ad-eng] open(%s) failed: %s\n",
                        X2D_AD_ENG_FW_PARAM_PATH, strerror(errno));
            } else {
                size_t plen = strlen(X2D_AD_ENG_ROUTE2_FW_PATH);
                if (write(fd, X2D_AD_ENG_ROUTE2_FW_PATH, plen) == (ssize_t)plen) {
                    printf("[x2d-ad-eng] Hot-loaded Route 2 Wi-Fi firmware (%s; kept until reboot)\n",
                           X2D_AD_ENG_ROUTE2_FW_PATH);
                    fflush(stdout);
                } else {
                    fprintf(stderr, "[x2d-ad-eng] write(%s) failed: %s\n",
                            X2D_AD_ENG_FW_PARAM_PATH, strerror(errno));
                }
                close(fd);
                usleep(200000);
            }
        }
    }

    if (set_ap_ip) {
        snprintf(cmd, sizeof(cmd), "ifconfig %s 192.168.2.1 netmask 255.255.255.0 up 2>/dev/null", ifname);
    } else {
        snprintf(cmd, sizeof(cmd), "ip link set %s up 2>/dev/null", ifname);
    }
    (void)system(cmd);
    usleep(1000000);
    return 0;
}

static inline void x2d_ad_eng_apply_awdl_radio(const char *ifname, uint8_t ch) {
    char cmd[512];
    snprintf(cmd, sizeof(cmd),
             "wl -i %s down 2>/dev/null; wl -i %s mpc 0 2>/dev/null; wl -i %s ap 1 2>/dev/null; "
             "wl -i %s country US 2>/dev/null; wl -i %s chanspec %u/80 2>/dev/null; "
             "wl -i %s up 2>/dev/null; wl -i %s ssid X2D_AWDL 2>/dev/null; wl -i %s bss up 2>/dev/null; "
             "wl -i %s wme_ac ap be aifsn 1 ecwmin 1 ecwmax 2 txop 0x5e 2>/dev/null",
             ifname, ifname, ifname, ifname, ifname,
             (unsigned)ch, ifname, ifname, ifname, ifname);
    (void)system(cmd);
    usleep(200000);
}

/* Enter AWDL radio mode + start Apple Continuity 0x05 BLE wake beacon.
 * Always resets wlan0 cleanly first so hostapd/cfg80211 teardown can never leave bss down. */
static inline int x2d_ad_engine_enter(x2d_ad_engine_t *e, const char *ifname, uint8_t ch) {
    if (!e) return -1;
    memset(e, 0, sizeof(*e));
    e->ctl_fd = -1;
    e->pfd = -1;
    e->channel = ch ? ch : X2D_AD_ENG_DEFAULT_CH;
    snprintf(e->ifname, sizeof(e->ifname), "%s", (ifname && ifname[0]) ? ifname : "wlan0");

    (void)x2d_ad_eng_reset_wlan0_clean(e->ifname, 0);
    x2d_ad_eng_apply_awdl_radio(e->ifname, e->channel);

    e->ctl_fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (e->ctl_fd < 0) return -2;

    /* Patiently wait up to ~2.5s for bcmdhd Route 2 firmware to accept SET_MONITOR
     * (handles cold boot when Settings -> Wi-Fi was just enabled by Share UI). */
    x2d_ad2x_stats_t st;
    int mon_ok = 0;
    for (int tries = 0; tries < 10; ++tries) {
        if (x2d_ad2x_ioctl(e->ctl_fd, e->ifname, X2D_AD2X_SET_MONITOR, 1u, NULL, 0u, &st) == 0) {
            mon_ok = 1;
            break;
        }
        if (tries == 3 || tries == 6) {
            x2d_ad_eng_apply_awdl_radio(e->ifname, e->channel);
        } else {
            usleep(250000);
        }
    }
    if (!mon_ok) {
        close(e->ctl_fd);
        e->ctl_fd = -1;
        return -4;
    }
    e->mon_on = 1;

    e->pfd = x2d_ad_eng_open_af_packet(e->ifname);
    if (e->pfd < 0) {
        (void)x2d_ad2x_ioctl(e->ctl_fd, e->ifname, X2D_AD2X_SET_MONITOR, 0u, NULL, 0u, NULL);
        e->mon_on = 0;
        close(e->ctl_fd);
        e->ctl_fd = -1;
        return -3;
    }
    e->ifindex = (int)if_nametoindex(e->ifname);
    x2d_ad_eng_get_self_mac(e->ctl_fd, e->ifname, e->self_mac);

    x2d_awdl_init(&e->awdl, e->self_mac, X2D_AD_ENG_DEFAULT_HOST);
    e->awdl.social_ch = e->channel;
    e->awdl.profile = 1u;

    x2d_net6_init(&e->n6, e->self_mac, x2d_ad_eng_net6_tx, x2d_ad_eng_udp_rx, e);
    e->n6.tx_flush_cb = x2d_ad_eng_net6_flush;
    e->n6.pre_rtx_cb  = x2d_ad_eng_net6_pre_rtx;

    e->rate_idx = 1u; /* VHT80 2SS MCS5 default */
    e->data_rspec = X2D_AD_ENG_RATE_LADDER[e->rate_idx];
    e->batch_max = 32u;

    if (x2d_tls6_api_load(&e->tls_api) == 0) {
        e->tls_loaded = 1;
    }

    /* Start Apple Continuity Type 0x05 BLE AirDrop wake beacon directly via BSA UIPC */
    if (x2d_airdrop_ble_start_wake(X2D_AIRDROP_BSA_SOCKET_PATH, 0) == 0) {
        e->ble_on = 1;
        e->last_ble_refresh_ms = x2d_tls6_now_ms();
    }

    e->active = 1;
    printf("[x2d-ad-eng] Entered AWDL ch=%u/80 mon=1 ble_wake=%d tls=%d\n",
           (unsigned)e->channel, e->ble_on, e->tls_loaded);
    fflush(stdout);
    return 0;
}

static inline void x2d_ad_engine_leave(x2d_ad_engine_t *e) {
    if (!e || !e->active) return;
    x2d_ad_eng_route_b_teardown(e);
    if (e->mon_on && e->ctl_fd >= 0) {
        x2d_ad2x_stats_t st;
        (void)x2d_ad2x_ioctl(e->ctl_fd, e->ifname, X2D_AD2X_SET_MONITOR, 0u, NULL, 0u, &st);
        e->mon_on = 0;
    }
    if (e->ble_on) {
        (void)x2d_airdrop_ble_stop_wake(X2D_AIRDROP_BSA_SOCKET_PATH);
        e->ble_on = 0;
    }
    if (e->tls_loaded) {
        x2d_tls6_api_unload(&e->tls_api);
        e->tls_loaded = 0;
    }
    if (e->pfd >= 0) { close(e->pfd); e->pfd = -1; }
    if (e->ctl_fd >= 0) { close(e->ctl_fd); e->ctl_fd = -1; }

    /* Keep wlan0 link UP (do not ip link down) so bcmdhd stays warm with Route 2 FW
     * and reopening the Share page never triggers a firmware reset race. */
    char cmd[256];
    snprintf(cmd, sizeof(cmd),
             "wl -i %s bss down 2>/dev/null; wl -i %s down 2>/dev/null; "
             "wl -i %s ap 0 2>/dev/null",
             e->ifname, e->ifname, e->ifname);
    (void)system(cmd);
    usleep(150000);

    e->active = 0;
    printf("[x2d-ad-eng] Left AWDL mode cleanly\n");
    fflush(stdout);
}

/* Perform one bounded AWDL + mDNS discovery cycle (~duration_ms) and opportunistically
 * resolve real Apple ReceiverComputerName + ReceiverModelName via lightweight /Discover. */
static inline void x2d_ad_engine_scan_step(x2d_ad_engine_t *e, int duration_ms,
                                           volatile int *abort_flag) {
    if (!e || !e->active) return;
    uint64_t t_end = x2d_tls6_now_ms() + (uint64_t)(duration_ms > 0 ? duration_ms : 400);

    /* Periodically refresh BLE AirDrop wake beacon every 12s while scanning */
    uint64_t now_ms = x2d_tls6_now_ms();
    if (!e->ble_on || now_ms - e->last_ble_refresh_ms >= 12000ULL) {
        if (x2d_airdrop_ble_start_wake(X2D_AIRDROP_BSA_SOCKET_PATH, 0) == 0) {
            e->ble_on = 1;
            e->last_ble_refresh_ms = now_ms;
        }
    }

    uint8_t mdns_q[128];
    int mdns_qlen = x2d_airdrop_mdns_build_query(mdns_q, sizeof(mdns_q), 1);
    uint8_t buf[2048];

    while (x2d_tls6_now_ms() < t_end) {
        if (abort_flag && *abort_flag) return;
        struct pollfd p = { .fd = e->pfd, .events = POLLIN };
        if (poll(&p, 1, 50) <= 0 || !(p.revents & POLLIN)) continue;

        ssize_t n = recv(e->pfd, buf, sizeof(buf), 0);
        x2d_awdl_rx_meta_t meta;
        if (n < 26 || !x2d_awdl_unpack_eth88b5(buf, (size_t)n, &meta)) continue;
        now_ms = x2d_tls6_now_ms();

        if (meta.flags == X2D_AWDL_FLAG_MGMT) {
            uint8_t stype = 0xFF;
            if (x2d_awdl_parse_action(&e->awdl, meta.rx_tsf, meta.dot11, meta.dot11_len, &stype)) {
                uint8_t slot = 0;
                uint32_t wait_us = 0;
                uint8_t active_ch = x2d_awdl_calc_slot(&e->awdl.peer, meta.rx_tsf, e->channel, &slot, &wait_us);
                if (active_ch == e->channel || stype == X2D_AWDL_SUBTYPE_MIF) {
                    if (now_ms - e->last_mdns_ms >= 250ULL) {
                        e->last_mdns_ms = now_ms;
                        uint8_t act[512];
                        size_t alen = x2d_awdl_build_action(&e->awdl, X2D_AWDL_SUBTYPE_MIF,
                                                            e->awdl.peer.last_phy_tx + 500U, act, sizeof(act));
                        if (alen > 0) (void)x2d_awdl_tx_raw(e->ctl_fd, e->ifname, act, alen, NULL);
                        if (mdns_qlen > 0) {
                            uint8_t pip[16];
                            x2d_net6_mac_to_ll(e->awdl.peer.mac, pip);
                            x2d_net6_send_udp(&e->n6, X2D_AWDL_MDNS_MAC, X2D_IPV6_MDNS_MCAST,
                                              5353, 5353, mdns_q, (size_t)mdns_qlen);
                            x2d_net6_send_udp(&e->n6, e->awdl.peer.mac, pip,
                                              5353, 5353, mdns_q, (size_t)mdns_qlen);
                        }
                    }
                }
                if (e->awdl.peer.has_airdrop_svc && e->awdl.peer.airdrop_port > 0) {
                    x2d_ad_eng_upsert_peer(e, e->awdl.peer.mac, NULL,
                                           e->awdl.peer.airdrop_port, -50, NULL, now_ms);
                }
            }
        } else if (meta.flags == X2D_AWDL_FLAG_DATA) {
            uint8_t smac[6];
            const uint8_t *ip6 = NULL;
            size_t ip6_len = 0;
            if (x2d_awdl_decap_ipv6(meta.dot11, meta.dot11_len, smac, &ip6, &ip6_len)) {
                e->mdns_tmp_cnt = 0;
                x2d_net6_input(&e->n6, smac, ip6, ip6_len);
                uint8_t smac_ip[16];
                x2d_net6_mac_to_ll(smac, smac_ip);
                for (size_t k = 0; k < e->mdns_tmp_cnt; ++k) {
                    if (e->mdns_tmp[k].port == 0) continue;
                    if (e->mdns_tmp[k].has_ipv6 && memcmp(e->mdns_tmp[k].ipv6, smac_ip, 16) != 0) {
                        continue;
                    }
                    x2d_ad_eng_upsert_peer(e, smac,
                                           e->mdns_tmp[k].has_ipv6 ? e->mdns_tmp[k].ipv6 : smac_ip,
                                           e->mdns_tmp[k].port, -48,
                                           e->mdns_tmp[k].instance, now_ms);
                }
            }
        }
    }

    /* Prune stale peers (> 18s unseen) */
    now_ms = x2d_tls6_now_ms();
    for (unsigned i = 0; i < X2D_AD_ENG_MAX_PEERS; ++i) {
        if (e->peers[i].used && now_ms > e->peers[i].last_seen_ms + 18000ULL) {
            e->peers[i].used = 0;
        }
    }

    /* Resolve real Apple ReceiverComputerName + ReceiverModelName via zero-prompt /Discover
     * for at most 1 unresolved peer per scan step so discovery stays snappy. */
    if (!e->tls_loaded || (abort_flag && *abort_flag)) return;
    for (unsigned i = 0; i < X2D_AD_ENG_MAX_PEERS; ++i) {
        x2d_ad_eng_peer_t *p = &e->peers[i];
        if (!p->used || p->name_resolved || p->port == 0 || p->discover_tries >= 3u) continue;
        if (p->last_discover_ms > 0 && now_ms < p->last_discover_ms + 2000ULL) continue;

        p->last_discover_ms = now_ms;
        p->discover_tries++;

        /* Drain stale RX before short TLS /Discover */
        while (recv(e->pfd, buf, sizeof(buf), MSG_DONTWAIT) > 0) {}

        x2d_tls6_opener_ctx_t opener;
        memset(&opener, 0, sizeof(opener));
        opener.api             = &e->tls_api;
        opener.n6              = &e->n6;
        memcpy(opener.peer_mac, p->mac, 6);
        memcpy(opener.peer_ip, p->ipv6, 16);
        opener.peer_port       = p->port;
        opener.next_local_port = (uint16_t)(42000U + (((unsigned)now_ms * 131U + i * 17U) % 18000U));
        opener.next_isn        = (uint32_t)now_ms ^ 0x5A1234A5U;
        opener.poll_rx         = x2d_ad_eng_poll_rx_cb;
        opener.poll_user       = e;

        char rname[64] = "", rmodel[64] = "";
        int http = x2d_airdrop_discover_peer_with_opener(
            x2d_tls6_opener_cb, &opener, 4, rname, sizeof(rname), rmodel, sizeof(rmodel));
        /* Only mark resolved when peer actually returns ReceiverComputerName (excludes Contacts-Only peers) */
        if (http == 200 && rname[0]) {
            snprintf(p->name, sizeof(p->name), "%s", rname);
            if (rmodel[0]) snprintf(p->model, sizeof(p->model), "%s", rmodel);
            p->device_kind = x2d_ad_classify_apple_kind(p->model, p->name);
            p->name_resolved = 1;
            p->last_seen_ms = x2d_tls6_now_ms();
            printf("[x2d-ad-eng] Resolved peer %02X:%02X:%02X:%02X:%02X:%02X -> '%s' (%s, kind=%u)\n",
                   p->mac[0], p->mac[1], p->mac[2], p->mac[3], p->mac[4], p->mac[5],
                   p->name, p->model, (unsigned)p->device_kind);
            fflush(stdout);
        }
        break;
    }
}

/* Send a single photo over AirDrop with Route B hardware A-MPDU & live progress callbacks.
 * Returns 0 on success, X2D_AD_ERR_REJECTED if user declined, X2D_AD_ERR_ABORTED if cancelled,
 * or negative error code. */
static inline int x2d_ad_engine_send_file(x2d_ad_engine_t *e, const uint8_t target_mac[6],
                                          const char *file_path,
                                          x2d_ad_progress_fn on_progress, void *progress_ctx,
                                          volatile int *stop_flag) {
    if (!e || !e->active || !e->tls_loaded || !target_mac || !file_path) return -10;

    uint8_t target_ip[16];
    uint16_t target_port = X2D_AD_ENG_DEFAULT_PORT;
    x2d_net6_mac_to_ll(target_mac, target_ip);
    for (unsigned i = 0; i < X2D_AD_ENG_MAX_PEERS; ++i) {
        if (e->peers[i].used && memcmp(e->peers[i].mac, target_mac, 6) == 0) {
            memcpy(target_ip, e->peers[i].ipv6, 16);
            if (e->peers[i].port > 0) target_port = e->peers[i].port;
            break;
        }
    }

    /* Reset rate ladder & counters cleanly for this transfer */
    e->rate_idx = 1u; /* VHT80 2SS MCS5 */
    e->data_rspec = X2D_AD_ENG_RATE_LADDER[e->rate_idx];
    e->rate_clean_wins = 0;
    e->rate_win_ms = 0;
    e->stall_since_ms = 0;
    e->tx_data_cnt = 0;
    e->tx_err_cnt = 0;
    e->rx_seq_cnt = 0;
    e->rx_seq_pos = 0;

    const char *files[1] = { file_path };
    struct X2dAirDropSendResult res;
    int rc = -1;
    uint64_t t0 = x2d_tls6_now_ms();

    for (int attempt = 0; attempt < 2; ++attempt) {
        uint8_t drain[2048];
        while (recv(e->pfd, drain, sizeof(drain), MSG_DONTWAIT) > 0) {}

        if (!e->ampdu_active) {
            if (e->scb_allocated) x2d_ad_eng_route_b_teardown(e);
            (void)x2d_ad_eng_route_b_setup(e, target_mac, stop_flag);
        }

        x2d_tls6_opener_ctx_t opener;
        memset(&opener, 0, sizeof(opener));
        opener.api             = &e->tls_api;
        opener.n6              = &e->n6;
        memcpy(opener.peer_mac, target_mac, 6);
        memcpy(opener.peer_ip, target_ip, 16);
        opener.peer_port       = target_port;
        uint64_t now_ms        = x2d_tls6_now_ms();
        opener.next_local_port = (uint16_t)(40000U + (((unsigned)now_ms * 131U + (unsigned)getpid() + (unsigned)attempt * 97U) % 20000U));
        opener.next_isn        = (uint32_t)now_ms ^ (0xA55A1234U + (uint32_t)attempt * 0x10101U);
        opener.poll_rx         = x2d_ad_eng_poll_rx_cb;
        opener.poll_user       = e;

        memset(&res, 0, sizeof(res));
        t0 = x2d_tls6_now_ms();
        rc = x2d_airdrop_send_files_with_opener_ex(
            x2d_tls6_opener_cb, &opener, X2D_AD_ENG_SENDER_NAME, files, 1,
            on_progress, progress_ctx, stop_flag, &res);

        /* Auto-retry once if a transient AWDL channel sleep caused /Discover to fail before /Ask */
        if (rc == 0 || rc == X2D_AD_ERR_REJECTED || rc == X2D_AD_ERR_ABORTED ||
            res.ask_http != 0 || (stop_flag && *stop_flag)) {
            break;
        }
        printf("[x2d-ad-eng] Pre-/Ask transient failure (rc=%d disc=%d), retrying once...\n",
               rc, res.discover_http);
        fflush(stdout);
        usleep(200000);
    }
    uint64_t dt = x2d_tls6_now_ms() - t0;
    if (dt == 0) dt = 1;
    printf("[x2d-ad-eng] SEND rc=%d disc=%d ask=%d up=%d wire=%llu B in %llu ms (%.2f MB/s) tx=%u err=%u rtx=%u bar=%u ridx=%u rspec=0x%08x\n",
           rc, res.discover_http, res.ask_http, res.upload_http,
           (unsigned long long)res.uploaded_wire_bytes, (unsigned long long)dt,
           ((double)res.uploaded_wire_bytes / (double)dt) / 1024.0,
           e->tx_data_cnt, e->tx_err_cnt, e->n6.tcp.rtx_cnt, e->bar_tx_cnt,
           (unsigned)e->rate_idx, e->data_rspec);
    fflush(stdout);

    x2d_ad_eng_route_b_teardown(e);

    /* Update peer name/model if /Discover during send returned fresher details */
    if (res.receiver_name[0]) {
        for (unsigned i = 0; i < X2D_AD_ENG_MAX_PEERS; ++i) {
            if (e->peers[i].used && memcmp(e->peers[i].mac, target_mac, 6) == 0) {
                snprintf(e->peers[i].name, sizeof(e->peers[i].name), "%s", res.receiver_name);
                if (res.receiver_model[0]) {
                    snprintf(e->peers[i].model, sizeof(e->peers[i].model), "%s", res.receiver_model);
                }
                e->peers[i].device_kind = x2d_ad_classify_apple_kind(e->peers[i].model, e->peers[i].name);
                e->peers[i].name_resolved = 1;
                e->peers[i].last_seen_ms = x2d_tls6_now_ms();
                break;
            }
        }
    }
    return rc;
}

#endif /* X2D_AIRDROP_ENGINE_H */
