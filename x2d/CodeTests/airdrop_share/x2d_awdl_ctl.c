/*
 * x2d_awdl_ctl.c — Control, raw 802.11 TX, live AWDL sniffer & AirDrop mDNS discovery tool
 *
 * Usage:
 *   x2d_awdl_ctl <ifname> stats
 *   x2d_awdl_ctl <ifname> monitor <0|1|2>
 *   x2d_awdl_ctl <ifname> txpsf [ch]
 *   x2d_awdl_ctl <ifname> sniff <seconds> [mode]
 *   x2d_awdl_ctl <ifname> discover <seconds> [ch]
 */
#define _GNU_SOURCE
#include <arpa/inet.h>
#include <errno.h>
#include <linux/if_ether.h>
#include <linux/if_packet.h>
#include <net/if.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include "x2d_airdrop_awdl.h"
#include "x2d_airdrop_net6.h"
#include "x2d_airdrop_mdns.h"
#include "x2d_airdrop_tls6.h"

static void print_stats(const char *tag, const x2d_ad2x_stats_t *st) {
    uint64_t tsf = ((uint64_t)st->tsf_high << 32) | st->tsf_low;
    printf("[%s] TSF=%llu us macctl=0x%08x mode=%u rx_total=%u rx_awdl=%u tx_rc=%d\n",
           tag, (unsigned long long)tsf, st->maccontrol, st->mode,
           st->rx_total, st->rx_awdl, st->tx_rc);
}

static int open_af_packet(const char *ifname) {
    /* Bind specifically to EtherType 0x88B5 (RX from firmware) so outgoing
     * 0x88B6 Data-Plane TX frames are never looped back into our RX queue. */
    int pfd = socket(AF_PACKET, SOCK_RAW, htons(X2D_AWDL_ETHERTYPE));
    if (pfd < 0) {
        perror("socket(AF_PACKET)");
        return -1;
    }
    struct ifreq ifr;
    memset(&ifr, 0, sizeof(ifr));
    strncpy(ifr.ifr_name, ifname, IFNAMSIZ - 1);
    if (ioctl(pfd, SIOCGIFINDEX, &ifr) < 0) {
        perror("SIOCGIFINDEX");
        close(pfd);
        return -1;
    }
    struct sockaddr_ll sll;
    memset(&sll, 0, sizeof(sll));
    sll.sll_family = AF_PACKET;
    sll.sll_protocol = htons(X2D_AWDL_ETHERTYPE);
    sll.sll_ifindex = ifr.ifr_ifindex;
    if (bind(pfd, (struct sockaddr *)&sll, sizeof(sll)) < 0) {
        perror("bind(AF_PACKET)");
        close(pfd);
        return -1;
    }
    int buf_sz = 524288;
    setsockopt(pfd, SOL_SOCKET, SO_RCVBUF, &buf_sz, sizeof(buf_sz));
    setsockopt(pfd, SOL_SOCKET, SO_SNDBUF, &buf_sz, sizeof(buf_sz));
    return pfd;
}

typedef struct {
    int ctl_fd;
    int pfd;
    int ifindex;
    int tx_mode;       /* 0 = AF_PACKET 0x88B6 data-plane (default), 1 = AD2X ioctl */
    uint32_t tx_pace_us;
    const char *ifname;
    x2d_awdl_ctx_t awdl;
    struct X2dAirDropPeer peers[8];
    size_t peer_count;
    unsigned tx_data_cnt;
    unsigned tx_err_cnt;
    unsigned rx_udp_cnt;
    unsigned rx_mgmt_cnt;
    unsigned rx_data_raw;
    unsigned rx_data_dup;
    unsigned rx_decap_fail;
    uint16_t rx_seq_ring[16];
    uint8_t  rx_seq_pos;
    uint8_t  rx_seq_cnt;
    uint32_t data_rspec;
    int      auto_rate;
    uint8_t  rate_idx;
    uint32_t stall_una;
    uint32_t stall_rtx_base;
    uint64_t stall_since_ms;
    uint32_t rate_good_una;
    uint32_t batch_max;
    uint8_t  batch_buf[7900];
    size_t   batch_len;
    uint32_t batch_cnt;
    uint8_t  mmsg_frames[16][1520];
    size_t   mmsg_lens[16];
    uint32_t mmsg_cnt;
    uint64_t last_mgmt_reply_ms;
    uint8_t  awdl_profile;
} discover_state_t;

static const uint32_t X2D_AUTO_RATE_LADDER[] = {
    X2D_AWDL_RSPEC_VHT80_2S9_SGI, /* 866.7 Mbps (Mac Studio / iPhone) */
    X2D_AWDL_RSPEC_VHT80_2S7,     /* 585 Mbps   (moderate SNR) */
    X2D_AWDL_RSPEC_HT_MCS15,      /* 130 Mbps   (20 MHz 2SS fallback) */
    X2D_AWDL_RSPEC_HT_MCS7        /* 65 Mbps    (20 MHz 1SS floor; avoids 6M FIFO saturation) */
};

static void disc_init_tx_opts(discover_state_t *ds, int pfd, const char *ifname) {
    ds->pfd = pfd;
    ds->ifindex = (int)if_nametoindex(ifname);
    ds->tx_mode = 0; /* default: AF_PACKET 0x88B6 data-plane */
    const char *tm = getenv("X2D_AWDL_TXMODE");
    if (tm && strcmp(tm, "ioctl") == 0) ds->tx_mode = 1;
    ds->rate_idx = 0;
    ds->auto_rate = 1;
    ds->data_rspec = X2D_AUTO_RATE_LADDER[0];
    const char *re = getenv("X2D_AWDL_RSPEC");
    if (re && re[0]) {
        ds->data_rspec = (uint32_t)strtoul(re, NULL, 0);
        ds->auto_rate = 0;
    }
    ds->batch_max = 1U;
    const char *bm = getenv("X2D_AWDL_BATCH");
    if (bm && bm[0]) ds->batch_max = (uint32_t)strtoul(bm, NULL, 0);
    ds->tx_pace_us = 0U;
    const char *pc = getenv("X2D_AWDL_PACE_US");
    if (pc && pc[0]) ds->tx_pace_us = (uint32_t)strtoul(pc, NULL, 0);
    ds->awdl_profile = 1U; /* default: modern HT40/VHT80/v9.3 TLVs */
    const char *pr = getenv("X2D_AWDL_PROFILE");
    if (pr && pr[0]) ds->awdl_profile = (uint8_t)strtoul(pr, NULL, 0);
}

static void disc_net6_flush_mmsg(discover_state_t *ds) {
    if (!ds || ds->mmsg_cnt == 0) return;
    struct sockaddr_ll sll;
    memset(&sll, 0, sizeof(sll));
    sll.sll_family = AF_PACKET;
    sll.sll_protocol = htons(X2D_AWDL_TX_ETHERTYPE);
    sll.sll_ifindex = ds->ifindex;
    sll.sll_halen = 6;
    memset(sll.sll_addr, 0xFF, 6);
    struct iovec iov[16];
    struct mmsghdr msgs[16];
    uint32_t total = ds->mmsg_cnt;
    for (uint32_t i = 0; i < total; ++i) {
        iov[i].iov_base = ds->mmsg_frames[i];
        iov[i].iov_len = ds->mmsg_lens[i];
        memset(&msgs[i], 0, sizeof(msgs[i]));
        msgs[i].msg_hdr.msg_name = &sll;
        msgs[i].msg_hdr.msg_namelen = sizeof(sll);
        msgs[i].msg_hdr.msg_iov = &iov[i];
        msgs[i].msg_hdr.msg_iovlen = 1;
    }
    uint32_t off = 0;
    for (int tries = 0; tries < 4 && off < total; ++tries) {
        int sent = sendmmsg(ds->pfd, msgs + off, total - off, MSG_DONTWAIT);
        if (sent > 0) {
            off += (uint32_t)sent;
            continue;
        }
        if (errno != EAGAIN && errno != EWOULDBLOCK && errno != ENOBUFS) break;
        usleep(200);
    }
    if (off < total) ds->tx_err_cnt += (total - off);
    ds->mmsg_cnt = 0;
}

static void disc_net6_flush(void *user) {
    discover_state_t *ds = (discover_state_t *)user;
    if (!ds) return;
    if (ds->mmsg_cnt > 0) disc_net6_flush_mmsg(ds);
    if (ds->batch_cnt == 0) return;
    x2d_ad2x_stats_t st;
    memset(&st, 0, sizeof(st));
    int rc = x2d_awdl_tx_batch(ds->ctl_fd, ds->ifname, ds->data_rspec,
                               ds->batch_cnt, ds->batch_buf, ds->batch_len, &st);
    static int s_blog = 0;
    if (ds->batch_cnt > 1 && ++s_blog <= 5) {
        fprintf(stderr, "[BATCH] cnt=%u len=%zu rc=%d tx_rc=%d\n",
                ds->batch_cnt, ds->batch_len, rc, st.tx_rc);
    }
    if (rc < 0) {
        ds->tx_err_cnt += ds->batch_cnt;
    } else if (st.tx_rc < (int32_t)ds->batch_cnt) {
        ds->tx_err_cnt += (unsigned)((int32_t)ds->batch_cnt - (st.tx_rc > 0 ? st.tx_rc : 0));
    }
    ds->batch_cnt = 0;
    ds->batch_len = 0;
}

static int disc_net6_tx(void *user, const uint8_t dst_mac[6], const uint8_t *ipv6_pkt, size_t ipv6_len) {
    discover_state_t *ds = (discover_state_t *)user;
    uint8_t dot11[1600];
    size_t flen = x2d_awdl_encap_ipv6(&ds->awdl, dst_mac, ipv6_pkt, ipv6_len, dot11, sizeof(dot11));
    if (flen == 0) return -1;
    int is_bulk = (!(dst_mac[0] & 1U) && ipv6_len > 500U);
    uint32_t rspec = is_bulk ? ds->data_rspec : X2D_AWDL_RSPEC_6M;

    /* Fast Data-Plane path: AF_PACKET EtherType 0x88B6 -> bcmdhd SDIO TX Glom -> wlc_sendpkt hook */
    if (ds->tx_mode == 0 && ds->pfd >= 0 && ds->ifindex > 0) {
        if (ds->mmsg_cnt >= 16U) disc_net6_flush_mmsg(ds);
        size_t elen = x2d_awdl_pack_tx88b6(ds->awdl.self_mac, rspec, dot11, flen,
                                           ds->mmsg_frames[ds->mmsg_cnt],
                                           sizeof(ds->mmsg_frames[0]));
        if (elen == 0) { ds->tx_err_cnt++; return -1; }
        ds->mmsg_lens[ds->mmsg_cnt] = elen;
        ds->mmsg_cnt++;
        ds->tx_data_cnt++;
        if (!is_bulk || ds->tx_pace_us > 0U || ds->mmsg_cnt >= 16U) {
            disc_net6_flush_mmsg(ds);
            if (is_bulk && ds->tx_pace_us > 0U) usleep(ds->tx_pace_us);
        }
        return (int)ipv6_len;
    }

    if (ds->batch_max > 1U && is_bulk) {
        if (ds->batch_cnt >= ds->batch_max || ds->batch_len + 2U + flen > sizeof(ds->batch_buf)) {
            disc_net6_flush(ds);
        }
        x2d_awdl_wr16(ds->batch_buf + ds->batch_len, (uint16_t)flen);
        memcpy(ds->batch_buf + ds->batch_len + 2U, dot11, flen);
        ds->batch_len += 2U + flen;
        ds->batch_cnt++;
        ds->tx_data_cnt++;
        if (ds->batch_cnt >= ds->batch_max) disc_net6_flush(ds);
        return (int)ipv6_len;
    }
    if (ds->batch_cnt > 0) disc_net6_flush(ds);
    x2d_ad2x_stats_t st;
    int rc = x2d_awdl_tx_raw_rate(ds->ctl_fd, ds->ifname, dot11, flen, rspec, &st);
    if (rc == 0 && st.tx_rc < 0) rc = st.tx_rc;
    if (rc < 0) ds->tx_err_cnt++;
    ds->tx_data_cnt++;
    return rc == 0 ? (int)ipv6_len : rc;
}

static void disc_udp_rx(void *user, const uint8_t src_ip[16], uint16_t sport,
                        uint16_t dport, const uint8_t *payload, size_t len) {
    discover_state_t *ds = (discover_state_t *)user;
    ds->rx_udp_cnt++;
    char ipstr[INET6_ADDRSTRLEN] = {0};
    inet_ntop(AF_INET6, src_ip, ipstr, sizeof(ipstr));
    printf("  [UDP6 #%u] from [%s]:%u -> :%u (%zu B)\n",
           ds->rx_udp_cnt, ipstr, sport, dport, len);
    if (ds->rx_udp_cnt <= 6 && len > 0) {
        size_t dump_n = len > 160 ? 160 : len;
        printf("    [HEX] ");
        for (size_t i = 0; i < dump_n; ++i) printf("%02x", payload[i]);
        printf("\n    [ASC] ");
        for (size_t i = 0; i < dump_n; ++i) putchar((payload[i] >= 32 && payload[i] < 127) ? payload[i] : '.');
        printf("\n");
    }
    if (sport == 5353 || dport == 5353) {
        size_t before = ds->peer_count;
        x2d_airdrop_mdns_parse_packet(payload, len, ds->peers, &ds->peer_count, 8);
        if (ds->peer_count > before || ds->peer_count > 0) {
            for (size_t i = 0; i < ds->peer_count; ++i) {
                char pip[INET6_ADDRSTRLEN] = "-";
                if (ds->peers[i].has_ipv6) {
                    inet_ntop(AF_INET6, ds->peers[i].ipv6, pip, sizeof(pip));
                }
                printf("    [AIRDROP-PEER #%zu] inst=%s target=%s port=%u flags=0x%x ipv6=%s\n",
                       i + 1, ds->peers[i].instance, ds->peers[i].target,
                       ds->peers[i].port, ds->peers[i].flags, pip);
            }
        }
    }
}

/* Pump incoming AF_PACKET 0x88B5 AWDL frames into AWDL + userspace IPv6/TCP stack */
typedef struct {
    int               pfd;
    discover_state_t *ds;
    x2d_net6_t       *n6;
} awdl_poll_ctx_t;

static void awdl_poll_rx_cb(void *user, int timeout_ms) {
    awdl_poll_ctx_t *pc = (awdl_poll_ctx_t *)user;
    uint8_t buf[2048];
    struct pollfd p = { .fd = pc->pfd, .events = POLLIN };
    if (poll(&p, 1, timeout_ms) <= 0 || !(p.revents & POLLIN)) return;
    for (int i = 0; i < 64; ++i) {
        ssize_t n = recv(pc->pfd, buf, sizeof(buf), MSG_DONTWAIT);
        if (n < 26) break;
        x2d_awdl_rx_meta_t meta;
        if (!x2d_awdl_unpack_eth88b5(buf, (size_t)n, &meta)) continue;
        if (meta.flags == X2D_AWDL_FLAG_MGMT) {
            /* Ignore AWDL action frames from unrelated Apple devices so they
             * never overwrite our target peer's TSF offset / AW timing mid-transfer! */
            if (meta.dot11_len < 16 || memcmp(meta.dot11 + 10, pc->n6->tcp.peer_mac, 6) != 0) {
                continue;
            }
            pc->ds->rx_mgmt_cnt++;
            pc->n6->tcp.last_peer_rx_ms = x2d_tls6_now_ms();
            uint8_t stype = 0xFF;
            if (x2d_awdl_parse_action(&pc->ds->awdl, meta.rx_tsf, meta.dot11, meta.dot11_len, &stype)) {
                static unsigned s_mgmt = 0;
                if (++s_mgmt <= 3) {
                    fprintf(stderr, "[POLL] MGMT #%u stype=%u tcp_state=%d\n",
                            s_mgmt, stype, (int)pc->n6->tcp.state);
                }
                uint64_t now_m = x2d_tls6_now_ms();
                uint64_t m_int = (pc->n6->tcp.state == X2D_TCP_ESTABLISHED && pc->n6->tcp.tx_len > 0) ? 200ULL : 40ULL;
                if (pc->ds->awdl_profile != 2U && now_m - pc->ds->last_mgmt_reply_ms >= m_int) {
                    pc->ds->last_mgmt_reply_ms = now_m;
                    uint32_t phy_tx = pc->ds->awdl.peer.last_phy_tx + 500U;
                    uint8_t act[512];
                    if (pc->n6->tcp.state != X2D_TCP_ESTABLISHED || pc->n6->tcp.tx_len == 0) {
                        size_t plen = x2d_awdl_build_action(&pc->ds->awdl, X2D_AWDL_SUBTYPE_PSF, phy_tx, act, sizeof(act));
                        if (plen > 0) x2d_awdl_tx_raw(pc->ds->ctl_fd, pc->ds->ifname, act, plen, NULL);
                    }
                    size_t mlen = x2d_awdl_build_action(&pc->ds->awdl, X2D_AWDL_SUBTYPE_MIF, phy_tx + 300U, act, sizeof(act));
                    if (mlen > 0) x2d_awdl_tx_raw(pc->ds->ctl_fd, pc->ds->ifname, act, mlen, NULL);
                }
                /* Fire pending TCP SYN or unacked TLS window RIGHT NOW inside the peer's AW! */
                if (pc->n6->tcp.state == X2D_TCP_SYN_SENT) {
                    x2d_net6_tcp_send_raw_seq(pc->n6, pc->n6->tcp.snd_una, X2D_TCP_SYN, NULL, 0);
                } else if (pc->n6->tcp.state == X2D_TCP_ESTABLISHED && pc->n6->tcp.tx_len > 0) {
                    /* Only fire MGMT-aligned recovery when snd_una has genuinely stalled */
                    if (pc->n6->tcp.snd_una == pc->ds->stall_una &&
                        pc->ds->stall_since_ms > 0ULL &&
                        (now_m - pc->ds->stall_since_ms) >= 25ULL &&
                        (now_m - pc->n6->tcp.last_rtx_ms) >= 25ULL) {
                        x2d_net6_tcp_retransmit_n(pc->n6, 6U);
                        pc->n6->tcp.last_rtx_ms = now_m;
                        pc->n6->tcp.last_rtx_una = pc->n6->tcp.snd_una;
                    }
                }
            }
        } else if (meta.flags == X2D_AWDL_FLAG_DATA) {
            pc->ds->rx_data_raw++;
            uint8_t smac[6];
            const uint8_t *ip6 = NULL;
            size_t ip6_len = 0;
            if (x2d_awdl_decap_ipv6(meta.dot11, meta.dot11_len, smac, &ip6, &ip6_len)) {
                /* Multi-peer isolation: ignore DATA frames from unrelated Apple devices */
                if (memcmp(smac, pc->n6->tcp.peer_mac, 6) != 0) {
                    continue;
                }
                pc->n6->tcp.last_peer_rx_ms = x2d_tls6_now_ms();
                /* Deduplicate 802.11 L2 retries (same 12-bit sequence number) */
                if (meta.dot11_len >= 24) {
                    uint16_t dseq = (uint16_t)((meta.dot11[22] | ((uint16_t)meta.dot11[23] << 8)) >> 4);
                    int is_dup = 0;
                    for (uint8_t k = 0; k < pc->ds->rx_seq_cnt; ++k) {
                        if (pc->ds->rx_seq_ring[k] == dseq) { is_dup = 1; break; }
                    }
                    if (is_dup) {
                        pc->ds->rx_data_dup++;
                        continue;
                    }
                    pc->ds->rx_seq_ring[pc->ds->rx_seq_pos] = dseq;
                    pc->ds->rx_seq_pos = (uint8_t)((pc->ds->rx_seq_pos + 1U) & 15U);
                    if (pc->ds->rx_seq_cnt < 16) pc->ds->rx_seq_cnt++;
                }
                static unsigned s_data = 0;
                uint8_t nh = ip6_len >= 7 ? ip6[6] : 0;
                uint16_t sp = ip6_len >= 44 ? x2d_n6_be16(ip6 + 40) : 0;
                uint16_t dp = ip6_len >= 44 ? x2d_n6_be16(ip6 + 42) : 0;
                uint8_t tf = (nh == 6 && ip6_len >= 54) ? ip6[53] : 0;
                if (pc->n6->tcp.state == X2D_TCP_SYN_SENT && ++s_data <= 8) {
                    fprintf(stderr, "[POLL-SYN] #%u nh=%u len=%zu p=%u->%u (lp=%u) tcpf=0x%02x\n",
                            s_data, nh, ip6_len, sp, dp, pc->n6->tcp.local_port, tf);
                } else if (nh == 6 && dp == pc->n6->tcp.local_port && tf != 0x12 && ++s_data <= 8) {
                    fprintf(stderr, "[POLL] TCP #%u len=%zu p=%u->%u tcpf=0x%02x state=%d\n",
                            s_data, ip6_len, sp, dp, tf, (int)pc->n6->tcp.state);
                }
                x2d_net6_input(pc->n6, smac, ip6, ip6_len);
                static unsigned s_dup_log = 0;
                if (nh == 6 && dp == pc->n6->tcp.local_port && pc->n6->tcp.dup_ack_cnt >= 3 && s_dup_log < 5) {
                    s_dup_log++;
                    size_t doff = (ip6_len >= 53) ? (size_t)((ip6[52] >> 4) * 4U) : 20U;
                    fprintf(stderr, "[DUPACK #%u] ip6_len=%zu doff=%zu ack=%u una=%u win=%u fl=0x%02x opts=",
                            pc->n6->tcp.dup_ack_cnt, ip6_len, doff,
                            pc->n6->tcp.last_rx_ack, pc->n6->tcp.snd_una,
                            (unsigned)pc->n6->tcp.last_rx_win, (unsigned)pc->n6->tcp.last_rx_flags);
                    for (size_t k = 20; k < doff && 40 + k < ip6_len; ++k) fprintf(stderr, "%02x", ip6[40 + k]);
                    fprintf(stderr, "\n");
                }
            } else {
                pc->ds->rx_decap_fail++;
                static unsigned s_df_log = 0;
                if (pc->ds->rx_decap_fail <= 5 && meta.dot11_len >= 26 && ++s_df_log <= 5) {
                    fprintf(stderr, "[DECAP-FAIL #%u] len=%u fc=%02x%02x sa=%02x:%02x:%02x:%02x:%02x:%02x\n",
                            s_df_log, meta.dot11_len, meta.dot11[0], meta.dot11[1],
                            meta.dot11[10], meta.dot11[11], meta.dot11[12],
                            meta.dot11[13], meta.dot11[14], meta.dot11[15]);
                }
            }
        }
    }
    static uint64_t s_last_stat_ms = 0;
    uint64_t now_s = x2d_tls6_now_ms();
    /* Automatic MCS rate fallback: only step down after >=2.5s & >=120 rtx while peer is on-channel,
     * so normal 260-500ms AWDL channel hops (e.g. iPhone/iPad ch 40) never trigger false rate collapse. */
    if (pc->ds->auto_rate && pc->n6->tcp.state == X2D_TCP_ESTABLISHED && pc->n6->tcp.tx_len > 0) {
        if (pc->n6->tcp.snd_una != pc->ds->stall_una || pc->ds->stall_since_ms == 0ULL) {
            pc->ds->stall_una = pc->n6->tcp.snd_una;
            pc->ds->stall_rtx_base = pc->n6->tcp.rtx_cnt;
            pc->ds->stall_since_ms = now_s;
            if (pc->ds->rate_idx > 0 && (uint32_t)(pc->n6->tcp.snd_una - pc->ds->rate_good_una) >= 2097152U) {
                pc->ds->rate_idx--;
                pc->ds->data_rspec = X2D_AUTO_RATE_LADDER[pc->ds->rate_idx];
                pc->ds->rate_good_una = pc->n6->tcp.snd_una;
                fprintf(stderr, "[RATE-RECOVER] una=%u -> rspec=0x%08x (idx=%u)\n",
                        pc->n6->tcp.snd_una, pc->ds->data_rspec, (unsigned)pc->ds->rate_idx);
            }
        } else if ((now_s - pc->ds->stall_since_ms) >= 2500ULL &&
                   (pc->n6->tcp.rtx_cnt - pc->ds->stall_rtx_base) >= 120U &&
                   (now_s - pc->n6->tcp.last_peer_rx_ms) < 250ULL) {
            size_t n_rates = sizeof(X2D_AUTO_RATE_LADDER) / sizeof(X2D_AUTO_RATE_LADDER[0]);
            if ((size_t)pc->ds->rate_idx + 1U < n_rates) {
                pc->ds->rate_idx++;
                pc->ds->data_rspec = X2D_AUTO_RATE_LADDER[pc->ds->rate_idx];
                pc->ds->stall_rtx_base = pc->n6->tcp.rtx_cnt;
                pc->ds->stall_since_ms = now_s;
                pc->ds->rate_good_una = pc->n6->tcp.snd_una;
                fprintf(stderr, "[RATE-FALLBACK] una=%u stalled -> rspec=0x%08x (idx=%u)\n",
                        pc->n6->tcp.snd_una, pc->ds->data_rspec, (unsigned)pc->ds->rate_idx);
            }
        }
    }
    if (pc->n6->tcp.state == X2D_TCP_ESTABLISHED && (now_s - s_last_stat_ms) >= 1500ULL) {
        s_last_stat_ms = now_s;
        x2d_ad2x_stats_t fst = {0};
        x2d_ad2x_ioctl(pc->ds->ctl_fd, pc->ds->ifname, X2D_AD2X_GET_STATS, 0, NULL, 0, &fst);
        fprintf(stderr, "[TCP-STAT] una=%u ack=%u fl=0x%02x tx_len=%zu win=%u rx_tcp=%u raw=%u df=%u l2dup=%u mgmt=%u tx=%u rtx=%u err=%u fw=%u/%u\n",
                pc->n6->tcp.snd_una, pc->n6->tcp.last_rx_ack, (unsigned)pc->n6->tcp.last_rx_flags,
                pc->n6->tcp.tx_len, (unsigned)pc->n6->tcp.last_rx_win,
                pc->n6->tcp.rx_tcp_cnt, pc->ds->rx_data_raw, pc->ds->rx_decap_fail,
                pc->ds->rx_data_dup, pc->ds->rx_mgmt_cnt,
                pc->ds->tx_data_cnt, pc->n6->tcp.rtx_cnt, pc->ds->tx_err_cnt,
                (unsigned)fst.rx_total, (unsigned)fst.rx_awdl);
    }
}

static int do_discover(int ctl_fd, const char *ifname, int seconds, uint8_t ch) {
    int pfd = open_af_packet(ifname);
    if (pfd < 0) return 1;

    uint8_t self_mac[6] = { 0x00, 0x90, 0x4C, 0x12, 0xD0, 0x01 };
    struct ifreq ifr;
    memset(&ifr, 0, sizeof(ifr));
    strncpy(ifr.ifr_name, ifname, IFNAMSIZ - 1);
    if (ioctl(ctl_fd, SIOCGIFHWADDR, &ifr) == 0) {
        memcpy(self_mac, ifr.ifr_hwaddr.sa_data, 6);
    }

    discover_state_t ds;
    memset(&ds, 0, sizeof(ds));
    ds.ctl_fd = ctl_fd;
    ds.ifname = ifname;
    disc_init_tx_opts(&ds, pfd, ifname);
    x2d_awdl_init(&ds.awdl, self_mac, "Hasselblad-X2D");
    ds.awdl.social_ch = ch;
    ds.awdl.profile = ds.awdl_profile;

    x2d_net6_t n6;
    x2d_net6_init(&n6, self_mac, disc_net6_tx, disc_udp_rx, &ds);

    char self_ip[INET6_ADDRSTRLEN] = {0};
    inet_ntop(AF_INET6, n6.self_ip, self_ip, sizeof(self_ip));
    printf("Starting AWDL discovery on ch=%u self_mac=%02x:%02x:%02x:%02x:%02x:%02x self_ip=%s\n",
           ch, self_mac[0], self_mac[1], self_mac[2], self_mac[3], self_mac[4], self_mac[5], self_ip);

    x2d_ad2x_stats_t st;
    if (x2d_ad2x_ioctl(ctl_fd, ifname, X2D_AD2X_SET_MONITOR, 1, NULL, 0, &st) == 0) {
        print_stats("mon_on", &st);
    }

    uint8_t mdns_q[128];
    int mdns_qlen = x2d_airdrop_mdns_build_query(mdns_q, sizeof(mdns_q), 1);

    struct timespec t_start, t_last_tx = {0, 0};
    clock_gettime(CLOCK_MONOTONIC, &t_start);

    unsigned mgmt_rx = 0, data_rx = 0, psf_tx = 0;
    struct { uint8_t mac[6]; uint8_t ver; uint8_t dev_class; uint16_t port; unsigned mgmt_cnt; } seen[16];
    size_t seen_cnt = 0;
    memset(seen, 0, sizeof(seen));
    uint8_t buf[2048];

    while (1) {
        struct timespec now;
        clock_gettime(CLOCK_MONOTONIC, &now);
        double elapsed = (now.tv_sec - t_start.tv_sec) + (now.tv_nsec - t_start.tv_nsec) / 1e9;
        if (elapsed >= seconds) break;

        /* Every 250ms, transmit our synced AWDL PSF + MIF + mDNS _airdrop._tcp.local query */
        double since_tx = (now.tv_sec - t_last_tx.tv_sec) + (now.tv_nsec - t_last_tx.tv_nsec) / 1e9;
        if (t_last_tx.tv_sec == 0 || since_tx >= 0.25) {
            t_last_tx = now;
            if (x2d_ad2x_ioctl(ctl_fd, ifname, X2D_AD2X_GET_STATS, 0, NULL, 0, &st) == 0) {
                uint32_t phy_tx = st.tsf_low;
                if (ds.awdl.peer.valid) {
                    phy_tx = (uint32_t)((int64_t)st.tsf_low + ds.awdl.peer.tsf_offset);
                }
                uint8_t act[512];
                size_t alen = x2d_awdl_build_action(&ds.awdl, X2D_AWDL_SUBTYPE_PSF, phy_tx, act, sizeof(act));
                if (alen > 0) {
                    x2d_awdl_tx_raw(ctl_fd, ifname, act, alen, NULL);
                    psf_tx++;
                }
                size_t mlen = x2d_awdl_build_action(&ds.awdl, X2D_AWDL_SUBTYPE_MIF, phy_tx + 500, act, sizeof(act));
                if (mlen > 0) {
                    x2d_awdl_tx_raw(ctl_fd, ifname, act, mlen, NULL);
                }
                if (mdns_qlen > 0) {
                    /* Send multicast mDNS query to [ff02::fb]:5353 */
                    x2d_net6_send_udp(&n6, X2D_AWDL_MDNS_MAC, X2D_IPV6_MDNS_MCAST,
                                      5353, 5353, mdns_q, (size_t)mdns_qlen);
                    /* Also send unicast mDNS query directly to synced peer's link-local IPv6 */
                    if (ds.awdl.peer.valid) {
                        uint8_t peer_ip[16];
                        x2d_net6_mac_to_ll(ds.awdl.peer.mac, peer_ip);
                        x2d_net6_send_udp(&n6, ds.awdl.peer.mac, peer_ip,
                                          5353, 5353, mdns_q, (size_t)mdns_qlen);
                    }
                }
            }
        }

        struct pollfd p = { .fd = pfd, .events = POLLIN };
        int r = poll(&p, 1, 50);
        if (r > 0 && (p.revents & POLLIN)) {
            ssize_t n = recv(pfd, buf, sizeof(buf), 0);
            if (n < 26) continue;
            x2d_awdl_rx_meta_t meta;
            if (!x2d_awdl_unpack_eth88b5(buf, (size_t)n, &meta)) continue;

            if (meta.flags == X2D_AWDL_FLAG_MGMT) {
                uint8_t stype = 0xFF;
                if (x2d_awdl_parse_action(&ds.awdl, meta.rx_tsf, meta.dot11, meta.dot11_len, &stype)) {
                    mgmt_rx++;
                    const x2d_awdl_peer_t *pr = &ds.awdl.peer;
                    size_t si = 0;
                    for (; si < seen_cnt; ++si) {
                        if (memcmp(seen[si].mac, pr->mac, 6) == 0) break;
                    }
                    if (si == seen_cnt && seen_cnt < 16) {
                        memcpy(seen[si].mac, pr->mac, 6);
                        seen[si].ver = pr->version;
                        seen[si].dev_class = pr->dev_class;
                        seen[si].port = pr->has_airdrop_svc ? pr->airdrop_port : 8770;
                        seen[si].mgmt_cnt = 1;
                        seen_cnt++;
                        char pip[INET6_ADDRSTRLEN] = {0};
                        uint8_t ip6[16];
                        x2d_net6_mac_to_ll(pr->mac, ip6);
                        inet_ntop(AF_INET6, ip6, pip, sizeof(pip));
                        printf("  [PEER #%zu] SA=%02x:%02x:%02x:%02x:%02x:%02x ipv6=%s ver=0x%02x/%u ch=%u/%u slots:",
                               seen_cnt, pr->mac[0], pr->mac[1], pr->mac[2], pr->mac[3], pr->mac[4], pr->mac[5],
                               pip, pr->version, pr->dev_class, pr->next_ch, pr->master_ch);
                        for (int i = 0; i < 16; i++) printf(" %u", pr->chanseq_slots[i]);
                        printf("\n");
                    } else if (si < seen_cnt) {
                        seen[si].mgmt_cnt++;
                        if (pr->has_airdrop_svc && pr->airdrop_port > 0) seen[si].port = pr->airdrop_port;
                    }
                    if (pr->has_airdrop_svc) {
                        printf("  [TLV2-SVC] inst=%s host=%s port=%u flags=0x%x\n",
                               pr->airdrop_instance, pr->hostname,
                               pr->airdrop_port, pr->airdrop_flags);
                    }
                    /* Immediate AW-aligned reply while peer is awake on this channel! */
                    uint32_t phy_tx = pr->last_phy_tx + 600U;
                    uint8_t act[512];
                    size_t alen = x2d_awdl_build_action(&ds.awdl, X2D_AWDL_SUBTYPE_PSF, phy_tx, act, sizeof(act));
                    if (alen > 0) {
                        x2d_awdl_tx_raw(ctl_fd, ifname, act, alen, NULL);
                        psf_tx++;
                    }
                    size_t mlen = x2d_awdl_build_action(&ds.awdl, X2D_AWDL_SUBTYPE_MIF, phy_tx + 400U, act, sizeof(act));
                    if (mlen > 0) {
                        /* Append AWDL TLV 1 (Service Request for _airdrop._tcp.local PTR) */
                        static const uint8_t svc_req[] = {
                            0x0B, 0x00, /* name_len = 11 */
                            0x08, '_','a','i','r','d','r','o','p', 0xC0, 0x0C,
                            0x0C, 0x00  /* PTR, pad */
                        };
                        mlen = x2d_awdl_append_tlv(act, sizeof(act), mlen, X2D_AWDL_TLV_SVC_REQ, svc_req, sizeof(svc_req));
                        x2d_awdl_tx_raw(ctl_fd, ifname, act, mlen, NULL);
                    }
                    if (mdns_qlen > 0) {
                        uint8_t peer_ip[16];
                        x2d_net6_mac_to_ll(pr->mac, peer_ip);
                        uint8_t mdns_qm[128];
                        int mdns_qmlen = x2d_airdrop_mdns_build_query(mdns_qm, sizeof(mdns_qm), 0);
                        static const uint8_t mdns_all_svc[] = {
                            0x00,0x00, 0x00,0x00, 0x00,0x01, 0x00,0x00, 0x00,0x00, 0x00,0x00,
                            9,'_','s','e','r','v','i','c','e','s', 7,'_','d','n','s','-','s','d',
                            4,'_','u','d','p', 5,'l','o','c','a','l', 0,
                            0x00,0x0C, 0x00,0x01
                        };
                        if (mgmt_rx == 1 || (mgmt_rx % 5) == 0) {
                            x2d_net6_send_echo_req(&n6, pr->mac, peer_ip, 0x4242, (uint16_t)mgmt_rx);
                        }
                        if (mdns_qmlen > 0) {
                            x2d_net6_send_udp(&n6, X2D_AWDL_MDNS_MAC, X2D_IPV6_MDNS_MCAST,
                                              5353, 5353, mdns_qm, (size_t)mdns_qmlen);
                            x2d_net6_send_udp(&n6, X2D_AWDL_MDNS_MAC, X2D_IPV6_MDNS_MCAST,
                                              5353, 5353, mdns_all_svc, sizeof(mdns_all_svc));
                            x2d_net6_send_udp(&n6, pr->mac, peer_ip,
                                              53531, 5353, mdns_all_svc, sizeof(mdns_all_svc));
                        }
                    }
                }
            } else if (meta.flags == X2D_AWDL_FLAG_DATA) {
                data_rx++;
                uint8_t smac[6];
                const uint8_t *ip6 = NULL;
                size_t ip6_len = 0;
                if (x2d_awdl_decap_ipv6(meta.dot11, meta.dot11_len, smac, &ip6, &ip6_len)) {
                    uint8_t nh = ip6_len >= 7 ? ip6[6] : 0;
                    if (data_rx <= 10 || nh != 58) {
                        uint8_t extra0 = (ip6_len >= 41) ? ip6[40] : 0;
                        uint16_t sp = (ip6_len >= 44) ? x2d_n6_be16(ip6 + 40) : 0;
                        uint16_t dp = (ip6_len >= 44) ? x2d_n6_be16(ip6 + 42) : 0;
                        uint8_t tf  = (nh == 6 && ip6_len >= 54) ? ip6[53] : 0;
                        printf("  [DATA-RX #%u] SA=%02x:%02x:%02x:%02x:%02x:%02x len=%zu nh=%u (icmp=%u/p=%u->%u/tcpf=0x%02x)\n",
                               data_rx, smac[0], smac[1], smac[2], smac[3], smac[4], smac[5],
                               ip6_len, nh, extra0, sp, dp, tf);
                    }
                    x2d_net6_input(&n6, smac, ip6, ip6_len);
                } else if (data_rx <= 5) {
                    printf("  [DATA-RX #%u non-ipv6] len=%u fc0=0x%02x\n",
                           data_rx, meta.dot11_len, meta.dot11[0]);
                }
            }
        }
    }

    x2d_ad2x_ioctl(ctl_fd, ifname, X2D_AD2X_SET_MONITOR, 0, NULL, 0, &st);
    printf("Discover summary: unique_awdl_peers=%zu mgmt_rx=%u data_rx=%u psf_tx=%u data_tx=%u udp_rx=%u tcp_state=%d mdns_peers=%zu\n",
           seen_cnt, mgmt_rx, data_rx, psf_tx, ds.tx_data_cnt, ds.rx_udp_cnt, (int)n6.tcp.state, ds.peer_count);
    for (size_t i = 0; i < seen_cnt; ++i) {
        printf("  [PEER-TABLE #%zu] mac=%02x:%02x:%02x:%02x:%02x:%02x ver=0x%02x/%u port=%u mgmt=%u\n",
               i + 1, seen[i].mac[0], seen[i].mac[1], seen[i].mac[2],
               seen[i].mac[3], seen[i].mac[4], seen[i].mac[5],
               seen[i].ver, seen[i].dev_class, seen[i].port, seen[i].mgmt_cnt);
    }
    close(pfd);
    return 0;
}

static int peer_matches_filter_mac(const char *filter, const char *inst,
                                   const uint8_t *mac, const uint8_t ip6[16]) {
    if (!filter || !filter[0]) return 1;
    char ip_str[64] = {0};
    char mac_str[32] = {0};
    if (ip6) inet_ntop(AF_INET6, ip6, ip_str, sizeof(ip_str));
    if (mac) {
        snprintf(mac_str, sizeof(mac_str), "%02x:%02x:%02x:%02x:%02x:%02x",
                 mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    }
    if (filter[0] == '!') {
        const char *excl = filter + 1;
        if ((inst && strcasestr(inst, excl)) ||
            (ip_str[0] && strcasestr(ip_str, excl)) ||
            (mac_str[0] && strcasestr(mac_str, excl))) {
            return 0;
        }
        return 1;
    }
    if ((inst && strcasestr(inst, filter)) ||
        (ip_str[0] && strcasestr(ip_str, filter)) ||
        (mac_str[0] && strcasestr(mac_str, filter))) {
        return 1;
    }
    return 0;
}

static int do_send(int ctl_fd, const char *ifname, const char *file_path, uint8_t ch, int seconds, const char *filter) {
    setvbuf(stdout, NULL, _IOLBF, 0);
    setvbuf(stderr, NULL, _IOLBF, 0);
    int pfd = open_af_packet(ifname);
    if (pfd < 0) return 1;

    uint8_t self_mac[6] = { 0x00, 0x90, 0x4C, 0x12, 0xD0, 0x01 };
    struct ifreq ifr;
    memset(&ifr, 0, sizeof(ifr));
    strncpy(ifr.ifr_name, ifname, IFNAMSIZ - 1);
    if (ioctl(ctl_fd, SIOCGIFHWADDR, &ifr) == 0) memcpy(self_mac, ifr.ifr_hwaddr.sa_data, 6);

    discover_state_t ds;
    memset(&ds, 0, sizeof(ds));
    ds.ctl_fd = ctl_fd;
    ds.ifname = ifname;
    disc_init_tx_opts(&ds, pfd, ifname);
    x2d_awdl_init(&ds.awdl, self_mac, "Hasselblad-X2D");
    ds.awdl.social_ch = ch;
    ds.awdl.profile = ds.awdl_profile;

    x2d_net6_t n6;
    x2d_net6_init(&n6, self_mac, disc_net6_tx, disc_udp_rx, &ds);
    n6.tx_flush_cb = disc_net6_flush;

    x2d_ad2x_stats_t st;
    x2d_ad2x_ioctl(ctl_fd, ifname, X2D_AD2X_SET_MONITOR, 1, NULL, 0, &st);

    uint8_t mdns_q[128];
    int mdns_qlen = x2d_airdrop_mdns_build_query(mdns_q, sizeof(mdns_q), 1);
    uint8_t buf[2048];
    struct timespec t0, now;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    uint16_t target_port = 0;
    uint8_t  target_mac[6] = {0};
    uint8_t  target_ip[16] = {0};
    uint64_t last_mdns_ms = 0;

    printf("[AWDL-SEND] Waiting up to %ds on ch=%u for AirDrop peer (filter=%s)...\n",
           seconds, ch, (filter && filter[0]) ? filter : "*");
    while (target_port == 0 || !ds.awdl.peer.valid) {
        clock_gettime(CLOCK_MONOTONIC, &now);
        if ((now.tv_sec - t0.tv_sec) >= seconds) break;
        struct pollfd p = { .fd = pfd, .events = POLLIN };
        if (poll(&p, 1, 50) > 0 && (p.revents & POLLIN)) {
            ssize_t n = recv(pfd, buf, sizeof(buf), 0);
            x2d_awdl_rx_meta_t meta;
            if (n >= 26 && x2d_awdl_unpack_eth88b5(buf, (size_t)n, &meta)) {
                if (meta.flags == X2D_AWDL_FLAG_MGMT) {
                    if (filter && filter[0] && meta.dot11_len >= 16) {
                        uint8_t sa_ip[16];
                        x2d_net6_mac_to_ll(meta.dot11 + 10, sa_ip);
                        if (!peer_matches_filter_mac(filter, NULL, meta.dot11 + 10, sa_ip)) {
                            continue;
                        }
                    }
                    uint8_t stype = 0xFF;
                    if (x2d_awdl_parse_action(&ds.awdl, meta.rx_tsf, meta.dot11, meta.dot11_len, &stype)) {
                        uint8_t slot = 0;
                        uint32_t wait_us = 0;
                        uint8_t active_ch = x2d_awdl_calc_slot(&ds.awdl.peer, meta.rx_tsf, ch, &slot, &wait_us);
                        if (active_ch == ch || stype == X2D_AWDL_SUBTYPE_MIF) {
                            uint64_t now_ms = x2d_tls6_now_ms();
                            if (now_ms - last_mdns_ms >= 250ULL) {
                                last_mdns_ms = now_ms;
                                uint8_t act[512];
                                size_t alen = x2d_awdl_build_action(&ds.awdl, X2D_AWDL_SUBTYPE_MIF,
                                                                    ds.awdl.peer.last_phy_tx + 500U, act, sizeof(act));
                                if (alen > 0) x2d_awdl_tx_raw(ctl_fd, ifname, act, alen, NULL);
                                if (mdns_qlen > 0) {
                                    uint8_t pip[16];
                                    x2d_net6_mac_to_ll(ds.awdl.peer.mac, pip);
                                    x2d_net6_send_udp(&n6, X2D_AWDL_MDNS_MAC, X2D_IPV6_MDNS_MCAST,
                                                      5353, 5353, mdns_q, (size_t)mdns_qlen);
                                    x2d_net6_send_udp(&n6, ds.awdl.peer.mac, pip,
                                                      5353, 5353, mdns_q, (size_t)mdns_qlen);
                                }
                            }
                        }
                        if (ds.awdl.peer.has_airdrop_svc && ds.awdl.peer.airdrop_port > 0) {
                            uint8_t cand_ip[16];
                            x2d_net6_mac_to_ll(ds.awdl.peer.mac, cand_ip);
                            if (peer_matches_filter_mac(filter, NULL, ds.awdl.peer.mac, cand_ip)) {
                                target_port = ds.awdl.peer.airdrop_port;
                                memcpy(target_mac, ds.awdl.peer.mac, 6);
                                memcpy(target_ip, cand_ip, 16);
                            }
                        }
                    }
                } else if (meta.flags == X2D_AWDL_FLAG_DATA) {
                    uint8_t smac[6];
                    const uint8_t *ip6 = NULL;
                    size_t ip6_len = 0;
                    if (x2d_awdl_decap_ipv6(meta.dot11, meta.dot11_len, smac, &ip6, &ip6_len)) {
                        x2d_net6_input(&n6, smac, ip6, ip6_len);
                        uint8_t smac_ip[16];
                        x2d_net6_mac_to_ll(smac, smac_ip);
                        for (size_t pi = 0; pi < ds.peer_count; ++pi) {
                            if (ds.peers[pi].port == 0) continue;
                            uint8_t cand_ip[16];
                            if (ds.peers[pi].has_ipv6) {
                                memcpy(cand_ip, ds.peers[pi].ipv6, 16);
                                /* Ensure mDNS peer entry actually belongs to this sender MAC */
                                if (memcmp(cand_ip, smac_ip, 16) != 0) continue;
                            } else {
                                memcpy(cand_ip, smac_ip, 16);
                            }
                            if (peer_matches_filter_mac(filter, ds.peers[pi].instance, smac, cand_ip)) {
                                target_port = ds.peers[pi].port;
                                memcpy(target_mac, smac, 6);
                                memcpy(target_ip, cand_ip, 16);
                                break;
                            }
                        }
                    }
                }
            }
        }
    }

    if (target_port == 0 && ds.awdl.peer.valid) {
        uint8_t cand_ip[16];
        x2d_net6_mac_to_ll(ds.awdl.peer.mac, cand_ip);
        if (peer_matches_filter_mac(filter, NULL, ds.awdl.peer.mac, cand_ip)) {
            target_port = 8770;
            memcpy(target_mac, ds.awdl.peer.mac, 6);
            memcpy(target_ip, cand_ip, 16);
            printf("[AWDL-SEND] Peer synced (%02x:%02x:%02x:%02x:%02x:%02x), using standard AirDrop port 8770\n",
                   target_mac[0], target_mac[1], target_mac[2],
                   target_mac[3], target_mac[4], target_mac[5]);
        }
    }
    if (target_port == 0) {
        printf("[AWDL-SEND] No AirDrop peer seen within %ds.\n", seconds);
        x2d_ad2x_ioctl(ctl_fd, ifname, X2D_AD2X_SET_MONITOR, 0, NULL, 0, &st);
        close(pfd);
        return 2;
    }

    x2d_tls6_api_t tls_api;
    if (x2d_tls6_api_load(&tls_api) != 0) {
        fprintf(stderr, "[AWDL-SEND] Failed to load libssl.so/libcrypto.so BIO API\n");
        x2d_ad2x_ioctl(ctl_fd, ifname, X2D_AD2X_SET_MONITOR, 0, NULL, 0, &st);
        close(pfd);
        return 3;
    }

    awdl_poll_ctx_t pctx = { .pfd = pfd, .ds = &ds, .n6 = &n6 };
    x2d_tls6_opener_ctx_t opener;
    memset(&opener, 0, sizeof(opener));
    opener.api             = &tls_api;
    opener.n6              = &n6;
    memcpy(opener.peer_mac, target_mac, 6);
    memcpy(opener.peer_ip, target_ip, 16);
    opener.peer_port       = target_port;
    opener.next_local_port = (uint16_t)(40000U + (((unsigned)time(NULL) * 131U + (unsigned)getpid()) % 20000U));
    opener.next_isn        = (uint32_t)time(NULL) ^ 0xA55A1234U;
    opener.poll_rx         = awdl_poll_rx_cb;
    opener.poll_user       = &pctx;

    while (recv(pfd, buf, sizeof(buf), MSG_DONTWAIT) > 0) {}
    char tip_str[INET6_ADDRSTRLEN] = {0};
    inet_ntop(AF_INET6, target_ip, tip_str, sizeof(tip_str));
    const char *files[1] = { file_path };
    struct X2dAirDropSendResult res;
    printf("[AWDL-SEND] Connecting TLS over AWDL to %02x:%02x:%02x:%02x:%02x:%02x [%s]:%u (rspec=0x%08x), sending %s...\n",
           target_mac[0], target_mac[1], target_mac[2], target_mac[3], target_mac[4], target_mac[5],
           tip_str, target_port, ds.data_rspec, file_path);
    int rc = x2d_airdrop_send_files_with_opener(
        x2d_tls6_opener_cb, &opener, "Hasselblad X2D", files, 1, &res);
    printf("[AWDL-SEND] rc=%d discover=%d ask=%d upload=%d receiver='%s' (%s) wire=%llu B tx=%u tx_err=%u rtx=%u\n",
           rc, res.discover_http, res.ask_http, res.upload_http,
           res.receiver_name, res.receiver_model, (unsigned long long)res.uploaded_wire_bytes,
           ds.tx_data_cnt, ds.tx_err_cnt, n6.tcp.rtx_cnt);

    x2d_tls6_api_unload(&tls_api);
    x2d_ad2x_ioctl(ctl_fd, ifname, X2D_AD2X_SET_MONITOR, 0, NULL, 0, &st);
    close(pfd);
    return rc == 0 ? 0 : 4;
}

static int send_echo_sized(x2d_net6_t *n6, const uint8_t dst_mac[6], const uint8_t dst_ip[16],
                           uint16_t id, uint16_t seq, size_t payload_len) {
    if (payload_len > 1360U) payload_len = 1360U;
    uint8_t pkt[40 + 8 + 1360];
    uint16_t ic_len = (uint16_t)(8U + payload_len);
    x2d_net6_write_hdr(pkt, n6->self_ip, dst_ip, X2D_IPV6_PROTO_ICMPV6, ic_len, 255);
    uint8_t *ic = pkt + 40;
    memset(ic, 0, ic_len);
    ic[0] = X2D_ICMPV6_ECHO_REQ;
    x2d_n6_wr_be16(ic + 4, id);
    x2d_n6_wr_be16(ic + 6, seq);
    for (size_t i = 0; i < payload_len; ++i) ic[8 + i] = (uint8_t)(i & 0xFFU);
    uint16_t csum = x2d_net6_checksum(n6->self_ip, dst_ip, X2D_IPV6_PROTO_ICMPV6, ic, ic_len);
    x2d_n6_wr_be16(ic + 2, csum);
    return n6->tx_cb(n6->user, dst_mac, pkt, 40U + ic_len);
}

static int do_bench(int ctl_fd, const char *ifname, uint8_t ch, const char *filter,
                    uint32_t one_rspec, size_t one_plen, int one_cnt) {
    setvbuf(stdout, NULL, _IOLBF, 0);
    int pfd = open_af_packet(ifname);
    if (pfd < 0) return 1;
    uint8_t self_mac[6] = { 0x00, 0x90, 0x4C, 0x12, 0xD0, 0x01 };
    struct ifreq ifr; memset(&ifr, 0, sizeof(ifr)); strncpy(ifr.ifr_name, ifname, IFNAMSIZ - 1);
    if (ioctl(ctl_fd, SIOCGIFHWADDR, &ifr) == 0) memcpy(self_mac, ifr.ifr_hwaddr.sa_data, 6);
    discover_state_t ds; memset(&ds, 0, sizeof(ds));
    ds.ctl_fd = ctl_fd; ds.ifname = ifname;
    disc_init_tx_opts(&ds, pfd, ifname);
    x2d_awdl_init(&ds.awdl, self_mac, "Hasselblad-X2D");
    ds.awdl.social_ch = ch;
    x2d_net6_t n6; x2d_net6_init(&n6, self_mac, disc_net6_tx, disc_udp_rx, &ds);
    x2d_ad2x_stats_t st;
    x2d_ad2x_ioctl(ctl_fd, ifname, X2D_AD2X_SET_MONITOR, 1, NULL, 0, &st);

    uint8_t peer_mac[6] = {0}, peer_ip[16] = {0}, buf[2048];
    int found = 0;
    uint64_t t0 = x2d_tls6_now_ms();
    while (!found && (x2d_tls6_now_ms() - t0) < 8000ULL) {
        struct pollfd p = { .fd = pfd, .events = POLLIN };
        if (poll(&p, 1, 50) > 0 && (p.revents & POLLIN)) {
            ssize_t n = recv(pfd, buf, sizeof(buf), 0);
            x2d_awdl_rx_meta_t meta;
            if (n >= 26 && x2d_awdl_unpack_eth88b5(buf, (size_t)n, &meta) && meta.flags == X2D_AWDL_FLAG_MGMT && meta.dot11_len >= 16) {
                uint8_t ip[16]; x2d_net6_mac_to_ll(meta.dot11 + 10, ip);
                if (peer_matches_filter_mac(filter, NULL, meta.dot11 + 10, ip)) {
                    uint8_t stype = 0;
                    if (x2d_awdl_parse_action(&ds.awdl, meta.rx_tsf, meta.dot11, meta.dot11_len, &stype)) {
                        memcpy(peer_mac, meta.dot11 + 10, 6); memcpy(peer_ip, ip, 16); found = 1;
                    }
                }
            }
        }
    }
    if (!found) { printf("[BENCH] Peer not found on ch=%u\n", ch); close(pfd); return 2; }
    printf("[BENCH] Synced peer %02x:%02x:%02x:%02x:%02x:%02x on ch=%u\n",
           peer_mac[0], peer_mac[1], peer_mac[2], peer_mac[3], peer_mac[4], peer_mac[5], ch);

    struct { const char *name; uint32_t rspec; size_t plen; int cnt; } cases[12] = {
        { "6M-64B",     X2D_AWDL_RSPEC_6M,       64,   20 },
        { "54M-64B",    X2D_AWDL_RSPEC_54M,      64,   20 },
        { "HT7-64B",    X2D_AWDL_RSPEC_HT_MCS7,  64,   20 },
        { "6M-1200B",   X2D_AWDL_RSPEC_6M,       1200, 20 },
        { "54M-1200B",  X2D_AWDL_RSPEC_54M,      1200, 20 },
        { "HT7-1200B",  X2D_AWDL_RSPEC_HT_MCS7,  1200, 20 },
        { "54M-1340B",  X2D_AWDL_RSPEC_54M,      1340, 20 },
        { "HT7-1340B",  X2D_AWDL_RSPEC_HT_MCS7,  1340, 20 },
    };
    size_t ncases = 8;
    if (one_cnt > 0) {
        cases[0].name = "CUSTOM"; cases[0].rspec = one_rspec;
        cases[0].plen = one_plen; cases[0].cnt = one_cnt;
        ncases = 1;
    }
    for (size_t ci = 0; ci < ncases; ++ci) {
        /* Drain stale frames and wait for a fresh MIF at the start of an AW */
        while (recv(pfd, buf, sizeof(buf), MSG_DONTWAIT) > 0) {}
        uint64_t w0 = x2d_tls6_now_ms();
        int mgmt_ok = 0;
        uint16_t aw_rem = 0;
        while (x2d_tls6_now_ms() - w0 < 2000ULL) {
            struct pollfd p = { .fd = pfd, .events = POLLIN };
            if (poll(&p, 1, 20) > 0 && (p.revents & POLLIN)) {
                ssize_t n = recv(pfd, buf, sizeof(buf), 0);
                x2d_awdl_rx_meta_t meta;
                if (n >= 26 && x2d_awdl_unpack_eth88b5(buf, (size_t)n, &meta) &&
                    meta.flags == X2D_AWDL_FLAG_MGMT && meta.dot11_len >= 16 &&
                    memcmp(meta.dot11 + 10, peer_mac, 6) == 0) {
                    uint8_t stype = 0xFF;
                    if (x2d_awdl_parse_action(&ds.awdl, meta.rx_tsf, meta.dot11, meta.dot11_len, &stype) &&
                        stype == X2D_AWDL_SUBTYPE_MIF) {
                        aw_rem = ds.awdl.peer.aw_remain;
                        uint8_t act[512];
                        size_t alen = x2d_awdl_build_action(&ds.awdl, X2D_AWDL_SUBTYPE_MIF, ds.awdl.peer.last_phy_tx + 500U, act, sizeof(act));
                        if (alen > 0) x2d_awdl_tx_raw(ctl_fd, ifname, act, alen, NULL);
                        mgmt_ok = 1;
                        break;
                    }
                }
            }
        }
        x2d_ad2x_stats_t st0 = {0}, st1 = {0};
        x2d_ad2x_ioctl(ctl_fd, ifname, X2D_AD2X_GET_STATS, 0, NULL, 0, &st0);
        ds.data_rspec = cases[ci].rspec;
        unsigned err_before = ds.tx_err_cnt;
        struct timespec ts0, ts1;
        clock_gettime(CLOCK_MONOTONIC, &ts0);
        uint16_t id = (uint16_t)(0x4200U + ci);
        const int N = cases[ci].cnt;
        for (int k = 0; k < N; ++k) {
            send_echo_sized(&n6, peer_mac, peer_ip, id, (uint16_t)k, cases[ci].plen);
        }
        clock_gettime(CLOCK_MONOTONIC, &ts1);
        double us_per = ((ts1.tv_sec - ts0.tv_sec) * 1e6 + (ts1.tv_nsec - ts0.tv_nsec) / 1e3) / N;
        int rx = 0;
        uint64_t r0 = x2d_tls6_now_ms();
        while (x2d_tls6_now_ms() - r0 < 120ULL) {
            struct pollfd p = { .fd = pfd, .events = POLLIN };
            if (poll(&p, 1, 10) > 0 && (p.revents & POLLIN)) {
                ssize_t n = recv(pfd, buf, sizeof(buf), 0);
                x2d_awdl_rx_meta_t meta;
                if (n >= 26 && x2d_awdl_unpack_eth88b5(buf, (size_t)n, &meta) && meta.flags == X2D_AWDL_FLAG_DATA) {
                    uint8_t smac[6]; const uint8_t *ip6 = NULL; size_t ip6_len = 0;
                    if (x2d_awdl_decap_ipv6(meta.dot11, meta.dot11_len, smac, &ip6, &ip6_len) &&
                        memcmp(smac, peer_mac, 6) == 0 && ip6_len >= 48 && ip6[6] == 58 &&
                        ip6[40] == X2D_ICMPV6_ECHO_REP && x2d_n6_be16(ip6 + 44) == id) {
                        rx++;
                    }
                }
            }
        }
        x2d_ad2x_ioctl(ctl_fd, ifname, X2D_AD2X_GET_STATS, 0, NULL, 0, &st1);
        printf("  %-11s mgmt=%d rem=%2u rspec=0x%08x plen=%4zu  tx=%2d rx=%2d fw_rx=%2u err=%u  %.0f us\n",
               cases[ci].name, mgmt_ok, (unsigned)aw_rem, cases[ci].rspec, cases[ci].plen,
               N, rx, (unsigned)(uint16_t)(st1.rx_awdl - st0.rx_awdl), ds.tx_err_cnt - err_before, us_per);
    }
    x2d_ad2x_ioctl(ctl_fd, ifname, X2D_AD2X_SET_MONITOR, 0, NULL, 0, &st);
    close(pfd);
    return 0;
}

static int do_tcpbench(int ctl_fd, const char *ifname, uint8_t ch, const char *filter, size_t total_kb) {
    setvbuf(stdout, NULL, _IOLBF, 0); setvbuf(stderr, NULL, _IOLBF, 0);
    int pfd = open_af_packet(ifname);
    if (pfd < 0) return 1;
    uint8_t self_mac[6] = { 0x00, 0x90, 0x4C, 0x12, 0xD0, 0x01 };
    struct ifreq ifr; memset(&ifr, 0, sizeof(ifr)); strncpy(ifr.ifr_name, ifname, IFNAMSIZ - 1);
    if (ioctl(ctl_fd, SIOCGIFHWADDR, &ifr) == 0) memcpy(self_mac, ifr.ifr_hwaddr.sa_data, 6);
    discover_state_t ds; memset(&ds, 0, sizeof(ds));
    ds.ctl_fd = ctl_fd; ds.ifname = ifname;
    disc_init_tx_opts(&ds, pfd, ifname);
    x2d_awdl_init(&ds.awdl, self_mac, "Hasselblad-X2D"); ds.awdl.social_ch = ch;
    ds.awdl.profile = ds.awdl_profile;
    x2d_net6_t n6; x2d_net6_init(&n6, self_mac, disc_net6_tx, disc_udp_rx, &ds);
    n6.tx_flush_cb = disc_net6_flush;
    x2d_ad2x_stats_t st; x2d_ad2x_ioctl(ctl_fd, ifname, X2D_AD2X_SET_MONITOR, 1, NULL, 0, &st);
    uint8_t peer_mac[6] = {0}, peer_ip[16] = {0}, buf[2048]; int found = 0;
    uint64_t t0 = x2d_tls6_now_ms();
    while (!found && x2d_tls6_now_ms() - t0 < 8000ULL) {
        struct pollfd p = { .fd = pfd, .events = POLLIN };
        if (poll(&p, 1, 50) > 0 && (p.revents & POLLIN)) {
            ssize_t n = recv(pfd, buf, sizeof(buf), 0); x2d_awdl_rx_meta_t meta;
            if (n >= 26 && x2d_awdl_unpack_eth88b5(buf, (size_t)n, &meta) && meta.flags == X2D_AWDL_FLAG_MGMT && meta.dot11_len >= 16) {
                uint8_t ip[16]; x2d_net6_mac_to_ll(meta.dot11 + 10, ip);
                if (peer_matches_filter_mac(filter, NULL, meta.dot11 + 10, ip) && x2d_awdl_parse_action(&ds.awdl, meta.rx_tsf, meta.dot11, meta.dot11_len, NULL)) {
                    memcpy(peer_mac, meta.dot11 + 10, 6); memcpy(peer_ip, ip, 16); found = 1;
                }
            }
        }
    }
    if (!found) { printf("[TCPBENCH] Peer not found\n"); close(pfd); return 2; }
    x2d_tls6_api_t api; if (x2d_tls6_api_load(&api) != 0) { close(pfd); return 3; }
    awdl_poll_ctx_t pctx = { .pfd = pfd, .ds = &ds, .n6 = &n6 };
    x2d_tls6_t t6;
    uint16_t lp = (uint16_t)(41000U + (((unsigned)time(NULL) * 131U + (unsigned)getpid()) % 15000U));
    if (x2d_tls6_connect(&t6, &api, &n6, peer_mac, peer_ip, lp, 8770, (uint32_t)time(NULL) ^ 0x12345678U, awdl_poll_rx_cb, &pctx, 12) != 0) {
        printf("[TCPBENCH] TLS connect failed\n"); x2d_tls6_api_unload(&api); close(pfd); return 4;
    }
    char hdr[256];
    size_t body_len = total_kb * 1024U;
    int hlen = snprintf(hdr, sizeof(hdr), "POST /Discover HTTP/1.1\r\nHost: x\r\nContent-Length: %zu\r\n\r\n", body_len);
    uint64_t s0 = x2d_tls6_now_ms();
    int rc = x2d_tls6_write(&t6, hdr, (size_t)hlen);
    static uint8_t blk[16384]; memset(blk, 'A', sizeof(blk));
    size_t sent = 0;
    while (rc > 0 && sent < body_len) {
        size_t chunk = body_len - sent; if (chunk > sizeof(blk)) chunk = sizeof(blk);
        rc = x2d_tls6_write(&t6, blk, chunk);
        if (rc > 0) sent += (size_t)rc;
    }
    while (n6.tcp.tx_len > 0 && n6.tcp.state == X2D_TCP_ESTABLISHED && (x2d_tls6_now_ms() - s0) < 15000ULL) {
        x2d_tls6_pump(&t6, 2);
    }
    uint64_t dt = x2d_tls6_now_ms() - s0; if (dt == 0) dt = 1;
    printf("[TCPBENCH] mode=%s rspec=0x%08x pace=%uus sent=%zu/%zu B in %llu ms (%.1f KB/s) unacked=%zu tx=%u rtx=%u err=%u rx_tcp=%u\n",
           ds.tx_mode == 0 ? "dp" : "ioctl", ds.data_rspec, ds.tx_pace_us,
           sent, body_len, (unsigned long long)dt, (double)sent / (double)dt,
           n6.tcp.tx_len, ds.tx_data_cnt, n6.tcp.rtx_cnt, ds.tx_err_cnt, n6.tcp.rx_tcp_cnt);
    x2d_tls6_close(&t6); x2d_tls6_api_unload(&api);
    x2d_ad2x_ioctl(ctl_fd, ifname, X2D_AD2X_SET_MONITOR, 0, NULL, 0, &st); close(pfd);
    return 0;
}

static int do_sniff(int ctl_fd, const char *ifname, int seconds) {
    int pfd = open_af_packet(ifname);
    if (pfd < 0) return 1;

    uint8_t dummy_mac[6] = { 0x00, 0x90, 0x4C, 0x12, 0xD0, 0x01 };
    x2d_awdl_ctx_t awdl;
    x2d_awdl_init(&awdl, dummy_mac, "Hasselblad-X2D");

    time_t start = time(NULL);
    time_t last_stat = 0;
    unsigned pkt_cnt = 0;
    unsigned mgmt_cnt = 0;
    unsigned data_cnt = 0;
    uint8_t buf[2048];

    while (time(NULL) - start < seconds) {
        time_t now = time(NULL);
        if (now != last_stat) {
            x2d_ad2x_stats_t st;
            if (x2d_ad2x_ioctl(ctl_fd, ifname, X2D_AD2X_GET_STATS, 0, NULL, 0, &st) == 0) {
                print_stats("poll", &st);
            }
            last_stat = now;
        }
        struct pollfd p = { .fd = pfd, .events = POLLIN };
        int r = poll(&p, 1, 200);
        if (r > 0 && (p.revents & POLLIN)) {
            ssize_t n = recv(pfd, buf, sizeof(buf), 0);
            if (n < 26) continue;
            pkt_cnt++;
            x2d_awdl_rx_meta_t meta;
            if (!x2d_awdl_unpack_eth88b5(buf, (size_t)n, &meta)) continue;

            if (meta.flags == X2D_AWDL_FLAG_MGMT) {
                uint8_t stype = 0xFF;
                if (x2d_awdl_parse_action(&awdl, meta.rx_tsf, meta.dot11, meta.dot11_len, &stype)) {
                    mgmt_cnt++;
                    if (mgmt_cnt <= 8) {
                        const x2d_awdl_peer_t *pr = &awdl.peer;
                        printf("  [AWDL-MGMT #%u %s] tsf=%llu offset=%lld us len=%u "
                               "SA=%02x:%02x:%02x:%02x:%02x:%02x ch=%u/%u aw=%u/%u host=%s\n",
                               mgmt_cnt, stype == 0 ? "PSF" : stype == 3 ? "MIF" : "ACT",
                               (unsigned long long)meta.rx_tsf, (long long)pr->tsf_offset,
                               meta.dot11_len,
                               pr->mac[0], pr->mac[1], pr->mac[2], pr->mac[3], pr->mac[4], pr->mac[5],
                               pr->next_ch, pr->master_ch, pr->aw_period, pr->ext_len,
                               pr->hostname[0] ? pr->hostname : "-");
                    }
                }
            } else if (meta.flags == X2D_AWDL_FLAG_DATA) {
                data_cnt++;
                uint8_t smac[6];
                const uint8_t *ip6 = NULL;
                size_t ip6_len = 0;
                if (x2d_awdl_decap_ipv6(meta.dot11, meta.dot11_len, smac, &ip6, &ip6_len)) {
                    if (data_cnt <= 12) {
                        printf("  [AWDL-DATA #%u IPv6] len=%zu next_hdr=%u SA=%02x:%02x:%02x:%02x:%02x:%02x\n",
                               data_cnt, ip6_len, ip6_len >= 7 ? ip6[6] : 0,
                               smac[0], smac[1], smac[2], smac[3], smac[4], smac[5]);
                    }
                } else if (data_cnt <= 6) {
                    printf("  [AWDL-DATA #%u raw] len=%u fc0=0x%02x\n",
                           data_cnt, meta.dot11_len, meta.dot11[0]);
                }
            }
        }
    }
    printf("Summary: af_packet=%u awdl_mgmt=%u awdl_data=%u\n", pkt_cnt, mgmt_cnt, data_cnt);
    close(pfd);
    return 0;
}

int main(int argc, char **argv) {
    if (argc < 3) {
        fprintf(stderr, "Usage:\n"
                        "  %s <ifname> stats\n"
                        "  %s <ifname> monitor <0|1|2>\n"
                        "  %s <ifname> txpsf [ch]\n"
                        "  %s <ifname> sniff <seconds> [mode]\n"
                        "  %s <ifname> discover <seconds> [ch]\n"
                        "  %s <ifname> send <file> [ch] [seconds]\n",
                argv[0], argv[0], argv[0], argv[0], argv[0], argv[0]);
        return 1;
    }
    const char *ifname = argv[1];
    const char *cmd = argv[2];

    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        perror("socket");
        return 2;
    }

    if (strcmp(cmd, "stats") == 0) {
        x2d_ad2x_stats_t s1, s2;
        int rc = x2d_ad2x_ioctl(fd, ifname, X2D_AD2X_GET_STATS, 0, NULL, 0, &s1);
        if (rc < 0) {
            fprintf(stderr, "AD2X_GET_STATS failed: %d (%s)\n", rc, strerror(-rc));
            close(fd);
            return 3;
        }
        print_stats("t0", &s1);
        usleep(100000);
        if (x2d_ad2x_ioctl(fd, ifname, X2D_AD2X_GET_STATS, 0, NULL, 0, &s2) == 0) {
            print_stats("t1", &s2);
            uint64_t t0 = ((uint64_t)s1.tsf_high << 32) | s1.tsf_low;
            uint64_t t1 = ((uint64_t)s2.tsf_high << 32) | s2.tsf_low;
            printf("TSF delta over 100ms = %lld us\n", (long long)(t1 - t0));
        }
    } else if (strcmp(cmd, "monitor") == 0 && argc >= 4) {
        uint32_t mode = (uint32_t)strtoul(argv[3], NULL, 0);
        x2d_ad2x_stats_t st;
        int rc = x2d_ad2x_ioctl(fd, ifname, X2D_AD2X_SET_MONITOR, mode, NULL, 0, &st);
        if (rc < 0) {
            fprintf(stderr, "AD2X_SET_MONITOR failed: %d (%s)\n", rc, strerror(-rc));
            close(fd);
            return 3;
        }
        print_stats("monitor", &st);
    } else if (strcmp(cmd, "txpsf") == 0) {
        uint8_t ch = (argc >= 4) ? (uint8_t)atoi(argv[3]) : 6;
        uint8_t self_mac[6] = { 0x00, 0x90, 0x4C, 0x12, 0xD0, 0x01 };
        struct ifreq ifr;
        memset(&ifr, 0, sizeof(ifr));
        strncpy(ifr.ifr_name, ifname, IFNAMSIZ - 1);
        if (ioctl(fd, SIOCGIFHWADDR, &ifr) == 0) {
            memcpy(self_mac, ifr.ifr_hwaddr.sa_data, 6);
        }
        x2d_ad2x_stats_t st;
        if (x2d_ad2x_ioctl(fd, ifname, X2D_AD2X_GET_STATS, 0, NULL, 0, &st) < 0) {
            fprintf(stderr, "AD2X_GET_STATS failed\n");
            close(fd);
            return 3;
        }
        x2d_awdl_ctx_t awdl;
        x2d_awdl_init(&awdl, self_mac, "Hasselblad-X2D");
        awdl.social_ch = ch;
        uint8_t frame[512];
        size_t flen = x2d_awdl_build_action(&awdl, X2D_AWDL_SUBTYPE_PSF, st.tsf_low, frame, sizeof(frame));
        int rc = x2d_awdl_tx_raw(fd, ifname, frame, flen, &st);
        printf("txpsf(ch=%u, len=%zu): ioctl_rc=%d tx_rc=%d\n", ch, flen, rc, st.tx_rc);
        print_stats("after_tx", &st);
    } else if (strcmp(cmd, "sniff") == 0 && argc >= 4) {
        int sec = atoi(argv[3]);
        if (sec <= 0) sec = 5;
        if (argc >= 5) {
            uint32_t mode = (uint32_t)strtoul(argv[4], NULL, 0);
            x2d_ad2x_stats_t st;
            if (x2d_ad2x_ioctl(fd, ifname, X2D_AD2X_SET_MONITOR, mode, NULL, 0, &st) == 0) {
                print_stats("set_mon", &st);
            }
        }
        do_sniff(fd, ifname, sec);
    } else if (strcmp(cmd, "discover") == 0 && argc >= 4) {
        int sec = atoi(argv[3]);
        if (sec <= 0) sec = 6;
        uint8_t ch = (argc >= 5) ? (uint8_t)atoi(argv[4]) : 6;
        do_discover(fd, ifname, sec, ch);
    } else if (strcmp(cmd, "send") == 0 && argc >= 4) {
        const char *fpath = argv[3];
        uint8_t ch = (argc >= 5) ? (uint8_t)atoi(argv[4]) : 149;
        int sec = (argc >= 6) ? atoi(argv[5]) : 20;
        const char *filter = (argc >= 7) ? argv[6] : NULL;
        int rc = do_send(fd, ifname, fpath, ch, sec, filter);
        close(fd);
        return rc;
    } else if (strcmp(cmd, "bench") == 0) {
        uint8_t ch = (argc >= 4) ? (uint8_t)atoi(argv[3]) : 149;
        const char *filter = (argc >= 5) ? argv[4] : NULL;
        uint32_t rspec = (argc >= 6) ? (uint32_t)strtoul(argv[5], NULL, 0) : 0U;
        size_t plen = (argc >= 7) ? (size_t)strtoul(argv[6], NULL, 0) : 0U;
        int cnt = (argc >= 8) ? atoi(argv[7]) : 0;
        int rc = do_bench(fd, ifname, ch, filter, rspec, plen, cnt);
        close(fd);
        return rc;
    } else if (strcmp(cmd, "tcpbench") == 0) {
        uint8_t ch = (argc >= 4) ? (uint8_t)atoi(argv[3]) : 149;
        const char *filter = (argc >= 5) ? argv[4] : NULL;
        size_t kb = (argc >= 6) ? (size_t)atoi(argv[5]) : 256U;
        int rc = do_tcpbench(fd, ifname, ch, filter, kb);
        close(fd);
        return rc;
    } else if (strcmp(cmd, "dump") == 0) {
        int pfd = open_af_packet(ifname);
        if (pfd < 0) { close(fd); return 4; }
        x2d_ad2x_stats_t st;
        x2d_ad2x_ioctl(fd, ifname, X2D_AD2X_SET_MONITOR, 1, NULL, 0, &st);
        uint8_t buf[2048];
        time_t end = time(NULL) + 5;
        int got_mgmt = 0, got_data = 0;
        while (time(NULL) < end && (!got_mgmt || !got_data)) {
            struct pollfd p = { .fd = pfd, .events = POLLIN };
            if (poll(&p, 1, 200) > 0 && (p.revents & POLLIN)) {
                ssize_t n = recv(pfd, buf, sizeof(buf), 0);
                x2d_awdl_rx_meta_t meta;
                if (n >= 26 && x2d_awdl_unpack_eth88b5(buf, (size_t)n, &meta)) {
                    if (meta.flags == X2D_AWDL_FLAG_MGMT && !got_mgmt) {
                        got_mgmt = 1;
                        printf("DUMP MGMT len=%u tsf=%llu\n", meta.dot11_len, (unsigned long long)meta.rx_tsf);
                        for (uint16_t i = 0; i < meta.dot11_len; i++) {
                            if ((i % 16) == 0) printf("%04x:", i);
                            printf(" %02x", meta.dot11[i]);
                            if ((i % 16) == 15 || i + 1 == meta.dot11_len) printf("\n");
                        }
                        break;
                    } else if (meta.flags == X2D_AWDL_FLAG_DATA && !got_data) {
                        got_data = 1;
                        printf("DUMP DATA len=%u tsf=%llu\n", meta.dot11_len, (unsigned long long)meta.rx_tsf);
                        for (uint16_t i = 0; i < meta.dot11_len && i < 128; i++) {
                            if ((i % 16) == 0) printf("%04x:", i);
                            printf(" %02x", meta.dot11[i]);
                            if ((i % 16) == 15 || i + 1 == meta.dot11_len) printf("\n");
                        }
                    }
                }
            }
        }
        close(pfd);
    } else if (strcmp(cmd, "mode") == 0 && argc >= 4) {
        const char *m = argv[3];
        if (strcmp(m, "awdl") == 0) {
            int ch = (argc >= 5) ? atoi(argv[4]) : 149;
            int bw = (argc >= 6) ? atoi(argv[5]) : 80;
            if (bw != 20 && bw != 40 && bw != 80) bw = 80;
            char scmd[640];
            snprintf(scmd, sizeof(scmd),
                     "ip link set %s up 2>/dev/null; "
                     "wl -i %s down; wl -i %s mpc 0; wl -i %s ap 1; "
                     "wl -i %s country US; wl -i %s chanspec %d/%d; "
                     "wl -i %s up; wl -i %s ssid X2D_AWDL; wl -i %s bss up; "
                     "wl -i %s wme_ac ap be aifsn 1 ecwmin 1 ecwmax 2 txop 0x5e 2>/dev/null",
                     ifname, ifname, ifname, ifname, ifname, ifname, ch, bw,
                     ifname, ifname, ifname, ifname);
            int rc = system(scmd);
            x2d_ad2x_stats_t st;
            memset(&st, 0, sizeof(st));
            x2d_ad2x_ioctl(fd, ifname, X2D_AD2X_GET_STATS, 0, NULL, 0, &st);
            printf("[MODE] switched to AWDL (ch=%d/%d rc=%d)\n", ch, bw, rc);
            print_stats("awdl_mode", &st);
        } else if (strcmp(m, "mta") == 0 || strcmp(m, "normal") == 0) {
            x2d_ad2x_stats_t st;
            memset(&st, 0, sizeof(st));
            x2d_ad2x_ioctl(fd, ifname, X2D_AD2X_SET_MONITOR, 0, NULL, 0, &st);
            char scmd[256];
            snprintf(scmd, sizeof(scmd),
                     "wl -i %s bss down 2>/dev/null; wl -i %s down 2>/dev/null; "
                     "wl -i %s ap 0 2>/dev/null; ip link set %s down 2>/dev/null",
                     ifname, ifname, ifname, ifname);
            int rc = system(scmd);
            printf("[MODE] switched to MTA/Normal Wi-Fi (monitor=0, rc=%d)\n", rc);
            print_stats("mta_mode", &st);
        } else {
            fprintf(stderr, "Usage: %s <ifname> mode <awdl|mta> [ch] [bw]\n", argv[0]);
            close(fd);
            return 1;
        }
    } else {
        fprintf(stderr, "Unknown command: %s\n", cmd);
        close(fd);
        return 1;
    }

    close(fd);
    return 0;
}
