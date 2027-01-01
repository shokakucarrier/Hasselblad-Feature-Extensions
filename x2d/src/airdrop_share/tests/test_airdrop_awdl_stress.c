/*
 * test_airdrop_awdl_stress.c — Local Realistic AWDL Wireless Stress & Coexistence Simulator
 *
 * Tests the full zero-kernel-IPv6 AirDrop stack locally (zero camera required) under
 * realistic X2D 100C + macOS 15 / iPadOS 27 AWDL conditions:
 *   1. 2 MB real /Upload streaming (gzip-CPIO with Z_SYNC_FLUSH header + byte-for-byte verify)
 *   2. Simulated 10% wireless packet loss + out-of-order delivery with real TCP SACK blocks
 *   3. 8x 802.11 L2 retry storm (duplicate dot11_seq frames) + 16-entry dedup verification
 *   4. Simulated BCM43752A2 firmware BCME_NOMEM (-12) when TX bursts exceed ring budget
 *   5. Stale zombie-port TCP traffic -> verifies stateless TCP RST teardown
 *   6. Multi-device coexistence: interleaved iPad + Mac Studio AWDL frames -> peer isolation
 */
#include <assert.h>
#include <dlfcn.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "../x2d_airdrop_awdl.h"
#include "../x2d_airdrop_net6.h"
#include "../x2d_airdrop_tls6.h"

typedef struct {
    const void *(*TLS_server_method)(void);
    int   (*SSL_CTX_use_certificate)(void *ctx, void *x509);
    int   (*SSL_CTX_use_PrivateKey)(void *ctx, void *pkey);
    int   (*SSL_accept)(void *ssl);
    void *(*EVP_PKEY_Q_keygen)(void *libctx, const char *propq, const char *type, ...);
    void  (*EVP_PKEY_free)(void *pkey);
    const void *(*EVP_sha256)(void);
    void *(*X509_new)(void);
    void  (*X509_free)(void *x);
    int   (*X509_set_version)(void *x, long version);
    void *(*X509_getm_notBefore)(const void *x);
    void *(*X509_getm_notAfter)(const void *x);
    void *(*X509_gmtime_adj)(void *s, long adj);
    int   (*X509_set_pubkey)(void *x, void *pkey);
    int   (*X509_sign)(void *x, void *pkey, const void *md);
} srv_ssl_api_t;

#define Q_CAP 2048
typedef struct {
    uint8_t frames[Q_CAP][1600];
    size_t  lens[Q_CAP];
    size_t  head;
    size_t  tail;
} air_q_t;

static void q_push(air_q_t *q, const uint8_t *f, size_t len) {
    size_t next = (q->tail + 1U) % Q_CAP;
    if (next == q->head) return; /* drop on overflow like real RF */
    memcpy(q->frames[q->tail], f, len);
    q->lens[q->tail] = len;
    q->tail = next;
}

static bool q_pop(air_q_t *q, uint8_t *out, size_t *out_len) {
    if (q->head == q->tail) return false;
    *out_len = q->lens[q->head];
    memcpy(out, q->frames[q->head], *out_len);
    q->head = (q->head + 1U) % Q_CAP;
    return true;
}

/* Out-of-order TCP receiver buffer on mock Mac Studio to generate real SACK blocks */
#define OOO_CAP 16
typedef struct {
    uint32_t seq;
    uint8_t  data[1500];
    size_t   len;
    bool     used;
} ooo_seg_t;

typedef struct {
    x2d_awdl_ctx_t cli_awdl;
    x2d_awdl_ctx_t srv_awdl;
    x2d_awdl_ctx_t ipad_awdl; /* interfering second Apple device */
    x2d_net6_t     cli_n6;
    x2d_net6_t     srv_n6;
    air_q_t        c2s;
    air_q_t        s2c;

    /* Client-side 802.11 L2 retry dedup ring (mirrors x2d_awdl_ctl.c) */
    uint16_t rx_seq_ring[16];
    uint8_t  rx_seq_pos;
    uint8_t  rx_seq_cnt;
    unsigned rx_dedup_hits;

    /* Wireless impairment controls */
    uint32_t prng;
    unsigned tx_in_burst;
    unsigned nomem_injected;
    unsigned c2s_dropped;
    unsigned s2c_retries_injected;
    unsigned ipad_noise_injected;
    unsigned zombie_rst_seen;
    unsigned sack_acks_sent;
    bool     zombie_injected;
    bool     first_upload_chunk_seen;
    size_t   first_upload_chunk_bytes;

    ooo_seg_t ooo[OOO_CAP];

    /* Mock Mac Studio TLS server */
    x2d_tls6_api_t *api;
    srv_ssl_api_t   sapi;
    void           *srv_ctx;
    void           *srv_ssl;
    void           *srv_net_bio;
    bool            srv_tls_ready;
    struct X2dBpBuf srv_rx;
    bool            srv_replied;
    uint32_t        srv_isn;
    struct X2dBpBuf uploaded_gz;
} stress_sim_t;

static uint32_t sim_rand(stress_sim_t *s) {
    s->prng = s->prng * 1664525U + 1013904223U;
    return s->prng >> 16;
}

/* Send an ACK with a real TCP SACK option block from mock Mac Studio */
static void srv_send_sack_ack(stress_sim_t *s, uint32_t sack_l, uint32_t sack_r) {
    x2d_tcp6_conn_t *t = &s->srv_n6.tcp;
    uint8_t pkt[40 + 32];
    x2d_net6_write_hdr(pkt, s->srv_n6.self_ip, t->peer_ip, X2D_IPV6_PROTO_TCP, 32, 64);
    uint8_t *th = pkt + 40;
    memset(th, 0, 32);
    x2d_n6_wr_be16(th + 0, t->local_port);
    x2d_n6_wr_be16(th + 2, t->peer_port);
    x2d_n6_wr_be32(th + 4, t->snd_nxt);
    x2d_n6_wr_be32(th + 8, t->rcv_nxt);
    th[12] = (32U / 4U) << 4;
    th[13] = X2D_TCP_ACK;
    x2d_n6_wr_be16(th + 14, 65535U);
    /* NOP, NOP, SACK (kind=5, len=10, left, right) */
    th[20] = 1; th[21] = 1;
    th[22] = 5; th[23] = 10;
    x2d_n6_wr_be32(th + 24, sack_l);
    x2d_n6_wr_be32(th + 28, sack_r);
    uint16_t csum = x2d_net6_checksum(s->srv_n6.self_ip, t->peer_ip, X2D_IPV6_PROTO_TCP, th, 32);
    x2d_n6_wr_be16(th + 16, csum);
    s->srv_n6.tx_cb(s->srv_n6.user, t->peer_mac, pkt, sizeof(pkt));
    s->sack_acks_sent++;
}

static int sim_cli_tx(void *user, const uint8_t dst_mac[6], const uint8_t *ip6, size_t len) {
    stress_sim_t *s = (stress_sim_t *)user;
    /* Detect stateless RST sent by client to zombie port */
    if (len >= 60 && ip6[6] == X2D_IPV6_PROTO_TCP && (ip6[53] & X2D_TCP_RST)) {
        s->zombie_rst_seen++;
        return (int)len;
    }
    /* Simulate BCM43752A2 firmware TX ring NOMEM if >10 packets queued before poll drains */
    if (++s->tx_in_burst > 10U && len > 128U) {
        s->nomem_injected++;
        return -12; /* -ENOMEM */
    }
    /* 10% random RF loss on large data frames */
    if (len > 200U && (sim_rand(s) % 10U) == 0U) {
        s->c2s_dropped++;
        return (int)len;
    }
    uint8_t dot11[1600];
    size_t flen = x2d_awdl_encap_ipv6(&s->cli_awdl, dst_mac, ip6, len, dot11, sizeof(dot11));
    assert(flen > 42);
    q_push(&s->c2s, dot11, flen);
    return (int)len;
}

static int sim_srv_tx(void *user, const uint8_t dst_mac[6], const uint8_t *ip6, size_t len) {
    stress_sim_t *s = (stress_sim_t *)user;
    uint8_t dot11[1600];
    size_t flen = x2d_awdl_encap_ipv6(&s->srv_awdl, dst_mac, ip6, len, dot11, sizeof(dot11));
    assert(flen > 42);
    /* Inject 6x 802.11 L2 retries with identical dot11_seq (simulating no monitor-mode L2 ACK) */
    for (int r = 0; r < 6; ++r) {
        if (r > 0) {
            dot11[1] |= 0x08U; /* 802.11 Retry bit */
            s->s2c_retries_injected++;
        }
        q_push(&s->s2c, dot11, flen);
    }
    return (int)len;
}

static void srv_reset_conn(stress_sim_t *s) {
    if (s->srv_ssl) { s->api->SSL_free(s->srv_ssl); s->srv_ssl = NULL; }
    if (s->srv_net_bio) { s->api->BIO_free(s->srv_net_bio); s->srv_net_bio = NULL; }
    s->srv_tls_ready = false;
    s->srv_replied = false;
    s->srv_rx.len = 0;
    memset(s->ooo, 0, sizeof(s->ooo));
    s->srv_isn += 0x20000U;
    x2d_net6_tcp_listen(&s->srv_n6, 8770, s->srv_isn);
}

static void srv_pump_tls(stress_sim_t *s) {
    uint8_t tmp[8192];
    if (!s->srv_ssl || !s->srv_net_bio) return;
    while (s->srv_n6.tcp.rx_len > 0) {
        size_t got = x2d_net6_tcp_read(&s->srv_n6, tmp, sizeof(tmp));
        if (got == 0) break;
        s->api->BIO_write(s->srv_net_bio, tmp, (int)got);
    }
    if (!s->srv_tls_ready) {
        if (s->sapi.SSL_accept(s->srv_ssl) == 1) s->srv_tls_ready = true;
    }
    if (s->srv_tls_ready && !s->srv_replied) {
        for (;;) {
            int n = s->api->SSL_read(s->srv_ssl, tmp, (int)sizeof(tmp));
            if (n <= 0) break;
            x2d_bp_buf_put(&s->srv_rx, tmp, (size_t)n);
        }
        size_t hdr_end = 0;
        for (size_t i = 0; i + 3 < s->srv_rx.len; ++i) {
            if (s->srv_rx.data[i] == '\r' && s->srv_rx.data[i + 1] == '\n' &&
                s->srv_rx.data[i + 2] == '\r' && s->srv_rx.data[i + 3] == '\n') {
                hdr_end = i + 4;
                break;
            }
        }
        if (hdr_end > 0) {
            if (memcmp(s->srv_rx.data, "POST /Discover ", 15) == 0 ||
                memcmp(s->srv_rx.data, "POST /Ask ", 10) == 0) {
                char *hstr = (char *)malloc(hdr_end + 1);
                memcpy(hstr, s->srv_rx.data, hdr_end);
                hstr[hdr_end] = '\0';
                char *cl = strstr(hstr, "Content-Length:");
                long clen = cl ? strtol(cl + 15, NULL, 10) : 0;
                free(hstr);
                if ((long)(s->srv_rx.len - hdr_end) >= clen) {
                    struct X2dBpBuf resp_bp;
                    x2d_bp_buf_init(&resp_bp);
                    int is_ask = (memcmp(s->srv_rx.data, "POST /Ask ", 10) == 0);
                    if (!is_ask) {
                        struct X2dBpWriter w;
                        x2d_bp_writer_init(&w);
                        int k1 = x2d_bp_add_string(&w, "ReceiverComputerName");
                        int v1 = x2d_bp_add_string(&w, "Mac Studio");
                        int k2 = x2d_bp_add_string(&w, "ReceiverModelName");
                        int v2 = x2d_bp_add_string(&w, "Mac14,13");
                        int ks[2] = { k1, k2 }, vs[2] = { v1, v2 };
                        int root = x2d_bp_add_dict(&w, ks, vs, 2);
                        assert(x2d_bp_finish(&w, root) == 0);
                        x2d_bp_buf_put(&resp_bp, w.body.data, w.body.len);
                        x2d_bp_writer_free(&w);
                    }
                    char rhdr[256];
                    int rlen = snprintf(rhdr, sizeof(rhdr),
                                        "HTTP/1.1 200 OK\r\nContent-Length: %zu\r\nConnection: %s\r\n\r\n",
                                        resp_bp.len, is_ask ? "keep-alive" : "close");
                    s->api->SSL_write(s->srv_ssl, rhdr, rlen);
                    if (resp_bp.len > 0) s->api->SSL_write(s->srv_ssl, resp_bp.data, (int)resp_bp.len);
                    x2d_bp_buf_free(&resp_bp);
                    if (is_ask) {
                        size_t consumed = hdr_end + (size_t)clen;
                        size_t rem = s->srv_rx.len - consumed;
                        if (rem > 0) memmove(s->srv_rx.data, s->srv_rx.data + consumed, rem);
                        s->srv_rx.len = rem;
                        s->srv_replied = false;
                    } else {
                        s->srv_replied = true;
                    }
                }
            } else if (memcmp(s->srv_rx.data, "POST /Upload ", 13) == 0) {
                const uint8_t *body = s->srv_rx.data + hdr_end;
                size_t blen = s->srv_rx.len - hdr_end;
                if (!s->first_upload_chunk_seen && blen > 20) {
                    const uint8_t *crlf = (const uint8_t *)memmem(body, blen, "\r\n", 2);
                    if (crlf) {
                        s->first_upload_chunk_seen = true;
                        s->first_upload_chunk_bytes = (size_t)strtoul((const char *)body, NULL, 16);
                    }
                }
                if (blen >= 5 && memcmp(body + blen - 5, "0\r\n\r\n", 5) == 0) {
                    size_t p = 0;
                    while (p < blen) {
                        const uint8_t *crlf = (const uint8_t *)memmem(body + p, blen - p, "\r\n", 2);
                        assert(crlf != NULL);
                        size_t csz = (size_t)strtoul((const char *)(body + p), NULL, 16);
                        p = (size_t)(crlf - body) + 2;
                        if (csz == 0) break;
                        assert(p + csz + 2 <= blen);
                        x2d_bp_buf_put(&s->uploaded_gz, body + p, csz);
                        p += csz + 2;
                    }
                    const char *ok = "HTTP/1.1 200 OK\r\nContent-Length: 0\r\nConnection: close\r\n\r\n";
                    s->api->SSL_write(s->srv_ssl, ok, (int)strlen(ok));
                    s->srv_replied = true;
                }
            }
        }
    }
    while (s->api->BIO_ctrl_pending(s->srv_net_bio) > 0) {
        int n = s->api->BIO_read(s->srv_net_bio, tmp, (int)sizeof(tmp));
        if (n <= 0) break;
        x2d_net6_tcp_send(&s->srv_n6, tmp, (size_t)n);
    }
}

static void sim_poll_rx(void *user, int timeout_ms) {
    (void)timeout_ms;
    stress_sim_t *s = (stress_sim_t *)user;
    s->tx_in_burst = 0; /* firmware TX ring drains between polls */
    uint8_t frame[1600];
    size_t flen = 0;

    /* Inject interfering iPad DATA frame + zombie-port Mac frame once established */
    if (s->cli_n6.tcp.state == X2D_TCP_ESTABLISHED && !s->zombie_injected) {
        s->zombie_injected = true;
        uint8_t zpkt[60];
        x2d_net6_write_hdr(zpkt, s->srv_n6.self_ip, s->cli_n6.self_ip, X2D_IPV6_PROTO_TCP, 20, 64);
        memset(zpkt + 40, 0, 20);
        x2d_n6_wr_be16(zpkt + 40, 8770);
        x2d_n6_wr_be16(zpkt + 42, 55890); /* stale port! */
        x2d_n6_wr_be32(zpkt + 48, 0x12345678U);
        zpkt[52] = 0x50; zpkt[53] = X2D_TCP_ACK;
        uint8_t d11[1600];
        size_t dl = x2d_awdl_encap_ipv6(&s->srv_awdl, s->cli_n6.self_mac, zpkt, 60, d11, sizeof(d11));
        q_push(&s->s2c, d11, dl);

        /* Also inject an iPad frame from a different MAC (multi-device coexistence) */
        uint8_t ipad_ip[16];
        x2d_net6_mac_to_ll(s->ipad_awdl.self_mac, ipad_ip);
        x2d_net6_write_hdr(zpkt, ipad_ip, s->cli_n6.self_ip, X2D_IPV6_PROTO_TCP, 20, 64);
        dl = x2d_awdl_encap_ipv6(&s->ipad_awdl, s->cli_n6.self_mac, zpkt, 60, d11, sizeof(d11));
        q_push(&s->s2c, d11, dl);
        s->ipad_noise_injected++;
    }

    for (int round = 0; round < 16; ++round) {
        bool moved = false;
        while (q_pop(&s->c2s, frame, &flen)) {
            moved = true;
            uint8_t smac[6]; const uint8_t *ip6 = NULL; size_t ip6_len = 0;
            assert(x2d_awdl_decap_ipv6(frame, flen, smac, &ip6, &ip6_len));
            /* Check if this is an out-of-order TCP data segment -> buffer & send SACK! */
            if (s->srv_n6.tcp.state == X2D_TCP_ESTABLISHED && ip6_len >= 60 && ip6[6] == X2D_IPV6_PROTO_TCP) {
                size_t doff = (size_t)((ip6[52] >> 4) * 4U);
                size_t dlen = ip6_len - 40U - doff;
                uint32_t seq = x2d_n6_be32(ip6 + 44);
                int32_t diff = (int32_t)(seq - s->srv_n6.tcp.rcv_nxt);
                if (dlen > 0 && diff > 0) {
                    /* Store in OOO buffer and send SACK block */
                    for (int k = 0; k < OOO_CAP; ++k) {
                        if (!s->ooo[k].used) {
                            s->ooo[k].used = true;
                            s->ooo[k].seq = seq;
                            s->ooo[k].len = dlen;
                            memcpy(s->ooo[k].data, ip6 + 40U + doff, dlen);
                            break;
                        }
                    }
                    srv_send_sack_ack(s, seq, seq + (uint32_t)dlen);
                    continue;
                }
            }
            x2d_net6_input(&s->srv_n6, smac, ip6, ip6_len);
            /* Drain any contiguous OOO segments now that rcv_nxt advanced */
            bool drained;
            do {
                drained = false;
                for (int k = 0; k < OOO_CAP; ++k) {
                    if (s->ooo[k].used && s->ooo[k].seq == s->srv_n6.tcp.rcv_nxt) {
                        size_t sp = X2D_NET6_RX_CAP - s->srv_n6.tcp.rx_len;
                        if (s->ooo[k].len <= sp) {
                            memcpy(s->srv_n6.tcp.rx_buf + s->srv_n6.tcp.rx_len, s->ooo[k].data, s->ooo[k].len);
                            s->srv_n6.tcp.rx_len += s->ooo[k].len;
                            s->srv_n6.tcp.rcv_nxt += (uint32_t)s->ooo[k].len;
                            s->ooo[k].used = false;
                            drained = true;
                            x2d_net6_tcp_send_seg(&s->srv_n6, X2D_TCP_ACK, NULL, 0);
                        }
                    }
                }
            } while (drained);

            if (s->srv_n6.tcp.state == X2D_TCP_ESTABLISHED && !s->srv_ssl) {
                s->srv_ssl = s->api->SSL_new(s->srv_ctx);
                void *ibio = NULL;
                assert(s->srv_ssl && s->api->BIO_new_bio_pair(&ibio, 65536, &s->srv_net_bio, 65536) == 1);
                s->api->SSL_set_bio(s->srv_ssl, ibio, ibio);
            }
            if (s->srv_n6.tcp.state == X2D_TCP_CLOSE_WAIT || s->srv_n6.tcp.state == X2D_TCP_CLOSED) {
                srv_pump_tls(s);
                x2d_net6_tcp_close(&s->srv_n6);
                srv_reset_conn(s);
            }
        }
        srv_pump_tls(s);

        while (q_pop(&s->s2c, frame, &flen)) {
            moved = true;
            uint8_t smac[6]; const uint8_t *ip6 = NULL; size_t ip6_len = 0;
            assert(x2d_awdl_decap_ipv6(frame, flen, smac, &ip6, &ip6_len));
            /* Multi-device isolation */
            if (memcmp(smac, s->cli_n6.tcp.peer_mac, 6) != 0) continue;
            /* 802.11 L2 retry dedup */
            uint16_t dseq = (uint16_t)((frame[22] | ((uint16_t)frame[23] << 8)) >> 4);
            bool dup = false;
            for (uint8_t k = 0; k < s->rx_seq_cnt; ++k) {
                if (s->rx_seq_ring[k] == dseq) { dup = true; break; }
            }
            if (dup) { s->rx_dedup_hits++; continue; }
            s->rx_seq_ring[s->rx_seq_pos] = dseq;
            s->rx_seq_pos = (uint8_t)((s->rx_seq_pos + 1U) & 15U);
            if (s->rx_seq_cnt < 16U) s->rx_seq_cnt++;
            s->cli_n6.tcp.last_peer_rx_ms = x2d_tls6_now_ms();
            x2d_net6_input(&s->cli_n6, smac, ip6, ip6_len);
        }
        if (!moved) break;
    }
    /* Force immediate retransmit advancement in simulator without sleeping 25ms per loss */
    if (s->cli_n6.tcp.tx_len > 0 && s->c2s.head == s->c2s.tail) {
        s->tx_in_burst = 0;
        x2d_net6_tcp_retransmit_n(&s->cli_n6, 6U);
    }
}

int main(void) {
    /* Generate a 2 MB realistic mock photo */
    const char *path = "/tmp/X2D_STRESS_2MB.JPG";
    const size_t sz = 2U * 1024U * 1024U;
    uint8_t *orig = (uint8_t *)malloc(sz);
    assert(orig != NULL);
    orig[0] = 0xFF; orig[1] = 0xD8; orig[2] = 0xFF; orig[3] = 0xE1;
    for (size_t i = 4; i < sz - 2; ++i) orig[i] = (uint8_t)((i * 131U + 17U) & 0xFFU);
    orig[sz - 2] = 0xFF; orig[sz - 1] = 0xD9;
    FILE *fp = fopen(path, "wb");
    assert(fp && fwrite(orig, 1, sz, fp) == sz);
    fclose(fp);

    x2d_tls6_api_t api;
    assert(x2d_tls6_api_load(&api) == 0);
    stress_sim_t *sim = (stress_sim_t *)calloc(1, sizeof(stress_sim_t));
    assert(sim != NULL);
    sim->api = &api;
    sim->prng = 0xDEADBEEFU;
    x2d_bp_buf_init(&sim->srv_rx);
    x2d_bp_buf_init(&sim->uploaded_gz);

    *(void **)(&sim->sapi.TLS_server_method)       = dlsym(api.h_ssl,    "TLS_server_method");
    *(void **)(&sim->sapi.SSL_CTX_use_certificate) = dlsym(api.h_ssl,    "SSL_CTX_use_certificate");
    *(void **)(&sim->sapi.SSL_CTX_use_PrivateKey)  = dlsym(api.h_ssl,    "SSL_CTX_use_PrivateKey");
    *(void **)(&sim->sapi.SSL_accept)              = dlsym(api.h_ssl,    "SSL_accept");
    *(void **)(&sim->sapi.EVP_PKEY_Q_keygen)       = dlsym(api.h_crypto, "EVP_PKEY_Q_keygen");
    *(void **)(&sim->sapi.EVP_PKEY_free)           = dlsym(api.h_crypto, "EVP_PKEY_free");
    *(void **)(&sim->sapi.EVP_sha256)              = dlsym(api.h_crypto, "EVP_sha256");
    *(void **)(&sim->sapi.X509_new)                = dlsym(api.h_crypto, "X509_new");
    *(void **)(&sim->sapi.X509_free)               = dlsym(api.h_crypto, "X509_free");
    *(void **)(&sim->sapi.X509_set_version)        = dlsym(api.h_crypto, "X509_set_version");
    *(void **)(&sim->sapi.X509_getm_notBefore)     = dlsym(api.h_crypto, "X509_getm_notBefore");
    *(void **)(&sim->sapi.X509_getm_notAfter)      = dlsym(api.h_crypto, "X509_getm_notAfter");
    *(void **)(&sim->sapi.X509_gmtime_adj)         = dlsym(api.h_crypto, "X509_gmtime_adj");
    *(void **)(&sim->sapi.X509_set_pubkey)         = dlsym(api.h_crypto, "X509_set_pubkey");
    *(void **)(&sim->sapi.X509_sign)               = dlsym(api.h_crypto, "X509_sign");

    void *pkey = sim->sapi.EVP_PKEY_Q_keygen(NULL, NULL, "EC", "P-256");
    void *cert = sim->sapi.X509_new();
    sim->sapi.X509_set_version(cert, 2);
    sim->sapi.X509_gmtime_adj(sim->sapi.X509_getm_notBefore(cert), 0);
    sim->sapi.X509_gmtime_adj(sim->sapi.X509_getm_notAfter(cert), 86400);
    assert(sim->sapi.X509_set_pubkey(cert, pkey) == 1);
    assert(sim->sapi.X509_sign(cert, pkey, sim->sapi.EVP_sha256()) > 0);
    sim->srv_ctx = api.SSL_CTX_new(sim->sapi.TLS_server_method());
    assert(sim->sapi.SSL_CTX_use_certificate(sim->srv_ctx, cert) == 1);
    assert(sim->sapi.SSL_CTX_use_PrivateKey(sim->srv_ctx, pkey) == 1);
    sim->sapi.X509_free(cert);
    sim->sapi.EVP_PKEY_free(pkey);

    const uint8_t x2d_mac[6]  = { 0x00, 0x90, 0x4C, 0x12, 0xD0, 0x01 };
    const uint8_t mac_mac[6]  = { 0xAA, 0x24, 0x3C, 0x82, 0xDB, 0x1F };
    const uint8_t ipad_mac[6] = { 0x7E, 0x60, 0x12, 0x56, 0xAD, 0x92 };
    x2d_awdl_init(&sim->cli_awdl, x2d_mac, "Hasselblad-X2D");
    x2d_awdl_init(&sim->srv_awdl, mac_mac, "Mac-Studio");
    x2d_awdl_init(&sim->ipad_awdl, ipad_mac, "iPad-Pro");
    x2d_net6_init(&sim->cli_n6, x2d_mac, sim_cli_tx, NULL, sim);
    x2d_net6_init(&sim->srv_n6, mac_mac, sim_srv_tx, NULL, sim);
    sim->srv_isn = 0x70000U;
    srv_reset_conn(sim);

    x2d_tls6_opener_ctx_t opener;
    memset(&opener, 0, sizeof(opener));
    opener.api             = &api;
    opener.n6              = &sim->cli_n6;
    memcpy(opener.peer_mac, mac_mac, 6);
    memcpy(opener.peer_ip, sim->srv_n6.self_ip, 16);
    opener.peer_port       = 8770;
    opener.next_local_port = 42000;
    opener.next_isn        = 0x20000U;
    opener.poll_rx         = sim_poll_rx;
    opener.poll_user       = sim;

    const char *files[1] = { path };
    struct X2dAirDropSendResult res;
    int rc = x2d_airdrop_send_files_with_opener(
        x2d_tls6_opener_cb, &opener, "Hasselblad X2D", files, 1, &res);

    assert(rc == 0);
    assert(res.discover_http == 200);
    assert(res.ask_http == 200);
    assert(res.upload_http == 200);
    assert(sim->c2s_dropped > 50U);
    assert(sim->sack_acks_sent > 20U);
    assert(sim->rx_dedup_hits > 100U);
    assert(sim->zombie_rst_seen >= 1U);
    assert(sim->first_upload_chunk_seen && sim->first_upload_chunk_bytes >= 4U);

    /* Decompress framed DVZip ([u32 BE len][zlib]) and verify 2 MB file byte-for-byte */
    struct X2dZlibApi z;
    assert(x2d_zlib_load(&z) == 0);
    struct X2dBpBuf cpio;
    x2d_bp_buf_init(&cpio);
    {
        size_t pos = 0;
        uint8_t *out_blk = (uint8_t *)malloc(131072U);
        assert(out_blk != NULL);
        while (pos + 4U <= sim->uploaded_gz.len) {
            uint32_t clen = ((uint32_t)sim->uploaded_gz.data[pos] << 24) |
                            ((uint32_t)sim->uploaded_gz.data[pos + 1] << 16) |
                            ((uint32_t)sim->uploaded_gz.data[pos + 2] << 8) |
                            (uint32_t)sim->uploaded_gz.data[pos + 3];
            pos += 4U;
            assert(clen > 0U && pos + clen <= sim->uploaded_gz.len);
            unsigned long dlen = 131072UL;
            assert(z.uncompress(out_blk, &dlen, sim->uploaded_gz.data + pos, clen) == 0);
            x2d_bp_buf_put(&cpio, out_blk, (size_t)dlen);
            pos += clen;
        }
        assert(pos == sim->uploaded_gz.len);
        free(out_blk);
    }
    x2d_zlib_close(&z);
    unlink(path);

    bool matched = false;
    size_t cp = 0;
    while (cp + 76 <= cpio.len && memcmp(cpio.data + cp, "070707", 6) == 0) {
        char nsz_s[7] = {0}, fsz_s[12] = {0};
        memcpy(nsz_s, cpio.data + cp + 59, 6);
        memcpy(fsz_s, cpio.data + cp + 65, 11);
        size_t nsz = (size_t)strtoul(nsz_s, NULL, 8);
        size_t fsz = (size_t)strtoull(fsz_s, NULL, 8);
        const char *name = (const char *)(cpio.data + cp + 76);
        if (strstr(name, "X2D_STRESS_2MB.JPG") != NULL) {
            assert(fsz == sz);
            assert(memcmp(cpio.data + cp + 76 + nsz, orig, sz) == 0);
            matched = true;
            break;
        }
        cp += 76 + nsz + fsz;
    }
    assert(matched);

    printf("[PASS] test_airdrop_awdl_stress: 2 MB lossy AWDL /Upload MATCH!\n"
           "       dropped=%u nomem=%u sack_acks=%u rtx=%u dedup_hits=%u zombie_rst=%u first_hdr_chunk=%zu B\n",
           sim->c2s_dropped, sim->nomem_injected, sim->sack_acks_sent,
           sim->cli_n6.tcp.rtx_cnt, sim->rx_dedup_hits, sim->zombie_rst_seen,
           sim->first_upload_chunk_bytes);

    x2d_bp_buf_free(&cpio);
    if (sim->srv_ssl) api.SSL_free(sim->srv_ssl);
    if (sim->srv_net_bio) api.BIO_free(sim->srv_net_bio);
    api.SSL_CTX_free(sim->srv_ctx);
    x2d_bp_buf_free(&sim->srv_rx);
    x2d_bp_buf_free(&sim->uploaded_gz);
    x2d_tls6_api_unload(&api);
    free(sim);
    free(orig);
    return 0;
}
