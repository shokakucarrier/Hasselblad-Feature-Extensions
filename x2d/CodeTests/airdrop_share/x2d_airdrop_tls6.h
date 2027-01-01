/*
 * x2d_airdrop_tls6.h — TLS 1.2+ over Userspace IPv6/TCP (x2d_airdrop_net6.h) via OpenSSL/BoringSSL BIO Pair
 *
 * Bridges stock libssl.so / libcrypto.so (runtime dlopen, zero compile-time TLS dependency,
 * verified against both X2D 4.2.0 BoringSSL and Fedora OpenSSL 3) to x2d_net6_t so AirDrop
 * HTTPS (/Discover -> /Ask -> /Upload) runs completely without Linux kernel IPv6 (CONFIG_IPV6=n).
 */
#ifndef X2D_AIRDROP_TLS6_H
#define X2D_AIRDROP_TLS6_H

#include <arpa/inet.h>
#include <dlfcn.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "x2d_airdrop_client.h"
#include "x2d_airdrop_net6.h"

#define X2D_SSL_ERROR_WANT_READ  2
#define X2D_SSL_ERROR_WANT_WRITE 3

typedef struct {
    void *h_ssl;
    void *h_crypto;
    const void *(*TLS_client_method)(void);
    void *(*SSL_CTX_new)(const void *meth);
    void  (*SSL_CTX_free)(void *ctx);
    void  (*SSL_CTX_set_verify)(void *ctx, int mode, void *cb);
    void *(*SSL_new)(void *ctx);
    void  (*SSL_free)(void *ssl);
    void  (*SSL_set_bio)(void *ssl, void *rbio, void *wbio);
    int   (*SSL_connect)(void *ssl);
    int   (*SSL_read)(void *ssl, void *buf, int num);
    int   (*SSL_write)(void *ssl, const void *buf, int num);
    int   (*SSL_shutdown)(void *ssl);
    int   (*SSL_get_error)(const void *ssl, int ret);

    int    (*BIO_new_bio_pair)(void **bio1, size_t writebuf1, void **bio2, size_t writebuf2);
    int    (*BIO_read)(void *b, void *data, int dlen);
    int    (*BIO_write)(void *b, const void *data, int dlen);
    size_t (*BIO_ctrl_pending)(void *b);
    int    (*BIO_free)(void *b);
} x2d_tls6_api_t;

static inline int x2d_tls6_api_load(x2d_tls6_api_t *a) {
    memset(a, 0, sizeof(*a));
    a->h_crypto = dlopen("libcrypto.so", RTLD_NOW | RTLD_LOCAL);
    if (!a->h_crypto) a->h_crypto = dlopen("libcrypto.so.4", RTLD_NOW | RTLD_LOCAL);
    if (!a->h_crypto) a->h_crypto = dlopen("libcrypto.so.3", RTLD_NOW | RTLD_LOCAL);
    a->h_ssl = dlopen("libssl.so", RTLD_NOW | RTLD_LOCAL);
    if (!a->h_ssl) a->h_ssl = dlopen("libssl.so.4", RTLD_NOW | RTLD_LOCAL);
    if (!a->h_ssl) a->h_ssl = dlopen("libssl.so.3", RTLD_NOW | RTLD_LOCAL);
    if (!a->h_ssl || !a->h_crypto) return -1;

    *(void **)(&a->TLS_client_method) = dlsym(a->h_ssl, "TLS_client_method");
    if (!a->TLS_client_method) *(void **)(&a->TLS_client_method) = dlsym(a->h_ssl, "SSLv23_client_method");
    *(void **)(&a->SSL_CTX_new)       = dlsym(a->h_ssl, "SSL_CTX_new");
    *(void **)(&a->SSL_CTX_free)      = dlsym(a->h_ssl, "SSL_CTX_free");
    *(void **)(&a->SSL_CTX_set_verify)= dlsym(a->h_ssl, "SSL_CTX_set_verify");
    *(void **)(&a->SSL_new)           = dlsym(a->h_ssl, "SSL_new");
    *(void **)(&a->SSL_free)          = dlsym(a->h_ssl, "SSL_free");
    *(void **)(&a->SSL_set_bio)       = dlsym(a->h_ssl, "SSL_set_bio");
    *(void **)(&a->SSL_connect)       = dlsym(a->h_ssl, "SSL_connect");
    *(void **)(&a->SSL_read)          = dlsym(a->h_ssl, "SSL_read");
    *(void **)(&a->SSL_write)         = dlsym(a->h_ssl, "SSL_write");
    *(void **)(&a->SSL_shutdown)      = dlsym(a->h_ssl, "SSL_shutdown");
    *(void **)(&a->SSL_get_error)     = dlsym(a->h_ssl, "SSL_get_error");

    *(void **)(&a->BIO_new_bio_pair)  = dlsym(a->h_crypto, "BIO_new_bio_pair");
    *(void **)(&a->BIO_read)          = dlsym(a->h_crypto, "BIO_read");
    *(void **)(&a->BIO_write)         = dlsym(a->h_crypto, "BIO_write");
    *(void **)(&a->BIO_ctrl_pending)  = dlsym(a->h_crypto, "BIO_ctrl_pending");
    *(void **)(&a->BIO_free)          = dlsym(a->h_crypto, "BIO_free");

    return (a->TLS_client_method && a->SSL_CTX_new && a->SSL_CTX_free &&
            a->SSL_new && a->SSL_free && a->SSL_set_bio && a->SSL_connect &&
            a->SSL_read && a->SSL_write && a->SSL_get_error &&
            a->BIO_new_bio_pair && a->BIO_read && a->BIO_write &&
            a->BIO_ctrl_pending && a->BIO_free) ? 0 : -1;
}

static inline void x2d_tls6_api_unload(x2d_tls6_api_t *a) {
    if (!a) return;
    if (a->h_ssl) dlclose(a->h_ssl);
    if (a->h_crypto) dlclose(a->h_crypto);
    memset(a, 0, sizeof(*a));
}

/* Callback invoked to pump incoming AWDL frames into x2d_net6_input() */
typedef void (*x2d_tls6_poll_rx_fn)(void *poll_user, int timeout_ms);

typedef struct {
    x2d_tls6_api_t     *api;
    x2d_net6_t         *n6;
    x2d_tls6_poll_rx_fn poll_rx;
    void               *poll_user;
    void               *ssl_ctx;
    void               *ssl;
    void               *net_bio;
    int                 timeout_ms;
    uint64_t            last_rtx_ms;
    uint32_t            last_seen_una;
    size_t              tls_tx_bytes;
    size_t              tls_rx_bytes;
} x2d_tls6_t;

static inline uint64_t x2d_tls6_now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)(ts.tv_nsec / 1000000L);
}

static inline size_t x2d_tls6_win_cap_bytes(void) {
    static size_t s_cap = 0;
    if (s_cap == 0) {
        s_cap = 131072U; /* 128 KB: optimal BDP across Mac Studio, iPad, and iPhone X */
        const char *env = getenv("X2D_AWDL_WIN_KB");
        if (env && env[0]) {
            unsigned long kb = strtoul(env, NULL, 0);
            if (kb >= 16UL && kb <= 512UL) s_cap = (size_t)kb * 1024U;
        }
    }
    return s_cap;
}

static inline uint64_t x2d_tls6_rto_ms(void) {
    static uint64_t s_rto = 0;
    if (s_rto == 0) {
        s_rto = 25ULL;
        const char *env = getenv("X2D_AWDL_RTO_MS");
        if (env && env[0]) {
            unsigned long ms = strtoul(env, NULL, 0);
            if (ms >= 15UL && ms <= 300UL) s_rto = (uint64_t)ms;
        }
    }
    return s_rto;
}

static inline uint64_t x2d_tls6_awake_ms(void) {
    static uint64_t s_awake = 0;
    if (s_awake == 0) {
        s_awake = 22ULL;
        const char *env = getenv("X2D_AWDL_AWAKE_MS");
        if (env && env[0]) {
            unsigned long ms = strtoul(env, NULL, 0);
            if (ms >= 8UL && ms <= 200UL) s_awake = (uint64_t)ms;
        }
    }
    return s_awake;
}

/* Flush pending TLS ciphertext out to TCP/IPv6 and ingest incoming TCP bytes into net_bio */
static inline void x2d_tls6_pump(x2d_tls6_t *t6, int wait_ms) {
    uint8_t tmp[65536];
    uint64_t now = x2d_tls6_now_ms();
    if (t6->n6 && t6->n6->tcp.snd_una != t6->last_seen_una) {
        t6->last_seen_una = t6->n6->tcp.snd_una;
        t6->last_rtx_ms = now;
    }
    /* Peer AW gate: if we track peer RX timestamps (wireless AWDL), avoid blasting
     * large bursts while peer is off-channel (>awake_ms since last MGMT/DATA RX). */
    int peer_awake = (t6->n6->tcp.last_peer_rx_ms == 0ULL) ||
                     ((now - t6->n6->tcp.last_peer_rx_ms) <= x2d_tls6_awake_ms());

    /* 1. Drain outbound ciphertext from net_bio -> TCP/IPv6 (bounded by peer_win & FW TX ring) */
    size_t max_win = x2d_tls6_win_cap_bytes();
    size_t win_cap = (t6->n6->tcp.last_rx_win > 0) ? (size_t)t6->n6->tcp.last_rx_win : max_win;
    if (win_cap > max_win) win_cap = max_win;
    if (win_cap > sizeof(t6->n6->tcp.tx_buf)) win_cap = sizeof(t6->n6->tcp.tx_buf);
    size_t min_burst = (win_cap >= 98304U) ? (16U * X2D_NET6_TCP_MSS) : (win_cap / 4U);
    size_t burst_sent = 0;
    while (t6->net_bio && t6->api->BIO_ctrl_pending(t6->net_bio) > 0) {
        if (t6->n6->tcp.state != X2D_TCP_ESTABLISHED) break;
        if (!peer_awake && t6->n6->tcp.tx_len >= 2U * X2D_NET6_TCP_MSS) break;
        if (t6->n6->tcp.tx_len >= win_cap) break;
        size_t avail = win_cap - t6->n6->tcp.tx_len;
        if (avail < X2D_NET6_TCP_MSS && t6->n6->tcp.tx_len > 0) break;
        /* Avoid tiny A-MPDU fragments when the pipe already has plenty in flight */
        size_t bio_pend = (size_t)t6->api->BIO_ctrl_pending(t6->net_bio);
        if (peer_awake && t6->n6->tcp.tx_len >= 32768U && avail < min_burst && bio_pend >= min_burst) break;
        size_t want = avail > sizeof(tmp) ? sizeof(tmp) : avail;
        int n = t6->api->BIO_read(t6->net_bio, tmp, (int)want);
        if (n <= 0) break;
        x2d_net6_tcp_send(t6->n6, tmp, (size_t)n);
        t6->tls_tx_bytes += (size_t)n;
        burst_sent += (size_t)n;
        if (t6->last_rtx_ms == 0ULL) t6->last_rtx_ms = now;
        if (burst_sent >= 98304U) break; /* feed up to ~70 MPDUs per pump for full 64-MPDU A-MPDU */
    }
    /* 1b. Retransmit unacked TCP window only when snd_una stalls without ACK progress */
    if (t6->n6 && t6->n6->tcp.tx_len > 0) {
        uint64_t last_tx = t6->last_rtx_ms > t6->n6->tcp.last_rtx_ms ? t6->last_rtx_ms : t6->n6->tcp.last_rtx_ms;
        uint64_t rto_base = x2d_tls6_rto_ms();
        uint64_t rtx_int = peer_awake ? rto_base : (rto_base > 50ULL ? rto_base : 50ULL);
        if (now - last_tx >= rtx_int) {
            x2d_net6_tcp_retransmit_n(t6->n6, peer_awake ? 16U : 1U);
            t6->last_rtx_ms = now;
            t6->n6->tcp.last_rtx_ms = now;
            t6->n6->tcp.last_rtx_una = t6->n6->tcp.snd_una;
        }
    }

    /* 2. Feed any already-buffered TCP RX bytes -> net_bio */
    while (t6->net_bio && t6->n6->tcp.rx_len > 0) {
        size_t got = x2d_net6_tcp_read(t6->n6, tmp, sizeof(tmp));
        if (got == 0) break;
        t6->tls_rx_bytes += got;
        int w = t6->api->BIO_write(t6->net_bio, tmp, (int)got);
        if (w <= 0) break;
    }

    /* 3. Poll underlying AWDL/IPv6 transport */
    if (t6->poll_rx && wait_ms >= 0) {
        t6->poll_rx(t6->poll_user, wait_ms);
    }

    /* 4. Feed newly arrived TCP RX bytes -> net_bio */
    while (t6->net_bio && t6->n6->tcp.rx_len > 0) {
        size_t got = x2d_net6_tcp_read(t6->n6, tmp, sizeof(tmp));
        if (got == 0) break;
        t6->tls_rx_bytes += got;
        int w = t6->api->BIO_write(t6->net_bio, tmp, (int)got);
        if (w <= 0) break;
    }
}

static inline void x2d_tls6_close(x2d_tls6_t *t6) {
    if (!t6) return;
    if (t6->ssl && t6->api) {
        if (t6->api->SSL_shutdown) {
            t6->api->SSL_shutdown(t6->ssl);
            x2d_tls6_pump(t6, 0);
        }
        t6->api->SSL_free(t6->ssl); /* also frees internal_bio owned by SSL */
        t6->ssl = NULL;
    }
    if (t6->net_bio && t6->api) {
        t6->api->BIO_free(t6->net_bio);
        t6->net_bio = NULL;
    }
    if (t6->ssl_ctx && t6->api) {
        t6->api->SSL_CTX_free(t6->ssl_ctx);
        t6->ssl_ctx = NULL;
    }
    if (t6->n6 && t6->n6->tcp.state != X2D_TCP_CLOSED) {
        x2d_net6_tcp_close(t6->n6);
        if (t6->poll_rx) t6->poll_rx(t6->poll_user, 10);
    }
}

static inline int x2d_tls6_connect(x2d_tls6_t *t6, x2d_tls6_api_t *api, x2d_net6_t *n6,
                                   const uint8_t peer_mac[6], const uint8_t peer_ip[16],
                                   uint16_t local_port, uint16_t peer_port, uint32_t isn,
                                   x2d_tls6_poll_rx_fn poll_rx, void *poll_user,
                                   int timeout_sec) {
    memset(t6, 0, sizeof(*t6));
    t6->api        = api;
    t6->n6         = n6;
    t6->poll_rx    = poll_rx;
    t6->poll_user  = poll_user;
    t6->timeout_ms = (timeout_sec > 0 ? timeout_sec : 15) * 1000;

    if (x2d_net6_tcp_connect(n6, peer_mac, peer_ip, local_port, peer_port, isn) < 0) {
        return -1;
    }

    /* 1. Wait for TCP 3-way handshake over AWDL */
    uint64_t t0 = x2d_tls6_now_ms();
    uint64_t last_syn = t0;
    while (n6->tcp.state == X2D_TCP_SYN_SENT) {
        if (poll_rx) poll_rx(poll_user, 15);
        uint64_t now = x2d_tls6_now_ms();
        if ((int)(now - t0) >= t6->timeout_ms) {
            fprintf(stderr, "[TLS6] TCP SYN timeout\n");
            return -2;
        }
        if (n6->tcp.state == X2D_TCP_SYN_SENT && now - last_syn >= 250ULL) {
            /* Retransmit SYN with original ISN */
            n6->tcp.snd_nxt = isn;
            x2d_net6_tcp_send_seg(n6, X2D_TCP_SYN, NULL, 0);
            last_syn = now;
        }
    }
    if (n6->tcp.state != X2D_TCP_ESTABLISHED) {
        fprintf(stderr, "[TLS6] TCP handshake failed (state=%d)\n", (int)n6->tcp.state);
        return -3;
    }
    fprintf(stderr, "[TLS6] TCP ESTABLISHED (%u -> %u, peer_mss=%u), starting TLS handshake...\n",
            local_port, peer_port, (unsigned)n6->tcp.peer_mss);

    /* 2. Set up OpenSSL / BoringSSL client with BIO pair */
    t6->ssl_ctx = api->SSL_CTX_new(api->TLS_client_method());
    if (!t6->ssl_ctx) return -4;
    if (api->SSL_CTX_set_verify) api->SSL_CTX_set_verify(t6->ssl_ctx, 0, NULL);

    t6->ssl = api->SSL_new(t6->ssl_ctx);
    void *internal_bio = NULL;
    if (!t6->ssl || api->BIO_new_bio_pair(&internal_bio, 262144, &t6->net_bio, 262144) != 1) {
        x2d_tls6_close(t6);
        return -5;
    }
    api->SSL_set_bio(t6->ssl, internal_bio, internal_bio);

    /* 3. Drive TLS handshake */
    while (1) {
        int r = api->SSL_connect(t6->ssl);
        x2d_tls6_pump(t6, 0);
        if (r == 1) {
            fprintf(stderr, "[TLS6] TLS handshake SUCCEEDED!\n");
            return 0;
        }
        int err = api->SSL_get_error(t6->ssl, r);
        if (err == X2D_SSL_ERROR_WANT_READ || err == X2D_SSL_ERROR_WANT_WRITE) {
            if ((int)(x2d_tls6_now_ms() - t0) >= t6->timeout_ms ||
                n6->tcp.state == X2D_TCP_CLOSED) {
                fprintf(stderr, "[TLS6] TLS timeout/closed (state=%d tx_bytes=%zu rx_bytes=%zu tx_unacked=%zu err=%d)\n",
                        (int)n6->tcp.state, t6->tls_tx_bytes, t6->tls_rx_bytes, n6->tcp.tx_len, err);
                x2d_tls6_close(t6);
                return -6;
            }
            x2d_tls6_pump(t6, 15);
            continue;
        }
        fprintf(stderr, "[TLS6] SSL_connect error r=%d ssl_err=%d state=%d\n", r, err, (int)n6->tcp.state);
        x2d_tls6_close(t6);
        return -7;
    }
}

static inline int x2d_tls6_write(x2d_tls6_t *t6, const void *buf, size_t len) {
    if (!t6 || !t6->ssl) return -1;
    uint64_t t0 = x2d_tls6_now_ms();
    while (1) {
        /* Pace outbound writes against peer receive window & FW TX ring budget */
        size_t max_win = x2d_tls6_win_cap_bytes();
        size_t wcap = (t6->n6->tcp.last_rx_win > 0) ? (size_t)t6->n6->tcp.last_rx_win : max_win;
        if (wcap > max_win) wcap = max_win;
        size_t pace_cap = (wcap * 3U) / 4U;
        if (pace_cap < 32768U) pace_cap = 32768U;
        while (t6->n6->tcp.tx_len > pace_cap) {
            if ((int)(x2d_tls6_now_ms() - t0) >= t6->timeout_ms ||
                t6->n6->tcp.state == X2D_TCP_CLOSED ||
                t6->n6->tcp.state == X2D_TCP_CLOSE_WAIT) {
                x2d_tls6_pump(t6, 0);
                char rbuf[512];
                int rn = t6->api->SSL_read(t6->ssl, rbuf, (int)sizeof(rbuf) - 1);
                if (rn > 0) {
                    rbuf[rn] = '\0';
                    fprintf(stderr, "[TLS6] peer sent before pace abort (%d B): %s\n", rn, rbuf);
                }
                fprintf(stderr, "[TLS6] write pace abort state=%d fl=0x%02x tx_len=%zu rx_len=%zu tls_tx=%zu tls_rx=%zu\n",
                        (int)t6->n6->tcp.state, (unsigned)t6->n6->tcp.last_rx_flags,
                        t6->n6->tcp.tx_len, t6->n6->tcp.rx_len, t6->tls_tx_bytes, t6->tls_rx_bytes);
                return -1;
            }
            x2d_tls6_pump(t6, 1);
        }
        int r = t6->api->SSL_write(t6->ssl, buf, (int)len);
        x2d_tls6_pump(t6, 0);
        if (r > 0) {
            /* Drain net_bio without sleeping unless TCP window is genuinely full */
            while (t6->api->BIO_ctrl_pending(t6->net_bio) > 0) {
                if ((int)(x2d_tls6_now_ms() - t0) >= t6->timeout_ms ||
                    t6->n6->tcp.state == X2D_TCP_CLOSED ||
                    t6->n6->tcp.state == X2D_TCP_CLOSE_WAIT) {
                    x2d_tls6_pump(t6, 0);
                    char rbuf[512];
                    int rn = t6->api->SSL_read(t6->ssl, rbuf, (int)sizeof(rbuf) - 1);
                    if (rn > 0) {
                        rbuf[rn] = '\0';
                        fprintf(stderr, "[TLS6] peer sent before drain abort (%d B): %s\n", rn, rbuf);
                    }
                    fprintf(stderr, "[TLS6] write drain abort state=%d fl=0x%02x tx_len=%zu rx_len=%zu tls_tx=%zu tls_rx=%zu\n",
                            (int)t6->n6->tcp.state, (unsigned)t6->n6->tcp.last_rx_flags,
                            t6->n6->tcp.tx_len, t6->n6->tcp.rx_len, t6->tls_tx_bytes, t6->tls_rx_bytes);
                    return -1;
                }
                int wms = (t6->n6->tcp.tx_len + (16U * X2D_NET6_TCP_MSS) > wcap) ? 1 : 0;
                x2d_tls6_pump(t6, wms);
            }
            return r;
        }
        int err = t6->api->SSL_get_error(t6->ssl, r);
        if (err == X2D_SSL_ERROR_WANT_READ || err == X2D_SSL_ERROR_WANT_WRITE) {
            if ((int)(x2d_tls6_now_ms() - t0) >= t6->timeout_ms ||
                t6->n6->tcp.state == X2D_TCP_CLOSED) {
                x2d_tls6_pump(t6, 0);
                char rbuf[512];
                int rn = t6->api->SSL_read(t6->ssl, rbuf, (int)sizeof(rbuf) - 1);
                if (rn > 0) {
                    rbuf[rn] = '\0';
                    fprintf(stderr, "[TLS6] peer sent before want abort (%d B): %s\n", rn, rbuf);
                }
                fprintf(stderr, "[TLS6] write fail state=%d fl=0x%02x tx_unacked=%zu rx_len=%zu tls_tx=%zu tls_rx=%zu\n",
                        (int)t6->n6->tcp.state, (unsigned)t6->n6->tcp.last_rx_flags,
                        t6->n6->tcp.tx_len, t6->n6->tcp.rx_len, t6->tls_tx_bytes, t6->tls_rx_bytes);
                return -1;
            }
            x2d_tls6_pump(t6, 15);
            continue;
        }
        fprintf(stderr, "[TLS6] write ssl_err=%d state=%d fl=0x%02x tls_tx=%zu tls_rx=%zu\n",
                err, (int)t6->n6->tcp.state, (unsigned)t6->n6->tcp.last_rx_flags,
                t6->tls_tx_bytes, t6->tls_rx_bytes);
        return -1;
    }
}

static inline int x2d_tls6_read(x2d_tls6_t *t6, void *buf, size_t cap) {
    if (!t6 || !t6->ssl) return -1;
    uint64_t t0 = x2d_tls6_now_ms();
    while (1) {
        x2d_tls6_pump(t6, 0);
        int r = t6->api->SSL_read(t6->ssl, buf, (int)cap);
        if (r > 0) return r;
        int err = t6->api->SSL_get_error(t6->ssl, r);
        if (err == X2D_SSL_ERROR_WANT_READ || err == X2D_SSL_ERROR_WANT_WRITE) {
            if ((t6->n6->tcp.state == X2D_TCP_CLOSE_WAIT || t6->n6->tcp.state == X2D_TCP_CLOSED) &&
                t6->n6->tcp.rx_len == 0 && t6->api->BIO_ctrl_pending(t6->net_bio) == 0) {
                fprintf(stderr, "[TLS6] read EOF state=%d tx_bytes=%zu rx_bytes=%zu\n",
                        (int)t6->n6->tcp.state, t6->tls_tx_bytes, t6->tls_rx_bytes);
                return 0; /* clean EOF */
            }
            if ((int)(x2d_tls6_now_ms() - t0) >= t6->timeout_ms) {
                fprintf(stderr, "[TLS6] read timeout state=%d tx_bytes=%zu rx_bytes=%zu tx_unacked=%zu\n",
                        (int)t6->n6->tcp.state, t6->tls_tx_bytes, t6->tls_rx_bytes, t6->n6->tcp.tx_len);
                return -1;
            }
            x2d_tls6_pump(t6, 15);
            continue;
        }
        fprintf(stderr, "[TLS6] read end r=%d ssl_err=%d state=%d tx_bytes=%zu rx_bytes=%zu tx_unacked=%zu\n",
                r, err, (int)t6->n6->tcp.state, t6->tls_tx_bytes, t6->tls_rx_bytes, t6->n6->tcp.tx_len);
        return 0;
    }
}

/* ---- Adapter for x2d_airdrop_send_files_with_opener() ---- */

typedef struct {
    x2d_tls6_api_t     *api;
    x2d_net6_t         *n6;
    uint8_t             peer_mac[6];
    uint8_t             peer_ip[16];
    uint16_t            peer_port;
    uint16_t            next_local_port;
    uint32_t            next_isn;
    x2d_tls6_poll_rx_fn poll_rx;
    void               *poll_user;
    x2d_tls6_t          active;
} x2d_tls6_opener_ctx_t;

static inline int x2d_tls6_conn_write_cb(void *ctx, const void *buf, size_t len) {
    return x2d_tls6_write((x2d_tls6_t *)ctx, buf, len);
}

static inline int x2d_tls6_conn_read_cb(void *ctx, void *buf, size_t cap) {
    return x2d_tls6_read((x2d_tls6_t *)ctx, buf, cap);
}

static inline void x2d_tls6_conn_close_cb(void *ctx) {
    x2d_tls6_close((x2d_tls6_t *)ctx);
}

static inline int x2d_tls6_opener_cb(void *open_ctx, struct X2dAirDropConn *c, int timeout_sec) {
    x2d_tls6_opener_ctx_t *o = (x2d_tls6_opener_ctx_t *)open_ctx;
    memset(c, 0, sizeof(*c));
    c->fd = -1;

    uint16_t lport = o->next_local_port++;
    if (lport < 40000) { lport = 40000; o->next_local_port = 40001; }
    uint32_t isn = o->next_isn;
    o->next_isn += 0x10000U;

    int rc = x2d_tls6_connect(&o->active, o->api, o->n6, o->peer_mac, o->peer_ip,
                              lport, o->peer_port, isn, o->poll_rx, o->poll_user, timeout_sec);
    if (rc != 0) return rc;

    char ipstr[INET6_ADDRSTRLEN] = {0};
    inet_ntop(AF_INET6, o->peer_ip, ipstr, sizeof(ipstr));
    snprintf(c->host_header, sizeof(c->host_header), "[%s]:%u", ipstr, (unsigned)o->peer_port);
    c->custom_write = x2d_tls6_conn_write_cb;
    c->custom_read  = x2d_tls6_conn_read_cb;
    c->custom_close = x2d_tls6_conn_close_cb;
    c->custom_ctx   = &o->active;
    return 0;
}

#endif /* X2D_AIRDROP_TLS6_H */
