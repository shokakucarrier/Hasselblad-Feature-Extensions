/* X2D 100C: Apple AirDrop HTTPS/TLS 1.2+ Client (/Discover -> /Ask -> /Upload).
 *
 * Implements the Apple AirDrop HTTP/1.1 over TLS client protocol (validated against
 * OpenDrop, opendrop-rs, and macOS 15+ / iOS 18+ sharingd):
 *   1. POST /Discover  (bplist00 body -> receiver computer name & model)
 *   2. POST /Ask       (bplist00 body with Files[] metadata + optional FileIcon JPEG)
 *   3. POST /Upload    (Transfer-Encoding: chunked, Content-Type: application/x-dvzip,
 *                       streaming ODC CPIO + DVZip directly from disk with zero temp files)
 *
 * Zero external compile-time TLS dependency: dynamically resolves libssl.so / libcrypto.so
 * at runtime via dlopen() (matching X2D 4.2.0 stock BoringSSL & Fedora OpenSSL 3). */
#ifndef X2D_AIRDROP_CLIENT_H
#define X2D_AIRDROP_CLIENT_H

#include <arpa/inet.h>
#include <dlfcn.h>
#include <errno.h>
#include <net/if.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

#include "x2d_airdrop_bplist.h"

static inline uint64_t x2d_ad_now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)(ts.tv_nsec / 1000000L);
}
#include "x2d_airdrop_dvzip.h"

struct X2dAirDropTlsApi {
    void *h_ssl;
    void *h_crypto;
    const void *(*TLS_client_method)(void);
    void *(*SSL_CTX_new)(const void *meth);
    void  (*SSL_CTX_free)(void *ctx);
    void  (*SSL_CTX_set_verify)(void *ctx, int mode, void *cb);
    void *(*SSL_new)(void *ctx);
    void  (*SSL_free)(void *ssl);
    int   (*SSL_set_fd)(void *ssl, int fd);
    int   (*SSL_connect)(void *ssl);
    int   (*SSL_read)(void *ssl, void *buf, int num);
    int   (*SSL_write)(void *ssl, const void *buf, int num);
    int   (*SSL_shutdown)(void *ssl);
};

static inline int x2d_ad_tls_load(struct X2dAirDropTlsApi *t) {
    memset(t, 0, sizeof(*t));
    t->h_crypto = dlopen("libcrypto.so", RTLD_NOW | RTLD_LOCAL);
    if (!t->h_crypto) t->h_crypto = dlopen("libcrypto.so.4", RTLD_NOW | RTLD_LOCAL);
    if (!t->h_crypto) t->h_crypto = dlopen("libcrypto.so.3", RTLD_NOW | RTLD_LOCAL);
    t->h_ssl = dlopen("libssl.so", RTLD_NOW | RTLD_LOCAL);
    if (!t->h_ssl) t->h_ssl = dlopen("libssl.so.4", RTLD_NOW | RTLD_LOCAL);
    if (!t->h_ssl) t->h_ssl = dlopen("libssl.so.3", RTLD_NOW | RTLD_LOCAL);
    if (!t->h_ssl) return -1;

    *(void **)(&t->TLS_client_method) = dlsym(t->h_ssl, "TLS_client_method");
    if (!t->TLS_client_method) *(void **)(&t->TLS_client_method) = dlsym(t->h_ssl, "SSLv23_client_method");
    *(void **)(&t->SSL_CTX_new) = dlsym(t->h_ssl, "SSL_CTX_new");
    *(void **)(&t->SSL_CTX_free) = dlsym(t->h_ssl, "SSL_CTX_free");
    *(void **)(&t->SSL_CTX_set_verify) = dlsym(t->h_ssl, "SSL_CTX_set_verify");
    *(void **)(&t->SSL_new) = dlsym(t->h_ssl, "SSL_new");
    *(void **)(&t->SSL_free) = dlsym(t->h_ssl, "SSL_free");
    *(void **)(&t->SSL_set_fd) = dlsym(t->h_ssl, "SSL_set_fd");
    *(void **)(&t->SSL_connect) = dlsym(t->h_ssl, "SSL_connect");
    *(void **)(&t->SSL_read) = dlsym(t->h_ssl, "SSL_read");
    *(void **)(&t->SSL_write) = dlsym(t->h_ssl, "SSL_write");
    *(void **)(&t->SSL_shutdown) = dlsym(t->h_ssl, "SSL_shutdown");

    return (t->TLS_client_method && t->SSL_CTX_new && t->SSL_CTX_free &&
            t->SSL_new && t->SSL_free && t->SSL_set_fd &&
            t->SSL_connect && t->SSL_read && t->SSL_write) ? 0 : -1;
}

static inline void x2d_ad_tls_unload(struct X2dAirDropTlsApi *t) {
    if (!t) return;
    if (t->h_ssl) dlclose(t->h_ssl);
    if (t->h_crypto) dlclose(t->h_crypto);
    memset(t, 0, sizeof(*t));
}

/* Transport abstraction: socket TLS/TCP OR custom userspace transport (e.g. x2d_airdrop_tls6.h). */
struct X2dAirDropConn {
    int                      fd;
    int                      use_tls;
    struct X2dAirDropTlsApi *tls;
    void                    *ssl_ctx;
    void                    *ssl;
    char                     host_header[128];
    int                    (*custom_write)(void *io_ctx, const void *buf, size_t len);
    int                    (*custom_read)(void *io_ctx, void *buf, size_t cap);
    void                   (*custom_close)(void *io_ctx);
    void                    *custom_ctx;
};

typedef int (*x2d_ad_open_conn_fn)(void *open_ctx, struct X2dAirDropConn *c, int timeout_sec);

static inline int x2d_ad_conn_open(struct X2dAirDropConn *c, const char *host, uint16_t port,
                                   const char *ifname, int use_tls, struct X2dAirDropTlsApi *tls,
                                   int timeout_sec) {
    memset(c, 0, sizeof(*c));
    c->fd = -1;
    c->use_tls = use_tls;
    c->tls = tls;

    struct in6_addr addr6;
    struct in_addr addr4;
    int is_v6 = (inet_pton(AF_INET6, host, &addr6) == 1);
    int is_v4 = (!is_v6 && inet_pton(AF_INET, host, &addr4) == 1);
    if (!is_v6 && !is_v4) return -1;

    int fd = socket(is_v6 ? AF_INET6 : AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return -2;

    int one = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    struct timeval tv;
    tv.tv_sec = timeout_sec > 0 ? timeout_sec : 30;
    tv.tv_usec = 0;
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    int cr = -1;
    if (is_v6) {
        struct sockaddr_in6 sa6;
        memset(&sa6, 0, sizeof(sa6));
        sa6.sin6_family = AF_INET6;
        sa6.sin6_port = htons(port);
        sa6.sin6_addr = addr6;
        if (ifname && ifname[0]) sa6.sin6_scope_id = if_nametoindex(ifname);
        cr = connect(fd, (struct sockaddr *)&sa6, sizeof(sa6));
        snprintf(c->host_header, sizeof(c->host_header), "[%s]:%u", host, (unsigned)port);
    } else {
        struct sockaddr_in sa4;
        memset(&sa4, 0, sizeof(sa4));
        sa4.sin_family = AF_INET;
        sa4.sin_port = htons(port);
        sa4.sin_addr = addr4;
        cr = connect(fd, (struct sockaddr *)&sa4, sizeof(sa4));
        snprintf(c->host_header, sizeof(c->host_header), "%s:%u", host, (unsigned)port);
    }
    if (cr != 0) {
        close(fd);
        return -3;
    }
    c->fd = fd;

    if (use_tls) {
        if (!tls || !tls->SSL_CTX_new) {
            close(fd);
            c->fd = -1;
            return -4;
        }
        c->ssl_ctx = tls->SSL_CTX_new(tls->TLS_client_method());
        if (!c->ssl_ctx) {
            close(fd);
            c->fd = -1;
            return -5;
        }
        /* AirDrop peers use self-signed link-local TLS certificates */
        if (tls->SSL_CTX_set_verify) tls->SSL_CTX_set_verify(c->ssl_ctx, 0, NULL);
        c->ssl = tls->SSL_new(c->ssl_ctx);
        if (!c->ssl || tls->SSL_set_fd(c->ssl, fd) != 1 || tls->SSL_connect(c->ssl) != 1) {
            if (c->ssl) tls->SSL_free(c->ssl);
            tls->SSL_CTX_free(c->ssl_ctx);
            close(fd);
            c->fd = -1;
            c->ssl = NULL;
            c->ssl_ctx = NULL;
            return -6;
        }
    }
    return 0;
}

static inline void x2d_ad_conn_close(struct X2dAirDropConn *c) {
    if (!c) return;
    if (c->custom_close) {
        c->custom_close(c->custom_ctx);
    } else {
        if (c->use_tls && c->tls) {
            if (c->ssl) {
                if (c->tls->SSL_shutdown) c->tls->SSL_shutdown(c->ssl);
                c->tls->SSL_free(c->ssl);
            }
            if (c->ssl_ctx) c->tls->SSL_CTX_free(c->ssl_ctx);
        }
        if (c->fd >= 0) close(c->fd);
    }
    memset(c, 0, sizeof(*c));
    c->fd = -1;
}

static inline int x2d_ad_write_all(struct X2dAirDropConn *c, const void *buf, size_t len) {
    const uint8_t *p = (const uint8_t *)buf;
    size_t sent = 0;
    while (sent < len) {
        int n;
        if (c->custom_write) {
            n = c->custom_write(c->custom_ctx, p + sent, len - sent);
        } else {
            n = c->use_tls
                ? c->tls->SSL_write(c->ssl, p + sent, (int)(len - sent))
                : (int)send(c->fd, p + sent, len - sent, MSG_NOSIGNAL);
        }
        if (n <= 0) return -1;
        sent += (size_t)n;
    }
    return 0;
}

static inline int x2d_ad_read_some(struct X2dAirDropConn *c, void *buf, size_t cap) {
    if (c->custom_read) {
        return c->custom_read(c->custom_ctx, buf, cap);
    }
    return c->use_tls
        ? c->tls->SSL_read(c->ssl, buf, (int)cap)
        : (int)recv(c->fd, buf, cap, 0);
}

/* Helper: try to decode HTTP/1.1 chunked body from buf[0..len).
 * Returns 1 if complete (terminating 0-chunk + CRLF found) and appends decoded
 * bytes to body_out (if non-NULL), 0 if incomplete, -1 on syntax error. */
static inline int x2d_ad_decode_chunked(const uint8_t *buf, size_t len, struct X2dBpBuf *body_out) {
    size_t pos = 0;
    while (pos < len) {
        /* Find CRLF ending chunk-size line */
        size_t line_end = pos;
        while (line_end + 1u < len && !(buf[line_end] == '\r' && buf[line_end + 1u] == '\n')) {
            line_end++;
        }
        if (line_end + 1u >= len) return 0; /* incomplete chunk header */
        char sz_buf[32];
        size_t sz_len = line_end - pos;
        if (sz_len == 0u || sz_len >= sizeof(sz_buf)) return -1;
        memcpy(sz_buf, buf + pos, sz_len);
        sz_buf[sz_len] = '\0';
        char *semi = strchr(sz_buf, ';');
        if (semi) *semi = '\0';
        char *endp = NULL;
        unsigned long chunk_sz = strtoul(sz_buf, &endp, 16);
        if (endp == sz_buf) return -1;
        pos = line_end + 2u;
        if (chunk_sz == 0u) {
            /* Expect trailing CRLF (or trailer headers ending with CRLFCRLF) */
            if (pos + 2u <= len && buf[pos] == '\r' && buf[pos + 1u] == '\n') return 1;
            for (size_t k = pos; k + 3u < len; ++k) {
                if (buf[k] == '\r' && buf[k + 1u] == '\n' &&
                    buf[k + 2u] == '\r' && buf[k + 3u] == '\n') return 1;
            }
            return 0; /* incomplete trailer */
        }
        if (pos + chunk_sz + 2u > len) return 0; /* incomplete chunk payload */
        if (body_out) x2d_bp_buf_put(body_out, buf + pos, (size_t)chunk_sz);
        pos += (size_t)chunk_sz + 2u;
    }
    return 0;
}

/* Read an HTTP/1.1 response (headers + body via Content-Length, chunked, or EOF).
 * Returns HTTP status code (e.g. 200, 401), or <0 on transport/parse error. */
static inline int x2d_ad_read_http_response(struct X2dAirDropConn *c, struct X2dBpBuf *body_out) {
    if (body_out) x2d_bp_buf_init(body_out);
    struct X2dBpBuf raw;
    x2d_bp_buf_init(&raw);

    uint8_t tmp[4096];
    size_t hdr_end = 0;
    int have_hdr = 0;
    int is_chunked = 0;
    long content_len = -1;

    for (;;) {
        int n = x2d_ad_read_some(c, tmp, sizeof(tmp));
        if (n <= 0) break;
        x2d_bp_buf_put(&raw, tmp, (size_t)n);
        if (raw.err) {
            x2d_bp_buf_free(&raw);
            return -1;
        }
        if (!have_hdr && raw.len >= 4u) {
            for (size_t i = 0; i + 3u < raw.len; ++i) {
                if (raw.data[i] == '\r' && raw.data[i + 1] == '\n' &&
                    raw.data[i + 2] == '\r' && raw.data[i + 3] == '\n') {
                    hdr_end = i + 4u;
                    have_hdr = 1;
                    /* Parse Content-Length / Transfer-Encoding if present */
                    char *hstr = (char *)malloc(hdr_end + 1u);
                    if (hstr) {
                        memcpy(hstr, raw.data, hdr_end);
                        hstr[hdr_end] = '\0';
                        char *cl = strcasestr(hstr, "Content-Length:");
                        if (cl) content_len = strtol(cl + 15, NULL, 10);
                        char *te = strcasestr(hstr, "Transfer-Encoding:");
                        if (te && strcasestr(te, "chunked")) is_chunked = 1;
                        fprintf(stderr, "[HTTP-HDR] %s", hstr);
                        free(hstr);
                    }
                    break;
                }
            }
        }
        if (have_hdr) {
            if (is_chunked) {
                int cr = x2d_ad_decode_chunked(raw.data + hdr_end, raw.len - hdr_end, NULL);
                if (cr == 1) {
                    break;
                }
            } else if (content_len >= 0 && raw.len >= hdr_end + (size_t)content_len) {
                break;
            }
        }
    }

    if (!have_hdr || raw.len < 12u || memcmp(raw.data, "HTTP/1.", 7u) != 0) {
        x2d_bp_buf_free(&raw);
        return -2;
    }
    int status = atoi((const char *)(raw.data + 9));
    if (body_out && raw.len > hdr_end) {
        if (is_chunked) {
            x2d_ad_decode_chunked(raw.data + hdr_end, raw.len - hdr_end, body_out);
        } else {
            size_t blen = (content_len >= 0 && (size_t)content_len <= raw.len - hdr_end)
                ? (size_t)content_len : (raw.len - hdr_end);
            x2d_bp_buf_put(body_out, raw.data + hdr_end, blen);
        }
    }
    x2d_bp_buf_free(&raw);
    return status;
}

/* Perform a standard AirDrop POST with bplist00 body (/Discover or /Ask).
 * Combines HTTP headers + bplist body into ONE single TLS record / TCP segment
 * so lossy AWDL never splits header from body. */
static inline int x2d_ad_http_post_bplist_hdr_ex(struct X2dAirDropConn *c, const char *path,
                                                 const uint8_t *body, size_t body_len,
                                                 int keep_alive, const char *transfer_id,
                                                 int chunked_req,
                                                 struct X2dBpBuf *resp_body_out) {
    char hdr[640];
    int hlen;
    char len_line[64];
    if (chunked_req) {
        snprintf(len_line, sizeof(len_line), "Transfer-Encoding: chunked\r\n");
    } else {
        snprintf(len_line, sizeof(len_line), "Content-Length: %zu\r\n", body_len);
    }
    if (transfer_id && transfer_id[0]) {
        hlen = snprintf(hdr, sizeof(hdr),
                        "POST %s HTTP/1.1\r\n"
                        "Host: %s\r\n"
                        "TransferID: %s\r\n"
                        "Content-Type: application/octet-stream\r\n"
                        "%s"
                        "User-Agent: AirDrop/1.0\r\n"
                        "Connection: %s\r\n"
                        "\r\n",
                        path, c->host_header, transfer_id, len_line,
                        keep_alive ? "keep-alive" : "close");
    } else {
        hlen = snprintf(hdr, sizeof(hdr),
                        "POST %s HTTP/1.1\r\n"
                        "Host: %s\r\n"
                        "Content-Type: application/octet-stream\r\n"
                        "%s"
                        "User-Agent: AirDrop/1.0\r\n"
                        "Connection: %s\r\n"
                        "\r\n",
                        path, c->host_header, len_line,
                        keep_alive ? "keep-alive" : "close");
    }
    if (hlen <= 0 || (size_t)hlen >= sizeof(hdr)) return -1;
    struct X2dBpBuf pkt;
    x2d_bp_buf_init(&pkt);
    x2d_bp_buf_put(&pkt, hdr, (size_t)hlen);
    if (chunked_req) {
        if (body && body_len > 0u) {
            char ch[32];
            int cn = snprintf(ch, sizeof(ch), "%zx\r\n", body_len);
            x2d_bp_buf_put(&pkt, ch, (size_t)cn);
            x2d_bp_buf_put(&pkt, body, body_len);
            x2d_bp_buf_put(&pkt, "\r\n", 2u);
        }
        x2d_bp_buf_put(&pkt, "0\r\n\r\n", 5u);
    } else if (body && body_len > 0u) {
        x2d_bp_buf_put(&pkt, body, body_len);
    }
    if (pkt.err) {
        x2d_bp_buf_free(&pkt);
        return -1;
    }
    int wrc = x2d_ad_write_all(c, pkt.data, pkt.len);
    x2d_bp_buf_free(&pkt);
    if (wrc != 0) return -2;
    return x2d_ad_read_http_response(c, resp_body_out);
}
static inline int x2d_ad_http_post_bplist_hdr(struct X2dAirDropConn *c, const char *path,
                                              const uint8_t *body, size_t body_len,
                                              int keep_alive, const char *transfer_id,
                                              struct X2dBpBuf *resp_body_out) {
    return x2d_ad_http_post_bplist_hdr_ex(c, path, body, body_len, keep_alive, transfer_id, 0, resp_body_out);
}
static inline int x2d_ad_http_post_bplist_ex(struct X2dAirDropConn *c, const char *path,
                                             const uint8_t *body, size_t body_len,
                                             int keep_alive,
                                             struct X2dBpBuf *resp_body_out) {
    return x2d_ad_http_post_bplist_hdr_ex(c, path, body, body_len, keep_alive, NULL, 0, resp_body_out);
}
static inline int x2d_ad_http_post_bplist(struct X2dAirDropConn *c, const char *path,
                                          const uint8_t *body, size_t body_len,
                                          struct X2dBpBuf *resp_body_out) {
    return x2d_ad_http_post_bplist_ex(c, path, body, body_len, 1, resp_body_out);
}

/* Chunked HTTP/1.1 write callback for streaming POST /Upload (coalesces chunk framing) */
static inline int x2d_ad_buf_write_cb(void *ctx, const uint8_t *data, size_t len) {
    struct X2dBpBuf *b = (struct X2dBpBuf *)ctx;
    if (len == 0u) return 0;
    x2d_bp_buf_put(b, data, len);
    return b->err ? -1 : 0;
}

static inline int x2d_ad_chunked_write_cb(void *ctx, const uint8_t *data, size_t len) {
    struct X2dAirDropConn *c = (struct X2dAirDropConn *)ctx;
    if (len == 0u) return 0;
    char chdr[32];
    int n = snprintf(chdr, sizeof(chdr), "%zx\r\n", len);
    if (n <= 0) return -1;
    size_t total = (size_t)n + len + 2u;
    uint8_t *pkt = (uint8_t *)malloc(total);
    if (!pkt) return -1;
    memcpy(pkt, chdr, (size_t)n);
    memcpy(pkt + n, data, len);
    pkt[(size_t)n + len] = '\r';
    pkt[(size_t)n + len + 1u] = '\n';
    int rc = x2d_ad_write_all(c, pkt, total);
    free(pkt);
    return rc;
}

#define X2D_AD_STAGE_CONNECTING     2u
#define X2D_AD_STAGE_WAITING_ACCEPT 3u
#define X2D_AD_STAGE_TRANSFERRING   4u
#define X2D_AD_STAGE_DONE           5u

#define X2D_AD_ERR_REJECTED         (-180)
#define X2D_AD_ERR_ABORTED          (-190)

typedef void (*x2d_ad_progress_fn)(void *ctx, uint8_t stage, uint8_t pct);

struct X2dAdChunkedCtx {
    struct X2dAirDropConn *conn;
    uint64_t               total_bytes;
    uint64_t               sent_bytes;
    uint8_t                last_pct;
    x2d_ad_progress_fn     on_progress;
    void                  *progress_ctx;
    volatile int          *stop_flag;
};

static inline int x2d_ad_chunked_progress_write_cb(void *ctx, const uint8_t *data, size_t len) {
    struct X2dAdChunkedCtx *cc = (struct X2dAdChunkedCtx *)ctx;
    if (cc->stop_flag && *cc->stop_flag) return -2;
    if (len == 0u) return 0;
    int rc = x2d_ad_chunked_write_cb(cc->conn, data, len);
    if (rc != 0) return rc;
    cc->sent_bytes += (uint64_t)len;
    if (cc->on_progress && cc->total_bytes > 0u) {
        /* DVZip for JPEG/HEIF/3FR is ~1:1 ratio; cap at 99% until HTTP 200 arrives */
        uint64_t p = (cc->sent_bytes * 99u) / cc->total_bytes;
        if (p > 99u) p = 99u;
        if ((uint8_t)p != cc->last_pct) {
            cc->last_pct = (uint8_t)p;
            cc->on_progress(cc->progress_ctx, X2D_AD_STAGE_TRANSFERRING, (uint8_t)p);
        }
    }
    return 0;
}

/* Lightweight /Discover-only probe (no user prompt on receiver) to resolve
 * Apple ReceiverComputerName and ReceiverModelName for UI display.
 * Returns HTTP status (200 on success) or <0 on connection/protocol error. */
static inline int x2d_airdrop_discover_peer_with_opener(
    x2d_ad_open_conn_fn open_fn, void *open_ctx, int timeout_sec,
    char *name_out, size_t name_cap,
    char *model_out, size_t model_cap) {
    if (name_out && name_cap) name_out[0] = '\0';
    if (model_out && model_cap) model_out[0] = '\0';
    if (!open_fn) return -10;

    struct X2dBpBuf req, resp;
    x2d_bp_buf_init(&req);
    x2d_bp_buf_init(&resp);
    if (x2d_airdrop_build_discover_plist(&req) != 0) {
        x2d_bp_buf_free(&req);
        x2d_bp_buf_free(&resp);
        return -12;
    }

    struct X2dAirDropConn c;
    memset(&c, 0, sizeof(c));
    if (open_fn(open_ctx, &c, timeout_sec > 0 ? timeout_sec : 6) != 0) {
        x2d_bp_buf_free(&req);
        x2d_bp_buf_free(&resp);
        return -13;
    }
    int http = x2d_ad_http_post_bplist_ex(&c, "/Discover", req.data, req.len, 0, &resp);
    x2d_ad_conn_close(&c);
    x2d_bp_buf_free(&req);

    if (http == 200 && resp.len >= 40u) {
        struct X2dBpReader rd;
        if (x2d_bp_reader_init(&rd, resp.data, resp.len) == 0) {
            if (name_out && name_cap) {
                x2d_bp_dict_get_string(&rd, "ReceiverComputerName", name_out, name_cap);
            }
            if (model_out && model_cap) {
                x2d_bp_dict_get_string(&rd, "ReceiverModelName", model_out, model_cap);
            }
        }
    }
    x2d_bp_buf_free(&resp);
    return http;
}

/* High-level 3-phase AirDrop send: /Discover -> /Ask -> /Upload (streaming DVZip).
 * Returns 0 on full success, X2D_AD_ERR_REJECTED if receiver declined (/Ask 401),
 * X2D_AD_ERR_ABORTED if cancelled via stop_flag, or negative error code. */
struct X2dAirDropSendResult {
    int      discover_http;
    int      ask_http;
    int      upload_http;
    char     receiver_name[128];
    char     receiver_model[128];
    uint64_t uploaded_wire_bytes;
};

static inline int x2d_airdrop_send_files_with_opener_ex(
    x2d_ad_open_conn_fn open_fn, void *open_ctx,
    const char *sender_name, const char *const *file_paths, size_t num_files,
    x2d_ad_progress_fn on_progress, void *progress_ctx, volatile int *stop_flag,
    struct X2dAirDropSendResult *res_out) {
    struct X2dAirDropSendResult res;
    memset(&res, 0, sizeof(res));
    if (!open_fn) return -10;

    struct X2dZlibApi zlib;
    if (x2d_zlib_load(&zlib) != 0) {
        return -11;
    }

    int rc = 0;
    uint64_t t_start = x2d_ad_now_ms();
    struct X2dAirDropConn c;
    memset(&c, 0, sizeof(c));
    int conn_open = 0;

    if (on_progress) on_progress(progress_ctx, X2D_AD_STAGE_CONNECTING, 0u);

    /* Phase 1: POST /Discover on Conn #1 */
    {
        struct X2dBpBuf req, resp;
        x2d_bp_buf_init(&req);
        x2d_bp_buf_init(&resp);
        if (x2d_airdrop_build_discover_plist(&req) != 0) {
            rc = -12;
            goto done;
        }
        if (stop_flag && *stop_flag) {
            x2d_bp_buf_free(&req);
            rc = X2D_AD_ERR_ABORTED;
            goto done;
        }
        if (open_fn(open_ctx, &c, 20) != 0) {
            x2d_bp_buf_free(&req);
            rc = -13;
            goto done;
        }
        conn_open = 1;
        fprintf(stderr, "[T+%llums] [AirDrop] Sending /Discover...\n",
                (unsigned long long)(x2d_ad_now_ms() - t_start));
        res.discover_http = x2d_ad_http_post_bplist_ex(&c, "/Discover", req.data, req.len, 0, &resp);
        x2d_bp_buf_free(&req);
        x2d_ad_conn_close(&c);
        conn_open = 0;

        if (res.discover_http == 200 && resp.len >= 40u) {
            struct X2dBpReader rd;
            if (x2d_bp_reader_init(&rd, resp.data, resp.len) == 0) {
                x2d_bp_dict_get_string(&rd, "ReceiverComputerName", res.receiver_name, sizeof(res.receiver_name));
                x2d_bp_dict_get_string(&rd, "ReceiverModelName", res.receiver_model, sizeof(res.receiver_model));
            }
        }
        fprintf(stderr, "[T+%llums] [AirDrop] /Discover -> HTTP %d receiver='%s' (%s)\n",
                (unsigned long long)(x2d_ad_now_ms() - t_start),
                res.discover_http, res.receiver_name, res.receiver_model);
        x2d_bp_buf_free(&resp);
        if (res.discover_http != 200) {
            rc = -14;
            goto done;
        }
    }

    if (stop_flag && *stop_flag) {
        rc = X2D_AD_ERR_ABORTED;
        goto done;
    }

    /* Generate a per-transfer UUID v4 shared between /Ask (TransferID: {id: UUID}) and /Upload (TransferID header) */
    char transfer_id[40];
    {
        uint64_t r1 = x2d_ad_now_ms() ^ ((uint64_t)getpid() << 32) ^ 0x58324431303043ULL;
        uint64_t r2 = (r1 * 6364136223846793005ULL) + 1442695040888963407ULL;
        snprintf(transfer_id, sizeof(transfer_id),
                 "%08X-%04X-4%03X-%04X-%012llX",
                 (unsigned)((r1 >> 32) & 0xFFFFFFFFU),
                 (unsigned)((r1 >> 16) & 0xFFFFU),
                 (unsigned)(r1 & 0x0FFFU),
                 (unsigned)(0x8000U | ((r2 >> 48) & 0x3FFFU)),
                 (unsigned long long)(r2 & 0xFFFFFFFFFFFFULL));
    }

    const char *umode = getenv("X2D_AD_UPLOAD_MODE");
    int use_legacy_cpio = (umode && strcmp(umode, "cpio") == 0);

    uint64_t total_file_bytes = 0u;
    /* Phase 2: POST /Ask on fresh Conn #2 (kept open for pipelined /Upload) */
    {
        struct X2dAirDropFileMeta metas[32];
        char bom_paths[32][300];
        if (num_files == 0u || num_files > 32u) {
            rc = -15;
            goto done;
        }
        memset(metas, 0, sizeof(metas));
        for (size_t i = 0; i < num_files; ++i) {
            const char *base = strrchr(file_paths[i], '/');
            base = base ? (base + 1) : file_paths[i];
            snprintf(bom_paths[i], sizeof(bom_paths[i]), "./%s", base);
            metas[i].file_name = base;
            metas[i].uti_type = x2d_airdrop_guess_uti(base);
            metas[i].bom_path = bom_paths[i];
            struct stat st;
            if (stat(file_paths[i], &st) == 0 && st.st_size > 0) {
                metas[i].file_size = (uint64_t)st.st_size;
                total_file_bytes += (uint64_t)st.st_size;
            }
        }

        struct X2dBpBuf req, resp;
        x2d_bp_buf_init(&req);
        x2d_bp_buf_init(&resp);
        char sender_id[16];
        uint64_t sid_v = (x2d_ad_now_ms() * 6364136223846793005ULL) ^ ((uint64_t)getpid() << 24) ^ 0xA5A5A5A5A5A5ULL;
        snprintf(sender_id, sizeof(sender_id), "%012llx",
                 (unsigned long long)(sid_v & 0xFFFFFFFFFFFFULL));
        if (x2d_airdrop_build_ask_plist_ex(&req, sender_name, "X2D 100C", sender_id,
                                           use_legacy_cpio ? NULL : transfer_id,
                                           metas, num_files, NULL, 0u) != 0) {
            rc = -16;
            goto done;
        }
        if (open_fn(open_ctx, &c, 90) != 0) {
            x2d_bp_buf_free(&req);
            x2d_bp_buf_free(&resp);
            rc = -17;
            goto done;
        }
        conn_open = 1;
        if (on_progress) on_progress(progress_ctx, X2D_AD_STAGE_WAITING_ACCEPT, 0u);
        fprintf(stderr, "[T+%llums] [AirDrop] Sending /Ask (%zu B, TransferID=%s) on Conn #2...\n",
                (unsigned long long)(x2d_ad_now_ms() - t_start), req.len,
                use_legacy_cpio ? "(legacy)" : transfer_id);
        res.ask_http = x2d_ad_http_post_bplist_ex(&c, "/Ask", req.data, req.len, 1, &resp);
        fprintf(stderr, "[T+%llums] [AirDrop] /Ask -> HTTP %d (body=%zu B)\n",
                (unsigned long long)(x2d_ad_now_ms() - t_start), res.ask_http, resp.len);
        x2d_bp_buf_free(&req);
        x2d_bp_buf_free(&resp);
        if (stop_flag && *stop_flag) {
            rc = X2D_AD_ERR_ABORTED;
            goto done;
        }
        if (res.ask_http == 401 || res.ask_http == 403) {
            rc = X2D_AD_ERR_REJECTED;
            goto done;
        }
        if (res.ask_http != 200) {
            rc = -18;
            goto done;
        }
    }

    /* Phase 3: POST /Upload on SAME Conn #2 (DVZip default; legacy gzip-CPIO via X2D_AD_UPLOAD_MODE=cpio) */
    {
        if (on_progress) on_progress(progress_ctx, X2D_AD_STAGE_TRANSFERRING, 1u);
        const char *ctype = use_legacy_cpio ? "application/x-cpio" : "application/x-dvzip";
        char hdr[640];
        int hlen = snprintf(hdr, sizeof(hdr),
                            "POST /Upload HTTP/1.1\r\n"
                            "Host: %s\r\n"
                            "TransferID: %s\r\n"
                            "TotalBytes: %llu\r\n"
                            "Content-Type: %s\r\n"
                            "Transfer-Encoding: chunked\r\n"
                            "User-Agent: AirDrop/1.0\r\n"
                            "Connection: close\r\n"
                            "\r\n",
                            c.host_header, transfer_id,
                            (unsigned long long)total_file_bytes, ctype);
        fprintf(stderr, "[T+%llums] [AirDrop] Streaming /Upload (%s, TotalBytes=%llu)...\n",
                (unsigned long long)(x2d_ad_now_ms() - t_start),
                ctype, (unsigned long long)total_file_bytes);
        if (hlen <= 0 || x2d_ad_write_all(&c, hdr, (size_t)hlen) != 0) {
            rc = -20;
            goto done;
        }
        struct X2dAdChunkedCtx cctx;
        memset(&cctx, 0, sizeof(cctx));
        cctx.conn = &c;
        cctx.total_bytes = total_file_bytes;
        cctx.last_pct = 1u;
        cctx.on_progress = on_progress;
        cctx.progress_ctx = progress_ctx;
        cctx.stop_flag = stop_flag;

        int s_rc = use_legacy_cpio
            ? x2d_airdrop_stream_files_gzip_cpio(&zlib, file_paths, num_files,
                                                 x2d_ad_chunked_progress_write_cb, &cctx,
                                                 &res.uploaded_wire_bytes)
            : x2d_airdrop_stream_files_dvzip(&zlib, file_paths, num_files,
                                             x2d_ad_chunked_progress_write_cb, &cctx,
                                             &res.uploaded_wire_bytes);
        if (stop_flag && *stop_flag) {
            rc = X2D_AD_ERR_ABORTED;
            goto done;
        }
        if (s_rc != 0) {
            rc = -21;
            goto done;
        }
        if (x2d_ad_write_all(&c, "0\r\n\r\n", 5u) != 0) {
            rc = -22;
            goto done;
        }
        fprintf(stderr, "[T+%llums] [AirDrop] /Upload payload sent (%llu wire B), awaiting HTTP 200...\n",
                (unsigned long long)(x2d_ad_now_ms() - t_start),
                (unsigned long long)res.uploaded_wire_bytes);
        res.upload_http = x2d_ad_read_http_response(&c, NULL);
        fprintf(stderr, "[T+%llums] [AirDrop] /Upload -> HTTP %d (%llu wire B)\n",
                (unsigned long long)(x2d_ad_now_ms() - t_start),
                res.upload_http, (unsigned long long)res.uploaded_wire_bytes);
        if (res.upload_http != 200) {
            rc = -23;
            goto done;
        }
        if (on_progress) on_progress(progress_ctx, X2D_AD_STAGE_DONE, 100u);
    }
done:
    if (conn_open) { x2d_ad_conn_close(&c); conn_open = 0; }
    x2d_zlib_close(&zlib);
    if (res_out) *res_out = res;
    return rc;
}

static inline int x2d_airdrop_send_files_with_opener(
    x2d_ad_open_conn_fn open_fn, void *open_ctx,
    const char *sender_name, const char *const *file_paths, size_t num_files,
    struct X2dAirDropSendResult *res_out) {
    return x2d_airdrop_send_files_with_opener_ex(
        open_fn, open_ctx, sender_name, file_paths, num_files,
        NULL, NULL, NULL, res_out);
}

struct X2dAdSockOpenerCtx {
    const char              *host;
    uint16_t                 port;
    const char              *ifname;
    int                      use_tls;
    struct X2dAirDropTlsApi *tls;
};

static inline int x2d_ad_sock_opener_cb(void *ctx, struct X2dAirDropConn *c, int timeout_sec) {
    struct X2dAdSockOpenerCtx *o = (struct X2dAdSockOpenerCtx *)ctx;
    return x2d_ad_conn_open(c, o->host, o->port, o->ifname, o->use_tls, o->tls, timeout_sec);
}

static inline int x2d_airdrop_send_files(
    const char *host, uint16_t port, const char *ifname,
    const char *sender_name, const char *const *file_paths, size_t num_files,
    int use_tls, struct X2dAirDropSendResult *res_out) {
    struct X2dAirDropTlsApi tls;
    memset(&tls, 0, sizeof(tls));
    if (use_tls && x2d_ad_tls_load(&tls) != 0) return -10;

    struct X2dAdSockOpenerCtx octx;
    octx.host = host;
    octx.port = port;
    octx.ifname = ifname;
    octx.use_tls = use_tls;
    octx.tls = &tls;
    int rc = x2d_airdrop_send_files_with_opener(x2d_ad_sock_opener_cb, &octx,
                                                sender_name, file_paths, num_files, res_out);
    if (use_tls) x2d_ad_tls_unload(&tls);
    return rc;
}

#endif /* X2D_AIRDROP_CLIENT_H */
