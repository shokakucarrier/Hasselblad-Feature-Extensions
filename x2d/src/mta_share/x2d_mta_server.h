/* X2D 100C: MTA Local HTTPS/HTTP + WebSocket Streaming File Server.
 *
 * Implements the Wi-Fi transport phase of Mutual Transmission Alliance (MTA):
 *   - Optional TLS 1.2/1.3 via runtime dlopen("libssl.so") + dlopen("libcrypto.so")
 *     (stock X2D 4.2.0 BoringSSL/OpenSSL) with an in-memory self-signed ECDSA P-256 cert,
 *     or plain TCP (--plain) for loopback/host testing without TLS headers.
 *   - Handles:
 *       1. GET /websocket -> RFC 6455 Upgrade -> versionNegotiation -> sendRequest -> wait ack
 *       2. GET /download?taskId=<id> -> HTTP/1.1 200 OK + exact Content-Length + 64 KB chunked
 *          Zero-Copy ZIP Store stream directly from SSD (zero temporary files!). */
#ifndef X2D_MTA_SERVER_H
#define X2D_MTA_SERVER_H

#include <arpa/inet.h>
#include <dlfcn.h>
#include <errno.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "x2d_mta_proto.h"
#include "x2d_zip_stream.h"

/* Minimal runtime-resolved BoringSSL/OpenSSL ABI (zero compile-time OpenSSL header dep!) */
struct X2dTlsApi {
    void *h_ssl;
    void *h_crypto;
    void *(*TLS_server_method)(void);
    void *(*SSL_CTX_new)(const void *meth);
    void  (*SSL_CTX_free)(void *ctx);
    int   (*SSL_CTX_use_certificate)(void *ctx, void *x509);
    int   (*SSL_CTX_use_PrivateKey)(void *ctx, void *pkey);
    void *(*SSL_new)(void *ctx);
    void  (*SSL_free)(void *ssl);
    int   (*SSL_set_fd)(void *ssl, int fd);
    int   (*SSL_accept)(void *ssl);
    int   (*SSL_read)(void *ssl, void *buf, int num);
    int   (*SSL_write)(void *ssl, const void *buf, int num);
    /* ECDSA P-256 self-signed X509 cert generation */
    void *(*EVP_PKEY_new)(void);
    void  (*EVP_PKEY_free)(void *pkey);
    void *(*EC_KEY_new_by_curve_name)(int nid);
    int   (*EC_KEY_generate_key)(void *eckey);
    int   (*EVP_PKEY_assign)(void *pkey, int type, void *key);
    void *(*X509_new)(void);
    void  (*X509_free)(void *x);
    int   (*X509_set_version)(void *x, long v);
    void *(*X509_get_serialNumber)(void *x);
    int   (*ASN1_INTEGER_set)(void *a, long v);
    void *(*X509_gmtime_adj)(void *s, long adj);
    void *(*X509_get_notBefore)(void *x);
    void *(*X509_get_notAfter)(void *x);
    int   (*X509_set_pubkey)(void *x, void *pkey);
    void *(*X509_get_subject_name)(void *x);
    int   (*X509_NAME_add_entry_by_txt)(void *name, const char *field, int type,
                                        const unsigned char *bytes, int len, int loc, int set);
    int   (*X509_set_issuer_name)(void *x, void *name);
    const void *(*EVP_sha256)(void);
    int   (*X509_sign)(void *x, void *pkey, const void *md);
};

static inline int x2d_tls_load(struct X2dTlsApi *t) {
    memset(t, 0, sizeof(*t));
    t->h_crypto = dlopen("libcrypto.so", RTLD_NOW | RTLD_LOCAL);
    if (!t->h_crypto) t->h_crypto = dlopen("libcrypto.so.3", RTLD_NOW | RTLD_LOCAL);
    if (!t->h_crypto) t->h_crypto = dlopen("libcrypto.so.4", RTLD_NOW | RTLD_LOCAL);
    t->h_ssl = dlopen("libssl.so", RTLD_NOW | RTLD_LOCAL);
    if (!t->h_ssl) t->h_ssl = dlopen("libssl.so.3", RTLD_NOW | RTLD_LOCAL);
    if (!t->h_ssl) t->h_ssl = dlopen("libssl.so.4", RTLD_NOW | RTLD_LOCAL);
    if (!t->h_crypto || !t->h_ssl) return -1;

#define X2D_SYM(h, name) do { *(void **)(&t->name) = dlsym(h, #name); if (!t->name) { fprintf(stderr, "[x2d-mta] TLS missing sym: %s\n", #name); return -1; } } while (0)
    X2D_SYM(t->h_ssl, TLS_server_method);
    X2D_SYM(t->h_ssl, SSL_CTX_new);
    X2D_SYM(t->h_ssl, SSL_CTX_free);
    X2D_SYM(t->h_ssl, SSL_CTX_use_certificate);
    X2D_SYM(t->h_ssl, SSL_CTX_use_PrivateKey);
    X2D_SYM(t->h_ssl, SSL_new);
    X2D_SYM(t->h_ssl, SSL_free);
    X2D_SYM(t->h_ssl, SSL_set_fd);
    X2D_SYM(t->h_ssl, SSL_accept);
    X2D_SYM(t->h_ssl, SSL_read);
    X2D_SYM(t->h_ssl, SSL_write);
    X2D_SYM(t->h_crypto, EVP_PKEY_new);
    X2D_SYM(t->h_crypto, EVP_PKEY_free);
    X2D_SYM(t->h_crypto, EC_KEY_new_by_curve_name);
    X2D_SYM(t->h_crypto, EC_KEY_generate_key);
    X2D_SYM(t->h_crypto, EVP_PKEY_assign);
    X2D_SYM(t->h_crypto, X509_new);
    X2D_SYM(t->h_crypto, X509_free);
    X2D_SYM(t->h_crypto, X509_set_version);
    X2D_SYM(t->h_crypto, X509_get_serialNumber);
    X2D_SYM(t->h_crypto, ASN1_INTEGER_set);
    X2D_SYM(t->h_crypto, X509_gmtime_adj);
    X2D_SYM(t->h_crypto, X509_set_pubkey);
    X2D_SYM(t->h_crypto, X509_get_subject_name);
    X2D_SYM(t->h_crypto, X509_NAME_add_entry_by_txt);
    X2D_SYM(t->h_crypto, X509_set_issuer_name);
    X2D_SYM(t->h_crypto, EVP_sha256);
    X2D_SYM(t->h_crypto, X509_sign);
#undef X2D_SYM
    /* OpenSSL 1.1+/3 uses X509_getm_notBefore; Android BoringSSL exports X509_get0_notBefore */
    *(void **)(&t->X509_get_notBefore) = dlsym(t->h_crypto, "X509_getm_notBefore");
    if (!t->X509_get_notBefore) *(void **)(&t->X509_get_notBefore) = dlsym(t->h_crypto, "X509_get0_notBefore");
    if (!t->X509_get_notBefore) *(void **)(&t->X509_get_notBefore) = dlsym(t->h_crypto, "X509_get_notBefore");
    *(void **)(&t->X509_get_notAfter) = dlsym(t->h_crypto, "X509_getm_notAfter");
    if (!t->X509_get_notAfter) *(void **)(&t->X509_get_notAfter) = dlsym(t->h_crypto, "X509_get0_notAfter");
    if (!t->X509_get_notAfter) *(void **)(&t->X509_get_notAfter) = dlsym(t->h_crypto, "X509_get_notAfter");
    return (t->X509_get_notBefore && t->X509_get_notAfter) ? 0 : -1;
}

static inline void *x2d_tls_create_server_ctx(struct X2dTlsApi *t) {
    /* NID_X9_62_prime256v1 = 415, EVP_PKEY_EC = 408, MBSTRING_ASC = 0x1001 */
    void *ctx = t->SSL_CTX_new(t->TLS_server_method());
    if (!ctx) return NULL;
    void *ec = t->EC_KEY_new_by_curve_name(415);
    void *pkey = t->EVP_PKEY_new();
    void *x509 = t->X509_new();
    if (!ec || !pkey || !x509 || !t->EC_KEY_generate_key(ec) || !t->EVP_PKEY_assign(pkey, 408, ec)) {
        if (x509) t->X509_free(x509);
        if (pkey) t->EVP_PKEY_free(pkey);
        t->SSL_CTX_free(ctx);
        return NULL;
    }
    t->X509_set_version(x509, 2);
    t->ASN1_INTEGER_set(t->X509_get_serialNumber(x509), 1);
    t->X509_gmtime_adj(t->X509_get_notBefore(x509), -86400L);
    t->X509_gmtime_adj(t->X509_get_notAfter(x509), 31536000L);
    t->X509_set_pubkey(x509, pkey);
    void *name = t->X509_get_subject_name(x509);
    t->X509_NAME_add_entry_by_txt(name, "CN", 0x1001, (const unsigned char *)"Hasselblad-X2D", -1, -1, 0);
    t->X509_set_issuer_name(x509, name);
    int sign_ok = t->X509_sign(x509, pkey, t->EVP_sha256());
    int cert_ok = sign_ok ? t->SSL_CTX_use_certificate(ctx, x509) : 0;
    int key_ok  = (cert_ok == 1) ? t->SSL_CTX_use_PrivateKey(ctx, pkey) : 0;
    if (!sign_ok || cert_ok != 1 || key_ok != 1) {
        fprintf(stderr, "[x2d-mta] TLS ctx step failed (sign=%d cert=%d key=%d)\n", sign_ok, cert_ok, key_ok);
        t->X509_free(x509);
        t->EVP_PKEY_free(pkey);
        t->SSL_CTX_free(ctx);
        return NULL;
    }
    t->X509_free(x509);
    t->EVP_PKEY_free(pkey);
    return ctx;
}

struct X2dMtaConn {
    int               fd;
    struct X2dTlsApi *tls;
    void             *ssl;
};

static inline ssize_t x2d_conn_read(struct X2dMtaConn *c, void *buf, size_t len) {
    if (c->ssl) return (ssize_t)c->tls->SSL_read(c->ssl, buf, (int)len);
    return read(c->fd, buf, len);
}

static inline int x2d_conn_write_all(struct X2dMtaConn *c, const void *buf, size_t len) {
    const uint8_t *p = (const uint8_t *)buf;
    size_t off = 0;
    while (off < len) {
        ssize_t n = c->ssl ? (ssize_t)c->tls->SSL_write(c->ssl, p + off, (int)(len - off))
                           : write(c->fd, p + off, len - off);
        if (n <= 0) {
            if (!c->ssl && errno == EINTR) continue;
            return -1;
        }
        off += (size_t)n;
    }
    return 0;
}

struct X2dDiskFile {
    const char *path;
    FILE       *fp;
    uint32_t    size;
};

static inline int x2d_disk_zip_read(unsigned idx, uint32_t off, uint8_t *dst, size_t len, void *ctx) {
    (void)idx;
    struct X2dDiskFile *df = (struct X2dDiskFile *)ctx;
    if (!df) return -1;
    if (!df->fp) {
        df->fp = fopen(df->path, "rb");
        if (!df->fp) return -1;
    }
    if (fseek(df->fp, (long)off, SEEK_SET) != 0) return -1;
    size_t n = fread(dst, 1, len, df->fp);
    if (off + (uint32_t)n >= df->size && df->fp) {
        fclose(df->fp);
        df->fp = NULL;
    }
    return (int)n;
}

struct X2dMtaServerCfg {
    uint16_t    port;
    int         use_tls;
    const char *task_id;
    const char *sender_id;
    const char *sender_name;
    const char *file_paths[X2D_ZIP_MAX_FILES];
    unsigned    file_count;
    int         timeout_sec;
    volatile int *stop_flag;
    void      (*on_progress)(void *ctx, uint8_t stage, uint8_t pct);
    void       *progress_ctx;
};

static inline const char *x2d_basename(const char *path) {
    const char *s = strrchr(path, '/');
    return s ? (s + 1) : path;
}

static inline const char *x2d_ci_strstr(const char *hay, const char *needle) {
    if (!hay || !needle || !*needle) return hay;
    size_t nlen = strlen(needle);
    for (const char *p = hay; *p; ++p) {
        size_t i = 0;
        while (i < nlen && p[i]) {
            char a = p[i], b = needle[i];
            if (a >= 'A' && a <= 'Z') a = (char)(a + 32);
            if (b >= 'A' && b <= 'Z') b = (char)(b + 32);
            if (a != b) break;
            ++i;
        }
        if (i == nlen) return p;
    }
    return NULL;
}

static inline int x2d_extract_http_header(const char *req, const char *key, char *out, size_t cap) {
    const char *p = x2d_ci_strstr(req, key);
    if (!p) return 0;
    p += strlen(key);
    while (*p == ' ' || *p == '\t') ++p;
    size_t w = 0;
    while (p[w] != '\0' && p[w] != '\r' && p[w] != '\n') {
        if (w + 1u >= cap) return 0;
        out[w] = p[w];
        ++w;
    }
    out[w] = '\0';
    return w > 0 ? 1 : 0;
}

struct X2dWsThreadArgs {
    struct X2dMtaConn conn;
    const struct X2dMtaServerCfg *cfg;
    uint64_t zip_total;
    char ws_key[96];
};

static inline void x2d_log_ws_client_frame(const uint8_t *buf, ssize_t n) {
    if (n < 6) return;
    uint8_t op = buf[0] & 0x0Fu;
    int masked = (buf[1] & 0x80u) ? 1 : 0;
    size_t plen = buf[1] & 0x7Fu;
    size_t off = 2;
    if (plen == 126u && n >= 4) {
        plen = ((size_t)buf[2] << 8) | buf[3];
        off = 4;
    }
    if (!masked || off + 4u + plen > (size_t)n) return;
    const uint8_t *mask = buf + off;
    const uint8_t *data = buf + off + 4u;
    printf("[x2d-mta] WS rx op=%u len=%zu: ", (unsigned)op, plen);
    for (size_t i = 0; i < plen && i < 300u; ++i) {
        char c = (char)(data[i] ^ mask[i & 3u]);
        putchar((c >= 32 && c < 127) ? c : '.');
    }
    printf("\n");
    fflush(stdout);
}

static inline void *x2d_ws_client_thread(void *arg) {
    struct X2dWsThreadArgs *a = (struct X2dWsThreadArgs *)arg;
    char accept_key[32];
    if (x2d_ws_compute_accept(a->ws_key, accept_key) == 0) {
        char rsp[256];
        int rn = snprintf(rsp, sizeof(rsp),
                          "HTTP/1.1 101 Switching Protocols\r\n"
                          "Upgrade: websocket\r\n"
                          "Connection: Upgrade\r\n"
                          "Sec-WebSocket-Accept: %s\r\n\r\n",
                          accept_key);
        x2d_conn_write_all(&a->conn, rsp, (size_t)rn);

        char jbuf[1024];
        uint8_t wbuf[1200];
        int jn = x2d_mta_build_ws_version_neg(jbuf, sizeof(jbuf));
        int wn = x2d_ws_encode_text(jbuf, (size_t)jn, wbuf, sizeof(wbuf));
        x2d_conn_write_all(&a->conn, wbuf, (size_t)wn);
        printf("[x2d-mta] WS sent versionNegotiation\n"); fflush(stdout);

        /* Brief non-blocking check for optional version ack before sending sendRequest */
        struct pollfd pfd = { .fd = a->conn.fd, .events = POLLIN };
        uint8_t rx[1024];
        if (poll(&pfd, 1, 350) > 0) {
            ssize_t rxn = x2d_conn_read(&a->conn, rx, sizeof(rx));
            if (rxn > 0) x2d_log_ws_client_frame(rx, rxn);
        }

        const char *disp_name = (a->cfg->file_count == 1u)
            ? x2d_basename(a->cfg->file_paths[0]) : "Hasselblad_X2D.zip";
        const char *mime = "application/zip";
        if (a->cfg->file_count == 1u) {
            size_t dn = strlen(disp_name);
            if (dn >= 4u && (strcmp(disp_name + dn - 4u, ".JPG") == 0 ||
                             strcmp(disp_name + dn - 4u, ".jpg") == 0)) {
                mime = "image/jpeg";
            } else if ((dn >= 4u && (strcmp(disp_name + dn - 4u, ".HIF") == 0 ||
                                     strcmp(disp_name + dn - 4u, ".hif") == 0)) ||
                       (dn >= 5u && (strcmp(disp_name + dn - 5u, ".HEIF") == 0 ||
                                     strcmp(disp_name + dn - 5u, ".heif") == 0 ||
                                     strcmp(disp_name + dn - 5u, ".HEIC") == 0 ||
                                     strcmp(disp_name + dn - 5u, ".heic") == 0))) {
                mime = "image/heif";
            } else {
                mime = "application/octet-stream";
            }
        }
        jn = x2d_mta_build_ws_send_req(jbuf, sizeof(jbuf), a->cfg->task_id,
                                       a->cfg->sender_id, a->cfg->sender_name,
                                       disp_name, mime, a->zip_total);
        wn = x2d_ws_encode_text(jbuf, (size_t)jn, wbuf, sizeof(wbuf));
        x2d_conn_write_all(&a->conn, wbuf, (size_t)wn);
        printf("[x2d-mta] WS sent sendRequest: %s\n", jbuf); fflush(stdout);
        if (a->cfg->on_progress) a->cfg->on_progress(a->cfg->progress_ctx, 3u /*WAITING_ACCEPT*/, 0u);

        /* Keep WebSocket alive, reply to Ping with Pong, and detect receiver Reject/Cancel */
        for (int tries = 0; tries < 300; ++tries) {
            if (a->cfg->stop_flag && *a->cfg->stop_flag) break;
            if (poll(&pfd, 1, 1000) <= 0) continue;
            ssize_t rxn = x2d_conn_read(&a->conn, rx, sizeof(rx));
            if (rxn <= 0) break;
            x2d_log_ws_client_frame(rx, rxn);
            uint8_t op = 0;
            uint8_t dec[1024];
            size_t dlen = 0;
            if (x2d_ws_decode_frame(rx, (size_t)rxn, &op, dec, sizeof(dec) - 1u, &dlen) > 0) {
                if (op == 0x9u && dlen <= 125u) {
                    /* RFC 6455 Pong reply to keep long 3FR transfers alive */
                    uint8_t pong[128];
                    pong[0] = 0x8Au;
                    pong[1] = (uint8_t)dlen;
                    if (dlen > 0u) memcpy(pong + 2, dec, dlen);
                    (void)x2d_conn_write_all(&a->conn, pong, 2u + dlen);
                } else if (op == 0x8u) {
                    break; /* Close frame */
                } else if (op == 0x1u) {
                    dec[dlen] = '\0';
                    const char *msg = (const char *)dec;
                    /* Receiver rejected (type:2) or cancelled (type:3) */
                    if (strstr(msg, ":status?") &&
                        (strstr(msg, "\"type\":2") || strstr(msg, "\"type\": 2") ||
                         strstr(msg, "\"type\":3") || strstr(msg, "\"type\": 3"))) {
                        printf("[x2d-mta] Receiver rejected/cancelled transfer\n");
                        fflush(stdout);
                        if (a->cfg->stop_flag) *(volatile int *)a->cfg->stop_flag = 1;
                        break;
                    }
                }
            }
        }
    }
    if (a->conn.ssl) a->conn.tls->SSL_free(a->conn.ssl);
    close(a->conn.fd);
    free(a);
    return NULL;
}

/* Run the MTA HTTP/HTTPS + WebSocket transfer server until transfer completes or timeout.
 * Returns 0 on successful ZIP download completion, -1 on error/timeout. */
static inline int x2d_mta_run_server(const struct X2dMtaServerCfg *cfg) {
    if (!cfg || cfg->file_count == 0) return -1;

    struct X2dDiskFile dfiles[X2D_ZIP_MAX_FILES];
    struct X2dZipStream zs;
    x2d_zip_init(&zs, x2d_disk_zip_read);

    for (unsigned i = 0; i < cfg->file_count && i < X2D_ZIP_MAX_FILES; ++i) {
        struct stat st;
        if (stat(cfg->file_paths[i], &st) != 0 || !S_ISREG(st.st_mode)) {
            fprintf(stderr, "[x2d-mta] Cannot stat file: %s\n", cfg->file_paths[i]);
            return -1;
        }
        dfiles[i].path = cfg->file_paths[i];
        dfiles[i].fp = NULL;
        dfiles[i].size = (uint32_t)st.st_size;
        if (x2d_zip_add_file(&zs, x2d_basename(cfg->file_paths[i]), dfiles[i].size, &dfiles[i]) != 0) {
            return -1;
        }
    }
    uint64_t zip_total = x2d_zip_total_size(&zs);

    struct X2dTlsApi tls;
    void *ssl_ctx = NULL;
    if (cfg->use_tls) {
        if (x2d_tls_load(&tls) == 0) {
            ssl_ctx = x2d_tls_create_server_ctx(&tls);
        }
        if (!ssl_ctx) {
            fprintf(stderr, "[x2d-mta] TLS init failed; falling back to plain HTTP/WS\n");
        }
    }

    int srv = socket(AF_INET, SOCK_STREAM, 0);
    if (srv < 0) return -1;
    int one = 1;
    setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    struct sockaddr_in sa;
    memset(&sa, 0, sizeof(sa));
    sa.sin_family = AF_INET;
    sa.sin_addr.s_addr = INADDR_ANY;
    sa.sin_port = htons(cfg->port);
    if (bind(srv, (struct sockaddr *)&sa, sizeof(sa)) < 0 || listen(srv, 4) < 0) {
        perror("[x2d-mta] bind/listen");
        close(srv);
        if (ssl_ctx) tls.SSL_CTX_free(ssl_ctx);
        return -1;
    }
    printf("[x2d-mta] %s server listening on :%u (files=%u, zip_bytes=%llu)\n",
           ssl_ctx ? "HTTPS/WSS" : "HTTP/WS", (unsigned)cfg->port,
           cfg->file_count, (unsigned long long)zip_total);
    fflush(stdout);

    int transfer_done = 0;
    time_t deadline = time(NULL) + (cfg->timeout_sec > 0 ? cfg->timeout_sec : 90);
    static uint8_t io_buf[65536];

    while (!transfer_done && time(NULL) < deadline && !(cfg->stop_flag && *cfg->stop_flag)) {
        struct pollfd pfd = { .fd = srv, .events = POLLIN };
        int pr = poll(&pfd, 1, 500);
        if (pr <= 0) continue;

        int cfd = accept(srv, NULL, NULL);
        if (cfd < 0) continue;
        setsockopt(cfd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));

        struct X2dMtaConn conn = { .fd = cfd, .tls = &tls, .ssl = NULL };
        if (ssl_ctx) {
            conn.ssl = tls.SSL_new(ssl_ctx);
            tls.SSL_set_fd(conn.ssl, cfd);
            if (tls.SSL_accept(conn.ssl) != 1) {
                fprintf(stderr, "[x2d-mta] TLS accept failed\n");
                tls.SSL_free(conn.ssl);
                close(cfd);
                continue;
            }
        }

        char req[2048];
        ssize_t r = x2d_conn_read(&conn, req, sizeof(req) - 1u);
        if (r > 0) {
            req[r] = '\0';
            char ws_key[96], tid[64];
            if (x2d_ci_strstr(req, "upgrade: websocket") &&
                x2d_extract_http_header(req, "sec-websocket-key:", ws_key, sizeof(ws_key))) {
                struct X2dWsThreadArgs *wa = (struct X2dWsThreadArgs *)calloc(1, sizeof(*wa));
                if (wa) {
                    wa->conn = conn;
                    wa->cfg = cfg;
                    wa->zip_total = zip_total;
                    snprintf(wa->ws_key, sizeof(wa->ws_key), "%s", ws_key);
                    pthread_t wth;
                    if (pthread_create(&wth, NULL, x2d_ws_client_thread, wa) == 0) {
                        pthread_detach(wth);
                        continue; /* ownership of conn transferred to WS thread */
                    }
                    free(wa);
                }
            } else if (x2d_mta_parse_download_req(req, tid, sizeof(tid)) &&
                       strcmp(tid, cfg->task_id) == 0) {
                printf("[x2d-mta] HTTP GET /download?taskId=%s — streaming %llu bytes...\n",
                       tid, (unsigned long long)zip_total);
                fflush(stdout);
                char hdr[256];
                int hn = snprintf(hdr, sizeof(hdr),
                                  "HTTP/1.1 200 OK\r\n"
                                  "Content-Type: application/zip\r\n"
                                  "Content-Length: %llu\r\n"
                                  "Connection: close\r\n\r\n",
                                  (unsigned long long)zip_total);
                if (x2d_conn_write_all(&conn, hdr, (size_t)hn) == 0) {
                    struct timespec t0, t1;
                    clock_gettime(CLOCK_MONOTONIC, &t0);
                    uint64_t sent = 0;
                    uint8_t last_pct = 255u;
                    int ok = 1;
                    if (cfg->on_progress) cfg->on_progress(cfg->progress_ctx, 4u /*TRANSFERRING*/, 0u);
                    for (;;) {
                        if (cfg->stop_flag && *cfg->stop_flag) { ok = 0; break; }
                        int zn = x2d_zip_stream_read(&zs, io_buf, sizeof(io_buf));
                        if (zn < 0) { ok = 0; break; }
                        if (zn == 0) break;
                        if (x2d_conn_write_all(&conn, io_buf, (size_t)zn) != 0) { ok = 0; break; }
                        sent += (uint64_t)zn;
                        if (cfg->on_progress && zip_total > 0ULL) {
                            uint8_t pct = (uint8_t)((sent * 99ULL) / zip_total);
                            if (pct != last_pct) {
                                last_pct = pct;
                                cfg->on_progress(cfg->progress_ctx, 4u /*TRANSFERRING*/, pct);
                            }
                        }
                    }
                    clock_gettime(CLOCK_MONOTONIC, &t1);
                    double sec = (double)(t1.tv_sec - t0.tv_sec) +
                                 (double)(t1.tv_nsec - t0.tv_nsec) * 1e-9;
                    if (sec < 1e-4) sec = 1e-4;
                    double mbps = ((double)sent / (1024.0 * 1024.0)) / sec;
                    if (ok && sent == zip_total) {
                        /* Wait for peer to finish draining kernel TCP/TLS buffers and close /download */
                        shutdown(cfd, SHUT_WR);
                        struct pollfd dpfd = { .fd = cfd, .events = POLLIN };
                        for (int w = 0; w < 60; ++w) {
                            int pr2 = poll(&dpfd, 1, 250);
                            if (pr2 > 0) {
                                uint8_t drain_b[64];
                                ssize_t dr = x2d_conn_read(&conn, drain_b, sizeof(drain_b));
                                if (dr <= 0) break;
                            }
                        }
                        clock_gettime(CLOCK_MONOTONIC, &t1);
                        sec = (double)(t1.tv_sec - t0.tv_sec) +
                              (double)(t1.tv_nsec - t0.tv_nsec) * 1e-9;
                        if (sec < 1e-4) sec = 1e-4;
                        mbps = ((double)sent / (1024.0 * 1024.0)) / sec;
                        printf("[x2d-mta] Streamed %llu bytes in %.2fs (%.1f MB/s)!\n",
                               (unsigned long long)sent, sec, mbps);
                        fflush(stdout);
                        if (cfg->on_progress) cfg->on_progress(cfg->progress_ctx, 5u /*DONE*/, 100u);
                        /* Give receiver's MediaStore rename + WS status ack 1.5s before restoring AP */
                        struct timespec settle = { 1, 500000000L };
                        nanosleep(&settle, NULL);
                        transfer_done = 1;
                    } else {
                        fprintf(stderr, "[x2d-mta] Download interrupted at %llu/%llu bytes (ok=%d errno=%d)\n",
                                (unsigned long long)sent, (unsigned long long)zip_total, ok, errno);
                    }
                }
            } else {
                const char *nf = "HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n";
                x2d_conn_write_all(&conn, nf, strlen(nf));
            }
        }

        if (conn.ssl) tls.SSL_free(conn.ssl);
        close(cfd);
    }

    for (unsigned i = 0; i < cfg->file_count && i < X2D_ZIP_MAX_FILES; ++i) {
        if (dfiles[i].fp) fclose(dfiles[i].fp);
    }
    close(srv);
    if (ssl_ctx) tls.SSL_CTX_free(ssl_ctx);
    return transfer_done ? 0 : -1;
}

#endif
