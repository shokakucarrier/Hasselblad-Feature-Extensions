/* X2D 100C: Zero-Temp-File Streaming ODC CPIO (070707) + Apple DVZip Encoder.
 *
 * Apple AirDrop POST /Upload uses:
 *   - Content-Type: application/x-dvzip (or application/x-cpio when gzipped)
 *   - Wire format: Framed zlib stream (DVZip) wrapping an ODC CPIO ("070707") archive:
 *       Each DVZip frame = [uint32_t big-endian compressed_len][zlib stream of one chunk]
 *       (validated against iOS 18 / macOS 15+ sharingd & opendrop-rs).
 *   - Zero external compile-time dependency: dynamically loads system libz.so at runtime
 *     via dlopen() (stock X2D 4.2.0 /system/lib64/libz.so, or libz.so.1 on Linux host).
 *   - O(1) memory (~160 KB) and zero temporary disk files — safe for 200+ MB 3FR RAW files! */
#ifndef X2D_AIRDROP_DVZIP_H
#define X2D_AIRDROP_DVZIP_H

#include <dlfcn.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

/* Minimal ABI-compatible zlib z_stream (matches zlib 1.2.x / 1.3.x on 64-bit LP64) */
struct X2dZStream {
    const uint8_t *next_in;
    unsigned int   avail_in;
    unsigned long  total_in;
    uint8_t       *next_out;
    unsigned int   avail_out;
    unsigned long  total_out;
    const char    *msg;
    void          *state;
    void          *zalloc;
    void          *zfree;
    void          *opaque;
    int            data_type;
    unsigned long  adler;
    unsigned long  reserved;
};

struct X2dZlibApi {
    void *h_z;
    const char *(*zlibVersion)(void);
    int (*compress2)(uint8_t *dest, unsigned long *destLen,
                     const uint8_t *source, unsigned long sourceLen, int level);
    int (*uncompress)(uint8_t *dest, unsigned long *destLen,
                      const uint8_t *source, unsigned long sourceLen);
    unsigned long (*compressBound)(unsigned long sourceLen);
    int (*deflateInit2_)(struct X2dZStream *strm, int level, int method,
                         int windowBits, int memLevel, int strategy,
                         const char *version, int stream_size);
    int (*deflate)(struct X2dZStream *strm, int flush);
    int (*deflateEnd)(struct X2dZStream *strm);
};

static inline int x2d_zlib_load(struct X2dZlibApi *z) {
    memset(z, 0, sizeof(*z));
    z->h_z = dlopen("libz.so", RTLD_NOW | RTLD_LOCAL);
    if (!z->h_z) z->h_z = dlopen("libz.so.1", RTLD_NOW | RTLD_LOCAL);
    if (!z->h_z) return -1;
    *(void **)(&z->zlibVersion) = dlsym(z->h_z, "zlibVersion");
    *(void **)(&z->compress2) = dlsym(z->h_z, "compress2");
    *(void **)(&z->uncompress) = dlsym(z->h_z, "uncompress");
    *(void **)(&z->compressBound) = dlsym(z->h_z, "compressBound");
    *(void **)(&z->deflateInit2_) = dlsym(z->h_z, "deflateInit2_");
    *(void **)(&z->deflate) = dlsym(z->h_z, "deflate");
    *(void **)(&z->deflateEnd) = dlsym(z->h_z, "deflateEnd");
    return (z->compress2 && z->uncompress && z->compressBound &&
            z->deflateInit2_ && z->deflate && z->deflateEnd && z->zlibVersion) ? 0 : -1;
}

static inline void x2d_zlib_close(struct X2dZlibApi *z) {
    if (z && z->h_z) {
        dlclose(z->h_z);
        z->h_z = NULL;
    }
}

/* Format a 76-byte ODC CPIO ("070707") header.
 * Returns 76 on success, -1 on error. */
static inline int x2d_cpio_odc_header(char out[77], uint32_t ino, uint32_t mode,
                                      uint32_t nlink, uint32_t mtime,
                                      size_t namesize_with_nul, uint64_t filesize) {
    /* ODC CPIO max filesize is 8 GiB (11 octal digits: 077777777777) */
    if (filesize > 077777777777ULL || namesize_with_nul > 0777777u) return -1;
    int n = snprintf(out, 77,
                     "070707"
                     "%06o"   /* dev */
                     "%06o"   /* ino */
                     "%06o"   /* mode */
                     "%06o"   /* uid */
                     "%06o"   /* gid */
                     "%06o"   /* nlink */
                     "%06o"   /* rdev */
                     "%011lo" /* mtime */
                     "%06o"   /* namesize */
                     "%011llo", /* filesize */
                     0u,
                     (unsigned)(ino & 0777777u),
                     (unsigned)(mode & 0777777u),
                     0u, 0u,
                     (unsigned)(nlink & 0777777u),
                     0u,
                     (unsigned long)(mtime & 0x7FFFFFFFu),
                     (unsigned)(namesize_with_nul & 0777777u),
                     (unsigned long long)filesize);
    return (n == 76) ? 76 : -1;
}

/* Callback invoked for each framed DVZip chunk: [u32 BE comp_len][zlib_bytes]. */
typedef int (*x2d_dvzip_write_fn)(void *ctx, const uint8_t *data, size_t len);

/* Streaming DVZip compressor: accumulates raw CPIO bytes into 64 KB blocks,
 * compresses each block with zlib (level 1 for high speed on already-compressed JPG/3FR),
 * and emits [u32 BE comp_len][zlib_block] to write_fn. */
#define X2D_DVZIP_BLOCK_SIZE 65536u

struct X2dDvzipStream {
    struct X2dZlibApi  *z;
    x2d_dvzip_write_fn  write_fn;
    void               *write_ctx;
    int                 level;
    uint8_t            *in_buf;
    size_t              in_used;
    uint8_t            *out_buf;
    size_t              out_cap;
    uint64_t            total_raw;
    uint64_t            total_wire;
};

static inline int x2d_dvzip_init(struct X2dDvzipStream *s, struct X2dZlibApi *z,
                                 x2d_dvzip_write_fn write_fn, void *write_ctx, int level) {
    memset(s, 0, sizeof(*s));
    if (!z || !z->compress2 || !write_fn) return -1;
    s->z = z;
    s->write_fn = write_fn;
    s->write_ctx = write_ctx;
    s->level = (level >= 0 && level <= 9) ? level : 1;
    s->in_buf = (uint8_t *)malloc(X2D_DVZIP_BLOCK_SIZE);
    s->out_cap = (size_t)z->compressBound(X2D_DVZIP_BLOCK_SIZE) + 16u;
    s->out_buf = (uint8_t *)malloc(4u + s->out_cap);
    if (!s->in_buf || !s->out_buf) {
        free(s->in_buf);
        free(s->out_buf);
        memset(s, 0, sizeof(*s));
        return -1;
    }
    return 0;
}

static inline int x2d_dvzip_flush_block(struct X2dDvzipStream *s) {
    if (s->in_used == 0u) return 0;
    unsigned long comp_len = (unsigned long)s->out_cap;
    int rc = s->z->compress2(s->out_buf + 4, &comp_len,
                             s->in_buf, (unsigned long)s->in_used, s->level);
    if (rc != 0) return -1;
    s->out_buf[0] = (uint8_t)((comp_len >> 24) & 0xFFu);
    s->out_buf[1] = (uint8_t)((comp_len >> 16) & 0xFFu);
    s->out_buf[2] = (uint8_t)((comp_len >> 8) & 0xFFu);
    s->out_buf[3] = (uint8_t)(comp_len & 0xFFu);
    size_t wire_len = 4u + (size_t)comp_len;
    if (s->write_fn(s->write_ctx, s->out_buf, wire_len) != 0) return -2;
    s->total_raw += s->in_used;
    s->total_wire += wire_len;
    s->in_used = 0u;
    return 0;
}

static inline int x2d_dvzip_feed(struct X2dDvzipStream *s, const void *data, size_t len) {
    const uint8_t *p = (const uint8_t *)data;
    while (len > 0u) {
        size_t avail = X2D_DVZIP_BLOCK_SIZE - s->in_used;
        size_t take = len < avail ? len : avail;
        memcpy(s->in_buf + s->in_used, p, take);
        s->in_used += take;
        p += take;
        len -= take;
        if (s->in_used == X2D_DVZIP_BLOCK_SIZE) {
            int rc = x2d_dvzip_flush_block(s);
            if (rc != 0) return rc;
        }
    }
    return 0;
}

static inline int x2d_dvzip_finish(struct X2dDvzipStream *s) {
    return x2d_dvzip_flush_block(s);
}

static inline void x2d_dvzip_free(struct X2dDvzipStream *s) {
    free(s->in_buf);
    free(s->out_buf);
    memset(s, 0, sizeof(*s));
}

/* Stream an array of local file paths as an ODC CPIO archive wrapped in DVZip frames.
 * Each file is stored as "./<basename>" matching Apple AirDrop's FileBomPath convention. */
static inline int x2d_airdrop_stream_files_dvzip(
    struct X2dZlibApi *z,
    const char *const *file_paths,
    size_t num_files,
    x2d_dvzip_write_fn write_fn,
    void *write_ctx,
    uint64_t *total_wire_out) {
    struct X2dDvzipStream st;
    /* Level 0 (stored zlib blocks) is valid RFC 1950 DVZip and avoids burning ARM CPU
     * trying to re-compress already-compressed 30-200 MB JPG / 3FR camera photos. */
    if (x2d_dvzip_init(&st, z, write_fn, write_ctx, 0) != 0) return -1;

    int rc = 0;
    /* Emit "." root directory entry first (matches libarchive / Apple BOMCopier) */
    {
        char hdr[77];
        x2d_cpio_odc_header(hdr, 1u, 0040755u, 2u, 0u, 2u, 0u);
        rc = x2d_dvzip_feed(&st, hdr, 76u);
        if (rc == 0) rc = x2d_dvzip_feed(&st, ".", 2u);
    }
    uint8_t io_buf[65536];
    for (size_t i = 0; rc == 0 && i < num_files; ++i) {
        const char *path = file_paths[i];
        struct stat sb;
        if (stat(path, &sb) != 0 || !S_ISREG(sb.st_mode)) {
            rc = -2;
            break;
        }
        const char *base = strrchr(path, '/');
        base = base ? (base + 1) : path;
        char cpio_name[300];
        int nlen = snprintf(cpio_name, sizeof(cpio_name), "./%s", base);
        if (nlen <= 0 || (size_t)nlen >= sizeof(cpio_name)) {
            rc = -3;
            break;
        }

        char hdr[77];
        if (x2d_cpio_odc_header(hdr, (uint32_t)(i + 2u), 0100644u, 1u,
                                (uint32_t)sb.st_mtime, (size_t)nlen + 1u,
                                (uint64_t)sb.st_size) != 76) {
            rc = -4;
            break;
        }
        if ((rc = x2d_dvzip_feed(&st, hdr, 76u)) != 0) break;
        if ((rc = x2d_dvzip_feed(&st, cpio_name, (size_t)nlen + 1u)) != 0) break;

        FILE *fp = fopen(path, "rb");
        if (!fp) {
            rc = -5;
            break;
        }
        uint64_t total_sz = (uint64_t)sb.st_size;
        uint64_t remain = total_sz;
        uint64_t next_log = 4ULL * 1024ULL * 1024ULL;
        while (remain > 0u) {
            size_t want = remain < sizeof(io_buf) ? (size_t)remain : sizeof(io_buf);
            size_t got = fread(io_buf, 1u, want, fp);
            if (got == 0u) {
                rc = -6;
                break;
            }
            if ((rc = x2d_dvzip_feed(&st, io_buf, got)) != 0) break;
            remain -= got;
            uint64_t sent_so_far = total_sz - remain;
            if (total_sz >= 4ULL * 1024ULL * 1024ULL && sent_so_far >= next_log) {
                fprintf(stderr, "[Upload-Progress] %s: %.1f / %.1f MB (%.0f%%)\n",
                        base, (double)sent_so_far / (1024.0 * 1024.0),
                        (double)total_sz / (1024.0 * 1024.0),
                        (double)sent_so_far * 100.0 / (double)total_sz);
                next_log += 4ULL * 1024ULL * 1024ULL;
            }
        }
        fclose(fp);
        if (rc != 0) break;
    }

    if (rc == 0) {
        /* CPIO ODC TRAILER!!! entry + 512-byte block padding */
        static const char trailer_name[] = "TRAILER!!!";
        char hdr[77];
        x2d_cpio_odc_header(hdr, 0u, 0u, 1u, 0u, sizeof(trailer_name), 0u);
        rc = x2d_dvzip_feed(&st, hdr, 76u);
        if (rc == 0) rc = x2d_dvzip_feed(&st, trailer_name, sizeof(trailer_name));
        if (rc == 0) {
            size_t rem = (size_t)((st.total_raw + st.in_used) % 512u);
            if (rem != 0u) {
                uint8_t pad[512];
                memset(pad, 0, sizeof(pad));
                rc = x2d_dvzip_feed(&st, pad, 512u - rem);
            }
        }
        if (rc == 0) rc = x2d_dvzip_finish(&st);
    }

    if (total_wire_out) *total_wire_out = st.total_wire;
    x2d_dvzip_free(&st);
    return rc;
}

/* Streaming standard gzip (RFC 1952, windowBits=15+16) wrapping ODC CPIO ("070707").
 * Matches OpenDrop & Apple AirDrop Content-Type: application/x-cpio wire format. */
struct X2dGzipStream {
    struct X2dZlibApi  *z;
    struct X2dZStream   zs;
    x2d_dvzip_write_fn  write_fn;
    void               *write_ctx;
    uint8_t             out_buf[65536];
    uint64_t            total_raw;
    uint64_t            total_wire;
    int                 initialized;
};

static inline int x2d_gzip_init(struct X2dGzipStream *g, struct X2dZlibApi *z,
                                x2d_dvzip_write_fn write_fn, void *write_ctx, int level) {
    memset(g, 0, sizeof(*g));
    if (!z || !z->deflateInit2_ || !z->deflate || !z->deflateEnd || !write_fn) return -1;
    g->z = z;
    g->write_fn = write_fn;
    g->write_ctx = write_ctx;
    int rc = z->deflateInit2_(&g->zs, level, 8 /* Z_DEFLATED */, 15 + 16 /* gzip */,
                              8, 0 /* Z_DEFAULT_STRATEGY */, z->zlibVersion(),
                              (int)sizeof(struct X2dZStream));
    if (rc != 0) return -2;
    g->initialized = 1;
    return 0;
}

static inline int x2d_gzip_pump(struct X2dGzipStream *g, const void *data, size_t len, int flush) {
    g->zs.next_in = (const uint8_t *)data;
    g->zs.avail_in = (unsigned int)len;
    g->total_raw += len;
    do {
        g->zs.next_out = g->out_buf;
        g->zs.avail_out = (unsigned int)sizeof(g->out_buf);
        int rc = g->z->deflate(&g->zs, flush);
        if (rc != 0 && rc != 1 /* Z_STREAM_END */) return -1;
        size_t have = sizeof(g->out_buf) - (size_t)g->zs.avail_out;
        if (have > 0u) {
            if (g->write_fn(g->write_ctx, g->out_buf, have) != 0) return -2;
            g->total_wire += have;
        }
        if (flush == 4 /* Z_FINISH */ && rc == 1) break;
    } while (g->zs.avail_in > 0u || g->zs.avail_out == 0u || flush == 4);
    return 0;
}

static inline int x2d_airdrop_stream_files_gzip_cpio(
    struct X2dZlibApi *z,
    const char *const *file_paths,
    size_t num_files,
    x2d_dvzip_write_fn write_fn,
    void *write_ctx,
    uint64_t *total_wire_out) {
    struct X2dGzipStream g;
    /* Level 0 (stored gzip blocks) is RFC 1952 compliant and avoids burning ARM CPU
     * trying to re-compress already-compressed 30-200 MB JPG / 3FR camera photos. */
    if (x2d_gzip_init(&g, z, write_fn, write_ctx, 0) != 0) return -1;

    int rc = 0;
    /* Emit "." root directory entry first (matches libarchive / Apple BOMCopier) */
    {
        char hdr[77];
        x2d_cpio_odc_header(hdr, 1u, 0040755u, 2u, 0u, 2u, 0u);
        rc = x2d_gzip_pump(&g, hdr, 76u, 0);
        if (rc == 0) rc = x2d_gzip_pump(&g, ".", 2u, 0);
    }

    uint8_t io_buf[65536];
    for (size_t i = 0; rc == 0 && i < num_files; ++i) {
        const char *path = file_paths[i];
        struct stat sb;
        if (stat(path, &sb) != 0 || !S_ISREG(sb.st_mode)) { rc = -2; break; }
        const char *base = strrchr(path, '/');
        base = base ? (base + 1) : path;
        char cpio_name[300];
        int nlen = snprintf(cpio_name, sizeof(cpio_name), "./%s", base);
        if (nlen <= 0 || (size_t)nlen >= sizeof(cpio_name)) { rc = -3; break; }

        char hdr[77];
        if (x2d_cpio_odc_header(hdr, (uint32_t)(i + 2u), 0100644u, 1u,
                                (uint32_t)sb.st_mtime, (size_t)nlen + 1u,
                                (uint64_t)sb.st_size) != 76) { rc = -4; break; }
        if ((rc = x2d_gzip_pump(&g, hdr, 76u, 0)) != 0) break;
        if ((rc = x2d_gzip_pump(&g, cpio_name, (size_t)nlen + 1u, 2 /* Z_SYNC_FLUSH */)) != 0) break;

        FILE *fp = fopen(path, "rb");
        if (!fp) { rc = -5; break; }
        uint64_t total_sz = (uint64_t)sb.st_size;
        uint64_t remain = total_sz;
        uint64_t next_log = 4ULL * 1024ULL * 1024ULL;
        while (remain > 0u) {
            size_t want = remain < sizeof(io_buf) ? (size_t)remain : sizeof(io_buf);
            size_t got = fread(io_buf, 1u, want, fp);
            if (got == 0u) { rc = -6; break; }
            if ((rc = x2d_gzip_pump(&g, io_buf, got, 0)) != 0) break;
            remain -= got;
            uint64_t sent_so_far = total_sz - remain;
            if (total_sz >= 4ULL * 1024ULL * 1024ULL && sent_so_far >= next_log) {
                fprintf(stderr, "[Upload-Progress] %s: %.1f / %.1f MB (%.0f%%)\n",
                        base, (double)sent_so_far / (1024.0 * 1024.0),
                        (double)total_sz / (1024.0 * 1024.0),
                        (double)sent_so_far * 100.0 / (double)total_sz);
                next_log += 4ULL * 1024ULL * 1024ULL;
            }
        }
        fclose(fp);
    }

    if (rc == 0) {
        static const char trailer_name[] = "TRAILER!!!";
        char hdr[77];
        x2d_cpio_odc_header(hdr, 0u, 0u, 1u, 0u, sizeof(trailer_name), 0u);
        rc = x2d_gzip_pump(&g, hdr, 76u, 0);
        if (rc == 0) rc = x2d_gzip_pump(&g, trailer_name, sizeof(trailer_name), 0);
        /* Pad CPIO stream to 512-byte block boundary */
        if (rc == 0) {
            size_t rem = (size_t)(g.total_raw % 512u);
            if (rem != 0u) {
                uint8_t pad[512];
                memset(pad, 0, sizeof(pad));
                rc = x2d_gzip_pump(&g, pad, 512u - rem, 0);
            }
        }
        if (rc == 0) rc = x2d_gzip_pump(&g, "", 0u, 4 /* Z_FINISH */);
    }

    if (total_wire_out) *total_wire_out = g.total_wire;
    if (g.initialized) g.z->deflateEnd(&g.zs);
    return rc;
}

#endif /* X2D_AIRDROP_DVZIP_H */
