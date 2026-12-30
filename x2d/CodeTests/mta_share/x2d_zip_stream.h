/* X2D 100C: Zero-Copy Streaming ZIP Store (Method 0) Archive Engine.
 *
 * Designed for Mutual Transmission Alliance (MTA) HTTPS GET /download?taskId=...
 * streams on Hasselblad X2D 100C (4.2.0):
 *   - Uses standard Store (Method 0, zero compression) WITHOUT Bit 3 Data Descriptor
 *     (gp_flag = 0x0800 UTF-8 only), writing exact CRC-32 & sizes in the Local File Header.
 *     This is strictly required by Android's java.util.zip.ZipInputStream, which throws
 *     "ZipException: only DEFLATED entries can have EXT descriptor" on STORED+bit3 streams.
 *   - Zero temporary files on /tmp or SSD, zero full-file RAM buffering,
 *     and exact total archive byte length known upfront for HTTP Content-Length.
 *
 * Pure freestanding C11 header (zero libm, zero external deps). */
#ifndef X2D_ZIP_STREAM_H
#define X2D_ZIP_STREAM_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define X2D_ZIP_MAX_FILES 64u
#define X2D_ZIP_MAX_NAME  192u

struct X2dZipEntry {
    char     name[X2D_ZIP_MAX_NAME];
    uint16_t name_len;
    uint32_t file_size;       /* <= 4 GiB per file (standard ZIP32) */
    uint32_t crc32;           /* Computed on the fly while streaming file bytes */
    uint32_t local_hdr_off;   /* Byte offset of this entry's Local File Header */
    void    *user_ctx;        /* Opaque file handle / memory cursor for read_fn */
};

/* Callback to read up to `len` bytes from entry `entry_idx` at byte offset `file_off`.
 * Returns bytes read (>0), 0 on EOF, or <0 on I/O error. */
typedef int (*X2dZipReadFn)(unsigned entry_idx, uint32_t file_off,
                            uint8_t *dst, size_t len, void *user_ctx);

enum X2dZipStage {
    X2D_ZIP_ST_LOCAL_HDR = 0,
    X2D_ZIP_ST_FILE_DATA = 1,
    X2D_ZIP_ST_CD_HDR    = 2,
    X2D_ZIP_ST_EOCD      = 3,
    X2D_ZIP_ST_DONE      = 4
};

struct X2dZipStream {
    struct X2dZipEntry entries[X2D_ZIP_MAX_FILES];
    unsigned           count;
    X2dZipReadFn       read_fn;

    enum X2dZipStage   stage;
    unsigned           cur_idx;
    uint32_t           stage_off;
    uint32_t           total_emitted;
    uint32_t           cd_start_off;
    uint32_t           cd_size;

    uint8_t            hdr_buf[64 + X2D_ZIP_MAX_NAME];
    uint32_t           hdr_len;
};

static inline void x2d_zip_put16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static inline void x2d_zip_put32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

/* Standard IEEE 802.3 CRC-32 (bitwise nibble/table-free compact version, fast for 64 KB chunks) */
static inline uint32_t x2d_crc32_update(uint32_t crc, const uint8_t *buf, size_t len) {
    static uint32_t tbl[256];
    static int tbl_init = 0;
    if (!tbl_init) {
        for (uint32_t i = 0; i < 256u; ++i) {
            uint32_t c = i;
            for (int k = 0; k < 8; ++k) {
                c = (c & 1u) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
            }
            tbl[i] = c;
        }
        tbl_init = 1;
    }
    uint32_t c = ~crc;
    for (size_t i = 0; i < len; ++i) {
        c = tbl[(c ^ buf[i]) & 0xFFu] ^ (c >> 8);
    }
    return ~c;
}

static inline void x2d_zip_init(struct X2dZipStream *zs, X2dZipReadFn read_fn) {
    memset(zs, 0, sizeof(*zs));
    zs->read_fn = read_fn;
    zs->stage = X2D_ZIP_ST_LOCAL_HDR;
}

static inline int x2d_zip_add_file(struct X2dZipStream *zs, const char *name,
                                   uint32_t file_size, void *user_ctx) {
    if (!zs || !name || zs->count >= X2D_ZIP_MAX_FILES) return -1;
    size_t nlen = strlen(name);
    if (nlen == 0 || nlen >= X2D_ZIP_MAX_NAME) return -1;
    struct X2dZipEntry *e = &zs->entries[zs->count++];
    memset(e, 0, sizeof(*e));
    memcpy(e->name, name, nlen);
    e->name[nlen] = '\0';
    e->name_len = (uint16_t)nlen;
    e->file_size = file_size;
    e->user_ctx = user_ctx;
    /* Precompute IEEE CRC-32 in 64 KB chunks so Local File Header carries exact CRC/size
     * without Bit 3 Data Descriptor (required by Android java.util.zip.ZipInputStream). */
    e->crc32 = 0u;
    if (file_size > 0u && zs->read_fn) {
        static uint8_t crc_buf[65536];
        unsigned idx = zs->count - 1u;
        uint32_t off = 0u;
        while (off < file_size) {
            size_t want = file_size - off;
            if (want > sizeof(crc_buf)) want = sizeof(crc_buf);
            int r = zs->read_fn(idx, off, crc_buf, want, user_ctx);
            if (r <= 0) { --zs->count; return -1; }
            e->crc32 = x2d_crc32_update(e->crc32, crc_buf, (size_t)r);
            off += (uint32_t)r;
        }
    }
    return 0;
}

/* Exact total ZIP archive size in bytes (known BEFORE streaming a single file byte!). */
static inline uint64_t x2d_zip_total_size(const struct X2dZipStream *zs) {
    if (!zs) return 0ULL;
    uint64_t total = 0ULL;
    for (unsigned i = 0; i < zs->count; ++i) {
        uint64_t n = zs->entries[i].name_len;
        /* Local File Header (30 + n) + file_size + Central Dir (46 + n) */
        total += (30ULL + n) + (uint64_t)zs->entries[i].file_size + (46ULL + n);
    }
    total += 22ULL; /* End of Central Directory (EOCD) */
    return total;
}

static inline void x2d_zip_build_local_hdr(struct X2dZipStream *zs) {
    struct X2dZipEntry *e = &zs->entries[zs->cur_idx];
    e->local_hdr_off = zs->total_emitted;
    uint8_t *h = zs->hdr_buf;
    x2d_zip_put32(h + 0,  0x04034B50u);       /* Local File Header signature */
    x2d_zip_put16(h + 4,  20u);               /* Version needed: 2.0 */
    x2d_zip_put16(h + 6,  0x0800u);           /* Flags: bit 11 (UTF-8) only (no bit 3 EXT!) */
    x2d_zip_put16(h + 8,  0u);                /* Compression: 0 (Store) */
    x2d_zip_put16(h + 10, 0u);                /* Mod time */
    x2d_zip_put16(h + 12, 0x5821u);           /* Mod date (2024-01-01) */
    x2d_zip_put32(h + 14, e->crc32);
    x2d_zip_put32(h + 18, e->file_size);
    x2d_zip_put32(h + 22, e->file_size);
    x2d_zip_put16(h + 26, e->name_len);
    x2d_zip_put16(h + 28, 0u);                /* Extra len */
    memcpy(h + 30, e->name, e->name_len);
    zs->hdr_len = 30u + (uint32_t)e->name_len;
    zs->stage_off = 0u;
}

static inline void x2d_zip_build_cd_hdr(struct X2dZipStream *zs) {
    const struct X2dZipEntry *e = &zs->entries[zs->cur_idx];
    uint8_t *h = zs->hdr_buf;
    x2d_zip_put32(h + 0,  0x02014B50u);       /* Central Directory Header signature */
    x2d_zip_put16(h + 4,  20u);               /* Version made by */
    x2d_zip_put16(h + 6,  20u);               /* Version needed */
    x2d_zip_put16(h + 8,  0x0800u);           /* Flags: bit 11 (UTF-8) only */
    x2d_zip_put16(h + 10, 0u);                /* Method: Store */
    x2d_zip_put16(h + 12, 0u);                /* Mod time */
    x2d_zip_put16(h + 14, 0x5821u);           /* Mod date */
    x2d_zip_put32(h + 16, e->crc32);
    x2d_zip_put32(h + 20, e->file_size);
    x2d_zip_put32(h + 24, e->file_size);
    x2d_zip_put16(h + 28, e->name_len);
    x2d_zip_put16(h + 30, 0u);                /* Extra len */
    x2d_zip_put16(h + 32, 0u);                /* Comment len */
    x2d_zip_put16(h + 34, 0u);                /* Disk start */
    x2d_zip_put16(h + 36, 0u);                /* Internal attrs */
    x2d_zip_put32(h + 38, 0u);                /* External attrs */
    x2d_zip_put32(h + 42, e->local_hdr_off);
    memcpy(h + 46, e->name, e->name_len);
    zs->hdr_len = 46u + (uint32_t)e->name_len;
    zs->stage_off = 0u;
}

static inline void x2d_zip_build_eocd(struct X2dZipStream *zs) {
    uint8_t *h = zs->hdr_buf;
    x2d_zip_put32(h + 0,  0x06054B50u);       /* EOCD signature */
    x2d_zip_put16(h + 4,  0u);                /* Disk number */
    x2d_zip_put16(h + 6,  0u);                /* Disk with CD */
    x2d_zip_put16(h + 8,  (uint16_t)zs->count);
    x2d_zip_put16(h + 10, (uint16_t)zs->count);
    x2d_zip_put32(h + 12, zs->cd_size);
    x2d_zip_put32(h + 16, zs->cd_start_off);
    x2d_zip_put16(h + 20, 0u);                /* Comment len */
    zs->hdr_len = 22u;
    zs->stage_off = 0u;
}

/* Pull up to `cap` bytes of the streaming ZIP archive into `out`.
 * Returns >0 bytes produced, 0 on clean EOF, or <0 on read_fn error. */
static inline int x2d_zip_stream_read(struct X2dZipStream *zs, uint8_t *out, size_t cap) {
    if (!zs || !out || cap == 0) return -1;
    size_t produced = 0;

    while (produced < cap && zs->stage != X2D_ZIP_ST_DONE) {
        size_t avail = cap - produced;

        if (zs->stage == X2D_ZIP_ST_LOCAL_HDR) {
            if (zs->count == 0) {
                zs->cd_start_off = 0u;
                zs->cd_size = 0u;
                zs->stage = X2D_ZIP_ST_EOCD;
                x2d_zip_build_eocd(zs);
                continue;
            }
            if (zs->hdr_len == 0u) {
                x2d_zip_build_local_hdr(zs);
            }
            size_t rem = zs->hdr_len - zs->stage_off;
            size_t n = rem < avail ? rem : avail;
            memcpy(out + produced, zs->hdr_buf + zs->stage_off, n);
            produced += n;
            zs->stage_off += (uint32_t)n;
            zs->total_emitted += (uint32_t)n;
            if (zs->stage_off == zs->hdr_len) {
                zs->hdr_len = 0u;
                zs->stage_off = 0u;
                zs->stage = X2D_ZIP_ST_FILE_DATA;
            }
        } else if (zs->stage == X2D_ZIP_ST_FILE_DATA) {
            struct X2dZipEntry *e = &zs->entries[zs->cur_idx];
            if (zs->stage_off >= e->file_size) {
                zs->stage_off = 0u;
                ++zs->cur_idx;
                if (zs->cur_idx < zs->count) {
                    zs->stage = X2D_ZIP_ST_LOCAL_HDR;
                } else {
                    zs->cur_idx = 0u;
                    zs->cd_start_off = zs->total_emitted;
                    zs->cd_size = 0u;
                    zs->stage = X2D_ZIP_ST_CD_HDR;
                }
                continue;
            }
            size_t rem = e->file_size - zs->stage_off;
            size_t want = rem < avail ? rem : avail;
            if (!zs->read_fn) return -1;
            int r = zs->read_fn(zs->cur_idx, zs->stage_off, out + produced, want, e->user_ctx);
            if (r <= 0) return -1;
            produced += (size_t)r;
            zs->stage_off += (uint32_t)r;
            zs->total_emitted += (uint32_t)r;
        } else if (zs->stage == X2D_ZIP_ST_CD_HDR) {
            if (zs->hdr_len == 0u) {
                x2d_zip_build_cd_hdr(zs);
            }
            size_t rem = zs->hdr_len - zs->stage_off;
            size_t n = rem < avail ? rem : avail;
            memcpy(out + produced, zs->hdr_buf + zs->stage_off, n);
            produced += n;
            zs->stage_off += (uint32_t)n;
            zs->total_emitted += (uint32_t)n;
            zs->cd_size += (uint32_t)n;
            if (zs->stage_off == zs->hdr_len) {
                zs->hdr_len = 0u;
                zs->stage_off = 0u;
                ++zs->cur_idx;
                if (zs->cur_idx >= zs->count) {
                    zs->stage = X2D_ZIP_ST_EOCD;
                    x2d_zip_build_eocd(zs);
                }
            }
        } else if (zs->stage == X2D_ZIP_ST_EOCD) {
            size_t rem = zs->hdr_len - zs->stage_off;
            size_t n = rem < avail ? rem : avail;
            memcpy(out + produced, zs->hdr_buf + zs->stage_off, n);
            produced += n;
            zs->stage_off += (uint32_t)n;
            zs->total_emitted += (uint32_t)n;
            if (zs->stage_off == zs->hdr_len) {
                zs->stage = X2D_ZIP_ST_DONE;
            }
        }
    }

    return (int)produced;
}

#endif
