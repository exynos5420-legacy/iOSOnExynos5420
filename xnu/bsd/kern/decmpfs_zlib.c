/*
 * decmpfs_zlib.c -- built-in decmpfs decompressors for compression types 3 and 4 (zlib).
 *
 * On iOS these come from AppleFSCompressionTypeZlib.kext; this kernel has no kexts, so they
 * are registered from decmpfs_init(). An iOS 10 rootfs uses only these two types.
 *
 *   Type 3: the whole file, zlib-compressed, follows the 16-byte decmpfs header in the
 *           com.apple.decmpfs xattr. A first byte with low nibble 0xF means "stored raw".
 *   Type 4: data lives in the resource fork:
 *             0x000  resource fork header (16 bytes, big-endian; data offset = 0x100)
 *             0x100  uint32 BE  data length
 *             0x104  uint32 LE  block count, then { uint32 LE offset, uint32 LE size } per block,
 *                    offsets relative to 0x104
 *           Each block holds 64 KiB of the file (last one shorter), zlib-compressed; a block
 *           whose first byte has low nibble 0xF is stored raw after that byte.
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/vnode.h>
#include <sys/vnode_internal.h>
#include <sys/xattr.h>
#include <sys/uio.h>
#include <sys/uio_internal.h>   /* UIO_SIZEOF */
#include <sys/errno.h>
#include <sys/decmpfs.h>
#include <kern/kalloc.h>
#include <libkern/zlib.h>

#if HFS_COMPRESSION

#define CMP_Type3 3   /* zlib, data in the decmpfs xattr */
#define CMP_Type4 4   /* zlib, data in the resource fork */

#define ZBLK            65536u
#define RSRC_DATA_OFF   0x100u
#define RSRC_TABLE_OFF  0x104u

/* zlib allocator: kalloc with a size header */
static void *z_kalloc(void *opaque, uInt items, uInt size)
{
    (void)opaque;
    vm_size_t n = (vm_size_t)items * size + sizeof(vm_size_t);
    vm_size_t *p = (vm_size_t *)kalloc(n);
    if (!p) return Z_NULL;
    *p = n;
    return p + 1;
}

static void z_kfree(void *opaque, void *ptr)
{
    (void)opaque;
    if (ptr) {
        vm_size_t *p = (vm_size_t *)ptr - 1;
        kfree(p, *p);
    }
}

/* Inflate src into dst; returns bytes produced or -1. Handles the "stored raw" marker. */
static int64_t z_unpack(const uint8_t *src, uint32_t slen, uint8_t *dst, uint32_t dlen)
{
    if (!slen) return 0;
    if ((src[0] & 0x0F) == 0x0F) {
        uint32_t n = slen - 1 < dlen ? slen - 1 : dlen;
        memcpy(dst, src + 1, n);
        return n;
    }
    z_stream zs;
    bzero(&zs, sizeof(zs));
    zs.zalloc = z_kalloc;
    zs.zfree = z_kfree;
    zs.next_in = (Bytef *)(uintptr_t)src;
    zs.avail_in = slen;
    zs.next_out = dst;
    zs.avail_out = dlen;
    if (inflateInit(&zs) != Z_OK) return -1;
    int r = inflate(&zs, Z_FINISH);
    int64_t out = (int64_t)(dlen - zs.avail_out);
    inflateEnd(&zs);
    if (r != Z_STREAM_END && !(r == Z_BUF_ERROR && zs.avail_out == 0) && r != Z_OK)
        return -1;
    return out;
}

/* Copy `size` bytes from src into the vector list, starting at the vector start. */
static user_ssize_t copy_to_vecs(const uint8_t *src, user_ssize_t size, int nvec, decmpfs_vector *vec,
                                 int *vi, user_ssize_t *voff)
{
    user_ssize_t done = 0;
    while (done < size && *vi < nvec) {
        user_ssize_t room = vec[*vi].size - *voff;
        user_ssize_t n = size - done < room ? size - done : room;
        memcpy((uint8_t *)vec[*vi].buf + *voff, src + done, n);
        done += n;
        *voff += n;
        if (*voff == vec[*vi].size) { (*vi)++; *voff = 0; }
    }
    return done;
}

/* ------------------------------ Type 3 ------------------------------ */

static int z3_validate(__unused vnode_t vp, __unused vfs_context_t ctx, decmpfs_header *hdr)
{
    return (hdr->attr_size > sizeof(decmpfs_disk_header)) ? 0 : EINVAL;
}

static int z3_fetch(__unused vnode_t vp, __unused vfs_context_t ctx, decmpfs_header *hdr, off_t offset,
                    user_ssize_t size, int nvec, decmpfs_vector *vec, uint64_t *bytes_read)
{
    uint64_t usize = hdr->uncompressed_size;
    uint32_t clen = (uint32_t)(hdr->attr_size - sizeof(decmpfs_disk_header));
    int vi = 0;
    user_ssize_t voff = 0, got = 0;

    if (offset < 0 || (uint64_t)offset >= usize) { if (bytes_read) *bytes_read = 0; return 0; }
    if ((uint64_t)offset + size > usize) size = (user_ssize_t)(usize - offset);
    if (usize > 16u * 1024 * 1024) return EFBIG;

    uint8_t *buf = (uint8_t *)kalloc((vm_size_t)usize);
    if (!buf) return ENOMEM;
    int64_t n = z_unpack(hdr->attr_bytes, clen, buf, (uint32_t)usize);
    if (n < 0) { kfree(buf, (vm_size_t)usize); return EIO; }
    if ((uint64_t)n < usize) bzero(buf + n, (size_t)(usize - n));
    got = copy_to_vecs(buf + offset, size, nvec, vec, &vi, &voff);
    kfree(buf, (vm_size_t)usize);
    if (bytes_read) *bytes_read = (uint64_t)got;
    return 0;
}

/* ------------------------------ Type 4 ------------------------------ */

static int rsrc_read(vnode_t vp, vfs_context_t ctx, uint64_t off, void *buf, size_t len)
{
    char uio_buf[UIO_SIZEOF(1)];
    size_t got = len;
    uio_t uio = uio_createwithbuffer(1, off, UIO_SYSSPACE, UIO_READ, &uio_buf[0], sizeof(uio_buf));
    uio_addiov(uio, CAST_USER_ADDR_T(buf), len);
    int err = vn_getxattr(vp, XATTR_RESOURCEFORK_NAME, uio, &got, XATTR_NOSECURITY | XATTR_SHOWCOMPRESSION, ctx);
    if (err) return err;
    return (uio_resid(uio) == 0) ? 0 : EIO;
}

static int z4_validate(vnode_t vp, vfs_context_t ctx, decmpfs_header *hdr)
{
    uint32_t nblk;
    if (rsrc_read(vp, ctx, RSRC_TABLE_OFF, &nblk, 4)) return EINVAL;
    uint64_t need = (hdr->uncompressed_size + ZBLK - 1) / ZBLK;
    return (nblk >= need) ? 0 : EINVAL;
}

/* Decompress whole 64 KiB blocks: widen the fetch range to block boundaries. */
static void z4_adjust(__unused vnode_t vp, __unused vfs_context_t ctx, decmpfs_header *hdr,
                      off_t *offset, user_ssize_t *size)
{
    off_t start = *offset & ~(off_t)(ZBLK - 1);
    off_t end = (*offset + *size + ZBLK - 1) & ~(off_t)(ZBLK - 1);
    if ((uint64_t)end > hdr->uncompressed_size) end = (off_t)hdr->uncompressed_size;
    if (end < start) end = start;
    *offset = start;
    *size = (user_ssize_t)(end - start);
}

static int z4_fetch(vnode_t vp, vfs_context_t ctx, decmpfs_header *hdr, off_t offset,
                    user_ssize_t size, int nvec, decmpfs_vector *vec, uint64_t *bytes_read)
{
    uint64_t usize = hdr->uncompressed_size;
    int err = 0, vi = 0;
    user_ssize_t voff = 0, done = 0;
    uint8_t *cbuf = NULL, *ubuf = NULL;
    vm_size_t ccap = 0;

    if (offset < 0 || (uint64_t)offset >= usize) { if (bytes_read) *bytes_read = 0; return 0; }
    if ((uint64_t)offset + size > usize) size = (user_ssize_t)(usize - offset);

    ubuf = (uint8_t *)kalloc(ZBLK);
    if (!ubuf) return ENOMEM;

    while (done < size) {
        uint64_t pos = (uint64_t)offset + done;
        uint32_t blk = (uint32_t)(pos / ZBLK), ent[2];
        uint32_t inblk = (uint32_t)(pos % ZBLK);
        uint32_t blen = (usize - (uint64_t)blk * ZBLK) < ZBLK ? (uint32_t)(usize - (uint64_t)blk * ZBLK) : ZBLK;

        if ((err = rsrc_read(vp, ctx, RSRC_TABLE_OFF + 4 + 8ull * blk, ent, 8))) break;
        if (ent[1] == 0 || ent[1] > ZBLK + 1024) { err = EIO; break; }
        if (ent[1] > ccap) {
            if (cbuf) kfree(cbuf, ccap);
            ccap = ZBLK + 1024;
            cbuf = (uint8_t *)kalloc(ccap);
            if (!cbuf) { ccap = 0; err = ENOMEM; break; }
        }
        if ((err = rsrc_read(vp, ctx, (uint64_t)RSRC_TABLE_OFF + ent[0], cbuf, ent[1]))) break;
        int64_t n = z_unpack(cbuf, ent[1], ubuf, blen);
        if (n < 0) { err = EIO; break; }
        if ((uint32_t)n < blen) bzero(ubuf + n, blen - (uint32_t)n);

        user_ssize_t take = (user_ssize_t)(blen - inblk);
        if (take > size - done) take = size - done;
        user_ssize_t c = copy_to_vecs(ubuf + inblk, take, nvec, vec, &vi, &voff);
        done += c;
        if (c < take) break;   /* out of vector space */
    }

    if (cbuf) kfree(cbuf, ccap);
    kfree(ubuf, ZBLK);
    if (bytes_read) *bytes_read = (uint64_t)done;
    if (err) printf("decmpfs_zlib: type4 fetch err %d at %lld\n", err, (long long)(offset + done));
    return err;
}

static decmpfs_registration Zlib3Reg = {
    .decmpfs_registration = DECMPFS_REGISTRATION_VERSION,
    .validate     = z3_validate,
    .adjust_fetch = NULL,
    .fetch        = z3_fetch,
    .free_data    = NULL,
    .get_flags    = NULL,
};

static decmpfs_registration Zlib4Reg = {
    .decmpfs_registration = DECMPFS_REGISTRATION_VERSION,
    .validate     = z4_validate,
    .adjust_fetch = z4_adjust,
    .fetch        = z4_fetch,
    .free_data    = NULL,
    .get_flags    = NULL,
};

void decmpfs_zlib_register(void)
{
    register_decmpfs_decompressor(CMP_Type3, &Zlib3Reg);
    register_decmpfs_decompressor(CMP_Type4, &Zlib4Reg);
}

#endif /* HFS_COMPRESSION */
