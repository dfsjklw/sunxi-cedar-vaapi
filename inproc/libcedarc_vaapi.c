/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * libcedarc_vaapi.c - Single-.so in-process VA-API 1.22 driver for Allwinner
 * A523/A527/T527 (sun55i) CedarX.
 *
 * Unlike the daemon-backed cedar-vad architecture, this prototype dlopens
 * libvdecoder.so, libvencoder.so, and libMemAdapter.so directly inside the
 * VA-API client process (zero daemon, zero systemd service, zero AF_UNIX IPC),
 * using a cross-process flock (/tmp/cedar-vpu.lock) to arbitrate the single
 * VE hardware core.
 */
#define _GNU_SOURCE
#define TINA_LINUX_SUPPORT 1

#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/dma-buf.h>
#include <linux/dma-heap.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include <va/va.h>
#include <va/va_backend.h>
#include <va/va_drmcommon.h>
#include <va/va_enc_h264.h>
#include <va/va_enc_hevc.h>

#include "vdecoder.h"
#include "vencoder.h"
#include "sc_interface.h"
#include "vbasetype.h"

#include "cedar_h264_ps.h"
#include "cedar_hevc_ps.h"
#include "cedar_util.h"

#define VPU_LOCK_PATH "/tmp/cedar-vpu.lock"
#include "vpu_lock.h"

#define MAX_CONFIGS  16
#define MAX_CONTEXTS 16
#define MAX_SURFACES 64
#define MAX_BUFFERS  512
#define MAX_AU       (8u << 20)
#define MAX_OUT      128
#define POOL_MAX     32
#define FBM_MAX      32
#define SYNC_TIMEOUT_MS 500
#define PUMP_BUDGET_DECODE_MS 200
#define PUMP_BUDGET_SYNC_MS   100

enum { CODEC_H264 = 1, CODEC_HEVC = 2 };

/* -------------------------------------------------------------------------
 * Vendor library loaders (dlopen once per process)
 * ---------------------------------------------------------------------- */
typedef struct {
    int loaded;
    VideoDecoder *(*create)(void);
    void (*destroy)(VideoDecoder *);
    int (*init)(VideoDecoder *, VideoStreamInfo *, VConfig *);
    int (*decode)(VideoDecoder *, int, int, int, int64_t);
    int (*req_sb)(VideoDecoder *, int, char **, int *, char **, int *, int);
    int (*submit)(VideoDecoder *, VideoStreamDataInfo *, int);
    VideoPicture *(*req_pic)(VideoDecoder *, int);
    int (*ret_pic)(VideoDecoder *, VideoPicture *);
    int (*data_size)(VideoDecoder *, int);
    void (*reset)(VideoDecoder *);
    FbmBufInfo *(*get_fbm)(VideoDecoder *);
    VideoPicture *(*set_fbm)(VideoDecoder *, VideoPicture *, int);
    void (*add_plugin)(void);
    struct ScMemOpsS *(*memops)(void);
} VdecApi;

typedef struct {
    int loaded;
    VideoEncoder *(*create)(int);
    void (*destroy)(VideoEncoder *);
    int (*init)(VideoEncoder *, VencBaseConfig *);
    int (*uninit)(VideoEncoder *);
    int (*add_in)(VideoEncoder *, VencInputBuffer *);
    int (*encode)(VideoEncoder *);
    int (*used_in)(VideoEncoder *, VencInputBuffer *);
    int (*get_bs)(VideoEncoder *, VencOutputBuffer *);
    int (*free_bs)(VideoEncoder *, VencOutputBuffer *);
    int (*set)(VideoEncoder *, int, void *);
    int (*get)(VideoEncoder *, int, void *);
} VencApi;

static VdecApi g_vdec;
static VencApi g_venc;
static int g_h265_enc_ok = -1;
static int g_caps_probed = 0;
static int g_dec_max_w = 1920, g_dec_max_h = 1088;
static int g_enc_max_w = 1920, g_enc_max_h = 1088;
static pthread_mutex_t g_lib_lock = PTHREAD_MUTEX_INITIALIZER;

static int load_vdec(void)
{
    pthread_mutex_lock(&g_lib_lock);
    if (g_vdec.loaded) { pthread_mutex_unlock(&g_lib_lock); return 0; }
    void *lib = dlopen("libvdecoder.so", RTLD_NOW);
    if (!lib) {
        fprintf(stderr, "libcedarc-vaapi: dlopen(libvdecoder.so): %s\n", dlerror());
        pthread_mutex_unlock(&g_lib_lock);
        return -1;
    }
#define DSYM(f, n) *(void **)(&g_vdec.f) = dlsym(lib, n); \
    if (!g_vdec.f) { fprintf(stderr, "libcedarc-vaapi: missing %s\n", n); pthread_mutex_unlock(&g_lib_lock); return -1; }
    DSYM(create, "CreateVideoDecoder");
    DSYM(destroy, "DestroyVideoDecoder");
    DSYM(init, "InitializeVideoDecoder");
    DSYM(decode, "DecodeVideoStream");
    DSYM(req_sb, "RequestVideoStreamBuffer");
    DSYM(submit, "SubmitVideoStreamData");
    DSYM(req_pic, "RequestPicture");
    DSYM(ret_pic, "ReturnPicture");
    DSYM(add_plugin, "AddVDPlugin");
#undef DSYM
    *(void **)(&g_vdec.data_size) = dlsym(lib, "VideoStreamDataSize");
    *(void **)(&g_vdec.reset) = dlsym(lib, "ResetVideoDecoder");
    *(void **)(&g_vdec.get_fbm) = dlsym(lib, "GetVideoFbmBufInfo");
    *(void **)(&g_vdec.set_fbm) = dlsym(lib, "SetVideoFbmBufAddress");
    g_vdec.add_plugin();
    void *mlib = dlopen("libMemAdapter.so", RTLD_NOW);
    if (mlib) *(void **)(&g_vdec.memops) = dlsym(mlib, "MemAdapterGetOpsS");
    g_vdec.loaded = 1;
    pthread_mutex_unlock(&g_lib_lock);
    return 0;
}

static int load_venc(void)
{
    pthread_mutex_lock(&g_lib_lock);
    if (g_venc.loaded) { pthread_mutex_unlock(&g_lib_lock); return 0; }
    void *lib = dlopen("libvencoder.so", RTLD_NOW);
    if (!lib) {
        fprintf(stderr, "libcedarc-vaapi: dlopen(libvencoder.so): %s\n", dlerror());
        pthread_mutex_unlock(&g_lib_lock);
        return -1;
    }
#define VSYM(f, n) *(void **)(&g_venc.f) = dlsym(lib, n); \
    if (!g_venc.f) { fprintf(stderr, "libcedarc-vaapi: missing %s\n", n); pthread_mutex_unlock(&g_lib_lock); return -1; }
    VSYM(create, "VideoEncCreate");
    VSYM(destroy, "VideoEncDestroy");
    VSYM(init, "VideoEncInit");
    VSYM(uninit, "VideoEncUnInit");
    VSYM(add_in, "AddOneInputBuffer");
    VSYM(encode, "VideoEncodeOneFrame");
    VSYM(used_in, "AlreadyUsedInputBuffer");
    VSYM(get_bs, "GetOneBitstreamFrame");
    VSYM(free_bs, "FreeOneBitStreamFrame");
    VSYM(set, "VideoEncSetParameter");
    VSYM(get, "VideoEncGetParameter");
#undef VSYM
    if (!g_vdec.memops) {
        void *mlib = dlopen("libMemAdapter.so", RTLD_NOW);
        if (mlib) *(void **)(&g_vdec.memops) = dlsym(mlib, "MemAdapterGetOpsS");
    }
    g_venc.loaded = 1;
    pthread_mutex_unlock(&g_lib_lock);
    return 0;
}

/* -------------------------------------------------------------------------
 * Driver state structs
 * ---------------------------------------------------------------------- */
typedef struct {
    int fd;
    uint8_t *map;
    uint32_t size;
} PoolBuf;

typedef struct {
    int used;
    int fd;
    uint8_t *map;
    uint32_t size;
    uint32_t stride;
    uint32_t uv_offset;
    int width;
    int height;
    unsigned long phy;
    int phy_ok;
    VideoPicture *vp;
} FbmSlot;

typedef struct {
    int64_t token;
    int fd;
    uint8_t *map;
    uint32_t size;
    uint32_t stride;
    uint32_t uv_offset;
    int width;
    int height;
} OutFrame;

typedef struct {
    int used;
    VAProfile profile;
    VAEntrypoint entrypoint;
    int codec;
    int encode;
} DConfig;

typedef struct {
    int used;
    int width, height, format;
    int fd;
    uint8_t *map;
    uint32_t size, stride, uv_offset;
    int ready;
    int exported_early;
    int64_t token;
    unsigned long phy;
    int phy_ok;
    /* Zero-copy FBM picture hold (when bound directly without memcpy) */
    VideoPicture *fbm_pic;
    int fbm_ctx_idx;
} DSurface;

typedef struct {
    int used;
    VABufferType type;
    unsigned int size, num;
    void *data;
    int is_image;
} DBuffer;

typedef struct {
    int used;
    int config, codec, encode;
    int width, height;
    VAProfile profile;
    /* Decode */
    VideoDecoder *dec;
    int dec_inited;
    uint8_t *au;
    size_t au_len, au_cap;
    int cur_surface;
    int64_t cur_token;
    VAPictureParameterBufferH264 h264_pp;
    VAIQMatrixBufferH264 h264_iq;
    VASliceParameterBufferH264 h264_sp;
    int have_h264_pp, have_h264_iq, have_h264_sp;
    int h264_ps_sent, h264_pps_id, h264_l0_minus1, h264_l1_minus1;
    VAPictureParameterBufferHEVC hevc_pp;
    VAIQMatrixBufferHEVC hevc_iq;
    VASliceParameterBufferHEVC hevc_sp;
    int have_hevc_pp, have_hevc_iq, have_hevc_sp;
    int hevc_sps_sent;
    uint8_t hevc_pps_last[8192];
    int hevc_pps_last_len;
    int has_reordering, have_last_poc, last_poc;
    PoolBuf pool[POOL_MAX];
    int pool_n;
    OutFrame out[MAX_OUT];
    uint32_t aus_in, pics_out, direct_copies, pool_copies, zc_hits;
    /* External FBM zero-copy DMA-BUF pool (A733-style 0-copy via bGpuBufValid=1) */
    int fbm_active;
    int fbm_alloced;
    int fbm_n;
    struct ScMemOpsS *fbm_mo;
    FbmSlot fbm[FBM_MAX];
    int ctx_idx;
    /* Encode */
    VideoEncoder *enc;
    struct ScMemOpsS *enc_mo;
    int enc_inited, enc_stride, enc_fps, enc_bitrate, enc_gop;
    int pending_bitrate, pending_fps;
    int enc_sps_sent, enc_frames, force_idr;
    VABufferID coded_buf;
    void *enc_stage;
    uint32_t enc_stage_size;
} DContext;

typedef struct {
    int64_t next_token;
    DConfig configs[MAX_CONFIGS];
    DContext contexts[MAX_CONTEXTS];
    DSurface surfaces[MAX_SURFACES];
    DBuffer buffers[MAX_BUFFERS];
} DState;

static pthread_mutex_t g_lock;
static pthread_once_t g_lock_once = PTHREAD_ONCE_INIT;
static void lock_init(void)
{
    pthread_mutexattr_t a;
    pthread_mutexattr_init(&a);
    pthread_mutexattr_settype(&a, PTHREAD_MUTEX_RECURSIVE);
    pthread_mutex_init(&g_lock, &a);
    pthread_mutexattr_destroy(&a);
}
#define LOCK()   do { pthread_once(&g_lock_once, lock_init); pthread_mutex_lock(&g_lock); } while (0)
#define UNLOCK() pthread_mutex_unlock(&g_lock)
#define RET(x)   do { VAStatus _r = (x); UNLOCK(); return _r; } while (0)

static DState *st(VADriverContextP ctx) { return (DState *)ctx->pDriverData; }
static DConfig *get_cfg(DState *s, VAConfigID id) {
    return (id >= 1 && id <= MAX_CONFIGS && s->configs[id - 1].used) ? &s->configs[id - 1] : NULL;
}
static DContext *get_ctx(DState *s, VAContextID id) {
    return (id >= 1 && id <= MAX_CONTEXTS && s->contexts[id - 1].used) ? &s->contexts[id - 1] : NULL;
}
static DSurface *get_sf(DState *s, VASurfaceID id) {
    return (id >= 1 && id <= MAX_SURFACES && s->surfaces[id - 1].used) ? &s->surfaces[id - 1] : NULL;
}

static int enc_supports(int codec)
{
    if (codec != VENC_CODEC_H265) return 1;
    if (g_h265_enc_ok >= 0) return g_h265_enc_ok;
    if (load_venc() != 0 || !g_vdec.memops) { g_h265_enc_ok = 0; return 0; }
    int vl = vpu_lock_acquire();
    struct ScMemOpsS *mo = g_vdec.memops();
    if (mo && mo->open) mo->open();
    VideoEncoder *t = g_venc.create(VENC_CODEC_H265);
    g_h265_enc_ok = (t != NULL);
    if (t) g_venc.destroy(t);
    if (mo && mo->close) mo->close();
    vpu_lock_release(vl);
    return g_h265_enc_ok;
}

/* -------------------------------------------------------------------------
 * Pool & copy helpers (direct single-copy for exported_early)
 * ---------------------------------------------------------------------- */
static int pool_acq(DContext *dc, uint32_t size, int *out_fd, uint8_t **out_map)
{
    for (int i = dc->pool_n - 1; i >= 0; i--) {
        if (dc->pool[i].size == size && dc->pool[i].fd >= 0 && dc->pool[i].map) {
            *out_fd = dc->pool[i].fd;
            *out_map = dc->pool[i].map;
            dc->pool[i] = dc->pool[--dc->pool_n];
            return 0;
        }
    }
    int fd = cedar_alloc_dmabuf(size);
    if (fd < 0) return -1;
    uint8_t *m = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (m == MAP_FAILED) { close(fd); return -1; }
    *out_fd = fd;
    *out_map = m;
    return 0;
}

static void pool_put(DContext *dc, int fd, uint8_t *map, uint32_t size)
{
    if (fd < 0) return;
    if (map && dc->pool_n < POOL_MAX) {
        dc->pool[dc->pool_n++] = (PoolBuf){ fd, map, size };
        return;
    }
    if (map) munmap(map, size);
    close(fd);
}

static void pool_clear(DContext *dc)
{
    for (int i = 0; i < dc->pool_n; i++) {
        if (dc->pool[i].map) munmap(dc->pool[i].map, dc->pool[i].size);
        if (dc->pool[i].fd >= 0) close(dc->pool[i].fd);
    }
    dc->pool_n = 0;
}

static void out_clear(DContext *dc)
{
    for (int i = 0; i < MAX_OUT; i++) {
        if (dc->out[i].fd >= 0) {
            if (dc->out[i].map) munmap(dc->out[i].map, dc->out[i].size);
            close(dc->out[i].fd);
        }
        dc->out[i].fd = -1;
        dc->out[i].map = NULL;
    }
}

static int copy_pic_to_mem(VideoPicture *pic, int dst_fd, uint8_t *dst_map,
                           int dst_w, int dst_h, uint32_t dst_size,
                           uint32_t dst_stride, uint32_t dst_uv)
{
    if (!pic || pic->nBufFd < 0 || !pic->pData0 || !pic->pData1 || dst_fd < 0 || !dst_map)
        return -1;
    int s_stride = pic->nLineStride;
    int cw = pic->nWidth < dst_w ? pic->nWidth : dst_w;
    int ch = pic->nHeight < dst_h ? pic->nHeight : dst_h;
    if (cw > s_stride) cw = s_stride;
    if (cw > (int)dst_stride) cw = (int)dst_stride;
    if (s_stride <= 0 || cw <= 0 || ch <= 0) return -1;

    cedar_dmabuf_sync(pic->nBufFd, DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ);
    size_t yb = (size_t)dst_stride * (size_t)ch;
    size_t uvb = (size_t)dst_stride * (size_t)(ch / 2);
    if (s_stride == (int)dst_stride && yb <= dst_size && dst_uv + uvb <= dst_size) {
        memcpy(dst_map, pic->pData0, yb);
        memcpy(dst_map + dst_uv, pic->pData1, uvb);
    } else {
        for (int r = 0; r < ch; r++) {
            size_t o = (size_t)r * dst_stride;
            if (o + (size_t)cw > dst_size) break;
            memcpy(dst_map + o, pic->pData0 + (size_t)r * s_stride, (size_t)cw);
        }
        for (int r = 0; r < ch / 2; r++) {
            size_t o = (size_t)dst_uv + (size_t)r * dst_stride;
            if (o + (size_t)cw > dst_size) break;
            memcpy(dst_map + o, pic->pData1 + (size_t)r * s_stride, (size_t)cw);
        }
    }
    cedar_dmabuf_sync(pic->nBufFd, DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ);
    cedar_dmabuf_sync(dst_fd, DMA_BUF_SYNC_START | DMA_BUF_SYNC_WRITE);
    cedar_dmabuf_sync(dst_fd, DMA_BUF_SYNC_END | DMA_BUF_SYNC_WRITE);
    return 0;
}

static int ensure_sf_map(DSurface *sf)
{
    if (!sf || sf->fd < 0) return -1;
    if (sf->map) return 0;
    uint8_t *m = mmap(NULL, sf->size, PROT_READ | PROT_WRITE, MAP_SHARED, sf->fd, 0);
    if (m == MAP_FAILED) return -1;
    sf->map = m;
    return 0;
}

static void store_pic_pool(DContext *dc, VideoPicture *pic)
{
    if (!pic || pic->nBufFd < 0 || !pic->pData0 || !pic->pData1) return;
    int w = pic->nWidth, h = pic->nHeight, stride = pic->nLineStride;
    if (w <= 0 || h <= 0 || stride <= 0) return;
    uint32_t uv = (uint32_t)((uintptr_t)pic->pData1 - (uintptr_t)pic->pData0);
    if (uv < (uint32_t)(stride * h)) uv = (uint32_t)(stride * h);
    uint32_t sz = uv + (uint32_t)(stride * (h / 2));
    int fd = -1;
    uint8_t *m = NULL;
    if (pool_acq(dc, sz, &fd, &m) != 0) return;
    if (copy_pic_to_mem(pic, fd, m, w, h, sz, (uint32_t)stride, uv) != 0) {
        pool_put(dc, fd, m, sz);
        return;
    }
    int slot = -1;
    for (int i = 0; i < MAX_OUT; i++) if (dc->out[i].fd < 0) { slot = i; break; }
    if (slot < 0) {
        /* Evict oldest */
        int64_t old = dc->out[0].token;
        slot = 0;
        for (int i = 1; i < MAX_OUT; i++)
            if (dc->out[i].token < old) { old = dc->out[i].token; slot = i; }
        pool_put(dc, dc->out[slot].fd, dc->out[slot].map, dc->out[slot].size);
    }
    dc->out[slot] = (OutFrame){ pic->nPts, fd, m, sz, (uint32_t)stride, uv, w, h };
    dc->pool_copies++;
    dc->pics_out++;
}

static int find_out(DContext *dc, int64_t tok)
{
    for (int i = 0; i < MAX_OUT; i++)
        if (dc->out[i].fd >= 0 && dc->out[i].token == tok) return i;
    return -1;
}

static DSurface *find_sf_by_tok(DState *s, int64_t tok)
{
    for (int i = 0; i < MAX_SURFACES; i++)
        if (s->surfaces[i].used && s->surfaces[i].token == tok)
            return &s->surfaces[i];
    return NULL;
}

/* -------------------------------------------------------------------------
 * Zero-copy external FBM DMA-BUF helpers (via bGpuBufValid=1)
 * ---------------------------------------------------------------------- */
static int zerocopy_enabled(void)
{
    const char *e = getenv("LIBVA_CEDARC_ZEROCOPY");
    if (e && strcmp(e, "0") == 0) return 0;
    return (g_vdec.get_fbm != NULL && g_vdec.set_fbm != NULL);
}

static FbmSlot *fbm_find_slot(DContext *dc, VideoPicture *pic)
{
    if (!dc || !pic) return NULL;
    for (int i = 0; i < dc->fbm_n; i++) {
        FbmSlot *fs = &dc->fbm[i];
        if (!fs->used) continue;
        if (fs->fd == pic->nBufFd ||
            (fs->map && (uint8_t *)pic->pData0 == fs->map))
            return fs;
    }
    return NULL;
}

static void fbm_release_sf_pic(DState *s, DSurface *sf)
{
    if (!sf || !sf->fbm_pic) return;
    int ci = sf->fbm_ctx_idx;
    VideoPicture *p = sf->fbm_pic;
    sf->fbm_pic = NULL;
    sf->fbm_ctx_idx = -1;
    if (ci >= 0 && ci < MAX_CONTEXTS && s->contexts[ci].used && s->contexts[ci].dec) {
        int vl = vpu_lock_acquire();
        g_vdec.ret_pic(s->contexts[ci].dec, p);
        vpu_lock_release(vl);
    }
}

static void fbm_clear(DContext *dc)
{
    for (int i = 0; i < dc->fbm_n; i++) {
        FbmSlot *fs = &dc->fbm[i];
        if (!fs->used) continue;
        if (fs->phy_ok && fs->phy && dc->fbm_mo && dc->fbm_mo->free_phy_by_fd)
            dc->fbm_mo->free_phy_by_fd(fs->fd, fs->phy);
        if (fs->map) munmap(fs->map, fs->size);
        if (fs->fd >= 0) close(fs->fd);
        memset(fs, 0, sizeof(*fs));
        fs->fd = -1;
    }
    dc->fbm_n = 0;
    dc->fbm_alloced = 0;
    if (dc->fbm_mo && dc->fbm_mo->close) dc->fbm_mo->close();
    dc->fbm_mo = NULL;
}

static int fbm_alloc_if_ready(DContext *dc)
{
    if (!dc->fbm_active || dc->fbm_alloced || !g_vdec.get_fbm || !g_vdec.set_fbm)
        return 0;
    FbmBufInfo *fi = g_vdec.get_fbm(dc->dec);
    if (!fi || fi->nBufNum <= 0 || fi->nBufWidth <= 0 || fi->nBufHeight <= 0)
        return 0;
    if (!dc->fbm_mo && g_vdec.memops) {
        dc->fbm_mo = g_vdec.memops();
        if (dc->fbm_mo && dc->fbm_mo->open) dc->fbm_mo->open();
    }
    if (!dc->fbm_mo || !dc->fbm_mo->get_phy_by_fd) {
        dc->fbm_active = 0;
        return -1;
    }
    uint32_t stride = (uint32_t)fi->nBufWidth;
    uint32_t uv = stride * (uint32_t)fi->nBufHeight;
    uint32_t total = uv + uv / 2;
    int count = fi->nBufNum < FBM_MAX ? fi->nBufNum : FBM_MAX;
    for (int k = 0; k < count; k++) {
        int fd = cedar_alloc_dmabuf(total);
        if (fd < 0) break;
        uint8_t *m = mmap(NULL, total, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        if (m == MAP_FAILED) { close(fd); break; }
        unsigned long phy = 0;
        if (dc->fbm_mo->get_phy_by_fd(fd, &phy) != 0 || !phy) {
            munmap(m, total); close(fd); break;
        }
        VideoPicture vp;
        memset(&vp, 0, sizeof(vp));
        vp.nID = k;
        vp.nWidth = fi->nBufWidth;
        vp.nHeight = fi->nBufHeight;
        vp.nLineStride = fi->nBufWidth;
        vp.ePixelFormat = fi->ePixelFormat;
        vp.nBufFd = fd;
        vp.pData0 = (char *)m;
        vp.pData1 = (char *)(m + uv);
        vp.phyYBufAddr = phy;
        vp.phyCBufAddr = phy + uv;
        VideoPicture *out = g_vdec.set_fbm(dc->dec, &vp, 0);
        if (!out) {
            if (dc->fbm_mo->free_phy_by_fd) dc->fbm_mo->free_phy_by_fd(fd, phy);
            munmap(m, total); close(fd); break;
        }
        dc->fbm[dc->fbm_n++] = (FbmSlot){
            .used = 1, .fd = fd, .map = m, .size = total,
            .stride = stride, .uv_offset = uv,
            .width = fi->nBufWidth, .height = fi->nBufHeight,
            .phy = phy, .phy_ok = 1, .vp = out
        };
    }
    dc->fbm_alloced = (dc->fbm_n > 0);
    return dc->fbm_alloced ? dc->fbm_n : -1;
}

static int bind_pic_zerocopy(DState *s, DContext *dc, DSurface *sf, VideoPicture *pic, FbmSlot *fs)
{
    if (!sf || !pic || !fs) return -1;
    int new_fd = dup(fs->fd);
    if (new_fd < 0) return -1;
    fbm_release_sf_pic(s, sf);
    if (sf->map) { munmap(sf->map, sf->size); sf->map = NULL; }
    if (sf->fd >= 0) close(sf->fd);
    sf->fd = new_fd;
    sf->map = NULL;
    sf->size = fs->size;
    sf->stride = fs->stride;
    sf->uv_offset = fs->uv_offset;
    sf->ready = 1;
    sf->token = 0;
    sf->fbm_pic = pic;
    sf->fbm_ctx_idx = dc->ctx_idx;
    dc->zc_hits++;
    dc->pics_out++;
    return 0;
}

/* -------------------------------------------------------------------------
 * Decoder lifecycle
 * ---------------------------------------------------------------------- */
static int dec_ensure_init(DContext *dc)
{
    if (dc->dec_inited) return 0;
    if (load_vdec() != 0) return -1;
    VideoStreamInfo si;
    VConfig vc;
    memset(&si, 0, sizeof(si));
    memset(&vc, 0, sizeof(vc));
    si.eCodecFormat = (dc->codec == CODEC_HEVC) ? VIDEO_CODEC_FORMAT_H265
                                                : VIDEO_CODEC_FORMAT_H264;
    si.nWidth = dc->width;
    si.nHeight = dc->height;
    si.nFrameRate = 60;
    si.bIsFramePackage = 0;
    vc.eOutputPixelFormat = PIXEL_FORMAT_NV12;
    vc.nFrameBufferNum = 24;
    vc.nDecodeSmoothFrameBufferNum = 8;
    vc.eCtlAfbcMode = DISABLE_AFBC_ALL_SIZE;
    vc.eCtlIptvMode = ENABLE_IPTV_JUST_SMALL_SIZE;
    dc->fbm_active = zerocopy_enabled();
    vc.bGpuBufValid = dc->fbm_active ? 1 : 0;
    vc.bSupportPallocBufBeforeDecode = dc->fbm_active ? 0 : 1;
    vc.memops = g_vdec.memops ? g_vdec.memops() : NULL;
    int vl = vpu_lock_acquire();
    dc->dec = g_vdec.create();
    int rc = dc->dec ? g_vdec.init(dc->dec, &si, &vc) : -1;
    if (rc != 0 && dc->dec) { g_vdec.destroy(dc->dec); dc->dec = NULL; }
    vpu_lock_release(vl);
    if (rc != 0) return -1;
    dc->dec_inited = 1;
    return 0;
}

static int dec_submit(DContext *dc, const uint8_t *data, size_t len, int64_t token)
{
    size_t off = 0;
    while (off < len) {
        char *buf = NULL, *ring = NULL;
        int bsz = 0, rsz = 0;
        int want = (int)(len - off);
        if (g_vdec.req_sb(dc->dec, want, &buf, &bsz, &ring, &rsz, 0) != 0 || !buf || bsz <= 0)
            return -1;
        int cap = bsz + (rsz > 0 ? rsz : 0);
        int n = want < cap ? want : cap;
        int w1 = n < bsz ? n : bsz;
        memcpy(buf, data + off, (size_t)w1);
        if (n > w1 && ring) memcpy(ring, data + off + w1, (size_t)(n - w1));
        VideoStreamDataInfo di;
        memset(&di, 0, sizeof(di));
        di.pData = buf;
        di.nLength = n;
        di.bIsFirstPart = 1;
        di.bIsLastPart = 1;
        di.bValid = 1;
        di.nPts = token;
        if (g_vdec.submit(dc->dec, &di, 0) != 0) return -1;
        off += (size_t)n;
    }
    return 0;
}

static void dec_pump(DState *s, DContext *dc, DSurface *cur_sf, int64_t want, int max_calls, int budget_ms)
{
    int idle = 0, last_data = -1;
    int direct_cur = (cur_sf && cur_sf->exported_early && !dc->has_reordering && ensure_sf_map(cur_sf) == 0);
    VideoPicture *latest = NULL;
    uint64_t deadline = cedar_now_ns() + (uint64_t)budget_ms * 1000000ull;
    int vl = vpu_lock_acquire();
    for (int i = 0; i < max_calls; i++) {
        if (cedar_now_ns() > deadline) break;
        int dr = g_vdec.decode(dc->dec, 0, 0, 0, 0);
        if (dc->fbm_active && !dc->fbm_alloced)
            fbm_alloc_if_ready(dc);
        VideoPicture *pic;
        int drained = 0;
        while ((pic = g_vdec.req_pic(dc->dec, 0)) != NULL) {
            drained++;
            if (direct_cur) {
                if (latest) g_vdec.ret_pic(dc->dec, latest);
                latest = pic;
            } else {
                DSurface *tsf = find_sf_by_tok(s, pic->nPts);
                if (!tsf && cur_sf && !cur_sf->exported_early && !dc->has_reordering && !cur_sf->ready)
                    tsf = cur_sf;
                FbmSlot *fs = dc->fbm_active ? fbm_find_slot(dc, pic) : NULL;
                if (tsf && !tsf->exported_early && fs && bind_pic_zerocopy(s, dc, tsf, pic, fs) == 0) {
                    /* True 0-copy: DMA-BUF FD bound directly to VA surface, no memcpy */
                    continue;
                }
                if (tsf && tsf->exported_early && ensure_sf_map(tsf) == 0) {
                    if (copy_pic_to_mem(pic, tsf->fd, tsf->map, tsf->width, tsf->height,
                                        tsf->size, tsf->stride, tsf->uv_offset) == 0) {
                        tsf->ready = 1;
                        tsf->token = 0;
                        dc->direct_copies++;
                        dc->pics_out++;
                    }
                    g_vdec.ret_pic(dc->dec, pic);
                } else {
                    store_pic_pool(dc, pic);
                    g_vdec.ret_pic(dc->dec, pic);
                }
            }
        }
        if (want && ((cur_sf && cur_sf->ready) || find_out(dc, want) >= 0)) break;
        int data = g_vdec.data_size ? g_vdec.data_size(dc->dec, 0) : -1;
        if (!drained && dr == VDECODE_RESULT_NO_BITSTREAM && data == last_data) {
            if (++idle >= 4) break;
        } else {
            idle = 0;
        }
        last_data = data;
    }
    if (latest) {
        if (copy_pic_to_mem(latest, cur_sf->fd, cur_sf->map, cur_sf->width, cur_sf->height,
                            cur_sf->size, cur_sf->stride, cur_sf->uv_offset) == 0) {
            cur_sf->ready = 1;
            dc->direct_copies++;
            dc->pics_out++;
        }
        g_vdec.ret_pic(dc->dec, latest);
    }
    vpu_lock_release(vl);
}

/* -------------------------------------------------------------------------
 * Encoder helpers (in-process, cross-process flock, free_phy_by_fd)
 * ---------------------------------------------------------------------- */
static void free_sf_phy(DState *s, DSurface *sf)
{
    if (!sf || !sf->phy_ok || !sf->phy || sf->fd < 0) return;
    for (int i = 0; i < MAX_CONTEXTS; i++) {
        if (s->contexts[i].used && s->contexts[i].enc_mo &&
            s->contexts[i].enc_mo->free_phy_by_fd) {
            s->contexts[i].enc_mo->free_phy_by_fd(sf->fd, sf->phy);
            break;
        }
    }
    sf->phy = 0;
    sf->phy_ok = 0;
}

static int venc_init_h264(VideoEncoder *enc, struct ScMemOpsS *mo,
                          int w, int h, int stride, int fps, int bitrate, int gop)
{
    int zero = 0;
    /* Level 5.1 covers >1080p resolutions including 1440p/2K and 4K. */
    int over_1080p = (w > 1920 || h > 1088);
    VencH264Param hp;
    memset(&hp, 0, sizeof(hp));
    hp.sProfileLevel.nProfile = VENC_H264ProfileHigh;
    hp.sProfileLevel.nLevel = over_1080p ? VENC_H264Level51 : VENC_H264Level41;
    hp.bEntropyCodingCABAC = 1;
    hp.sQPRange.nMinqp = 20;
    hp.sQPRange.nMaxqp = 50;
    hp.nFramerate = fps;
    hp.nSrcFramerate = fps;
    hp.nBitrate = bitrate;
    hp.nMaxKeyInterval = gop;
    hp.nCodingMode = VENC_FRAME_CODING;
    hp.sGopParam.bUseGopCtrlEn = 1;
    hp.sGopParam.eGopMode = AW_NORMALP;
    hp.sRcParam.eRcMode = AW_CBR;
    g_venc.set(enc, VENC_IndexParamH264Param, &hp);
    g_venc.set(enc, VENC_IndexParamIfilter, &zero);
    g_venc.set(enc, VENC_IndexParamRotation, &zero);
    g_venc.set(enc, VENC_IndexParamFastEnc, &zero);
    g_venc.set(enc, VENC_IndexParamSetPSkip, &zero);
    VencBaseConfig base;
    memset(&base, 0, sizeof(base));
    base.memops = mo;
    base.nInputWidth = w;
    base.nInputHeight = h;
    base.nStride = stride ? stride : w;
    base.nDstWidth = w;
    base.nDstHeight = h;
    base.eInputFormat = VENC_PIXEL_YUV420SP;
    base.bEncH264Nalu = 0;
    return g_venc.init(enc, &base);
}

static int enc_probe_4k(void)
{
    if (load_venc() != 0 || !g_vdec.memops) return 0;
    int vl = vpu_lock_acquire();
    int ok = 0;
    struct ScMemOpsS *mo = g_vdec.memops();
    if (mo && mo->open) mo->open();
    VideoEncoder *t = g_venc.create(VENC_CODEC_H264);
    if (t) {
        if (venc_init_h264(t, mo, 3840, 2160, 3840, 30, 8000000, 30) == 0) {
            ok = 1;
            g_venc.uninit(t);
        }
        g_venc.destroy(t);
    }
    if (mo && mo->close) mo->close();
    vpu_lock_release(vl);
    return ok;
}

static void probe_caps_once(void)
{
    if (g_caps_probed) return;
    cedar_dt_default_caps(&g_dec_max_w, &g_dec_max_h, NULL, NULL);
    if (enc_probe_4k()) {
        g_enc_max_w = 3840;
        g_enc_max_h = 2160;
    }
    g_caps_probed = 1;
    fprintf(stderr, "libcedarc-vaapi: detected caps dec_max=%dx%d enc_max=%dx%d\n",
            g_dec_max_w, g_dec_max_h, g_enc_max_w, g_enc_max_h);
}

static int max_pic_dim(const char *env, int def)
{
    const char *v = getenv(env);
    if (!v || !*v) return def;
    int n = atoi(v);
    return (n >= 16 && n <= 16384) ? n : def;
}

static void get_max_dims(int is_enc, int *out_w, int *out_h)
{
    probe_caps_once();
    int w = is_enc ? g_enc_max_w : g_dec_max_w;
    int h = is_enc ? g_enc_max_h : g_dec_max_h;
    w = max_pic_dim("CEDAR_VA_MAX_WIDTH", w);
    h = max_pic_dim("CEDAR_VA_MAX_HEIGHT", h);
    if (is_enc) {
        w = max_pic_dim("CEDAR_VA_ENC_MAX_WIDTH", w);
        h = max_pic_dim("CEDAR_VA_ENC_MAX_HEIGHT", h);
    } else {
        w = max_pic_dim("CEDAR_VA_DEC_MAX_WIDTH", w);
        h = max_pic_dim("CEDAR_VA_DEC_MAX_HEIGHT", h);
    }
    *out_w = w;
    *out_h = h;
}

static int enc_ensure_init(DContext *dc)
{
    if (dc->enc_inited) return 0;
    if (venc_init_h264(dc->enc, dc->enc_mo, dc->width, dc->height,
                       dc->enc_stride, dc->enc_fps, dc->enc_bitrate, dc->enc_gop) != 0)
        return -1;
    dc->enc_inited = 1;
    return 0;
}

static int enc_do_frame(DContext *dc, DSurface *sf, DBuffer *coded)
{
    if (!dc->enc || !sf || sf->fd < 0 || !coded || !coded->data) return -1;
    if (coded->size < sizeof(VACodedBufferSegment) + 64) return -1;
    if (sf->stride) dc->enc_stride = (int)sf->stride;
    int vl = vpu_lock_acquire();
    if (enc_ensure_init(dc) != 0) { vpu_lock_release(vl); return -1; }
    if (dc->pending_bitrate > 0) {
        int b = dc->pending_bitrate; dc->pending_bitrate = 0;
        g_venc.set(dc->enc, VENC_IndexParamBitrate, &b);
    }
    if (dc->pending_fps > 0) {
        int f = dc->pending_fps; dc->pending_fps = 0;
        g_venc.set(dc->enc, VENC_IndexParamFramerate, &f);
    }
    unsigned long phy = 0;
    if (sf->phy_ok && sf->phy) {
        phy = sf->phy;
    } else if (dc->enc_mo->get_phy_by_fd && dc->enc_mo->get_phy_by_fd(sf->fd, &phy) == 0 && phy) {
        sf->phy = phy;
        sf->phy_ok = 1;
    } else {
        vpu_lock_release(vl);
        return -1;
    }
    size_t c_off = sf->uv_offset ? sf->uv_offset : (size_t)sf->stride * (size_t)sf->height;
    VencInputBuffer in;
    memset(&in, 0, sizeof(in));
    in.pAddrPhyY = (unsigned char *)phy;
    in.pAddrPhyC = (unsigned char *)(phy + c_off);
    in.nWidth = sf->width;
    in.nHeight = sf->height;
    in.nPts = dc->enc_frames;
    if (dc->force_idr) {
        int one = 1;
        g_venc.set(dc->enc, VENC_IndexParamForceKeyFrame, &one);
    }
    if (g_venc.add_in(dc->enc, &in) != 0 || g_venc.encode(dc->enc) != VENC_RESULT_OK) {
        vpu_lock_release(vl);
        return -1;
    }
    if (g_venc.used_in) g_venc.used_in(dc->enc, &in);
    VencOutputBuffer ob;
    memset(&ob, 0, sizeof(ob));
    if (g_venc.get_bs(dc->enc, &ob) != 0) { vpu_lock_release(vl); return -1; }

    VACodedBufferSegment *seg = (VACodedBufferSegment *)coded->data;
    uint8_t *dst = (uint8_t *)coded->data + sizeof(*seg) + 8;
    uint32_t cap = coded->size - (uint32_t)(sizeof(*seg) + 8);
    uint32_t n = 0;
    if (!dc->enc_sps_sent || ob.nFlag == VENC_BUFFERFLAG_KEYFRAME) {
        VencHeaderData hdr;
        memset(&hdr, 0, sizeof(hdr));
        if (g_venc.get(dc->enc, VENC_IndexParamH264SPSPPS, &hdr) == 0 &&
            hdr.pBuffer && hdr.nLength && hdr.nLength < cap) {
            memcpy(dst, hdr.pBuffer, hdr.nLength);
            n += hdr.nLength;
            dc->enc_sps_sent = 1;
        }
    }
    if (ob.nSize0 && n + ob.nSize0 < cap) { memcpy(dst + n, ob.pData0, ob.nSize0); n += ob.nSize0; }
    if (ob.nSize1 && ob.pData1 && n + ob.nSize1 < cap) { memcpy(dst + n, ob.pData1, ob.nSize1); n += ob.nSize1; }
    if (g_venc.free_bs) g_venc.free_bs(dc->enc, &ob);
    vpu_lock_release(vl);

    memset(seg, 0, sizeof(*seg));
    seg->size = n;
    seg->buf = dst;
    dc->enc_frames++;
    return n > 0 ? 0 : -1;
}

/* -------------------------------------------------------------------------
 * VA-API entry points
 * ---------------------------------------------------------------------- */
static VAStatus stub(void) { return VA_STATUS_ERROR_UNIMPLEMENTED; }

static VAStatus d_query_profiles(VADriverContextP ctx, VAProfile *list, int *n)
{
    LOCK(); (void)ctx;
    static const VAProfile p[] = {
        VAProfileH264ConstrainedBaseline, VAProfileH264Main,
        VAProfileH264High, VAProfileHEVCMain,
    };
    int c = (int)(sizeof(p) / sizeof(p[0]));
    if (list) memcpy(list, p, sizeof(p));
    *n = c;
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_query_entrypoints(VADriverContextP ctx, VAProfile prof, VAEntrypoint *list, int *n)
{
    LOCK(); (void)ctx;
    if (prof != VAProfileH264ConstrainedBaseline && prof != VAProfileH264Main &&
        prof != VAProfileH264High && prof != VAProfileHEVCMain) {
        *n = 0; RET(VA_STATUS_SUCCESS);
    }
    int enc = (prof == VAProfileHEVCMain) ? enc_supports(VENC_CODEC_H265) : 1;
    if (list) { list[0] = VAEntrypointVLD; *n = 1; if (enc) { list[1] = VAEntrypointEncSlice; *n = 2; } }
    else *n = enc ? 2 : 1;
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_get_attributes(VADriverContextP ctx, VAProfile p, VAEntrypoint e, VAConfigAttrib *a, int num)
{
    LOCK(); (void)ctx; (void)p;
    int max_w = 1920, max_h = 1088;
    get_max_dims(e == VAEntrypointEncSlice, &max_w, &max_h);
    for (int i = 0; i < num; i++) {
        if (e == VAEntrypointEncSlice) {
            switch (a[i].type) {
            case VAConfigAttribRTFormat: a[i].value = VA_RT_FORMAT_YUV420; break;
            case VAConfigAttribRateControl: a[i].value = VA_RC_CBR | VA_RC_VBR; break;
            case VAConfigAttribEncPackedHeaders: a[i].value = VA_ATTRIB_NOT_SUPPORTED; break;
            case VAConfigAttribEncMaxRefFrames: a[i].value = 1; break;
            case VAConfigAttribMaxPictureWidth: a[i].value = (uint32_t)max_w; break;
            case VAConfigAttribMaxPictureHeight: a[i].value = (uint32_t)max_h; break;
            default: a[i].value = VA_ATTRIB_NOT_SUPPORTED; break;
            }
            continue;
        }
        switch (a[i].type) {
        case VAConfigAttribRTFormat: a[i].value = VA_RT_FORMAT_YUV420; break;
        case VAConfigAttribDecSliceMode: a[i].value = VA_DEC_SLICE_MODE_NORMAL; break;
        case VAConfigAttribMaxPictureWidth: a[i].value = (uint32_t)max_w; break;
        case VAConfigAttribMaxPictureHeight: a[i].value = (uint32_t)max_h; break;
        default: a[i].value = VA_ATTRIB_NOT_SUPPORTED; break;
        }
    }
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_create_config(VADriverContextP ctx, VAProfile prof, VAEntrypoint ep,
                                VAConfigAttrib *a, int num, VAConfigID *id)
{
    LOCK(); (void)a; (void)num;
    DState *s = st(ctx);
    int codec = (prof == VAProfileHEVCMain) ? CODEC_HEVC : CODEC_H264;
    for (int i = 0; i < MAX_CONFIGS; i++) {
        if (!s->configs[i].used) {
            s->configs[i] = (DConfig){ 1, prof, ep, codec, ep == VAEntrypointEncSlice };
            *id = (VAConfigID)(i + 1);
            RET(VA_STATUS_SUCCESS);
        }
    }
    RET(VA_STATUS_ERROR_MAX_NUM_EXCEEDED);
}

static VAStatus d_destroy_config(VADriverContextP ctx, VAConfigID id)
{
    LOCK(); DConfig *c = get_cfg(st(ctx), id);
    if (!c) RET(VA_STATUS_ERROR_INVALID_CONFIG);
    memset(c, 0, sizeof(*c));
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_query_config(VADriverContextP ctx, VAConfigID id, VAProfile *prof,
                               VAEntrypoint *ep, VAConfigAttrib *a, int *num)
{
    LOCK(); DConfig *c = get_cfg(st(ctx), id);
    if (!c) RET(VA_STATUS_ERROR_INVALID_CONFIG);
    if (prof) *prof = c->profile;
    if (ep) *ep = c->entrypoint;
    if (a) { a[0].type = VAConfigAttribRTFormat; a[0].value = VA_RT_FORMAT_YUV420; }
    if (num) *num = 1;
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_create_surfaces(VADriverContextP ctx, int w, int h, int fmt, int num, VASurfaceID *ids)
{
    LOCK(); DState *s = st(ctx);
    if (w <= 0 || h <= 0 || num <= 0) RET(VA_STATUS_ERROR_INVALID_PARAMETER);
    for (int n = 0; n < num; n++) {
        int slot = -1;
        for (int i = 0; i < MAX_SURFACES; i++) if (!s->surfaces[i].used) { slot = i; break; }
        if (slot < 0) RET(VA_STATUS_ERROR_MAX_NUM_EXCEEDED);
        DSurface *sf = &s->surfaces[slot];
        memset(sf, 0, sizeof(*sf));
        sf->used = 1; sf->width = w; sf->height = h; sf->format = fmt; sf->fd = -1; sf->fbm_ctx_idx = -1;
        /* Align stride to 64 bytes: CedarX libvencoder times out when nStride % 64 == 32. */
        sf->stride = (uint32_t)((w + 63) & ~63);
        uint32_t ah = (uint32_t)((h + 15) & ~15);
        sf->uv_offset = sf->stride * ah;
        sf->size = sf->uv_offset + sf->stride * ah / 2;
        ids[n] = (VASurfaceID)(slot + 1);
    }
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_create_surfaces2(VADriverContextP ctx, unsigned int fmt, unsigned int w, unsigned int h,
                                   VASurfaceID *ids, unsigned int num, VASurfaceAttrib *a, unsigned int na)
{
    (void)a; (void)na;
    return d_create_surfaces(ctx, (int)w, (int)h, (int)fmt, (int)num, ids);
}

static VAStatus d_destroy_surfaces(VADriverContextP ctx, VASurfaceID *ids, int num)
{
    LOCK(); DState *s = st(ctx);
    for (int n = 0; n < num; n++) {
        DSurface *sf = get_sf(s, ids[n]);
        if (!sf) continue;
        fbm_release_sf_pic(s, sf);
        free_sf_phy(s, sf);
        if (sf->map) { munmap(sf->map, sf->size); sf->map = NULL; }
        if (sf->fd >= 0) close(sf->fd);
        memset(sf, 0, sizeof(*sf)); sf->fd = -1; sf->fbm_ctx_idx = -1;
    }
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_create_context(VADriverContextP ctx, VAConfigID cid, int w, int h, int flag,
                                 VASurfaceID *t, int nt, VAContextID *out_id)
{
    LOCK(); (void)flag; (void)t; (void)nt;
    DState *s = st(ctx); DConfig *c = get_cfg(s, cid);
    if (!c) RET(VA_STATUS_ERROR_INVALID_CONFIG);
    for (int i = 0; i < MAX_CONTEXTS; i++) {
        if (!s->contexts[i].used) {
            DContext *dc = &s->contexts[i];
            memset(dc, 0, sizeof(*dc));
            for (int j = 0; j < MAX_OUT; j++) dc->out[j].fd = -1;
            dc->used = 1; dc->ctx_idx = i; dc->config = (int)cid; dc->codec = c->codec;
            dc->encode = c->encode; dc->profile = c->profile;
            dc->width = w; dc->height = h; dc->h264_pps_id = -1;
            if (c->encode) {
                if (load_venc() != 0 || !g_vdec.memops) RET(VA_STATUS_ERROR_OPERATION_FAILED);
                dc->enc_mo = g_vdec.memops();
                if (!dc->enc_mo) RET(VA_STATUS_ERROR_OPERATION_FAILED);
                if (dc->enc_mo->open) dc->enc_mo->open();
                int vl = vpu_lock_acquire();
                dc->enc = g_venc.create(c->codec == CODEC_HEVC ? VENC_CODEC_H265 : VENC_CODEC_H264);
                vpu_lock_release(vl);
                if (!dc->enc) {
                    if (dc->enc_mo->close) dc->enc_mo->close();
                    memset(dc, 0, sizeof(*dc));
                    RET(VA_STATUS_ERROR_OPERATION_FAILED);
                }
                dc->enc_fps = 30; dc->enc_bitrate = 4000000; dc->enc_gop = 30;
            }
            *out_id = (VAContextID)(i + 1);
            RET(VA_STATUS_SUCCESS);
        }
    }
    RET(VA_STATUS_ERROR_MAX_NUM_EXCEEDED);
}

static VAStatus d_destroy_context(VADriverContextP ctx, VAContextID id)
{
    LOCK(); DState *s = st(ctx); DContext *dc = get_ctx(s, id);
    if (!dc) RET(VA_STATUS_ERROR_INVALID_CONTEXT);
    if (dc->dec && dc->dec_inited) {
        for (int i = 0; i < MAX_SURFACES; i++) {
            if (s->surfaces[i].used && s->surfaces[i].fbm_pic &&
                s->surfaces[i].fbm_ctx_idx == dc->ctx_idx)
                fbm_release_sf_pic(s, &s->surfaces[i]);
        }
        int vl = vpu_lock_acquire();
        if (g_vdec.reset) g_vdec.reset(dc->dec);
        g_vdec.destroy(dc->dec);
        vpu_lock_release(vl);
        int fbm_used = dc->fbm_n;
        fbm_clear(dc);
        fprintf(stderr, "libcedarc-vaapi: dec %dx%d done: aus=%u pics=%u zc=%u direct=%u pool=%u fbm=%d\n",
                dc->width, dc->height, dc->aus_in, dc->pics_out, dc->zc_hits,
                dc->direct_copies, dc->pool_copies, fbm_used);
    }
    if (dc->enc) {
        int vl = vpu_lock_acquire();
        if (dc->enc_inited) g_venc.uninit(dc->enc);
        g_venc.destroy(dc->enc);
        vpu_lock_release(vl);
        for (int i = 0; i < MAX_SURFACES; i++) if (s->surfaces[i].used) free_sf_phy(s, &s->surfaces[i]);
        if (dc->enc_mo && dc->enc_mo->close) dc->enc_mo->close();
        fprintf(stderr, "libcedarc-vaapi: enc %dx%d done: frames=%d\n", dc->width, dc->height, dc->enc_frames);
    }
    out_clear(dc);
    pool_clear(dc);
    free(dc->au);
    memset(dc, 0, sizeof(*dc));
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_create_buffer(VADriverContextP ctx, VAContextID cid, VABufferType type,
                                unsigned int size, unsigned int num, void *data, VABufferID *bid)
{
    LOCK(); (void)cid; DState *s = st(ctx);
    if (!size) RET(VA_STATUS_ERROR_INVALID_PARAMETER);
    for (int i = 0; i < MAX_BUFFERS; i++) {
        if (!s->buffers[i].used) {
            void *p = malloc(size);
            if (!p) RET(VA_STATUS_ERROR_ALLOCATION_FAILED);
            if (data) memcpy(p, data, size); else memset(p, 0, size);
            s->buffers[i] = (DBuffer){ 1, type, size, num, p, 0 };
            *bid = (VABufferID)(i + 1);
            RET(VA_STATUS_SUCCESS);
        }
    }
    RET(VA_STATUS_ERROR_MAX_NUM_EXCEEDED);
}

static VAStatus d_buffer_set_num(VADriverContextP ctx, VABufferID id, unsigned int num)
{
    LOCK(); DState *s = st(ctx);
    if (id < 1 || id > MAX_BUFFERS || !s->buffers[id - 1].used) RET(VA_STATUS_ERROR_INVALID_BUFFER);
    s->buffers[id - 1].num = num;
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_map_buffer(VADriverContextP ctx, VABufferID id, void **p)
{
    LOCK(); DState *s = st(ctx);
    if (id < 1 || id > MAX_BUFFERS || !s->buffers[id - 1].used) RET(VA_STATUS_ERROR_INVALID_BUFFER);
    *p = s->buffers[id - 1].data;
    RET(VA_STATUS_SUCCESS);
}
static VAStatus d_map_buffer2(VADriverContextP ctx, VABufferID id, void **p, uint32_t f) { (void)f; return d_map_buffer(ctx, id, p); }
static VAStatus d_unmap_buffer(VADriverContextP ctx, VABufferID id) { (void)ctx; (void)id; return VA_STATUS_SUCCESS; }

static VAStatus d_destroy_buffer(VADriverContextP ctx, VABufferID id)
{
    LOCK(); DState *s = st(ctx);
    if (id < 1 || id > MAX_BUFFERS || !s->buffers[id - 1].used) RET(VA_STATUS_ERROR_INVALID_BUFFER);
    free(s->buffers[id - 1].data);
    memset(&s->buffers[id - 1], 0, sizeof(s->buffers[id - 1]));
    RET(VA_STATUS_SUCCESS);
}

static int append_au(DContext *dc, const void *data, size_t len, int add_sc)
{
    size_t need = dc->au_len + len + (add_sc ? 4 : 0);
    if (need > MAX_AU) return -1;
    if (need > dc->au_cap) {
        size_t cap = dc->au_cap ? dc->au_cap : 65536;
        while (cap < need) cap *= 2;
        uint8_t *p = realloc(dc->au, cap);
        if (!p) return -1;
        dc->au = p; dc->au_cap = cap;
    }
    if (add_sc) { dc->au[dc->au_len++] = 0; dc->au[dc->au_len++] = 0; dc->au[dc->au_len++] = 0; dc->au[dc->au_len++] = 1; }
    memcpy(dc->au + dc->au_len, data, len);
    dc->au_len += len;
    return 0;
}

static int is_sc(const uint8_t *p, size_t n)
{
    return n >= 3 && p[0] == 0 && p[1] == 0 && (p[2] == 1 || (n >= 4 && p[2] == 0 && p[3] == 1));
}

static VAStatus d_begin_picture(VADriverContextP ctx, VAContextID cid, VASurfaceID target)
{
    LOCK(); DState *s = st(ctx); DContext *dc = get_ctx(s, cid); DSurface *sf = get_sf(s, target);
    if (!dc || !sf) RET(VA_STATUS_ERROR_INVALID_CONTEXT);
    dc->cur_surface = (int)target;
    if (dc->encode) { dc->coded_buf = 0; dc->force_idr = 0; RET(VA_STATUS_SUCCESS); }
    dc->au_len = 0;
    dc->cur_token = ++s->next_token + 1000;
    dc->have_h264_sp = 0; dc->have_hevc_sp = 0;
    fbm_release_sf_pic(s, sf);
    if (!sf->exported_early && sf->fd >= 0) {
        if (sf->map) { munmap(sf->map, sf->size); sf->map = NULL; }
        close(sf->fd); sf->fd = -1;
    }
    sf->ready = 0;
    sf->token = dc->cur_token;
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_render_picture(VADriverContextP ctx, VAContextID cid, VABufferID *bufs, int num)
{
    LOCK(); DState *s = st(ctx); DContext *dc = get_ctx(s, cid);
    if (!dc) RET(VA_STATUS_ERROR_INVALID_CONTEXT);
    if (dc->encode) {
        for (int i = 0; i < num; i++) {
            VABufferID bid = bufs[i];
            if (bid < 1 || bid > MAX_BUFFERS || !s->buffers[bid - 1].used) continue;
            DBuffer *b = &s->buffers[bid - 1];
            if (b->type == VAEncSequenceParameterBufferType) {
                VAEncSequenceParameterBufferH264 *seq = b->data;
                if (seq->bits_per_second) {
                    if (dc->enc_inited && (int)seq->bits_per_second != dc->enc_bitrate) dc->pending_bitrate = (int)seq->bits_per_second;
                    dc->enc_bitrate = (int)seq->bits_per_second;
                }
                if (seq->time_scale && seq->num_units_in_tick) {
                    int fps = (int)(seq->time_scale / (2 * seq->num_units_in_tick));
                    if (fps > 0) {
                        if (dc->enc_inited && fps != dc->enc_fps) dc->pending_fps = fps;
                        dc->enc_fps = fps;
                    }
                }
                if (seq->intra_period) dc->enc_gop = (int)seq->intra_period;
                dc->force_idr = 1;
            } else if (b->type == VAEncPictureParameterBufferType) {
                VAEncPictureParameterBufferH264 *pic = b->data;
                dc->coded_buf = pic->coded_buf;
                if (pic->pic_fields.bits.idr_pic_flag) dc->force_idr = 1;
            } else if (b->type == VAEncMiscParameterBufferType) {
                VAEncMiscParameterBuffer *m = b->data;
                if (m->type == VAEncMiscParameterTypeRateControl) {
                    VAEncMiscParameterRateControl *rc = (VAEncMiscParameterRateControl *)m->data;
                    if (rc->bits_per_second) {
                        if (dc->enc_inited && (int)rc->bits_per_second != dc->enc_bitrate) dc->pending_bitrate = (int)rc->bits_per_second;
                        dc->enc_bitrate = (int)rc->bits_per_second;
                    }
                } else if (m->type == VAEncMiscParameterTypeFrameRate) {
                    VAEncMiscParameterFrameRate *fr = (VAEncMiscParameterFrameRate *)m->data;
                    int fn = (int)(fr->framerate & 0xffff), fd = (int)(fr->framerate >> 16);
                    int fps = (fd > 0 && fn > 0) ? (fn / fd) : 0;
                    if (fps > 0 && fps <= 240) {
                        if (dc->enc_inited && fps != dc->enc_fps) dc->pending_fps = fps;
                        dc->enc_fps = fps;
                    }
                }
            }
        }
        RET(VA_STATUS_SUCCESS);
    }

    for (int i = 0; i < num; i++) {
        VABufferID bid = bufs[i];
        if (bid < 1 || bid > MAX_BUFFERS || !s->buffers[bid - 1].used) continue;
        DBuffer *b = &s->buffers[bid - 1];
        if (b->type == VAPictureParameterBufferType && dc->codec == CODEC_H264 && b->size >= sizeof(VAPictureParameterBufferH264)) {
            memcpy(&dc->h264_pp, b->data, sizeof(VAPictureParameterBufferH264)); dc->have_h264_pp = 1;
        } else if (b->type == VAIQMatrixBufferType && dc->codec == CODEC_H264 && b->size >= sizeof(VAIQMatrixBufferH264)) {
            memcpy(&dc->h264_iq, b->data, sizeof(VAIQMatrixBufferH264)); dc->have_h264_iq = 1;
        } else if (b->type == VASliceParameterBufferType && dc->codec == CODEC_H264 && b->size >= sizeof(VASliceParameterBufferH264)) {
            memcpy(&dc->h264_sp, b->data, sizeof(VASliceParameterBufferH264)); dc->have_h264_sp = 1;
        } else if (b->type == VAPictureParameterBufferType && dc->codec == CODEC_HEVC && b->size >= sizeof(VAPictureParameterBufferHEVC)) {
            memcpy(&dc->hevc_pp, b->data, sizeof(VAPictureParameterBufferHEVC)); dc->have_hevc_pp = 1;
        } else if (b->type == VAIQMatrixBufferType && dc->codec == CODEC_HEVC && b->size >= sizeof(VAIQMatrixBufferHEVC)) {
            memcpy(&dc->hevc_iq, b->data, sizeof(VAIQMatrixBufferHEVC)); dc->have_hevc_iq = 1;
        } else if (b->type == VASliceParameterBufferType && dc->codec == CODEC_HEVC && b->size >= sizeof(VASliceParameterBufferHEVC)) {
            memcpy(&dc->hevc_sp, b->data, sizeof(VASliceParameterBufferHEVC)); dc->have_hevc_sp = 1;
        } else if (b->type == VASliceDataBufferType && b->size > 0) {
            const uint8_t *nal = b->data; size_t nl = b->size;
            if (nl >= 4 && nal[0]==0 && nal[1]==0 && nal[2]==0 && nal[3]==1) { nal += 4; nl -= 4; }
            else if (nl >= 3 && nal[0]==0 && nal[1]==0 && nal[2]==1) { nal += 3; nl -= 3; }
            if (dc->codec == CODEC_HEVC && dc->have_hevc_pp && nl >= 3) {
                if (dc->au_len == 0) {
                    int nt = (nal[0] >> 1) & 0x3F, irap = (nt >= 16 && nt <= 21);
                    int poc = dc->hevc_pp.CurrPic.pic_order_cnt;
                    if (irap || !dc->have_last_poc) { dc->have_last_poc = 1; dc->last_poc = poc; }
                    else if (poc < dc->last_poc && (dc->last_poc - poc) <= 64) dc->has_reordering = 1;
                    else dc->last_poc = poc;
                    int pps_id = hevc_peek_pps_id(nal, nl); if (pps_id < 0) pps_id = 0;
                    uint8_t hdr[8192];
                    if (!dc->hevc_sps_sent || irap) {
                        int m10 = dc->hevc_pp.bit_depth_luma_minus8 > 0;
                        int vn = hevc_write_vps(hdr, sizeof(hdr), &dc->hevc_pp, m10);
                        if (vn > 0) append_au(dc, hdr, (size_t)vn, 0);
                        int sn = hevc_write_sps(hdr, sizeof(hdr), &dc->hevc_pp, m10);
                        if (sn > 0) append_au(dc, hdr, (size_t)sn, 0);
                        dc->hevc_pps_last_len = 0; dc->hevc_sps_sent = 1;
                    }
                    int pn = hevc_write_pps(hdr, sizeof(hdr), &dc->hevc_pp, pps_id,
                                            (dc->have_hevc_iq && hevc_iq_usable(&dc->hevc_iq)) ? &dc->hevc_iq : NULL);
                    if (pn > 0 && (pn != dc->hevc_pps_last_len || memcmp(hdr, dc->hevc_pps_last, (size_t)pn) != 0)) {
                        append_au(dc, hdr, (size_t)pn, 0);
                        memcpy(dc->hevc_pps_last, hdr, (size_t)pn); dc->hevc_pps_last_len = pn;
                    }
                }
                if ((dc->hevc_pp.num_short_term_ref_pic_sets > 0 || dc->hevc_pp.num_long_term_ref_pic_sps > 0) && dc->have_hevc_sp) {
                    size_t rc_cap = (size_t)dc->hevc_sp.slice_data_byte_offset * 2 + 1024;
                    uint8_t *rew = malloc(rc_cap);
                    if (rew) {
                        size_t ds = 0;
                        int rn = hevc_rewrite_slice_rps(nal, nl, &dc->hevc_pp, dc->hevc_sp.RefPicList,
                                                        dc->hevc_sp.slice_data_byte_offset, rew, rc_cap, &ds);
                        if (rn > 0) {
                            append_au(dc, rew, (size_t)rn, 1);
                            append_au(dc, nal + ds, nl - ds, 0);
                            free(rew); continue;
                        }
                        free(rew);
                    }
                }
            } else if (dc->codec == CODEC_H264 && dc->have_h264_pp && dc->au_len == 0 && nl > 0) {
                int idr = ((nal[0] & 0x1F) == 5);
                int poc = dc->h264_pp.CurrPic.TopFieldOrderCnt;
                if (idr || !dc->have_last_poc) { dc->have_last_poc = 1; dc->last_poc = poc; }
                else if (poc < dc->last_poc && (dc->last_poc - poc) <= 64) dc->has_reordering = 1;
                else dc->last_poc = poc;
                int pps_id = cedar_h264_peek_pps_id(nal, nl); if (pps_id < 0) pps_id = 0;
                int l0 = dc->h264_l0_minus1, l1 = dc->h264_l1_minus1, st5 = -1;
                if (cedar_h264_peek_ref_override(nal, nl, &dc->h264_pp, &st5) == 0 && dc->have_h264_sp) {
                    l0 = dc->h264_sp.num_ref_idx_l0_active_minus1;
                    if (st5 == 1) l1 = dc->h264_sp.num_ref_idx_l1_active_minus1;
                }
                if (!dc->h264_ps_sent || idr || pps_id != dc->h264_pps_id || l0 != dc->h264_l0_minus1 || l1 != dc->h264_l1_minus1) {
                    int pidc = dc->profile == VAProfileH264ConstrainedBaseline ? 66 :
                               dc->profile == VAProfileH264Main ? 77 : 100;
                    uint8_t sps[512], pps[1024];
                    int sn = cedar_h264_write_sps(sps, sizeof(sps), &dc->h264_pp, pidc);
                    int pn = cedar_h264_write_pps(pps, sizeof(pps), &dc->h264_pp, pps_id,
                                                  dc->have_h264_iq ? &dc->h264_iq : NULL,
                                                  6 * dc->h264_pp.bit_depth_luma_minus8, l0, l1);
                    if (sn > 0) append_au(dc, sps, (size_t)sn, 0);
                    if (pn > 0) append_au(dc, pps, (size_t)pn, 0);
                    dc->h264_ps_sent = 1; dc->h264_pps_id = pps_id;
                    dc->h264_l0_minus1 = l0; dc->h264_l1_minus1 = l1;
                }
            }
            if (append_au(dc, b->data, b->size, !is_sc(b->data, b->size)) < 0)
                RET(VA_STATUS_ERROR_ALLOCATION_FAILED);
        }
    }
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_end_picture(VADriverContextP ctx, VAContextID cid)
{
    LOCK(); DState *s = st(ctx); DContext *dc = get_ctx(s, cid);
    if (!dc) RET(VA_STATUS_ERROR_INVALID_CONTEXT);
    DSurface *sf = get_sf(s, (VASurfaceID)dc->cur_surface);
    if (!sf) RET(VA_STATUS_ERROR_INVALID_SURFACE);
    if (dc->encode) {
        if (dc->coded_buf < 1 || dc->coded_buf > MAX_BUFFERS || !s->buffers[dc->coded_buf - 1].used)
            RET(VA_STATUS_ERROR_INVALID_BUFFER);
        if (enc_do_frame(dc, sf, &s->buffers[dc->coded_buf - 1]) != 0)
            RET(VA_STATUS_ERROR_ENCODING_ERROR);
        RET(VA_STATUS_SUCCESS);
    }
    if (!dc->au_len) RET(VA_STATUS_ERROR_INVALID_PARAMETER);
    if (dec_ensure_init(dc) != 0) RET(VA_STATUS_ERROR_OPERATION_FAILED);
    static const uint8_t sc[4] = { 0, 0, 0, 1 };
    if (dec_submit(dc, dc->au, dc->au_len, dc->cur_token) != 0 ||
        dec_submit(dc, sc, 4, dc->cur_token) != 0)
        RET(VA_STATUS_ERROR_DECODING_ERROR);
    dc->aus_in++;
    dec_pump(s, dc, sf, sf->exported_early ? 0 : dc->cur_token, 64, PUMP_BUDGET_DECODE_MS);
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_sync_surface(VADriverContextP ctx, VASurfaceID id)
{
    LOCK(); DState *s = st(ctx); DSurface *sf = get_sf(s, id);
    if (!sf) RET(VA_STATUS_ERROR_INVALID_SURFACE);
    if (sf->ready || !sf->token) RET(VA_STATUS_SUCCESS);
    DContext *dc = NULL;
    for (int i = 0; i < MAX_CONTEXTS; i++)
        if (s->contexts[i].used && !s->contexts[i].encode && s->contexts[i].dec_inited) { dc = &s->contexts[i]; break; }
    if (!dc) RET(VA_STATUS_SUCCESS);
    int64_t deadline = cedar_now_ms() + SYNC_TIMEOUT_MS;
    int idx;
    while ((idx = find_out(dc, sf->token)) < 0) {
        if (sf->ready) RET(VA_STATUS_SUCCESS);
        dec_pump(s, dc, NULL, sf->token, 8, PUMP_BUDGET_SYNC_MS);
        if (sf->ready) RET(VA_STATUS_SUCCESS);
        if ((idx = find_out(dc, sf->token)) >= 0) break;
        if (cedar_now_ms() > deadline) RET(VA_STATUS_ERROR_TIMEDOUT);
        UNLOCK(); usleep(2000); LOCK();
        if (!sf->used) RET(VA_STATUS_ERROR_INVALID_SURFACE);
    }
    OutFrame *of = &dc->out[idx];
    if (sf->exported_early && ensure_sf_map(sf) == 0) {
        cedar_dmabuf_sync(of->fd, DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ);
        memcpy(sf->map, of->map, of->size < sf->size ? of->size : sf->size);
        cedar_dmabuf_sync(of->fd, DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ);
        pool_put(dc, of->fd, of->map, of->size);
    } else {
        if (sf->map) { munmap(sf->map, sf->size); sf->map = NULL; }
        if (sf->fd >= 0) close(sf->fd);
        sf->fd = of->fd; sf->map = of->map; sf->size = of->size;
        sf->stride = of->stride; sf->uv_offset = of->uv_offset;
    }
    of->fd = -1; of->map = NULL;
    sf->ready = 1; sf->token = 0;
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_query_status(VADriverContextP ctx, VASurfaceID id, VASurfaceStatus *st_out)
{
    LOCK(); DSurface *sf = get_sf(st(ctx), id);
    if (!sf || !st_out) RET(VA_STATUS_ERROR_INVALID_SURFACE);
    *st_out = (sf->ready || !sf->token) ? VASurfaceReady : VASurfaceRendering;
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_export(VADriverContextP ctx, VASurfaceID id, uint32_t mt, uint32_t flags, void *desc)
{
    LOCK(); (void)mt; DSurface *sf = get_sf(st(ctx), id);
    if (!sf || !desc) RET(VA_STATUS_ERROR_INVALID_SURFACE);
    if (!sf->ready && sf->token) {
        VAStatus r = d_sync_surface(ctx, id);
        if (r != VA_STATUS_SUCCESS) RET(r);
    }
    if (sf->fd < 0) {
        sf->fd = cedar_alloc_dmabuf(sf->size);
        if (sf->fd < 0) RET(VA_STATUS_ERROR_ALLOCATION_FAILED);
        if (!sf->token) sf->exported_early = 1;
    }
    int fd = dup(sf->fd);
    if (fd < 0) RET(VA_STATUS_ERROR_OPERATION_FAILED);
    VADRMPRIMESurfaceDescriptor *d = desc;
    memset(d, 0, sizeof(*d));
    d->fourcc = VA_FOURCC_NV12; d->width = (uint32_t)sf->width; d->height = (uint32_t)sf->height;
    d->num_objects = 1; d->objects[0].fd = fd; d->objects[0].size = sf->size;
    if (flags & 0x0004u) {
        d->num_layers = 2;
        d->layers[0].drm_format = 0x20203852; d->layers[0].num_planes = 1;
        d->layers[0].pitch[0] = sf->stride;
        d->layers[1].drm_format = 0x38385247; d->layers[1].num_planes = 1;
        d->layers[1].offset[0] = sf->uv_offset; d->layers[1].pitch[0] = sf->stride;
    } else {
        d->num_layers = 1;
        d->layers[0].drm_format = 0x3231564e; d->layers[0].num_planes = 2;
        d->layers[0].offset[1] = sf->uv_offset;
        d->layers[0].pitch[0] = sf->stride; d->layers[0].pitch[1] = sf->stride;
    }
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_query_surface_attributes(VADriverContextP ctx, VAConfigID cid, VASurfaceAttrib *a, unsigned int *num)
{
    LOCK();
    DState *s = st(ctx);
    DConfig *c = get_cfg(s, cid);
    int max_w = 1920, max_h = 1088;
    get_max_dims(c ? c->encode : 0, &max_w, &max_h);
    if (!a || *num < 7) { *num = 7; RET(a ? VA_STATUS_ERROR_MAX_NUM_EXCEEDED : VA_STATUS_SUCCESS); }
    memset(a, 0, 7 * sizeof(*a));
    a[0] = (VASurfaceAttrib){ VASurfaceAttribPixelFormat, VA_SURFACE_ATTRIB_GETTABLE | VA_SURFACE_ATTRIB_SETTABLE, { VAGenericValueTypeInteger, { .i = VA_FOURCC_NV12 } } };
    a[1] = (VASurfaceAttrib){ VASurfaceAttribMemoryType, VA_SURFACE_ATTRIB_GETTABLE | VA_SURFACE_ATTRIB_SETTABLE, { VAGenericValueTypeInteger, { .i = VA_SURFACE_ATTRIB_MEM_TYPE_VA | VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME | VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2 } } };
    a[2] = (VASurfaceAttrib){ VASurfaceAttribUsageHint, VA_SURFACE_ATTRIB_GETTABLE | VA_SURFACE_ATTRIB_SETTABLE, { VAGenericValueTypeInteger, { .i = VA_SURFACE_ATTRIB_USAGE_HINT_DECODER | VA_SURFACE_ATTRIB_USAGE_HINT_EXPORT } } };
    a[3] = (VASurfaceAttrib){ VASurfaceAttribMinWidth, VA_SURFACE_ATTRIB_GETTABLE, { VAGenericValueTypeInteger, { .i = 16 } } };
    a[4] = (VASurfaceAttrib){ VASurfaceAttribMinHeight, VA_SURFACE_ATTRIB_GETTABLE, { VAGenericValueTypeInteger, { .i = 16 } } };
    a[5] = (VASurfaceAttrib){ VASurfaceAttribMaxWidth, VA_SURFACE_ATTRIB_GETTABLE, { VAGenericValueTypeInteger, { .i = max_w } } };
    a[6] = (VASurfaceAttrib){ VASurfaceAttribMaxHeight, VA_SURFACE_ATTRIB_GETTABLE, { VAGenericValueTypeInteger, { .i = max_h } } };
    *num = 7;
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_query_image_formats(VADriverContextP ctx, VAImageFormat *l, int *n)
{
    LOCK(); (void)ctx;
    if (l) { memset(l, 0, sizeof(*l)); l->fourcc = VA_FOURCC_NV12; l->byte_order = VA_LSB_FIRST; l->bits_per_pixel = 12; }
    *n = 1; RET(VA_STATUS_SUCCESS);
}
static VAStatus d_query_subpic_formats(VADriverContextP ctx, VAImageFormat *l, unsigned int *f, unsigned int *n)
{
    (void)ctx; (void)l; if (f) *f = 0; if (n) *n = 0; return VA_STATUS_SUCCESS;
}

static VAStatus d_create_image(VADriverContextP ctx, VAImageFormat *fmt, int w, int h, VAImage *img)
{
    LOCK(); DState *s = st(ctx);
    int stride = (w + 63) & ~63, ah = (h + 15) & ~15;
    uint32_t sz = (uint32_t)stride * (uint32_t)ah * 3 / 2;
    int slot = -1;
    for (int i = 0; i < MAX_BUFFERS; i++) if (!s->buffers[i].used) { slot = i; break; }
    if (slot < 0) RET(VA_STATUS_ERROR_MAX_NUM_EXCEEDED);
    void *p = malloc(sz); if (!p) RET(VA_STATUS_ERROR_ALLOCATION_FAILED);
    s->buffers[slot] = (DBuffer){ 1, VAImageBufferType, sz, 1, p, 2 };
    memset(img, 0, sizeof(*img));
    img->image_id = img->buf = (VABufferID)(slot + 1);
    img->format = *fmt; img->width = w; img->height = h; img->data_size = sz;
    img->num_planes = 2; img->pitches[0] = img->pitches[1] = stride;
    img->offsets[1] = (uint32_t)stride * (uint32_t)ah;
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_derive_image(VADriverContextP ctx, VASurfaceID id, VAImage *img)
{
    LOCK(); DState *s = st(ctx); DSurface *sf = get_sf(s, id);
    if (!sf || !img) RET(VA_STATUS_ERROR_INVALID_SURFACE);
    if (!sf->ready && sf->token) { VAStatus r = d_sync_surface(ctx, id); if (r != VA_STATUS_SUCCESS) RET(r); }
    if (sf->fd < 0) { sf->fd = cedar_alloc_dmabuf(sf->size); if (sf->fd < 0) RET(VA_STATUS_ERROR_ALLOCATION_FAILED); }
    if (ensure_sf_map(sf) != 0) RET(VA_STATUS_ERROR_OPERATION_FAILED);
    int slot = -1;
    for (int i = 0; i < MAX_BUFFERS; i++) if (!s->buffers[i].used) { slot = i; break; }
    if (slot < 0) RET(VA_STATUS_ERROR_MAX_NUM_EXCEEDED);
    s->buffers[slot] = (DBuffer){ 1, VAImageBufferType, sf->size, 1, sf->map, 1 };
    memset(img, 0, sizeof(*img));
    img->image_id = img->buf = (VABufferID)(slot + 1);
    img->format.fourcc = VA_FOURCC_NV12; img->format.byte_order = VA_LSB_FIRST; img->format.bits_per_pixel = 12;
    img->width = sf->width; img->height = sf->height; img->data_size = sf->size;
    img->num_planes = 2; img->pitches[0] = img->pitches[1] = sf->stride; img->offsets[1] = sf->uv_offset;
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_destroy_image(VADriverContextP ctx, VAImageID id)
{
    LOCK(); DState *s = st(ctx);
    if (id < 1 || id > MAX_BUFFERS || !s->buffers[id - 1].used) RET(VA_STATUS_ERROR_INVALID_IMAGE);
    if (s->buffers[id - 1].is_image != 1) free(s->buffers[id - 1].data);
    memset(&s->buffers[id - 1], 0, sizeof(s->buffers[id - 1]));
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_get_image(VADriverContextP ctx, VASurfaceID sid, int x, int y,
                            unsigned int w, unsigned int h, VAImageID iid)
{
    LOCK(); (void)x; (void)y; DState *s = st(ctx); DSurface *sf = get_sf(s, sid);
    if (!sf || iid < 1 || iid > MAX_BUFFERS || !s->buffers[iid - 1].used) RET(VA_STATUS_ERROR_INVALID_IMAGE);
    if (!sf->ready && sf->token) { VAStatus r = d_sync_surface(ctx, sid); if (r != VA_STATUS_SUCCESS) RET(r); }
    if (ensure_sf_map(sf) != 0) RET(VA_STATUS_ERROR_OPERATION_FAILED);
    uint8_t *dst = s->buffers[iid - 1].data;
    for (unsigned r = 0; r < h && r < (unsigned)sf->height; r++)
        memcpy(dst + (size_t)r * sf->stride, sf->map + (size_t)r * sf->stride, w);
    for (unsigned r = 0; r < h / 2 && r < (unsigned)sf->height / 2; r++)
        memcpy(dst + sf->uv_offset + (size_t)r * sf->stride, sf->map + sf->uv_offset + (size_t)r * sf->stride, w);
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_put_image(VADriverContextP ctx, VASurfaceID sid, VAImageID iid,
                            int sx, int sy, unsigned int sw, unsigned int sh,
                            int dx, int dy, unsigned int dw, unsigned int dh)
{
    LOCK(); (void)sx; (void)sy; (void)sw; (void)sh; (void)dx; (void)dy; (void)dw; (void)dh;
    DState *s = st(ctx); DSurface *sf = get_sf(s, sid);
    if (!sf || iid < 1 || iid > MAX_BUFFERS || !s->buffers[iid - 1].used) RET(VA_STATUS_ERROR_INVALID_IMAGE);
    if (sf->fd < 0) { sf->fd = cedar_alloc_dmabuf(sf->size); if (sf->fd < 0) RET(VA_STATUS_ERROR_ALLOCATION_FAILED); }
    if (ensure_sf_map(sf) != 0) RET(VA_STATUS_ERROR_OPERATION_FAILED);
    cedar_dmabuf_sync(sf->fd, DMA_BUF_SYNC_START | DMA_BUF_SYNC_WRITE);
    DBuffer *img = &s->buffers[iid - 1];
    memcpy(sf->map, img->data, img->size < sf->size ? img->size : sf->size);
    cedar_dmabuf_sync(sf->fd, DMA_BUF_SYNC_END | DMA_BUF_SYNC_WRITE);
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_buffer_info(VADriverContextP ctx, VABufferID id, VABufferType *t, unsigned int *sz, unsigned int *n)
{
    LOCK(); DState *s = st(ctx);
    if (id < 1 || id > MAX_BUFFERS || !s->buffers[id - 1].used) RET(VA_STATUS_ERROR_INVALID_BUFFER);
    if (t) *t = s->buffers[id - 1].type;
    if (sz) *sz = s->buffers[id - 1].size;
    if (n) *n = s->buffers[id - 1].num;
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_terminate(VADriverContextP ctx)
{
    LOCK(); DState *s = st(ctx);
    if (s) {
        for (int i = 0; i < MAX_CONTEXTS; i++) if (s->contexts[i].used) d_destroy_context(ctx, (VAContextID)(i + 1));
        for (int i = 0; i < MAX_SURFACES; i++) {
            if (!s->surfaces[i].used) continue;
            if (s->surfaces[i].map) munmap(s->surfaces[i].map, s->surfaces[i].size);
            if (s->surfaces[i].fd >= 0) close(s->surfaces[i].fd);
        }
        for (int i = 0; i < MAX_BUFFERS; i++)
            if (s->buffers[i].used && s->buffers[i].is_image != 1) free(s->buffers[i].data);
        free(s);
        ctx->pDriverData = NULL;
    }
    RET(VA_STATUS_SUCCESS);
}

static struct VADriverVTable vtable = {
    .vaTerminate = d_terminate,
    .vaQueryConfigProfiles = d_query_profiles,
    .vaQueryConfigEntrypoints = d_query_entrypoints,
    .vaGetConfigAttributes = d_get_attributes,
    .vaCreateConfig = d_create_config,
    .vaDestroyConfig = d_destroy_config,
    .vaQueryConfigAttributes = d_query_config,
    .vaCreateSurfaces = d_create_surfaces,
    .vaCreateSurfaces2 = d_create_surfaces2,
    .vaDestroySurfaces = d_destroy_surfaces,
    .vaCreateContext = d_create_context,
    .vaDestroyContext = d_destroy_context,
    .vaCreateBuffer = d_create_buffer,
    .vaBufferSetNumElements = d_buffer_set_num,
    .vaMapBuffer = d_map_buffer,
    .vaUnmapBuffer = d_unmap_buffer,
    .vaDestroyBuffer = d_destroy_buffer,
    .vaBeginPicture = d_begin_picture,
    .vaRenderPicture = d_render_picture,
    .vaEndPicture = d_end_picture,
    .vaSyncSurface = d_sync_surface,
    .vaQuerySurfaceStatus = d_query_status,
    .vaExportSurfaceHandle = d_export,
    .vaQuerySurfaceAttributes = d_query_surface_attributes,
    .vaQueryImageFormats = d_query_image_formats,
    .vaQuerySubpictureFormats = d_query_subpic_formats,
    .vaCreateImage = d_create_image,
    .vaDeriveImage = d_derive_image,
    .vaDestroyImage = d_destroy_image,
    .vaGetImage = d_get_image,
    .vaPutImage = d_put_image,
    .vaBufferInfo = d_buffer_info,
    .vaMapBuffer2 = d_map_buffer2,
};

VAStatus __vaDriverInit_1_22(VADriverContextP ctx)
{
    if (!ctx) return VA_STATUS_ERROR_INVALID_CONTEXT;
    DState *s = calloc(1, sizeof(*s));
    if (!s) return VA_STATUS_ERROR_ALLOCATION_FAILED;
    for (int i = 0; i < MAX_SURFACES; i++) s->surfaces[i].fd = -1;
    ctx->pDriverData = s;
    ctx->version_major = VA_MAJOR_VERSION;
    ctx->version_minor = VA_MINOR_VERSION;
    ctx->max_profiles = 8;
    ctx->max_entrypoints = 2;
    ctx->max_attributes = 8;
    ctx->max_image_formats = 1;
    ctx->max_subpic_formats = 1;
    ctx->max_display_attributes = 1;
    ctx->str_vendor = strdup("libcedarc-vaapi (Allwinner A527 in-process)");
    ctx->vtable = calloc(1, sizeof(*ctx->vtable));
    if (!ctx->vtable) return VA_STATUS_ERROR_ALLOCATION_FAILED;
    memcpy(ctx->vtable, &vtable, sizeof(vtable));
    void **slots = (void **)ctx->vtable;
    for (size_t i = 0; i < sizeof(*ctx->vtable) / sizeof(void *); i++)
        if (!slots[i]) slots[i] = (void *)stub;
    return VA_STATUS_SUCCESS;
}
VAStatus __vaDriverInit_1_0(VADriverContextP ctx) __attribute__((alias("__vaDriverInit_1_22")));
VAStatus vaDriverInit(VADriverContextP ctx) __attribute__((alias("__vaDriverInit_1_22")));
