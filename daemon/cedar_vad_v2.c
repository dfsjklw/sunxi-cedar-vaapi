/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * cedar-vad - resident CedarX decoder daemon (copy-out edition).
 *
 * The daemon owns libvdecoder.  It decodes one Annex-B access unit, copies
 * the NV12 frame into a dma-buf from /dev/dma_heap/system, returns the dma-buf
 * fd to the client, and immediately returns the VideoPicture to CedarX.  This
 * avoids holding the vendor's frame pool while keeping the VA-API surface
 * exportable through EGL/DRM.
 *
 * Frames are owned by token (the access unit's nPts), never by surface: a
 * client can request any submitted token, in any order, and gets exactly that
 * frame.  CEDAR_OP_FLUSH drains the vendor reorder pipeline at end of stream.
 *
 * The VPU writes the VideoPicture buffer asynchronously, so every CPU read is
 * bracketed by DMA_BUF_IOCTL_SYNC(READ).  Without it the CPU sees stale cache
 * lines and frames come out with random pixel corruption.
 */
#define _GNU_SOURCE
#define TINA_LINUX_SUPPORT 1

#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <glob.h>
#include <linux/dma-heap.h>
#include <linux/dma-buf.h>
#include <pthread.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include "vdecoder.h"
#include "vencoder.h"
#include "sc_interface.h"
#include "vbasetype.h"

#include "../common/cedar_ipc.h"
#include "../common/vpu_lock.h"

#define MAX_OUT 256
#define MAX_PUMP 512
#define MAX_FLUSH 512
#define MAX_PUMP_SYNC 8
#define MAX_PUMP_DECODE 64

/* Wall-clock budgets for a single DECODE/SYNC request.  The iteration caps
 * above only bound the loop when the VPU is healthy: a wedged job would spin
 * 512 times inside the driver lock, which used to starve the client's sync. */
#define PUMP_BUDGET_DECODE_MS 200
#define PUMP_BUDGET_SYNC_MS   100

/* A VE job that does not complete in this time is considered wedged.  The
 * vendor driver busy-waits for the completion interrupt inside
 * cedardev_ioctl(), so the only recovery is to restart the process. */
#define VE_OP_TIMEOUT_MS 3000

/* Safety net on undelivered frames per session.  The byte budget already caps
 * 1080p at ~60 frames, but a pipelined client legitimately queues dozens (the
 * regression harness queues all 90 AUs of a stream), so this only catches a
 * runaway.  Stale frames are dropped by the TTL below, which is what keeps a
 * wedged session from pinning memory for minutes. */
#define MAX_LIVE_FRAMES 128
#define MAX_REG_SURFS 64
#define POOL_MAX 32
#define MAX_LEASED_COPY 48
/* Undelivered frames older than this can no longer be useful to a 60 fps
 * client and are dropped on the next allocation. */
#define FRAME_TTL_MS 3000

/* Memory guards.  A 1080p NV12 frame is ~3.1 MB, so an unbounded frame table
 * can exhaust the board: four concurrent sessions queueing a burst of AUs
 * tripped the OOM killer and rebooted the box.  Frames beyond these budgets
 * are evicted oldest-first, and the client gets a clean sync error for that
 * token instead of the whole system going down. */
#define FRAME_BUDGET_SESSION (192ull << 20)
#define FRAME_BUDGET_GLOBAL  (768ull << 20)

/* CedarX allocates only 9 pictures per session (nFrameBufferNum is ignored), so
 * at most 8 may be held at once.  Frames beyond that are copied out instead. */
/* Leave a few buffers to the decoder itself for reference frames. */
#define HOLD_MAX_PICS 6

typedef struct {
    int fd;
    uint8_t *map;
    uint32_t size;
} PoolBuf;

typedef struct {
    int used;
    int32_t surface_id;
    int fd;
    uint8_t *map;
    int width;
    int height;
    uint32_t size;
    uint32_t stride;
    uint32_t uv_offset;
    unsigned long phy;
    int phy_ok;
} RegSurf;

typedef struct {
    VideoEncoder *enc;
    struct ScMemOpsS *mo;
    int w, h;
    int stride;
    int fps, bitrate, gop;
    int pending_bitrate;
    int pending_fps;
    int inited;
    int codec;
    int sps_sent;
    int frames;
    VencInputBuffer in;
    void *stage;
    uint32_t stage_size;
    uint8_t *bs_buf;
    size_t bs_cap;
} EncSession;

typedef struct {
    int64_t token;
    int32_t surface_id;
} TokSurf;

typedef struct {
    int64_t token;
    uint64_t born_ns;    /* when the frame was queued (TTL / stats) */
    int fd;              /* copy-out path: our own dma-buf */
    uint8_t *map;        /* copy-out path: persistent mmap for pool reuse */
    int width;
    int height;
    VideoPicture *pic;   /* zero-copy path: vendor picture we hold */
    uint32_t size;
    uint32_t stride;
    uint32_t uv_offset;
    int sent;            /* delivered to the client */
    int leased;          /* client still owns the frame */
} FrameOut;

typedef struct {
    VideoDecoder *dec;
    int codec;
    int width;
    int height;
    int inited;
    int flushed;
    int admitted;
    uint64_t start_ns;
    /* The first access unit of the session, kept so a single-frame decode can
     * be unblocked by submitting it a second time (see the SYNC handler). */
    uint8_t *first_au;
    uint32_t first_au_len;
    int64_t first_token;
    int rescued;
    int64_t last_token;
    uint32_t aus_in;
    uint32_t pics_out;
    uint32_t delivered;
    uint32_t evicted;
    uint32_t copy_errors;
    uint32_t zero_copy;
    uint32_t copied;
    uint32_t held_pics;
    uint32_t peak_held;
    uint32_t peak_out;
    uint32_t aus_since_pic;  /* poisoned-decoder detection */
    uint32_t rebuilt;        /* decoder rebuilds caused by a stalled stream */
    int no_pic;              /* session ended with AUs but zero pictures */
    uint64_t last_pic_ns;
    uint32_t sync_calls;
    uint32_t sync_misses;
    int pool_pics;
    /* External FBM: application-owned pictures handed to CedarX. */
    void *fbm_mem[16];
    uint32_t fbm_size[16];
    int n_fbm;
    struct ScMemOpsS *mo;
    uint64_t queued_bytes;
    uint64_t dec_calls;
    uint64_t dec_ns;
    uint64_t copy_ns;
    uint64_t alloc_ns;
    uint64_t map_ns;
    uint64_t mem_ns;
    uint64_t sync_ns;
    PoolBuf pool[POOL_MAX];
    int pool_n;
    uint32_t pool_hits;
    uint32_t pool_misses;
    uint32_t direct_copied;
    RegSurf reg[MAX_REG_SURFS];
    TokSurf tok_surf[MAX_REG_SURFS];
    int tok_surf_pos;
    EncSession enc;
    FrameOut out[MAX_OUT];
} Session;

/* A session whose vendor decoder could not be destroyed under cedar_lock.
 * Ownership of the decoder, frames and FBM moves here; the reaper thread
 * destroys it once the lock is available. */
typedef struct Deferred {
    VideoDecoder *dec;
    int inited;
    FrameOut out[MAX_OUT];
    PoolBuf pool[POOL_MAX];
    int pool_n;
    void *fbm_mem[16];
    uint32_t fbm_size[16];
    int n_fbm;
    struct ScMemOpsS *mo;
    uint64_t born_ns;
    struct Deferred *next;
} Deferred;

static Deferred *g_deferred;
static pthread_mutex_t deferred_lock = PTHREAD_MUTEX_INITIALIZER;
static uint32_t g_deferred_count;
static uint32_t g_zero_pic_streak;

typedef struct {
    void *lib;
    VideoDecoder *(*create)(void);
    void (*destroy)(VideoDecoder *);
    int (*init)(VideoDecoder *, VideoStreamInfo *, VConfig *);
    int (*decode)(VideoDecoder *, int, int, int, int64_t);
    int (*req_sb)(VideoDecoder *, int, char **, int *, char **, int *, int);
    int (*submit)(VideoDecoder *, VideoStreamDataInfo *, int);
    VideoPicture *(*req_pic)(VideoDecoder *, int);
    int (*ret_pic)(VideoDecoder *, VideoPicture *);
    int (*data_size)(VideoDecoder *, int);
    int (*empty_pic)(VideoDecoder *, int);
    void (*reset)(VideoDecoder *);
    FbmBufInfo *(*fbm_info)(VideoDecoder *);
    VideoPicture *(*fbm_addr)(VideoDecoder *, VideoPicture *, int);
    void (*add_plugin)(void);
    struct ScMemOpsS *(*memops)(void);
} Cedar;

static Cedar cx;
static pthread_mutex_t cedar_lock = PTHREAD_MUTEX_INITIALIZER;
static uint64_t g_frame_bytes; /* bytes held in all sessions' frame tables */

static void *must_sym(void *lib, const char *name)
{
    void *p = dlsym(lib, name);
    if (!p) fprintf(stderr, "cedar-vad: missing %s\n", name);
    return p;
}

static int cedar_load(void)
{
    cx.lib = dlopen("libvdecoder.so", RTLD_NOW);
    if (!cx.lib) return -1;
    *(void **)(&cx.create) = must_sym(cx.lib, "CreateVideoDecoder");
    *(void **)(&cx.destroy) = must_sym(cx.lib, "DestroyVideoDecoder");
    *(void **)(&cx.init) = must_sym(cx.lib, "InitializeVideoDecoder");
    *(void **)(&cx.decode) = must_sym(cx.lib, "DecodeVideoStream");
    *(void **)(&cx.req_sb) = must_sym(cx.lib, "RequestVideoStreamBuffer");
    *(void **)(&cx.submit) = must_sym(cx.lib, "SubmitVideoStreamData");
    *(void **)(&cx.req_pic) = must_sym(cx.lib, "RequestPicture");
    *(void **)(&cx.ret_pic) = must_sym(cx.lib, "ReturnPicture");
    /* Optional: lets pump() stop early instead of spinning the VPU. */
    *(void **)(&cx.data_size) = dlsym(cx.lib, "VideoStreamDataSize");
    /* Used to decide whether a vendor picture can be held for zero-copy. */
    *(void **)(&cx.empty_pic) = dlsym(cx.lib, "EmptyPictureBufferNum");
    *(void **)(&cx.reset) = dlsym(cx.lib, "ResetVideoDecoder");
    *(void **)(&cx.fbm_info) = dlsym(cx.lib, "GetVideoFbmBufInfo");
    *(void **)(&cx.fbm_addr) = dlsym(cx.lib, "SetVideoFbmBufAddress");
    *(void **)(&cx.add_plugin) = must_sym(cx.lib, "AddVDPlugin");
    if (cx.add_plugin) cx.add_plugin();
    void *mlib = dlopen("libMemAdapter.so", RTLD_NOW);
    if (mlib) *(void **)(&cx.memops) = dlsym(mlib, "MemAdapterGetOpsS");
    return 0;
}

/* -------------------------------------------------------------------------
 * Daemon-hosted hardware encoder (libvencoder.so)
 * ---------------------------------------------------------------------- */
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

static VencApi g_venc;
static int g_h265_enc_ok = -1;

/* SoC-agnostic VE concurrency policy:
 *  - VE_MODE_SHARED (default when 1 /dev/cedar_dev* node): decode & encode share cedar_lock + vpu.lock
 *  - VE_MODE_SPLIT  (default when >=2 /dev/cedar_dev* nodes): decode & encode use independent locks
 *  - VE_MODE_FREE   (CEDAR_VAD_VE_MODE=free): no global encode mutex (kernel/libcedarc schedules) */
enum { VE_MODE_SHARED = 0, VE_MODE_SPLIT = 1, VE_MODE_FREE = 2 };
static int g_ve_mode = VE_MODE_SHARED;
static int g_ve_count = 1;
static int g_dec_max_w = 1920, g_dec_max_h = 1088;
static int g_enc_max_w = 1920, g_enc_max_h = 1088;
static pthread_mutex_t enc_lock = PTHREAD_MUTEX_INITIALIZER;

static void ve_op_begin(int tag);
static void ve_op_end(void);
static int cedar_lock_ms(int ms);
static void reg_free_phy(Session *s, RegSurf *sf);

static int enc_lock_ms(int ms)
{
    if (g_ve_mode == VE_MODE_FREE) return 0;
    if (g_ve_mode == VE_MODE_SHARED) return cedar_lock_ms(ms);
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    ts.tv_sec += ms / 1000;
    ts.tv_nsec += (long)(ms % 1000) * 1000000L;
    if (ts.tv_nsec >= 1000000000L) { ts.tv_sec++; ts.tv_nsec -= 1000000000L; }
    return pthread_mutex_timedlock(&enc_lock, &ts);
}

static void enc_unlock(void)
{
    if (g_ve_mode == VE_MODE_SHARED) pthread_mutex_unlock(&cedar_lock);
    else if (g_ve_mode == VE_MODE_SPLIT) pthread_mutex_unlock(&enc_lock);
}

static void ve_detect_mode(void)
{
    glob_t g;
    memset(&g, 0, sizeof(g));
    if (glob("/dev/cedar_dev*", 0, NULL, &g) == 0 && g.gl_pathc > 0)
        g_ve_count = (int)g.gl_pathc;
    else
        g_ve_count = 1;
    globfree(&g);

    const char *env = getenv("CEDAR_VAD_VE_MODE");
    if (env && strcmp(env, "shared") == 0) g_ve_mode = VE_MODE_SHARED;
    else if (env && strcmp(env, "split") == 0) g_ve_mode = VE_MODE_SPLIT;
    else if (env && strcmp(env, "free") == 0) g_ve_mode = VE_MODE_FREE;
    else g_ve_mode = (g_ve_count >= 2) ? VE_MODE_SPLIT : VE_MODE_SHARED;

    const char *name = g_ve_mode == VE_MODE_FREE ? "free" :
                       g_ve_mode == VE_MODE_SPLIT ? "split" : "shared";
    fprintf(stderr, "cedar-vad: detected %d VE device(s), ve_mode=%s\n", g_ve_count, name);
}

static int venc_load(void)
{
    if (g_venc.loaded) return 0;
    void *lib = dlopen("libvencoder.so", RTLD_NOW);
    if (!lib) {
        fprintf(stderr, "cedar-vad: venc dlopen failed: %s\n", dlerror());
        return -1;
    }
#define VSYM(f, n) *(void **)(&g_venc.f) = must_sym(lib, n); if (!g_venc.f) return -1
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
    g_venc.loaded = 1;
    return 0;
}

static int dt_compat_has_any(const char *const *needles, size_t n)
{
    int fd = open("/proc/device-tree/compatible", O_RDONLY);
    if (fd < 0) return 0;
    char buf[512];
    ssize_t r = read(fd, buf, sizeof(buf) - 1);
    close(fd);
    if (r <= 0) return 0;
    for (ssize_t i = 0; i < r; i++) {
        if (buf[i] == '\0') buf[i] = ' ';
    }
    buf[r] = '\0';
    for (size_t i = 0; i < n; i++) {
        if (strstr(buf, needles[i]) != NULL) return 1;
    }
    return 0;
}

static int enc_probe_4k(void)
{
    if (venc_load() != 0 || !cx.memops) return 0;
    if (enc_lock_ms(2000) != 0) return 0;
    int ok = 0;
    struct ScMemOpsS *mo = cx.memops();
    if (mo && mo->open) mo->open();
    VideoEncoder *t = g_venc.create(VENC_CODEC_H264);
    if (t) {
        int zero = 0;
        VencH264Param hp;
        memset(&hp, 0, sizeof(hp));
        hp.sProfileLevel.nProfile = VENC_H264ProfileHigh;
        hp.sProfileLevel.nLevel = VENC_H264Level51;
        hp.bEntropyCodingCABAC = 1;
        hp.sQPRange.nMinqp = 20;
        hp.sQPRange.nMaxqp = 50;
        hp.nFramerate = 30;
        hp.nSrcFramerate = 30;
        hp.nBitrate = 8000000;
        hp.nMaxKeyInterval = 30;
        hp.nCodingMode = VENC_FRAME_CODING;
        hp.sGopParam.bUseGopCtrlEn = 1;
        hp.sGopParam.eGopMode = AW_NORMALP;
        hp.sRcParam.eRcMode = AW_CBR;
        g_venc.set(t, VENC_IndexParamH264Param, &hp);
        g_venc.set(t, VENC_IndexParamIfilter, &zero);
        g_venc.set(t, VENC_IndexParamRotation, &zero);
        g_venc.set(t, VENC_IndexParamFastEnc, &zero);
        g_venc.set(t, VENC_IndexParamSetPSkip, &zero);

        VencBaseConfig base;
        memset(&base, 0, sizeof(base));
        base.memops = mo;
        base.nInputWidth = 3840;
        base.nInputHeight = 2160;
        base.nStride = 3840;
        base.nDstWidth = 3840;
        base.nDstHeight = 2160;
        base.eInputFormat = VENC_PIXEL_YUV420SP;
        base.bEncH264Nalu = 0;
        ve_op_begin(15);
        int rc = g_venc.init(t, &base);
        ve_op_end();
        if (rc == 0) {
            ok = 1;
            g_venc.uninit(t);
        }
        g_venc.destroy(t);
    }
    if (mo && mo->close) mo->close();
    enc_unlock();
    return ok;
}

static void ve_detect_caps(void)
{
    static const char *const dec_4k_socs[] = {
        "sun60i", "a733", "sun55i", "a527", "a523", "t527",
        "sun50i-h616", "sun50i-h618",
    };
    if (g_ve_count >= 2 ||
        dt_compat_has_any(dec_4k_socs, sizeof(dec_4k_socs) / sizeof(dec_4k_socs[0]))) {
        g_dec_max_w = 3840;
        g_dec_max_h = 2160;
    }
    if (enc_probe_4k()) {
        g_enc_max_w = 3840;
        g_enc_max_h = 2160;
    }
    fprintf(stderr, "cedar-vad: detected caps dec_max=%dx%d enc_max=%dx%d\n",
            g_dec_max_w, g_dec_max_h, g_enc_max_w, g_enc_max_h);
}

static int enc_probe_codec(int codec)
{
    int vcodec = (codec == CEDAR_CODEC_HEVC) ? VENC_CODEC_H265 : VENC_CODEC_H264;
    if (vcodec != VENC_CODEC_H265) return 1;
    if (g_h265_enc_ok >= 0) return g_h265_enc_ok;
    if (venc_load() != 0 || !cx.memops) { g_h265_enc_ok = 0; return 0; }
    if (enc_lock_ms(2000) != 0) return 0;
    struct ScMemOpsS *mo = cx.memops();
    if (mo && mo->open) mo->open();
    VideoEncoder *t = g_venc.create(VENC_CODEC_H265);
    g_h265_enc_ok = (t != NULL);
    if (t) g_venc.destroy(t);
    if (mo && mo->close) mo->close();
    enc_unlock();
    return g_h265_enc_ok;
}

static void enc_session_destroy_locked(Session *s)
{
    EncSession *e = &s->enc;
    if (e->enc) {
        if (e->inited) { ve_op_begin(11); g_venc.uninit(e->enc); ve_op_end(); }
        ve_op_begin(12);
        g_venc.destroy(e->enc);
        ve_op_end();
        if (e->frames > 0)
            fprintf(stderr, "cedar-vad: enc session %dx%d done: frames=%d\n", e->w, e->h, e->frames);
    }
    if (e->stage && e->mo && e->mo->pfree) e->mo->pfree(e->stage, NULL, NULL);
    for (int i = 0; i < MAX_REG_SURFS; i++) {
        if (s->reg[i].used) reg_free_phy(s, &s->reg[i]);
    }
    if (e->mo && e->mo->close) e->mo->close();
    free(e->bs_buf);
    memset(e, 0, sizeof(*e));
}

static int enc_session_create(Session *s, int codec, int w, int h)
{
    if (venc_load() != 0 || !cx.memops) return -1;
    if (enc_lock_ms(2000) != 0) return -1;
    enc_session_destroy_locked(s);
    EncSession *e = &s->enc;
    e->w = w;
    e->h = h;
    e->codec = (codec == CEDAR_CODEC_HEVC) ? VENC_CODEC_H265 : VENC_CODEC_H264;
    e->fps = 30;
    e->bitrate = 4000000;
    e->gop = 30;
    e->mo = cx.memops();
    if (!e->mo) { enc_unlock(); return -1; }
    if (e->mo->open) e->mo->open();
    ve_op_begin(10);
    e->enc = g_venc.create(e->codec);
    ve_op_end();
    if (!e->enc) {
        if (e->mo->close) e->mo->close();
        memset(e, 0, sizeof(*e));
        enc_unlock();
        return -1;
    }
    enc_unlock();
    return 0;
}

static void enc_session_seq(Session *s, int bitrate, int fps, int gop)
{
    EncSession *e = &s->enc;
    if (bitrate > 0) {
        if (e->inited && bitrate != e->bitrate) e->pending_bitrate = bitrate;
        e->bitrate = bitrate;
    }
    if (fps > 0) {
        if (e->inited && fps != e->fps) e->pending_fps = fps;
        e->fps = fps;
    }
    if (gop > 0) e->gop = gop;
}

static int enc_ensure_init_locked(EncSession *e)
{
    if (e->inited) return 0;
    int zero = 0;
    /* Level 5.1 covers >1080p resolutions including 1440p/2K and 4K. */
    int over_1080p = (e->w > 1920 || e->h > 1088);
    if (e->codec == VENC_CODEC_H265) {
        VencH265Param hp;
        memset(&hp, 0, sizeof(hp));
        hp.idr_period = e->gop;
        hp.sProfileLevel.nProfile = VENC_H265ProfileMain;
        hp.sProfileLevel.nLevel = over_1080p ? VENC_H265Level51 : VENC_H265Level41;
        hp.sQPRange.nMinqp = 20;
        hp.sQPRange.nMaxqp = 50;
        hp.nFramerate = e->fps;
        hp.nSrcFramerate = e->fps;
        hp.nBitrate = e->bitrate;
        hp.nIntraPeriod = e->gop;
        hp.nGopSize = e->gop;
        hp.sRcParam.eRcMode = AW_CBR;
        hp.sGopParam.bUseGopCtrlEn = 1;
        hp.sGopParam.eGopMode = AW_NORMALP;
        g_venc.set(e->enc, VENC_IndexParamH265Param, &hp);
    } else {
        VencH264Param hp;
        memset(&hp, 0, sizeof(hp));
        hp.sProfileLevel.nProfile = VENC_H264ProfileHigh;
        hp.sProfileLevel.nLevel = over_1080p ? VENC_H264Level51 : VENC_H264Level41;
        hp.bEntropyCodingCABAC = 1;
        hp.sQPRange.nMinqp = 20;
        hp.sQPRange.nMaxqp = 50;
        hp.nFramerate = e->fps;
        hp.nSrcFramerate = e->fps;
        hp.nBitrate = e->bitrate;
        hp.nMaxKeyInterval = e->gop;
        hp.nCodingMode = VENC_FRAME_CODING;
        hp.sGopParam.bUseGopCtrlEn = 1;
        hp.sGopParam.eGopMode = AW_NORMALP;
        hp.sRcParam.eRcMode = AW_CBR;
        g_venc.set(e->enc, VENC_IndexParamH264Param, &hp);
    }
    g_venc.set(e->enc, VENC_IndexParamIfilter, &zero);
    g_venc.set(e->enc, VENC_IndexParamRotation, &zero);
    g_venc.set(e->enc, VENC_IndexParamFastEnc, &zero);
    g_venc.set(e->enc, VENC_IndexParamSetPSkip, &zero);

    VencBaseConfig base;
    memset(&base, 0, sizeof(base));
    base.memops = e->mo;
    base.nInputWidth = e->w;
    base.nInputHeight = e->h;
    base.nStride = e->stride ? e->stride : e->w;
    base.nDstWidth = e->w;
    base.nDstHeight = e->h;
    base.eInputFormat = VENC_PIXEL_YUV420SP;
    base.bEncH264Nalu = 0;
    ve_op_begin(13);
    int rc = g_venc.init(e->enc, &base);
    ve_op_end();
    if (rc != 0) return -1;
    e->inited = 1;
    return 0;
}

static unsigned char *enc_reg_phys(RegSurf *sf, EncSession *e)
{
    if (sf->phy_ok && sf->phy) return (unsigned char *)sf->phy;
    unsigned long phy = 0;
    if (e->mo->get_phy_by_fd && sf->fd >= 0 &&
        e->mo->get_phy_by_fd(sf->fd, &phy) == 0 && phy) {
        sf->phy = phy;
        sf->phy_ok = 1;
        return (unsigned char *)phy;
    }
    size_t need = sf->size ? sf->size : (size_t)sf->stride * (size_t)sf->height * 3 / 2;
    if (!e->stage || e->stage_size < need) {
        if (e->stage && e->mo->pfree) e->mo->pfree(e->stage, NULL, NULL);
        e->stage = e->mo->palloc ? e->mo->palloc((int)need, NULL, NULL) : NULL;
        e->stage_size = e->stage ? (uint32_t)need : 0;
        if (!e->stage) return NULL;
    }
    if (!sf->map) return NULL;
    memcpy(e->stage, sf->map, need);
    return (unsigned char *)e->mo->ve_get_phyaddr(e->stage);
}

static int enc_session_frame_locked(Session *s, RegSurf *sf, int force_idr, uint32_t *out_len)
{
    EncSession *e = &s->enc;
    if (!e->enc || !sf || sf->fd < 0) return -1;
    if (sf->stride) e->stride = (int)sf->stride;
    if (enc_ensure_init_locked(e) != 0) return -1;
    if (e->pending_bitrate > 0) {
        int br = e->pending_bitrate;
        e->pending_bitrate = 0;
        g_venc.set(e->enc, VENC_IndexParamBitrate, &br);
    }
    if (e->pending_fps > 0) {
        int fr = e->pending_fps;
        e->pending_fps = 0;
        g_venc.set(e->enc, VENC_IndexParamFramerate, &fr);
    }
    unsigned char *phy = enc_reg_phys(sf, e);
    if (!phy) return -1;
    size_t c_off = sf->uv_offset ? sf->uv_offset : (size_t)sf->stride * (size_t)sf->height;
    memset(&e->in, 0, sizeof(e->in));
    e->in.pAddrPhyY = phy;
    e->in.pAddrPhyC = phy + c_off;
    e->in.nWidth = sf->width;
    e->in.nHeight = sf->height;
    e->in.nPts = e->frames;
    e->in.nFlag = 0;
    if (force_idr) {
        int one = 1;
        g_venc.set(e->enc, VENC_IndexParamForceKeyFrame, &one);
    }
    if (g_venc.add_in(e->enc, &e->in) != 0) return -1;
    ve_op_begin(14);
    int er = g_venc.encode(e->enc);
    ve_op_end();
    if (er != VENC_RESULT_OK) return -1;
    if (g_venc.used_in) g_venc.used_in(e->enc, &e->in);

    VencOutputBuffer ob;
    memset(&ob, 0, sizeof(ob));
    if (g_venc.get_bs(e->enc, &ob) != 0) return -1;

    VencHeaderData hdr;
    memset(&hdr, 0, sizeof(hdr));
    int want_hdr = (!e->sps_sent || ob.nFlag == VENC_BUFFERFLAG_KEYFRAME);
    if (want_hdr) {
        int hidx = (e->codec == VENC_CODEC_H265) ? VENC_IndexParamH265Header
                                                 : VENC_IndexParamH264SPSPPS;
        if (g_venc.get(e->enc, hidx, &hdr) != 0) {
            hdr.pBuffer = NULL;
            hdr.nLength = 0;
        }
    }
    size_t need = (size_t)(hdr.nLength + ob.nSize0 + (ob.pData1 ? ob.nSize1 : 0));
    if (need > e->bs_cap) {
        size_t ncap = need < 65536 ? 65536 : need * 2;
        uint8_t *nb = realloc(e->bs_buf, ncap);
        if (!nb) {
            if (g_venc.free_bs) g_venc.free_bs(e->enc, &ob);
            return -1;
        }
        e->bs_buf = nb;
        e->bs_cap = ncap;
    }
    uint32_t n = 0;
    if (want_hdr && hdr.pBuffer && hdr.nLength) {
        memcpy(e->bs_buf, hdr.pBuffer, hdr.nLength);
        n += hdr.nLength;
        e->sps_sent = 1;
    }
    if (ob.nSize0) { memcpy(e->bs_buf + n, ob.pData0, ob.nSize0); n += ob.nSize0; }
    if (ob.nSize1 && ob.pData1) { memcpy(e->bs_buf + n, ob.pData1, ob.nSize1); n += ob.nSize1; }
    if (g_venc.free_bs) g_venc.free_bs(e->enc, &ob);
    e->frames++;
    *out_len = n;
    return n > 0 ? 0 : -1;
}

static int g_heap_fd = -1;
static pthread_mutex_t g_heap_lock = PTHREAD_MUTEX_INITIALIZER;

static int alloc_dmabuf(uint32_t size)
{
    pthread_mutex_lock(&g_heap_lock);
    if (g_heap_fd < 0)
        g_heap_fd = open("/dev/dma_heap/system", O_RDWR | O_CLOEXEC);
    int heap = g_heap_fd;
    pthread_mutex_unlock(&g_heap_lock);
    if (heap < 0) return -1;
    struct dma_heap_allocation_data data;
    memset(&data, 0, sizeof(data));
    data.len = size;
    data.fd_flags = O_RDWR | O_CLOEXEC;
    if (ioctl(heap, DMA_HEAP_IOCTL_ALLOC, &data) < 0)
        return -1;
    return (int)data.fd;
}

static int pool_acquire(Session *s, uint32_t size, int *out_fd, uint8_t **out_map)
{
    for (int i = s->pool_n - 1; i >= 0; i--) {
        if (s->pool[i].size == size && s->pool[i].fd >= 0 && s->pool[i].map) {
            *out_fd = s->pool[i].fd;
            *out_map = s->pool[i].map;
            s->pool[i] = s->pool[s->pool_n - 1];
            s->pool_n--;
            s->pool_hits++;
            return 0;
        }
    }
    int fd = alloc_dmabuf(size);
    if (fd < 0) return -1;
    uint8_t *map = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (map == MAP_FAILED) {
        close(fd);
        return -1;
    }
    *out_fd = fd;
    *out_map = map;
    s->pool_misses++;
    return 0;
}

static void pool_recycle(Session *s, int fd, uint8_t *map, uint32_t size)
{
    if (fd < 0) return;
    if (map && s->pool_n < POOL_MAX) {
        s->pool[s->pool_n].fd = fd;
        s->pool[s->pool_n].map = map;
        s->pool[s->pool_n].size = size;
        s->pool_n++;
        return;
    }
    if (map) munmap(map, size);
    close(fd);
}

static void pool_clear(Session *s)
{
    for (int i = 0; i < s->pool_n; i++) {
        if (s->pool[i].map) munmap(s->pool[i].map, s->pool[i].size);
        if (s->pool[i].fd >= 0) close(s->pool[i].fd);
        s->pool[i].map = NULL;
        s->pool[i].fd = -1;
        s->pool[i].size = 0;
    }
    s->pool_n = 0;
}

static RegSurf *find_reg_surf(Session *s, int32_t surface_id)
{
    for (int i = 0; i < MAX_REG_SURFS; i++) {
        if (s->reg[i].used && s->reg[i].surface_id == surface_id)
            return &s->reg[i];
    }
    return NULL;
}

static void reg_free_phy(Session *s, RegSurf *sf)
{
    if (!sf || !sf->phy_ok || !sf->phy || sf->fd < 0) return;
    struct ScMemOpsS *mo = s->enc.mo;
    if (mo && mo->free_phy_by_fd)
        mo->free_phy_by_fd(sf->fd, sf->phy);
    sf->phy = 0;
    sf->phy_ok = 0;
}

static void reg_remove(Session *s, int32_t surface_id)
{
    for (int i = 0; i < MAX_REG_SURFS; i++) {
        if (s->reg[i].used && s->reg[i].surface_id == surface_id) {
            reg_free_phy(s, &s->reg[i]);
            if (s->reg[i].map) munmap(s->reg[i].map, s->reg[i].size);
            if (s->reg[i].fd >= 0) close(s->reg[i].fd);
            memset(&s->reg[i], 0, sizeof(s->reg[i]));
            s->reg[i].fd = -1;
        }
    }
}

static void reg_clear(Session *s)
{
    for (int i = 0; i < MAX_REG_SURFS; i++) {
        if (s->reg[i].used) {
            reg_free_phy(s, &s->reg[i]);
            if (s->reg[i].map) munmap(s->reg[i].map, s->reg[i].size);
            if (s->reg[i].fd >= 0) close(s->reg[i].fd);
            memset(&s->reg[i], 0, sizeof(s->reg[i]));
            s->reg[i].fd = -1;
        }
    }
    memset(s->tok_surf, 0, sizeof(s->tok_surf));
    s->tok_surf_pos = 0;
}

static int reg_add(Session *s, int32_t surface_id, int fd, int width, int height,
                   uint32_t size, uint32_t stride, uint32_t uv_offset)
{
    if (fd < 0 || size == 0 || stride == 0 || width <= 0 || height <= 0) {
        if (fd >= 0) close(fd);
        return -1;
    }
    reg_remove(s, surface_id);
    int slot = -1;
    for (int i = 0; i < MAX_REG_SURFS; i++) {
        if (!s->reg[i].used) { slot = i; break; }
    }
    if (slot < 0) { close(fd); return -1; }
    uint8_t *map = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (map == MAP_FAILED) { close(fd); return -1; }
    s->reg[slot].used = 1;
    s->reg[slot].surface_id = surface_id;
    s->reg[slot].fd = fd;
    s->reg[slot].map = map;
    s->reg[slot].width = width;
    s->reg[slot].height = height;
    s->reg[slot].size = size;
    s->reg[slot].stride = stride;
    s->reg[slot].uv_offset = uv_offset;
    s->reg[slot].phy = 0;
    s->reg[slot].phy_ok = 0;
    return 0;
}

static void tok_surf_record(Session *s, int64_t token, int32_t surface_id)
{
    int idx = s->tok_surf_pos % MAX_REG_SURFS;
    s->tok_surf[idx].token = token;
    s->tok_surf[idx].surface_id = surface_id;
    s->tok_surf_pos = (s->tok_surf_pos + 1) % MAX_REG_SURFS;
}

static int32_t tok_surf_lookup(Session *s, int64_t token)
{
    for (int i = 0; i < MAX_REG_SURFS; i++) {
        if (s->tok_surf[i].token == token && s->tok_surf[i].surface_id != 0)
            return s->tok_surf[i].surface_id;
    }
    return 0;
}

static uint64_t now_ns(void);

/* -------------------------------------------------------------------------
 * VPU health watchdog.
 *
 * A wedged VE job blocks forever inside cedardev_ioctl(): the vendor driver
 * busy-waits for the completion interrupt in kernel space.  A thread stuck
 * there cannot be cancelled, it holds cedar_lock, and the daemon then ignores
 * every client until the board is rebooted.  We mark every vendor call as an
 * operation in flight; if the marker does not move for VE_OP_TIMEOUT_MS the
 * whole process exits and systemd (Restart=always) starts a clean one.
 * ---------------------------------------------------------------------- */
static volatile uint64_t g_ve_op_ns;   /* 0 = idle */
static volatile int g_ve_op_tag;

static void ve_op_begin(int tag)
{
    g_ve_op_tag = tag;
    g_ve_op_ns = now_ns();
}

static void ve_op_end(void)
{
    g_ve_op_ns = 0;
}

static void *watchdog_thread(void *arg)
{
    (void)arg;
    for (;;) {
        usleep(250 * 1000);
        uint64_t t = g_ve_op_ns;
        if (t && now_ns() - t > (uint64_t)VE_OP_TIMEOUT_MS * 1000000ull) {
            fprintf(stderr,
                    "cedar-vad: WATCHDOG: VE op %d stuck for %llu ms, exiting for restart\n",
                    g_ve_op_tag, (unsigned long long)((now_ns() - t) / 1000000ull));
            fflush(stderr);
            _exit(3);
        }
    }
    return NULL;
}

/* Take cedar_lock, but never block forever: a wedged session must not freeze
 * every other client.  Returns 0 on success, ETIMEDOUT on failure. */
static int cedar_lock_ms(int ms)
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    ts.tv_sec += ms / 1000;
    ts.tv_nsec += (long)(ms % 1000) * 1000000L;
    if (ts.tv_nsec >= 1000000000L) { ts.tv_sec++; ts.tv_nsec -= 1000000000L; }
    return pthread_mutex_timedlock(&cedar_lock, &ts);
}

/* Free one frame slot and update the byte budgets.  Caller holds cedar_lock. */
static void out_release(Session *s, int i)
{
    if (s->out[i].fd >= 0) {
        if (s->out[i].map && s->inited) {
            pool_recycle(s, s->out[i].fd, s->out[i].map, s->out[i].size);
        } else {
            if (s->out[i].map) munmap(s->out[i].map, s->out[i].size);
            close(s->out[i].fd);
        }
        if (s->queued_bytes >= s->out[i].size) s->queued_bytes -= s->out[i].size;
        if (g_frame_bytes >= s->out[i].size) g_frame_bytes -= s->out[i].size;
    }
    if (s->out[i].pic) {
        cx.ret_pic(s->dec, s->out[i].pic);
        if (s->queued_bytes >= s->out[i].size) s->queued_bytes -= s->out[i].size;
        if (g_frame_bytes >= s->out[i].size) g_frame_bytes -= s->out[i].size;
        if (s->held_pics) s->held_pics--;
    }
    s->out[i].fd = -1;
    s->out[i].map = NULL;
    s->out[i].width = 0;
    s->out[i].height = 0;
    s->out[i].pic = NULL;
    s->out[i].token = 0;
    s->out[i].born_ns = 0;
    s->out[i].sent = 0;
    s->out[i].leased = 0;
}

/* Pick a frame slot, evicting the oldest uncollected frame when the table or
 * the byte budgets are full.  Leased (client-owned) entries are never evicted. */
static int alloc_slot(Session *s, uint32_t size)
{
    /* Expire frames the client will never ask for any more.  Without this a
     * stall leaves tens of megabytes pinned until the session ends. */
    uint64_t now = now_ns();
    for (int i = 0; i < MAX_OUT; i++) {
        if ((s->out[i].fd < 0 && !s->out[i].pic) || s->out[i].leased) continue;
        if (s->out[i].born_ns && now - s->out[i].born_ns > (uint64_t)FRAME_TTL_MS * 1000000ull) {
            if (getenv("CEDAR_VAD_DEBUG"))
                fprintf(stderr, "cedar-vad: evict token %lld (ttl)\n",
                        (long long)s->out[i].token);
            out_release(s, i);
            s->evicted++;
        }
    }
    /* Hard count cap, independent of the byte budget. */
    for (;;) {
        int live = 0, victim = -1;
        int64_t oldest = 0;
        for (int i = 0; i < MAX_OUT; i++) {
            if ((s->out[i].fd < 0 && !s->out[i].pic) || s->out[i].leased) continue;
            live++;
            if (victim < 0 || s->out[i].token < oldest) { victim = i; oldest = s->out[i].token; }
        }
        if (live < MAX_LIVE_FRAMES || victim < 0) break;
        if (getenv("CEDAR_VAD_DEBUG"))
            fprintf(stderr, "cedar-vad: evict token %lld (live cap)\n", (long long)oldest);
        out_release(s, victim);
        s->evicted++;
    }
    while (s->queued_bytes + size > FRAME_BUDGET_SESSION ||
           g_frame_bytes + size > FRAME_BUDGET_GLOBAL) {
        int victim = -1;
        int64_t oldest = 0;
        for (int i = 0; i < MAX_OUT; i++) {
            if ((s->out[i].fd < 0 && !s->out[i].pic) || s->out[i].leased) continue;
            if (victim < 0 || s->out[i].token < oldest) { victim = i; oldest = s->out[i].token; }
        }
        if (victim < 0) break;
        if (getenv("CEDAR_VAD_DEBUG"))
            fprintf(stderr, "cedar-vad: evict token %lld (memory budget)\n", (long long)oldest);
        out_release(s, victim);
        s->evicted++;
    }
    int slot = -1;
    for (int i = 0; i < MAX_OUT; i++) {
        if (s->out[i].fd < 0 && !s->out[i].pic) { slot = i; break; }
    }
    if (slot < 0) {
        int64_t oldest = 0;
        for (int i = 0; i < MAX_OUT; i++) {
            if ((s->out[i].fd < 0 && !s->out[i].pic) || s->out[i].leased) continue;
            if (slot < 0 || s->out[i].token < oldest) { slot = i; oldest = s->out[i].token; }
        }
        if (slot < 0) return -1;
        if (getenv("CEDAR_VAD_DEBUG"))
            fprintf(stderr, "cedar-vad: evict token %lld (table full)\n", (long long)oldest);
        out_release(s, slot);
        s->evicted++;
    }
    return slot;
}

/* Zero-copy: keep the vendor picture and hand out its own dma-buf later. */
static int hold_picture(Session *s, VideoPicture *pic)
{
    /* Zero-copy: keep the vendor picture and hand out its own dma-buf.  Only
     * safe while the decoder still has spare buffers for reference frames; the
     * vendor pool is 9 pictures, so hold at most a few and copy the rest. */
    /* Off by default: measured 0.6% of frames on a real 1080p stream, and
     * holding vendor pictures risks stalling the decoder.  Enable to study. */
    if (!getenv("CEDAR_VAD_ZEROCPY")) return -1;
    /* Keep a third of the vendor pool for the decoder itself (reference
     * frames, B-frame window); the rest may be held for zero-copy. */
    int reserve = getenv("CEDAR_VAD_HOLD") ? atoi(getenv("CEDAR_VAD_HOLD")) :
                  (s->pool_pics > 0 ? s->pool_pics / 3 : 2);
    if (reserve < 1) reserve = 1;
    if ((int)s->held_pics >= reserve) return -1;
    if (cx.empty_pic && cx.empty_pic(s->dec, 0) <= reserve) return -1;
    if (pic->nBufFd < 0 || pic->nLineStride <= 0 || pic->nWidth <= 0 || pic->nHeight <= 0)
        return -1;
    if (s->held_pics >= HOLD_MAX_PICS) return -1;
    uint32_t size = (uint32_t)pic->nBufSize;
    if (size == 0)
        size = (uint32_t)pic->nLineStride * (uint32_t)((pic->nHeight + 31) & ~31) * 3 / 2;
    int slot = alloc_slot(s, size);
    if (slot < 0) return -1;
    uint32_t uv = (uint32_t)((uintptr_t)pic->pData1 - (uintptr_t)pic->pData0);
    s->out[slot].token = pic->nPts;
    s->out[slot].born_ns = now_ns();
    s->out[slot].fd = -1;
    s->out[slot].map = NULL;
    s->out[slot].width = pic->nWidth;
    s->out[slot].height = pic->nHeight;
    s->out[slot].pic = pic;
    s->out[slot].size = size;
    s->out[slot].stride = (uint32_t)pic->nLineStride;
    s->out[slot].uv_offset = uv;
    s->out[slot].sent = 0;
    s->out[slot].leased = 0;
    s->queued_bytes += size;
    g_frame_bytes += size;
    s->held_pics++;
    if (s->held_pics > s->peak_held) s->peak_held = s->held_pics;
    s->zero_copy++;
    s->pics_out++;
    return 0;
}

static int copy_picture(Session *s, VideoPicture *pic);

/* Take ownership of a decoded picture: hold it for zero-copy when the pool
 * allows, otherwise copy it out and give the picture straight back. */
static int store_picture(Session *s, VideoPicture *pic)
{
    if (hold_picture(s, pic) == 0) return 0;
    int r = copy_picture(s, pic);
    cx.ret_pic(s->dec, pic);
    return r;
}

static int copy_picture_to_reg(Session *s, VideoPicture *pic, RegSurf *dst)
{
    if (!pic || !dst || !dst->map || dst->fd < 0 ||
        pic->nBufFd < 0 || !pic->pData0 || !pic->pData1) {
        s->copy_errors++;
        return -1;
    }
    uint64_t t0 = now_ns();
    int src_stride = pic->nLineStride;
    int copy_w = pic->nWidth < dst->width ? pic->nWidth : dst->width;
    int copy_h = pic->nHeight < dst->height ? pic->nHeight : dst->height;
    if (copy_w > src_stride) copy_w = src_stride;
    if (copy_w > (int)dst->stride) copy_w = (int)dst->stride;
    if (src_stride <= 0 || copy_w <= 0 || copy_h <= 0) {
        s->copy_errors++;
        return -1;
    }
    uint32_t dst_stride = dst->stride;
    uint32_t dst_uv = dst->uv_offset;
    struct dma_buf_sync sync;
    memset(&sync, 0, sizeof(sync));
    uint64_t tc = now_ns();
    sync.flags = DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ;
    ioctl(pic->nBufFd, DMA_BUF_IOCTL_SYNC, &sync);
    size_t y_bytes = (size_t)dst_stride * (size_t)copy_h;
    size_t uv_bytes = (size_t)dst_stride * (size_t)(copy_h / 2);
    if (src_stride == (int)dst_stride &&
        y_bytes <= dst->size &&
        dst_uv + uv_bytes <= dst->size) {
        memcpy(dst->map, pic->pData0, y_bytes);
        memcpy(dst->map + dst_uv, pic->pData1, uv_bytes);
    } else {
        for (int r = 0; r < copy_h; r++) {
            size_t off = (size_t)r * dst_stride;
            if (off + (size_t)copy_w > dst->size) break;
            memcpy(dst->map + off, pic->pData0 + (size_t)r * src_stride, (size_t)copy_w);
        }
        for (int r = 0; r < copy_h / 2; r++) {
            size_t off = (size_t)dst_uv + (size_t)r * dst_stride;
            if (off + (size_t)copy_w > dst->size) break;
            memcpy(dst->map + off, pic->pData1 + (size_t)r * src_stride, (size_t)copy_w);
        }
    }
    sync.flags = DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ;
    ioctl(pic->nBufFd, DMA_BUF_IOCTL_SYNC, &sync);
    s->mem_ns += now_ns() - tc;

    memset(&sync, 0, sizeof(sync));
    uint64_t ts = now_ns();
    sync.flags = DMA_BUF_SYNC_START | DMA_BUF_SYNC_WRITE;
    ioctl(dst->fd, DMA_BUF_IOCTL_SYNC, &sync);
    sync.flags = DMA_BUF_SYNC_END | DMA_BUF_SYNC_WRITE;
    ioctl(dst->fd, DMA_BUF_IOCTL_SYNC, &sync);
    s->sync_ns += now_ns() - ts;

    s->pics_out++;
    s->direct_copied++;
    s->delivered++;
    s->copy_ns += now_ns() - t0;
    return 0;
}

static int copy_picture(Session *s, VideoPicture *pic)
{
    if (pic->nBufFd < 0 || !pic->pData0 || !pic->pData1) {
        fprintf(stderr, "cedar-vad: bad picture fd=%d d0=%p d1=%p\n",
                pic->nBufFd, (void *)pic->pData0, (void *)pic->pData1);
        s->copy_errors++;
        return -1;
    }
    uint64_t t0 = now_ns();
    int stride = pic->nLineStride;
    int w = pic->nWidth;
    int h = pic->nHeight;
    if (stride <= 0 || w <= 0 || h <= 0) { s->copy_errors++; return -1; }
    uint32_t uv_off = (uint32_t)((uintptr_t)pic->pData1 - (uintptr_t)pic->pData0);
    if (uv_off < (uint32_t)(stride * h)) uv_off = (uint32_t)(stride * h);
    uint32_t size = uv_off + (uint32_t)(stride * (h / 2));
    uint64_t ta = now_ns();
    int fd = -1;
    uint8_t *dst = NULL;
    if (pool_acquire(s, size, &fd, &dst) != 0) {
        s->alloc_ns += now_ns() - ta;
        fprintf(stderr, "cedar-vad: dma-heap pool acquire failed (%u bytes)\n", size);
        s->copy_errors++;
        return -1;
    }
    s->alloc_ns += now_ns() - ta;

    /* The VPU owns this buffer until ReturnPicture(): invalidate the CPU cache
     * before reading it, otherwise stale lines leak into the exported frame. */
    struct dma_buf_sync sync;
    memset(&sync, 0, sizeof(sync));
    uint64_t tc = now_ns();
    sync.flags = DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ;
    ioctl(pic->nBufFd, DMA_BUF_IOCTL_SYNC, &sync);
    if (w == stride) {
        /* Full-width planes: one contiguous copy beats 1600+ row calls. */
        /* Plain memcpy beats memops->mem_cpy here (measured on 1080p). */
        memcpy(dst, pic->pData0, (size_t)stride * (size_t)h);
        memcpy(dst + uv_off, pic->pData1, (size_t)stride * (size_t)(h / 2));
    } else {
        for (int r = 0; r < h; r++)
            memcpy(dst + (size_t)r * stride, pic->pData0 + (size_t)r * stride, (size_t)w);
        for (int r = 0; r < h / 2; r++)
            memcpy(dst + uv_off + (size_t)r * stride, pic->pData1 + (size_t)r * stride, (size_t)w);
    }
    sync.flags = DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ;
    ioctl(pic->nBufFd, DMA_BUF_IOCTL_SYNC, &sync);
    s->mem_ns += now_ns() - tc;

    memset(&sync, 0, sizeof(sync));
    uint64_t ts = now_ns();
    sync.flags = DMA_BUF_SYNC_START | DMA_BUF_SYNC_WRITE;
    ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync);
    sync.flags = DMA_BUF_SYNC_END | DMA_BUF_SYNC_WRITE;
    ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync);
    s->sync_ns += now_ns() - ts;

    int slot = alloc_slot(s, size);
    if (slot < 0) {
        pool_recycle(s, fd, dst, size);
        s->copy_errors++;
        return -1;
    }
    s->out[slot].token = pic->nPts;
    s->out[slot].born_ns = now_ns();
    s->out[slot].fd = fd;
    s->out[slot].map = dst;
    s->out[slot].width = w;
    s->out[slot].height = h;
    s->out[slot].pic = NULL;
    s->out[slot].size = size;
    s->out[slot].stride = (uint32_t)stride;
    s->out[slot].uv_offset = uv_off;
    s->out[slot].sent = 0;
    s->out[slot].leased = 0;
    s->queued_bytes += size;
    g_frame_bytes += size;
    s->pics_out++;
    s->copied++;
    {
        int live = 0;
        for (int i = 0; i < MAX_OUT; i++)
            if (s->out[i].fd >= 0 || s->out[i].pic) live++;
        if (live > (int)s->peak_out) s->peak_out = (uint32_t)live;
    }
    s->copy_ns += now_ns() - t0;
    return 0;
}


static uint64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

static void free_fbm(Session *s);

/* Tear a session down.  Caller must hold cedar_lock (or have given up on it):
 * this is the only place allowed to call DestroyVideoDecoder. */
static void session_teardown_locked(Session *s)
{
    for (int i = 0; i < MAX_OUT; i++) out_release(s, i);
    pool_clear(s);
    if (s->dec && s->inited) {
        /* A zero-picture session means CedarX was left in a state that cannot
         * produce frames (mid-GOP start, stale params, vendor reset).  Always
         * reset those before destroying, even without the env knob, so the
         * next short session starts clean instead of inheriting the state. */
        s->no_pic = (s->pics_out == 0 && s->aus_in >= 15) ? 1 : 0;
        if (cx.reset && (s->no_pic || getenv("CEDAR_VAD_RESET_ON_TEARDOWN"))) {
            ve_op_begin(6);
            cx.reset(s->dec);
            ve_op_end();
            fprintf(stderr, "cedar-vad: ResetVideoDecoder done (no_pic=%d)\n",
                    s->no_pic);
        }
        ve_op_begin(4);
        cx.destroy(s->dec);
        ve_op_end();
    }
    s->dec = NULL;
    s->inited = 0;
    free_fbm(s);
}

static void session_finish_stats(Session *s)
{
    if (s->aus_in || s->pics_out) {
        double secs = s->start_ns ? (double)(now_ns() - s->start_ns) / 1e9 : 0.0;
        double fps = secs > 0.0 ? (double)s->aus_in / secs : 0.0;
        fprintf(stderr, "cedar-vad: session %dx%d done: fps=%.1f aus=%u pics=%u delivered=%u "
                "zerocopy=%u copied=%u direct=%u peak_held=%u peak_out=%u sync=%u/%u evicted=%u errors=%u rebuilt=%u "
                "calls=%llu dec_ms=%llu copy_ms=%llu "
                "(alloc=%llu map=%llu mem=%llu sync=%llu) pool=%u/%u deferred=%u no_pic=%d\n",
                s->width, s->height, fps, s->aus_in, s->pics_out, s->delivered,
                s->zero_copy, s->copied, s->direct_copied, s->peak_held, s->peak_out, s->sync_calls,
                s->sync_misses, s->evicted, s->copy_errors, s->rebuilt,
                (unsigned long long)s->dec_calls,
                (unsigned long long)(s->dec_ns / 1000000),
                (unsigned long long)(s->copy_ns / 1000000),
                (unsigned long long)(s->alloc_ns / 1000000),
                (unsigned long long)(s->map_ns / 1000000),
                (unsigned long long)(s->mem_ns / 1000000),
                (unsigned long long)(s->sync_ns / 1000000),
                s->pool_hits, s->pool_misses, g_deferred_count,
                s->no_pic || (s->pics_out == 0 && s->aus_in >= 15));
        if (s->pics_out == 0 && s->aus_in >= 180) {
            g_zero_pic_streak++;
            fprintf(stderr, "cedar-vad: zero-picture session streak=%u\n", g_zero_pic_streak);
            if (g_zero_pic_streak >= 2) {
                fprintf(stderr, "cedar-vad: repeated zero-picture sessions; exiting for clean restart\n");
                fflush(stderr);
                _exit(3);
            }
        } else {
            g_zero_pic_streak = 0;
        }
    }
    s->aus_in = s->pics_out = s->delivered = s->evicted = s->copy_errors = 0;
    s->zero_copy = s->copied = s->direct_copied = s->held_pics = s->peak_held = s->peak_out = 0;
    s->sync_calls = s->sync_misses = 0;
    s->alloc_ns = s->map_ns = s->mem_ns = s->sync_ns = 0;
    s->pool_hits = s->pool_misses = 0;
    s->last_token = 0;
    s->flushed = 0;
    free(s->first_au);
    s->first_au = NULL;
    s->first_au_len = 0;
    s->first_token = 0;
    s->rescued = 0;
}

/* Move decoder/frame ownership out of a stack Session so the reaper can
 * destroy it later without touching the vendor library on the client thread. */
static int defer_session(Session *s)
{
    Deferred *d = calloc(1, sizeof(*d));
    if (!d) {
        fprintf(stderr, "cedar-vad: defer_session alloc failed; exiting\n");
        fflush(stderr);
        _exit(3);
    }
    d->dec = s->dec;
    d->inited = s->inited;
    d->mo = s->mo;
    d->n_fbm = s->n_fbm;
    memcpy(d->out, s->out, sizeof(d->out));
    memcpy(d->pool, s->pool, sizeof(d->pool));
    d->pool_n = s->pool_n;
    memcpy(d->fbm_mem, s->fbm_mem, sizeof(d->fbm_mem));
    memcpy(d->fbm_size, s->fbm_size, sizeof(d->fbm_size));
    d->born_ns = now_ns();
    s->dec = NULL;
    s->inited = 0;
    s->n_fbm = 0;
    s->pool_n = 0;
    memset(s->fbm_mem, 0, sizeof(s->fbm_mem));
    for (int i = 0; i < MAX_OUT; i++) {
        s->out[i].fd = -1;
        s->out[i].map = NULL;
        s->out[i].pic = NULL;
        s->out[i].token = 0;
        s->out[i].size = 0;
        s->out[i].sent = 0;
        s->out[i].leased = 0;
    }
    pthread_mutex_lock(&deferred_lock);
    d->next = g_deferred;
    g_deferred = d;
    g_deferred_count++;
    uint32_t pending = g_deferred_count;
    pthread_mutex_unlock(&deferred_lock);
    fprintf(stderr, "cedar-vad: deferred destroy queued (pending=%u)\n", pending);
    return 1;
}

static void *deferred_thread(void *arg)
{
    (void)arg;
    for (;;) {
        Deferred *d = NULL;
        pthread_mutex_lock(&deferred_lock);
        d = g_deferred;
        if (d) {
            g_deferred = d->next;
            g_deferred_count--;
            d->next = NULL;
        }
        pthread_mutex_unlock(&deferred_lock);
        if (!d) {
            usleep(200 * 1000);
            continue;
        }
        if (cedar_lock_ms(1500) == 0) {
            Session tmp;
            memset(&tmp, 0, sizeof(tmp));
            tmp.dec = d->dec;
            tmp.inited = d->inited;
            tmp.mo = d->mo;
            tmp.n_fbm = d->n_fbm;
            memcpy(tmp.out, d->out, sizeof(tmp.out));
            memcpy(tmp.pool, d->pool, sizeof(tmp.pool));
            tmp.pool_n = d->pool_n;
            memcpy(tmp.fbm_mem, d->fbm_mem, sizeof(tmp.fbm_mem));
            memcpy(tmp.fbm_size, d->fbm_size, sizeof(tmp.fbm_size));
            session_teardown_locked(&tmp);
            pthread_mutex_unlock(&cedar_lock);
            fprintf(stderr, "cedar-vad: deferred destroy ok age=%llu ms\n",
                    (unsigned long long)((now_ns() - d->born_ns) / 1000000));
            free(d);
        } else {
            uint64_t age_ms = (now_ns() - d->born_ns) / 1000000;
            if (age_ms > 10000) {
                fprintf(stderr, "cedar-vad: deferred destroy stuck %llu ms; exiting\n",
                        (unsigned long long)age_ms);
                fflush(stderr);
                _exit(3);
            }
            pthread_mutex_lock(&deferred_lock);
            d->next = g_deferred;
            g_deferred = d;
            g_deferred_count++;
            pthread_mutex_unlock(&deferred_lock);
            usleep(200 * 1000);
        }
    }
    return NULL;
}

static int session_clear(Session *s)
{
    if (cedar_lock_ms(3000) == 0) {
        session_teardown_locked(s);
        pthread_mutex_unlock(&cedar_lock);
        session_finish_stats(s);
        return 0;
    }
    fprintf(stderr, "cedar-vad: lock busy in session_clear; deferring destroy\n");
    int rc = defer_session(s);
    session_finish_stats(s);
    return rc;
}

/* Hand CedarX a pool of application-owned pictures (external FBM).  The vendor
 * picture pool is only 9 entries and ignores nFrameBufferNum, so owning the
 * buffers is what makes zero-copy export possible at all.
 *
 * Empirical recipe (see spike/spike_fbm.c): the VideoPicture must carry the
 * virtual planes AND the physical addresses, and SetVideoFbmBufRelease() must
 * NOT be called - it releases the pool and decoding stops. */
static void free_fbm(Session *s)
{
    for (int i = 0; i < s->n_fbm; i++) {
        if (s->fbm_mem[i] && s->mo && s->mo->pfree)
            s->mo->pfree(s->fbm_mem[i], NULL, NULL);
        s->fbm_mem[i] = NULL;
    }
    s->n_fbm = 0;
}

static int setup_fbm(Session *s, int width, int height)
{
    /* Opt-in until the vendor pool can cover a pipelined client (see P1 notes):
     * CedarX caps external FBM at 9 pictures while a 24-surface client keeps
     * ~12 frames in flight, so holding pictures stalls the decoder. */
    if (!getenv("CEDAR_VAD_ZEROCPY")) return -1;
    if (!cx.fbm_info || !cx.fbm_addr || !s->mo) return -1;
    FbmBufInfo *fbi = cx.fbm_info(s->dec);
    if (!fbi || fbi->nBufNum <= 0 || fbi->nBufNum > 16) {
        fprintf(stderr, "cedar-vad: FBM info unusable (n=%d)\n", fbi ? fbi->nBufNum : -1);
        return -1;
    }
    int w = fbi->nBufWidth > 0 ? fbi->nBufWidth : width;
    int h = fbi->nBufHeight > 0 ? fbi->nBufHeight : height;
    int ah = (h + 31) & ~31;
    int stride = w;
    uint32_t size = (uint32_t)stride * (uint32_t)ah * 3 / 2 + 4096;

    for (int i = 0; i < fbi->nBufNum; i++) {
        void *mem = s->mo->palloc((int)size, NULL, NULL);
        if (!mem) { fprintf(stderr, "cedar-vad: fbm palloc failed\n"); free_fbm(s); return -1; }
        VideoPicture *p = calloc(1, sizeof(*p));
        if (!p) { s->mo->pfree(mem, NULL, NULL); free_fbm(s); return -1; }
        p->pData0 = mem;
        p->pData1 = (char *)mem + (size_t)stride * ah;
        p->nBufFd = s->mo->get_fd_by_vir ? s->mo->get_fd_by_vir(mem) : -1;
        p->nBufSize = (int)size;
        p->nWidth = w;
        p->nHeight = h;
        p->nLineStride = stride;
        p->phyYBufAddr = (size_addr)s->mo->ve_get_phyaddr(mem);
        p->phyCBufAddr = (size_addr)s->mo->ve_get_phyaddr(p->pData1);
        if (!cx.fbm_addr(s->dec, p, 0)) {
            fprintf(stderr, "cedar-vad: SetVideoFbmBufAddress failed\n");
            s->mo->pfree(mem, NULL, NULL);
            free(p);
            free_fbm(s);
            return -1;
        }
        s->fbm_mem[i] = mem;
        s->fbm_size[i] = size;
        s->n_fbm = i + 1;
    }
    fprintf(stderr, "cedar-vad: external FBM: %d buffers %dx%d stride=%d size=%u\n",
            s->n_fbm, w, h, stride, size);
    return 0;
}

static int session_init(Session *s, int codec, int width, int height)
{
    if (s->inited && s->flushed) {
        /* A flushed decoder cannot take new input; rebuild it. */
        session_clear(s);
    }
    if (s->inited && s->codec == codec && s->width == width && s->height == height)
        return 0;
    if (s->inited) {
        if (session_clear(s) != 0)
            return -2;
    }
    VideoStreamInfo si;
    VConfig vc;
    memset(&si, 0, sizeof(si));
    memset(&vc, 0, sizeof(vc));
    si.eCodecFormat = codec == CEDAR_CODEC_HEVC ? VIDEO_CODEC_FORMAT_H265
                                                : VIDEO_CODEC_FORMAT_H264;
    si.nWidth = width;
    si.nHeight = height;
    si.nFrameRate = 60;
    /* Annex-B byte stream, not one "frame package" per submit: CedarX's H.264
     * decoder stalls after 1 frame in frame-package mode on A527. */
    si.bIsFramePackage = 0;

    vc.eOutputPixelFormat = PIXEL_FORMAT_NV12;
    vc.nFrameBufferNum = 24;
    vc.nDecodeSmoothFrameBufferNum = 8;
    vc.eCtlAfbcMode = DISABLE_AFBC_ALL_SIZE;
    vc.eCtlIptvMode = ENABLE_IPTV_JUST_SMALL_SIZE;
    vc.bSupportPallocBufBeforeDecode = 1;
    vc.memops = cx.memops ? cx.memops() : NULL;

    if (cedar_lock_ms(2000) != 0) return -1;
    ve_op_begin(5);
    s->dec = cx.create();
    int ret = s->dec ? cx.init(s->dec, &si, &vc) : -1;
    ve_op_end();
    if (ret != 0) {
        if (s->dec) { ve_op_begin(4); cx.destroy(s->dec); ve_op_end(); s->dec = NULL; }
        pthread_mutex_unlock(&cedar_lock);
        return -1;
    }
    pthread_mutex_unlock(&cedar_lock);
    s->codec = codec;
    s->width = width;
    s->height = height;
    s->inited = 1;
    s->mo = vc.memops;
    s->pool_pics = cx.empty_pic ? cx.empty_pic(s->dec, 0) : 0;
    if (s->mo && setup_fbm(s, width, height) != 0)
        fprintf(stderr, "cedar-vad: external FBM unavailable, using vendor pool\n");
    if (getenv("CEDAR_VAD_DEBUG"))
        fprintf(stderr, "cedar-vad: decoder init codec=%d %dx%d\n", codec, width, height);
    return 0;
}

static int pump(Session *s, int64_t want, int max_calls, int budget_ms)
{
    int got = 0;
    int idle = 0;
    int last_data = -1;
    uint64_t deadline = now_ns() + (uint64_t)budget_ms * 1000000ull;
    /* One VPU turn per access unit: Sunshine's encoder (another process) takes
     * the same lock per frame, so the single VE core is used by one job at a
     * time instead of two streams fighting over it. */
    int vpu_locked = vpu_lock_acquire();
    for (int i = 0; i < max_calls; i++) {
        if (now_ns() > deadline) break;
        uint64_t td = now_ns();
        ve_op_begin(1);
        int dr = cx.decode(s->dec, 0, 0, 0, 0);
        ve_op_end();
        s->dec_ns += now_ns() - td;
        s->dec_calls++;
        VideoPicture *pic;
        int drained = 0;
        while ((pic = cx.req_pic(s->dec, 0)) != NULL) {
            if (pic->nPts == want) got = 1;
            store_picture(s, pic);
            drained++;
        }
        if (drained) { s->aus_since_pic = 0; s->last_pic_ns = now_ns(); }
        if (got) break;
        /* Stop when the decoder stops making progress: no picture came out and
         * the amount of buffered bitstream did not change.  This covers both
         * "input fully consumed" and the common case of a residual few KB that
         * CedarX keeps parked (it will never consume those without new input).
         * Without this, every failed CEDAR_OP_SYNC burned hundreds of VPU calls
         * and the client's sync deadline expired behind the daemon's back. */
        int data = cx.data_size ? cx.data_size(s->dec, 0) : -1;
        if (!drained && dr == VDECODE_RESULT_NO_BITSTREAM && data == last_data) {
            if (++idle >= 4) break;
        } else {
            idle = 0;
        }
        last_data = data;
    }
    vpu_lock_release(vpu_locked);
    return got;
}

static int pump_direct_cur(Session *s, RegSurf *dst, int64_t *out_tok,
                           int max_calls, int budget_ms)
{
    int wrote = 0;
    int idle = 0;
    int last_data = -1;
    VideoPicture *latest = NULL;
    uint64_t deadline = now_ns() + (uint64_t)budget_ms * 1000000ull;
    int vpu_locked = vpu_lock_acquire();
    for (int i = 0; i < max_calls; i++) {
        if (now_ns() > deadline) break;
        uint64_t td = now_ns();
        ve_op_begin(1);
        int dr = cx.decode(s->dec, 0, 0, 0, 0);
        ve_op_end();
        s->dec_ns += now_ns() - td;
        s->dec_calls++;
        VideoPicture *pic;
        int drained = 0;
        while ((pic = cx.req_pic(s->dec, 0)) != NULL) {
            if (latest) cx.ret_pic(s->dec, latest);
            latest = pic;
            drained++;
        }
        if (drained) { s->aus_since_pic = 0; s->last_pic_ns = now_ns(); }
        int data = cx.data_size ? cx.data_size(s->dec, 0) : -1;
        if (!drained && dr == VDECODE_RESULT_NO_BITSTREAM && data == last_data) {
            if (++idle >= 4) break;
        } else {
            idle = 0;
        }
        last_data = data;
    }
    if (latest) {
        *out_tok = latest->nPts;
        if (copy_picture_to_reg(s, latest, dst) == 0) wrote = 1;
        cx.ret_pic(s->dec, latest);
    }
    vpu_lock_release(vpu_locked);
    return wrote;
}

static int pump_direct_tok(Session *s, int64_t *last_tok, int *fallback_queued,
                           int max_calls, int budget_ms)
{
    int written = 0;
    int idle = 0;
    int last_data = -1;
    *fallback_queued = 0;
    uint64_t deadline = now_ns() + (uint64_t)budget_ms * 1000000ull;
    int vpu_locked = vpu_lock_acquire();
    for (int i = 0; i < max_calls; i++) {
        if (now_ns() > deadline) break;
        uint64_t td = now_ns();
        ve_op_begin(1);
        int dr = cx.decode(s->dec, 0, 0, 0, 0);
        ve_op_end();
        s->dec_ns += now_ns() - td;
        s->dec_calls++;
        VideoPicture *pic;
        int drained = 0;
        while ((pic = cx.req_pic(s->dec, 0)) != NULL) {
            int32_t sid = tok_surf_lookup(s, pic->nPts);
            RegSurf *dst = sid ? find_reg_surf(s, sid) : NULL;
            if (dst) {
                if (copy_picture_to_reg(s, pic, dst) == 0) {
                    *last_tok = pic->nPts;
                    written++;
                }
                cx.ret_pic(s->dec, pic);
            } else {
                store_picture(s, pic);
                *fallback_queued = 1;
            }
            drained++;
        }
        if (drained) { s->aus_since_pic = 0; s->last_pic_ns = now_ns(); }
        int data = cx.data_size ? cx.data_size(s->dec, 0) : -1;
        if (!drained && dr == VDECODE_RESULT_NO_BITSTREAM && data == last_data) {
            if (++idle >= 4) break;
        } else {
            idle = 0;
        }
        last_data = data;
    }
    vpu_lock_release(vpu_locked);
    return written;
}

static int submit_au(Session *s, const uint8_t *data, size_t len, int64_t token);

/* Drain the vendor reorder pipeline.  CedarX only emits the last few frames
 * (the B-frame reorder window) after DecodeVideoStream() sees end-of-stream,
 * and a flushed decoder accepts no further input, so this is a terminal
 * operation for the session.
 *
 * Each submitted AU already ends with a start code (see submit_au), so the
 * last picture is delimited; the additional access-unit delimiter below tells
 * the parser that a fresh unit starts, which also ends the stream cleanly. */
static int flush_session(Session *s)
{
    if (!s->inited || s->flushed) return 0;
    static const uint8_t aud_h264[] = { 0x00, 0x00, 0x00, 0x01, 0x09, 0xF0 };
    static const uint8_t aud_hevc[] = { 0x00, 0x00, 0x00, 0x01, 0x46, 0x01, 0x50 };
    const uint8_t *aud = s->codec == CEDAR_CODEC_HEVC ? aud_hevc : aud_h264;
    size_t aud_len = s->codec == CEDAR_CODEC_HEVC ? sizeof(aud_hevc) : sizeof(aud_h264);
    if (submit_au(s, aud, aud_len, s->last_token + 1) != 0)
        fprintf(stderr, "cedar-vad: flush marker submit failed\n");

    int idle = 0;
    uint64_t deadline = now_ns() + (uint64_t)PUMP_BUDGET_DECODE_MS * 4 * 1000000ull;
    int vpu_locked = vpu_lock_acquire();
    for (int i = 0; i < MAX_FLUSH; i++) {
        if (now_ns() > deadline) {
            fprintf(stderr, "cedar-vad: flush budget exhausted\n");
            break;
        }
        ve_op_begin(6);
        int dr = cx.decode(s->dec, 1, 0, 0, 0);
        ve_op_end();
        VideoPicture *pic;
        int drained = 0;
        while ((pic = cx.req_pic(s->dec, 0)) != NULL) {
            store_picture(s, pic);
            drained++;
        }
        if (drained) {
            idle = 0;
        } else if (dr == VDECODE_RESULT_NO_BITSTREAM) {
            /* Some codecs report end-of-stream a few times before the last
             * reordered pictures appear; require several quiet rounds. */
            if (++idle >= 32) break;
        } else {
            idle = 0;
        }
    }
    vpu_lock_release(vpu_locked);
    s->flushed = 1;
    if (getenv("CEDAR_VAD_DEBUG"))
        fprintf(stderr, "cedar-vad: flushed, %u frames out total\n", s->pics_out);
    return 0;
}

static int find_out(Session *s, int64_t token, int *idx)
{
    for (int i = 0; i < MAX_OUT; i++) {
        if ((s->out[i].fd >= 0 || s->out[i].pic) && s->out[i].token == token) {
            *idx = i; return 0;
        }
    }
    return -1;
}

static int find_oldest_undelivered(Session *s, int *idx)
{
    int best = -1;
    int64_t oldest = 0;
    for (int i = 0; i < MAX_OUT; i++) {
        if ((s->out[i].fd < 0 && !s->out[i].pic) || s->out[i].sent || s->out[i].leased)
            continue;
        if (best < 0 || s->out[i].token < oldest) {
            best = i;
            oldest = s->out[i].token;
        }
    }
    if (best < 0) return -1;
    *idx = best;
    return 0;
}

static uint32_t count_undelivered(Session *s)
{
    uint32_t n = 0;
    for (int i = 0; i < MAX_OUT; i++) {
        if ((s->out[i].fd >= 0 || s->out[i].pic) && !s->out[i].sent && !s->out[i].leased)
            n++;
    }
    return n;
}

static int count_leased_copy(Session *s)
{
    int n = 0;
    for (int i = 0; i < MAX_OUT; i++) {
        if (s->out[i].fd >= 0 && s->out[i].leased) n++;
    }
    return n;
}

static int send_reply(int fd, int status, const FrameOut *out, int send_fd, uint32_t more_pending)
{
    CedarReply r;
    memset(&r, 0, sizeof(r));
    r.magic = CEDAR_IPC_MAGIC;
    r.version = CEDAR_IPC_VERSION;
    r.status = status;
    if (out) {
        r.width = out->width;
        r.height = out->height;
        r.size = out->size;
        r.stride = out->stride;
        r.uv_offset = out->uv_offset;
        r.reserved[0] = (uint32_t)out->token;
        r.reserved[1] = (uint32_t)((uint64_t)out->token >> 32);
        r.reserved[2] = more_pending;
    }
    struct iovec iov = { .iov_base = &r, .iov_len = sizeof(r) };
    char cbuf[CMSG_SPACE(sizeof(int))];
    struct msghdr msg;
    memset(&msg, 0, sizeof(msg));
    msg.msg_iov = &iov;
    msg.msg_iovlen = 1;
    if (send_fd && out && out->fd >= 0) {
        msg.msg_control = cbuf;
        msg.msg_controllen = sizeof(cbuf);
        struct cmsghdr *c = CMSG_FIRSTHDR(&msg);
        c->cmsg_level = SOL_SOCKET;
        c->cmsg_type = SCM_RIGHTS;
        c->cmsg_len = CMSG_LEN(sizeof(int));
        memcpy(CMSG_DATA(c), &out->fd, sizeof(int));
    }
    while (sendmsg(fd, &msg, MSG_NOSIGNAL) < 0) {
        if (errno == EINTR) continue;
        return -1;
    }
    return 0;
}

static int submit_bytes(Session *s, const uint8_t *data, size_t len, int64_t token)
{
    size_t off = 0;
    while (off < len) {
        char *buf = NULL, *ring = NULL;
        int bufsz = 0, ringsz = 0;
        int want = (int)(len - off);
        ve_op_begin(7);
        int sb_rc = cx.req_sb(s->dec, want, &buf, &bufsz, &ring, &ringsz, 0);
        ve_op_end();
        if (sb_rc != 0 || !buf || bufsz <= 0) return -1;
        int cap = bufsz + (ringsz > 0 ? ringsz : 0);
        int n = want < cap ? want : cap;
        int w1 = n < bufsz ? n : bufsz;
        memcpy(buf, data + off, (size_t)w1);
        if (n > w1 && ring) memcpy(ring, data + off + w1, (size_t)(n - w1));
        VideoStreamDataInfo di;
        memset(&di, 0, sizeof(di));
        di.pData = buf;
        di.nLength = n;
        di.bIsFirstPart = 1;
        di.bIsLastPart = 1;
        di.nStreamIndex = 0;
        di.bValid = 1;
        di.nPts = token;
        ve_op_begin(8);
        int sub_rc = cx.submit(s->dec, &di, 0);
        ve_op_end();
        if (sub_rc != 0) return -1;
        off += (size_t)n;
    }
    return 0;
}

/* Submit one access unit followed by a bare start code.  An Annex-B NAL is
 * only terminated by the next start code, so without this the decoder keeps
 * the last AU buffered until more input arrives: a client that decodes a
 * single frame (SDL's test decode) would never get its picture, and every
 * stream would lose its final frame.  The extra start code is inert; it just
 * delimits the NAL that precedes it. */
static int submit_au(Session *s, const uint8_t *data, size_t len, int64_t token)
{
    static const uint8_t start_code[4] = { 0x00, 0x00, 0x00, 0x01 };
    if (submit_bytes(s, data, len, token) != 0) return -1;
    return submit_bytes(s, start_code, sizeof(start_code), token);
}

static void deliver(int fd, Session *s, int64_t token, int flags)
{
    int idx = -1;
    int found = (flags & CEDAR_FLAG_ANY_READY)
                    ? find_oldest_undelivered(s, &idx)
                    : find_out(s, token, &idx);
    if (found != 0) {
        send_reply(fd, CEDAR_REPLY_EAGAIN, NULL, 0, 0);
        return;
    }
    uint32_t undel = count_undelivered(s);
    uint32_t more = undel > 0 ? undel - 1 : 0;
    if (s->out[idx].pic) {
        /* Zero-copy: hand out the vendor picture's own dma-buf and keep the
         * picture held until the client releases the token. */
        struct dma_buf_sync zs;
        memset(&zs, 0, sizeof(zs));
        zs.flags = DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ;
        ioctl(s->out[idx].pic->nBufFd, DMA_BUF_IOCTL_SYNC, &zs);
        zs.flags = DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ;
        ioctl(s->out[idx].pic->nBufFd, DMA_BUF_IOCTL_SYNC, &zs);
        int dfd = dup(s->out[idx].pic->nBufFd);
        if (dfd < 0) {
            fprintf(stderr, "cedar-vad: dup(picture fd) failed\n");
            send_reply(fd, CEDAR_REPLY_ERROR, NULL, 0, 0);
            return;
        }
        FrameOut tmp = s->out[idx];
        tmp.fd = dfd;
        int r = send_reply(fd, CEDAR_REPLY_OK, &tmp, 1, more);
        close(dfd);
        if (r < 0) return;
        s->out[idx].sent = 1;
        s->out[idx].leased = 1;
        s->delivered++;
        return;
    }
    if ((flags & CEDAR_FLAG_LEASE) && count_leased_copy(s) < MAX_LEASED_COPY) {
        if (send_reply(fd, CEDAR_REPLY_OK, &s->out[idx], 1, more) < 0) return;
        s->out[idx].sent = 1;
        s->out[idx].leased = 1;
        s->delivered++;
        return;
    }
    send_reply(fd, CEDAR_REPLY_OK, &s->out[idx], 1, more);
    s->delivered++;
    pthread_mutex_lock(&cedar_lock);
    out_release(s, idx);
    pthread_mutex_unlock(&cedar_lock);
}

static int make_payload_memfd(const char *name, const void *data, size_t len)
{
    int fd = memfd_create(name, MFD_CLOEXEC);
    if (fd < 0) return -1;
    const uint8_t *p = (const uint8_t *)data;
    size_t off = 0;
    while (off < len) {
        ssize_t w = write(fd, p + off, len - off);
        if (w < 0) {
            if (errno == EINTR) continue;
            int e = errno;
            close(fd);
            errno = e;
            return -1;
        }
        off += (size_t)w;
    }
    return fd;
}

static int read_fd_exact(int fd, uint8_t *dst, size_t len)
{
    size_t off = 0;
    while (off < len) {
        ssize_t got = pread(fd, dst + off, len - off, (off_t)off);
        if (got < 0) {
            if (errno == EINTR) continue;
            return -1;
        }
        if (got == 0) return -1;
        off += (size_t)got;
    }
    return 0;
}

static int g_sessions; /* live client sessions, protected by cedar_lock */

#define MAX_SESSIONS 4

static void *client_thread(void *arg)
{
    int fd = (int)(intptr_t)arg;
    Session s;
    memset(&s, 0, sizeof(s));
    for (int i = 0; i < MAX_OUT; i++) s.out[i].fd = -1;
    for (int i = 0; i < MAX_REG_SURFS; i++) s.reg[i].fd = -1;
    uint8_t *rx = malloc(sizeof(CedarMsg) + (4u << 20));
    if (!rx) { close(fd); return NULL; }

    for (;;) {
        CedarMsg m;
        char cbuf[CMSG_SPACE(sizeof(int))];
        struct iovec iov = { .iov_base = rx, .iov_len = sizeof(CedarMsg) + (4u << 20) };
        struct msghdr msg;
        memset(&msg, 0, sizeof(msg));
        msg.msg_iov = &iov;
        msg.msg_iovlen = 1;
        msg.msg_control = cbuf;
        msg.msg_controllen = sizeof(cbuf);
        ssize_t n = recvmsg(fd, &msg, 0);
        int in_fd = -1;
        if (n > 0) {
            for (struct cmsghdr *c = CMSG_FIRSTHDR(&msg); c; c = CMSG_NXTHDR(&msg, c)) {
                if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_RIGHTS) {
                    memcpy(&in_fd, CMSG_DATA(c), sizeof(int));
                }
            }
        }
        if (n <= 0) { if (in_fd >= 0) close(in_fd); break; }
        if ((size_t)n < sizeof(m)) { if (in_fd >= 0) close(in_fd); break; }
        memcpy(&m, rx, sizeof(m));
        if (m.magic != CEDAR_IPC_MAGIC || m.payload_len > (8u << 20) ||
            (!(m.flags & CEDAR_FLAG_PAYLOAD_FD) &&
             (size_t)n < sizeof(m) + m.payload_len)) {
            if (in_fd >= 0) close(in_fd);
            break;
        }
        uint8_t *payload = rx + sizeof(m);
        int keep_fd = (m.op == CEDAR_OP_REG_SURFACE) ||
                      (m.op == CEDAR_OP_DECODE && (m.flags & CEDAR_FLAG_PAYLOAD_FD));
        if (!keep_fd && in_fd >= 0) {
            close(in_fd);
            in_fd = -1;
        }

        if (m.op == CEDAR_OP_HELLO) {
            /* Admission control: at most MAX_SESSIONS decoders at once.  The
             * board cannot sustain more, and the old behaviour (accept, then
             * starve) ended in an OOM kill. */
            pthread_mutex_lock(&cedar_lock);
            int busy = g_sessions >= MAX_SESSIONS;
            if (!busy) g_sessions++;
            pthread_mutex_unlock(&cedar_lock);
            if (busy) {
                fprintf(stderr, "cedar-vad: reject session (%d already active)\n",
                        MAX_SESSIONS);
                send_reply(fd, CEDAR_REPLY_BUSY, NULL, 0, 0);
                break;
            }
            s.admitted = 1;
            s.start_ns = now_ns();
            CedarReply hr;
            memset(&hr, 0, sizeof(hr));
            hr.magic = CEDAR_IPC_MAGIC;
            hr.version = CEDAR_IPC_VERSION;
            hr.op = CEDAR_OP_HELLO;
            hr.status = CEDAR_REPLY_OK;
            hr.width = g_dec_max_w;
            hr.height = g_dec_max_h;
            hr.reserved[0] = (uint32_t)g_enc_max_w;
            hr.reserved[1] = (uint32_t)g_enc_max_h;
            struct iovec hiov = { .iov_base = &hr, .iov_len = sizeof(hr) };
            struct msghdr hmsg;
            memset(&hmsg, 0, sizeof(hmsg));
            hmsg.msg_iov = &hiov;
            hmsg.msg_iovlen = 1;
            while (sendmsg(fd, &hmsg, MSG_NOSIGNAL) < 0 && errno == EINTR) {}

        } else if (m.op == CEDAR_OP_DECODE) {
            uint8_t *fd_buf = NULL;
            const uint8_t *au_ptr = payload;
            if (m.flags & CEDAR_FLAG_PAYLOAD_FD) {
                if (in_fd < 0 || m.payload_len == 0 || m.payload_len > (8u << 20)) {
                    if (in_fd >= 0) { close(in_fd); in_fd = -1; }
                    send_reply(fd, CEDAR_REPLY_ERROR, NULL, 0, 0);
                    continue;
                }
                fd_buf = malloc(m.payload_len);
                int rrc = fd_buf ? read_fd_exact(in_fd, fd_buf, m.payload_len) : -1;
                close(in_fd);
                in_fd = -1;
                if (rrc != 0) {
                    free(fd_buf);
                    send_reply(fd, CEDAR_REPLY_ERROR, NULL, 0, 0);
                    continue;
                }
                au_ptr = fd_buf;
            }
            int ir = session_init(&s, m.codec, m.width, m.height);
            if (ir == -2) {
                free(fd_buf);
                send_reply(fd, CEDAR_REPLY_EAGAIN, NULL, 0, 0);
                continue;
            }
            if (ir < 0) {
                free(fd_buf);
                send_reply(fd, CEDAR_REPLY_ERROR, NULL, 0, 0);
                continue;
            }
            const char *dump = getenv("CEDAR_VAD_DUMP_AU");
            if (dump && s.aus_in < 6) {
                fprintf(stderr, "cedar-vad: AU[%u] token=%lld len=%u codec=%d %dx%d\n",
                        s.aus_in, (long long)m.token, m.payload_len, m.codec,
                        m.width, m.height);
                FILE *df = fopen(dump, "ab");
                if (df) {
                    uint32_t n32 = m.payload_len;
                    fwrite(&n32, 4, 1, df);
                    fwrite(au_ptr, 1, m.payload_len, df);
                    fclose(df);
                }
            }
            if (cedar_lock_ms(2000) != 0) {
                /* Another session is wedged inside the vendor library; tell
                 * this client to retry instead of blocking it forever. */
                free(fd_buf);
                send_reply(fd, CEDAR_REPLY_EAGAIN, NULL, 0, 0);
                continue;
            }
            int direct_cur = (m.flags & CEDAR_FLAG_DIRECT_CUR) != 0;
            int direct_tok = (m.flags & CEDAR_FLAG_DIRECT_TOK) != 0;
            int direct_wrote = 0;
            int64_t direct_out_tok = 0;
            int fallback_queued = 0;
            RegSurf *direct_dst = direct_cur ? find_reg_surf(&s, m.surface) : NULL;
            int r = submit_au(&s, au_ptr, m.payload_len, m.token);
            if (r == 0) {
                if (s.aus_in == 0) {
                    free(s.first_au);
                    s.first_au = malloc(m.payload_len ? m.payload_len : 1);
                    if (s.first_au) {
                        memcpy(s.first_au, au_ptr, m.payload_len);
                        s.first_au_len = m.payload_len;
                        s.first_token = m.token;
                    }
                }
                free(fd_buf);
                fd_buf = NULL;
                s.aus_in++;
                s.aus_since_pic++;
                s.last_token = m.token;
                if (direct_dst) {
                    direct_wrote = pump_direct_cur(&s, direct_dst, &direct_out_tok,
                                                   MAX_PUMP, PUMP_BUDGET_DECODE_MS);
                } else if (direct_tok) {
                    tok_surf_record(&s, m.token, m.surface);
                    direct_wrote = pump_direct_tok(&s, &direct_out_tok, &fallback_queued,
                                                   MAX_PUMP, PUMP_BUDGET_DECODE_MS);
                } else {
                    pump(&s, m.token, MAX_PUMP, PUMP_BUDGET_DECODE_MS);
                }
            }
            free(fd_buf);
            fd_buf = NULL;
            /* Poisoned decoder: AUs keep arriving but CedarX has not produced a
             * picture for a long time (typical after a VPU hiccup / decoder
             * re-init mid-GOP).  Rebuild it instead of hammering it forever. */
            if (r == 0 && s.inited && s.aus_since_pic > 180) {
                fprintf(stderr, "cedar-vad: no picture for %u AUs, rebuilding decoder\n",
                        s.aus_since_pic);
                session_teardown_locked(&s);
                s.rebuilt++;
                s.aus_since_pic = 0;
            }
            pthread_mutex_unlock(&cedar_lock);
            if (r != 0) {
                send_reply(fd, CEDAR_REPLY_ERROR, NULL, 0, 0);
                continue;
            }
            if (getenv("CEDAR_VAD_DEBUG"))
                fprintf(stderr, "cedar-vad: decode token=%lld pics=%u data=%d\n",
                        (long long)m.token, s.pics_out,
                        (s.dec && cx.data_size) ? cx.data_size(s.dec, 0) : -1);
            if (direct_dst || (direct_tok && !fallback_queued)) {
                CedarReply dr;
                memset(&dr, 0, sizeof(dr));
                dr.magic = CEDAR_IPC_MAGIC;
                dr.version = CEDAR_IPC_VERSION;
                if (direct_wrote > 0) {
                    dr.status = CEDAR_REPLY_OK;
                    dr.reserved[0] = (uint32_t)direct_out_tok;
                    dr.reserved[1] = (uint32_t)((uint64_t)direct_out_tok >> 32);
                    dr.reserved[2] = 0;
                    dr.reserved[3] = CEDAR_REPLY_DIRECT;
                } else {
                    dr.status = CEDAR_REPLY_EAGAIN;
                }
                struct iovec diov = { .iov_base = &dr, .iov_len = sizeof(dr) };
                struct msghdr dmsg;
                memset(&dmsg, 0, sizeof(dmsg));
                dmsg.msg_iov = &diov;
                dmsg.msg_iovlen = 1;
                while (sendmsg(fd, &dmsg, MSG_NOSIGNAL) < 0 && errno == EINTR) {}
                continue;
            }
            deliver(fd, &s, m.token, m.flags);
        } else if (m.op == CEDAR_OP_SYNC) {
            if (m.flags & CEDAR_FLAG_NONBLOCK) {
                deliver(fd, &s, m.token, m.flags);
                continue;
            }
            int idx = -1;
            s.sync_calls++;
            if (find_out(&s, m.token, &idx) != 0) s.sync_misses++;
            if (cedar_lock_ms(2000) != 0) {
                send_reply(fd, CEDAR_REPLY_EAGAIN, NULL, 0, 0);
                continue;
            }
            if (!s.flushed && find_out(&s, m.token, &idx) != 0) {
                /* Short pump only: the client keeps submitting access units
                 * (FFmpeg decodes on another thread) and those DECODE messages
                 * queue behind this request.  A long pump starves them and the
                 * sync deadline expires while the daemon is still spinning. */
                pump(&s, m.token, MAX_PUMP_SYNC, PUMP_BUDGET_SYNC_MS);
            }
            /* Single-frame decode (SDL's test decode, a one-picture stream):
             * CedarX will not emit a picture until it sees more input or
             * end-of-stream, so the first frame of a session would never
             * become syncable.  Submit that same access unit once more; it
             * supplies the "next" unit the parser needs and the picture for
             * the original token appears.  Only ever done for the very first
             * AU of a session, so a real stream is unaffected. */
            if (find_out(&s, m.token, &idx) != 0 && !s.rescued && !s.flushed &&
                s.aus_in == 1 && s.first_au && m.token == s.first_token) {
                int64_t dup_token = m.token + (1LL << 40);
                if (submit_au(&s, s.first_au, s.first_au_len, dup_token) == 0) {
                    pump(&s, m.token, MAX_PUMP, PUMP_BUDGET_DECODE_MS);
                    s.rescued = 1;
                    if (getenv("CEDAR_VAD_DEBUG"))
                        fprintf(stderr, "cedar-vad: single-frame rescue for token %lld\n",
                                (long long)m.token);
                }
            }
            pthread_mutex_unlock(&cedar_lock);
            if (getenv("CEDAR_VAD_DEBUG")) {
                int newer = 0;
                for (int i = 0; i < MAX_OUT; i++)
                    if ((s.out[i].fd >= 0 || s.out[i].pic) && s.out[i].token > m.token &&
                        s.out[i].token < (1LL << 40)) newer = 1;
                fprintf(stderr, "cedar-vad: sync token=%lld found=%d newer=%d aus=%u pics=%u data=%d\n",
                        (long long)m.token, find_out(&s, m.token, &idx) == 0, newer,
                        s.aus_in, s.pics_out,
                        (s.dec && cx.data_size) ? cx.data_size(s.dec, 0) : -1);
            }
            deliver(fd, &s, m.token, m.flags);
        } else if (m.op == CEDAR_OP_FLUSH) {
            if (cedar_lock_ms(2000) == 0) {
                flush_session(&s);
                pthread_mutex_unlock(&cedar_lock);
                send_reply(fd, CEDAR_REPLY_OK, NULL, 0, 0);
            } else {
                send_reply(fd, CEDAR_REPLY_EAGAIN, NULL, 0, 0);
            }
        } else if (m.op == CEDAR_OP_RELEASE) {
            if (cedar_lock_ms(2000) == 0) {
                int idx = -1;
                if (find_out(&s, m.token, &idx) == 0) out_release(&s, idx);
                pthread_mutex_unlock(&cedar_lock);
                send_reply(fd, CEDAR_REPLY_OK, NULL, 0, 0);
            } else {
                send_reply(fd, CEDAR_REPLY_EAGAIN, NULL, 0, 0);
            }
        } else if (m.op == CEDAR_OP_REG_SURFACE) {
            if (in_fd >= 0 && m.payload_len >= sizeof(CedarSurfaceInfo)) {
                CedarSurfaceInfo si;
                memcpy(&si, payload, sizeof(si));
                int rc = reg_add(&s, m.surface, in_fd, m.width, m.height,
                                 si.size, si.stride, si.uv_offset);
                send_reply(fd, rc == 0 ? CEDAR_REPLY_OK : CEDAR_REPLY_ERROR, NULL, 0, 0);
            } else {
                if (in_fd >= 0) close(in_fd);
                send_reply(fd, CEDAR_REPLY_ERROR, NULL, 0, 0);
            }
        } else if (m.op == CEDAR_OP_UNREG_SURFACE) {
            if (s.enc.mo && enc_lock_ms(2000) == 0) {
                reg_remove(&s, m.surface);
                enc_unlock();
            } else {
                reg_remove(&s, m.surface);
            }
            send_reply(fd, CEDAR_REPLY_OK, NULL, 0, 0);
        } else if (m.op == CEDAR_OP_ENC_PROBE) {
            int ok = enc_probe_codec(m.codec);
            send_reply(fd, ok ? CEDAR_REPLY_OK : CEDAR_REPLY_ERROR, NULL, 0, 0);
        } else if (m.op == CEDAR_OP_ENC_CREATE) {
            int rc = enc_session_create(&s, m.codec, m.width, m.height);
            send_reply(fd, rc == 0 ? CEDAR_REPLY_OK : CEDAR_REPLY_ERROR, NULL, 0, 0);
        } else if (m.op == CEDAR_OP_ENC_SEQ) {
            if (m.payload_len >= sizeof(CedarEncSeq)) {
                CedarEncSeq es;
                memcpy(&es, payload, sizeof(es));
                enc_session_seq(&s, es.bitrate, es.fps, es.gop);
            }
            send_reply(fd, CEDAR_REPLY_OK, NULL, 0, 0);
        } else if (m.op == CEDAR_OP_ENC_FRAME) {
            RegSurf *sf = find_reg_surf(&s, m.surface);
            uint32_t bs_len = 0;
            int rc = -1;
            if (sf && enc_lock_ms(2000) == 0) {
                int vpu_locked = (g_ve_mode == VE_MODE_SHARED) ? vpu_lock_acquire() : 0;
                rc = enc_session_frame_locked(&s, sf,
                                              (m.flags & CEDAR_ENC_FLAG_FORCE_IDR) != 0,
                                              &bs_len);
                if (g_ve_mode == VE_MODE_SHARED) vpu_lock_release(vpu_locked);
                enc_unlock();
            }
            if (rc == 0 && bs_len > 0 && s.enc.bs_buf) {
                CedarReply er;
                memset(&er, 0, sizeof(er));
                er.magic = CEDAR_IPC_MAGIC;
                er.version = CEDAR_IPC_VERSION;
                er.op = CEDAR_OP_ENC_FRAME;
                er.status = CEDAR_REPLY_OK;
                er.size = bs_len;
                ssize_t sent = -1;
                if (bs_len > CEDAR_IPC_INLINE_MAX) {
                    int mfd = make_payload_memfd("cedar-bs", s.enc.bs_buf, bs_len);
                    if (mfd >= 0) {
                        er.reserved[3] = CEDAR_REPLY_PAYLOAD_FD;
                        struct iovec eiov = { .iov_base = &er, .iov_len = sizeof(er) };
                        char cbuf[CMSG_SPACE(sizeof(int))];
                        struct msghdr emsg;
                        memset(&emsg, 0, sizeof(emsg));
                        emsg.msg_iov = &eiov;
                        emsg.msg_iovlen = 1;
                        emsg.msg_control = cbuf;
                        emsg.msg_controllen = sizeof(cbuf);
                        struct cmsghdr *c = CMSG_FIRSTHDR(&emsg);
                        c->cmsg_level = SOL_SOCKET;
                        c->cmsg_type = SCM_RIGHTS;
                        c->cmsg_len = CMSG_LEN(sizeof(int));
                        memcpy(CMSG_DATA(c), &mfd, sizeof(int));
                        while ((sent = sendmsg(fd, &emsg, MSG_NOSIGNAL)) < 0 && errno == EINTR) {}
                        int se = errno;
                        close(mfd);
                        errno = se;
                    } else {
                        fprintf(stderr, "cedar-vad: enc memfd failed (len=%u errno=%d)\n",
                                bs_len, errno);
                    }
                } else {
                    struct iovec eiov[2] = {
                        { .iov_base = &er, .iov_len = sizeof(er) },
                        { .iov_base = s.enc.bs_buf, .iov_len = bs_len },
                    };
                    struct msghdr emsg;
                    memset(&emsg, 0, sizeof(emsg));
                    emsg.msg_iov = eiov;
                    emsg.msg_iovlen = 2;
                    while ((sent = sendmsg(fd, &emsg, MSG_NOSIGNAL)) < 0 && errno == EINTR) {}
                }
                if (sent < 0) {
                    fprintf(stderr, "cedar-vad: enc reply send failed (len=%u errno=%d)\n",
                            bs_len, errno);
                    send_reply(fd, CEDAR_REPLY_ERROR, NULL, 0, 0);
                }
            } else {
                send_reply(fd, CEDAR_REPLY_ERROR, NULL, 0, 0);
            }
        } else if (m.op == CEDAR_OP_ENC_DESTROY) {
            if (enc_lock_ms(2000) == 0) {
                enc_session_destroy_locked(&s);
                enc_unlock();
            }
            send_reply(fd, CEDAR_REPLY_OK, NULL, 0, 0);
        } else if (m.op == CEDAR_OP_DESTROY) {
            session_clear(&s);
            if (enc_lock_ms(2000) == 0) {
                enc_session_destroy_locked(&s);
                enc_unlock();
            }
            reg_clear(&s);
            send_reply(fd, CEDAR_REPLY_OK, NULL, 0, 0);
        } else {
            send_reply(fd, CEDAR_REPLY_ERROR, NULL, 0, 0);
        }
    }
    session_clear(&s);
    if (enc_lock_ms(2000) == 0) {
        enc_session_destroy_locked(&s);
        enc_unlock();
    }
    reg_clear(&s);
    free(rx);
    close(fd);
    if (s.admitted) {
        pthread_mutex_lock(&cedar_lock);
        if (g_sessions > 0) g_sessions--;
        pthread_mutex_unlock(&cedar_lock);
    }
    return NULL;
}

int main(int argc, char **argv)
{
    const char *sockpath = argc > 1 ? argv[1] : CEDAR_IPC_SOCKET_USER;
    if (cedar_load() < 0) return 1;
    ve_detect_mode();
    ve_detect_caps();
    signal(SIGPIPE, SIG_IGN);

    int lfd = socket(AF_UNIX, SOCK_SEQPACKET, 0);
    if (lfd < 0) return 1;
    struct sockaddr_un addr;
    memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    snprintf(addr.sun_path, sizeof(addr.sun_path), "%s", sockpath);
    unlink(sockpath);
    if (bind(lfd, (struct sockaddr *)&addr, sizeof(addr)) < 0) return 1;
    chmod(sockpath, 0660);
    if (listen(lfd, 8) < 0) return 1;
    fprintf(stderr, "cedar-vad: listening on %s\n", sockpath);

    /* Create /run/cedar-vad/vpu.lock now, owned by this service (video group),
     * so Sunshine can open it too. */
    vpu_lock_ensure();

    /* A wedged VE job cannot be cancelled: exit and let systemd restart. */
    pthread_t wd;
    if (pthread_create(&wd, NULL, watchdog_thread, NULL) == 0)
        pthread_detach(wd);

    pthread_t dr;
    if (pthread_create(&dr, NULL, deferred_thread, NULL) == 0)
        pthread_detach(dr);

    for (;;) {
        int fd = accept(lfd, NULL, NULL);
        if (fd < 0) {
            if (errno == EINTR) continue;
            break;
        }
        pthread_t th;
        if (pthread_create(&th, NULL, client_thread, (void *)(intptr_t)fd) != 0) {
            close(fd);
            continue;
        }
        pthread_detach(th);
    }
    close(lfd);
    unlink(sockpath);
    return 0;
}
