/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * cedar_encoder.c - VA-API encode backend over the vendor libvencoder.
 *
 * This file is #included by cedar_drv_video.c so the encoder shares the same
 * driver state and .so as the decoder: "in-process vendor library + VA-API\n * front end", no daemon on the encode path.
 *
 * Input frames are handed to the VPU by physical address: the VA surface's
 * dma-buf is resolved with memops->get_phy_by_fd(), so encoding never copies
 * the NV12 frame (validated in spike/spike_enc.c).
 */

#include <va/va.h>
#include <va/va_enc_h264.h>
#include <va/va_enc_hevc.h>
#include <dlfcn.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include "vencoder.h"
#include "sc_interface.h"

typedef struct {
    void *lib, *mlib;
    struct ScMemOpsS *mo;
    VideoEncoder *enc;
    int w, h;
    int stride;             /* surface stride (16-aligned width), 0 until first frame */
    int fps, bitrate, gop;
    int pending_bitrate;
    int pending_fps;
    int inited;
    int codec;              /* VENC_CODEC_H264 / VENC_CODEC_H265 */
    int sps_sent;
    int frames;
    /* Set when the VA context is destroyed.  The VPU teardown (VideoEncUnInit)
     * is handed to the retire thread instead of blocking Sunshine's session
     * thread; no new job may be queued once this is set. */
    volatile int dying;
    VencInputBuffer in;
    /* staging buffer, only used if get_phy_by_fd() cannot resolve a surface */
    void *stage;
    uint32_t stage_size;
} CedarEnc;

typedef struct {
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
    struct ScMemOpsS *(*memops)(void);
} VencApi;

static VencApi g_venc;
static int g_venc_loaded;

static int enc_load(void)
{
    if (g_venc_loaded) return 0;
    void *lib = dlopen("libvencoder.so", RTLD_NOW);
    if (!lib) {
        fprintf(stderr, "cedar_va: encode: %s\n", dlerror());
        return -1;
    }
    void *mlib = dlopen("libMemAdapter.so", RTLD_NOW);
    if (!mlib) {
        fprintf(stderr, "cedar_va: encode: %s\n", dlerror());
        return -1;
    }
#define VSYM(f, n) *(void **)(&g_venc.f) = dlsym(lib, n); \
    if (!g_venc.f) { fprintf(stderr, "cedar_va: encode: missing %s\n", n); return -1; }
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
    *(void **)(&g_venc.memops) = dlsym(mlib, "MemAdapterGetOpsS");
    if (!g_venc.memops) {
        fprintf(stderr, "cedar_va: encode: no MemAdapterGetOpsS\n");
        return -1;
    }
    g_venc_loaded = 1;
    return 0;
}

static void enc_setup_params(CedarEnc *e, VencH264Param *hp)
{
    memset(hp, 0, sizeof(*hp));
    hp->sProfileLevel.nProfile = VENC_H264ProfileHigh;
    hp->sProfileLevel.nLevel = VENC_H264Level41;
    hp->bEntropyCodingCABAC = 1;
    hp->sQPRange.nMinqp = 20;
    hp->sQPRange.nMaxqp = 50;
    hp->nFramerate = e->fps;
    hp->nSrcFramerate = e->fps;
    hp->nBitrate = e->bitrate;
    hp->nMaxKeyInterval = e->gop;
    hp->nCodingMode = VENC_FRAME_CODING;
    hp->sGopParam.bUseGopCtrlEn = 1;
    hp->sGopParam.eGopMode = AW_NORMALP;
    hp->sRcParam.eRcMode = AW_CBR;
}

/*
 * Probe what the vendor encoder can actually do.  On the A527 (ic 12011) the
 * H.265 encoder refuses to open ("the driver do not support the ic"), so the
 * driver must not advertise EncSlice for HEVC or FFmpeg would pick it and fail.
 */
static int g_h265_ok = -1;
static int enc_supports(int codec)
{
    if (codec != VENC_CODEC_H265) return 1;
    if (g_h265_ok >= 0) return g_h265_ok;
    if (enc_load() != 0) { g_h265_ok = 0; return 0; }
    struct ScMemOpsS *mo = g_venc.memops();
    if (mo && mo->open) mo->open();
    VideoEncoder *t = g_venc.create(VENC_CODEC_H265);
    g_h265_ok = (t != NULL);
    if (t) g_venc.destroy(t);
    if (mo && mo->close) mo->close();
    if (dbg()) fprintf(stderr, "cedar_va: encode: h265 supported=%d\n", g_h265_ok);
    return g_h265_ok;
}

static int enc_ensure_init(CedarEnc *e)
{
    if (e->inited) return 0;
    /* Parameters must be set before VideoEncInit: a later H264Param set makes
     * CedarX fall back to a much lower bitrate (measured: 4 Mbps -> 0.8 Mbps). */
    int zero = 0;
    if (e->codec == VENC_CODEC_H265) {
        VencH265Param hp;
        memset(&hp, 0, sizeof(hp));
        hp.idr_period = e->gop;
        hp.sProfileLevel.nProfile = VENC_H265ProfileMain;
        hp.sProfileLevel.nLevel = VENC_H265Level41;
        hp.sQPRange.nMinqp = 20;
        hp.sQPRange.nMaxqp = 50;
        hp.nFramerate = e->fps;
        hp.nSrcFramerate = e->fps;
        hp.nBitrate = e->bitrate;
        hp.nIntraPeriod = e->gop;
        hp.nGopSize = e->gop;
        hp.nQPInit = 0;
        hp.sRcParam.eRcMode = AW_CBR;
        hp.sGopParam.bUseGopCtrlEn = 1;
        hp.sGopParam.eGopMode = AW_NORMALP;
        g_venc.set(e->enc, VENC_IndexParamH265Param, &hp);
    } else {
        VencH264Param hp;
        enc_setup_params(e, &hp);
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
    /* Surfaces are allocated with a 16-pixel aligned stride; use it so the VPU
     * reads rows at the same pitch the GL conversion wrote them. */
    base.nStride = e->stride ? e->stride : e->w;
    base.nDstWidth = e->w;
    base.nDstHeight = e->h;
    base.eInputFormat = VENC_PIXEL_YUV420SP;
    base.bEncH264Nalu = 0;   /* Annex-B with start codes */
    if (g_venc.init(e->enc, &base) != 0) {
        fprintf(stderr, "cedar_va: encode: VideoEncInit failed\n");
        return -1;
    }
    e->inited = 1;
    if (dbg()) fprintf(stderr, "cedar_va: encode: init %dx%d %d fps %d bps gop=%d\n",
                       e->w, e->h, e->fps, e->bitrate, e->gop);
    return 0;
}

static CedarEnc *enc_create(int w, int h, int bitrate, int fps, int gop, int codec)
{
    if (dbg()) fprintf(stderr, "enc: create enter\n");
    if (enc_load() != 0) return NULL;
    if (dbg()) fprintf(stderr, "enc: libs loaded\n");
    CedarEnc *e = calloc(1, sizeof(*e));
    if (!e) return NULL;
    e->w = w;
    e->h = h;
    e->codec = codec;
    e->fps = fps > 0 ? fps : 30;
    e->bitrate = bitrate > 0 ? bitrate : 4000000;
    e->gop = gop > 0 ? gop : e->fps;
    e->stride = 0;
    e->mo = g_venc.memops();
    if (dbg()) fprintf(stderr, "enc: memops=%p\n", (void *) e->mo);
    if (!e->mo) { free(e); return NULL; }
    if (e->mo->open) e->mo->open();

    if (dbg()) fprintf(stderr, "enc: calling VideoEncCreate codec=%d\n", codec);
    e->enc = g_venc.create(codec);
    if (!e->enc) {
        fprintf(stderr, "cedar_va: encode: VideoEncCreate failed\n");
        if (e->mo && e->mo->close) e->mo->close();
        free(e);
        return NULL;
    }
    e->inited = 0;
    e->frames = 0;
    e->sps_sent = 0;
    return e;
}

static void enc_destroy(CedarEnc *e)
{
    if (!e) return;
    if (e->enc) {
        if (e->inited) g_venc.uninit(e->enc);
        g_venc.destroy(e->enc);
    }
    if (e->stage && e->mo && e->mo->pfree) e->mo->pfree(e->stage, NULL, NULL);
    if (e->mo && e->mo->close) e->mo->close();
    free(e);
}

static void enc_update_seq(CedarEnc *e, int bitrate, int fps, int gop)
{
    if (!e) return;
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

/* Resolve the surface's dma-buf to a physical address (VPU input). */
static unsigned char *enc_phys(DSurface *sf, CedarEnc *e, size_t *out_size)
{
    unsigned long phy = 0;
    /* Cache the physical address: libMemAdapter's get_phy_by_fd() allocates a
     * new mapping on every call and the iommu table runs out after ~150 calls
     * ("ion_alloc_get_phy: get iommu addr maybe wrong:ffff"), which makes the
     * VPU encode garbage. The address is stable for a given dma-buf fd. */
    if (sf->phy_ok && sf->phy && sf->phy_fd == sf->fd) {
        *out_size = 0;
        return (unsigned char *)sf->phy;
    }
    if (e->mo->get_phy_by_fd && sf->fd >= 0 &&
        e->mo->get_phy_by_fd(sf->fd, &phy) == 0 && phy) {
        sf->phy = phy;
        sf->phy_fd = sf->fd;
        sf->phy_ok = 1;
        *out_size = 0;
        return (unsigned char *)phy;
    }
    /* Fallback: stage through a vendor buffer (costs one copy per frame). */
    size_t need = sf->size ? sf->size : (size_t)sf->stride * sf->height * 3 / 2;
    if (!e->stage || e->stage_size < need) {
        if (e->stage && e->mo->pfree) e->mo->pfree(e->stage, NULL, NULL);
        e->stage = e->mo->palloc ? e->mo->palloc((int)need, NULL, NULL) : NULL;
        e->stage_size = e->stage ? (uint32_t)need : 0;
        if (!e->stage) return NULL;
    }
    void *src = sf->map;
    if (!src) {
        src = mmap(NULL, need, PROT_READ, MAP_SHARED, sf->fd, 0);
        if (src == MAP_FAILED) return NULL;
        memcpy(e->stage, src, need);
        munmap(src, need);
    } else {
        memcpy(e->stage, src, need);
    }
    unsigned char *phy2 = (unsigned char *)e->mo->ve_get_phyaddr(e->stage);
    *out_size = need;
    return phy2;
}

/*
 * Encode one frame from a VA surface into a VAEncCodedBufferType buffer.
 * The coded buffer holds one VACodedBufferSegment followed by the Annex-B
 * bitstream (SPS/PPS on key frames, then the slice data).
 */
static int enc_frame(CedarEnc *e, DSurface *sf, DBuffer *coded, int force_idr)
{
    if (!e || !e->enc || !sf || !coded || !coded->data) return -1;
    if (e->dying) return -1;
    if (sf->stride) e->stride = (int) sf->stride;
    if (enc_ensure_init(e) != 0) return -1;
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
    if (sf->fd < 0) return -1;
    if (coded->size < sizeof(VACodedBufferSegment) + 64) return -1;

    size_t staged = 0;
    unsigned char *phy = enc_phys(sf, e, &staged);
    if (!phy) return -1;

    int stride = sf->stride;
    /* The chroma plane starts at the offset advertised by vaExportSurfaceHandle()
     * (stride * ALIGN(height,16)), because that is where Sunshine's GL conversion
     * writes the NV12 UV plane through the exported EGLImage. Deriving it from
     * stride * height shifted chroma up by 8 rows (16 luma rows) for 1080p. */
    size_t c_off = sf->uv_offset ? sf->uv_offset : (size_t) stride * sf->height;
    {
        /* Dump the raw NV12 input surface once, to verify what the VPU sees. */
        static int yuv_dumped = 0;
        const char *yp = getenv("CEDAR_DUMP_YUV");
        if (yp && e->frames < 6 && sf->fd >= 0) {
            void *m = mmap(NULL, sf->size, PROT_READ, MAP_SHARED, sf->fd, 0);
            if (m != MAP_FAILED) {
                char path[512];
                snprintf(path, sizeof(path), "%s-%d", yp, e->frames);
                FILE *f = fopen(path, "wb");
                if (f) { fwrite(m, 1, sf->size, f); fclose(f); }
                munmap(m, sf->size);
                fprintf(stderr, "cedar_va: dumped NV12 surface %ux%u stride=%d size=%u\n", sf->width, sf->height, stride, sf->size);
            }
        }
    }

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
    if (g_venc.encode(e->enc) != VENC_RESULT_OK) return -1;
    if (g_venc.used_in) g_venc.used_in(e->enc, &e->in);

    VencOutputBuffer ob;
    memset(&ob, 0, sizeof(ob));
    if (g_venc.get_bs(e->enc, &ob) != 0) return -1;

    VACodedBufferSegment *seg = (VACodedBufferSegment *)coded->data;
    uint8_t *dst = (uint8_t *)coded->data + sizeof(*seg) + 8;
    uint32_t cap = coded->size - (uint32_t)(sizeof(*seg) + 8);
    uint32_t n = 0;

    if (!e->sps_sent || ob.nFlag == VENC_BUFFERFLAG_KEYFRAME) {
        VencHeaderData hdr;
        memset(&hdr, 0, sizeof(hdr));
        int hidx = (e->codec == VENC_CODEC_H265) ? VENC_IndexParamH265Header
                                                 : VENC_IndexParamH264SPSPPS;
        if (g_venc.get(e->enc, hidx, &hdr) == 0 &&
            hdr.pBuffer && hdr.nLength && hdr.nLength < cap) {
            memcpy(dst, hdr.pBuffer, hdr.nLength);
            n += hdr.nLength;
            e->sps_sent = 1;
        }
    }
    if ((ob.nSize0 && n + ob.nSize0 >= cap) ||
        (ob.nSize1 && ob.pData1 && n + ob.nSize0 + ob.nSize1 >= cap)) {
        fprintf(stderr, "cedar_va: encode: coded buffer too small (have=%u need=%u)\n",
                cap, n + ob.nSize0 + (ob.pData1 ? ob.nSize1 : 0));
        if (g_venc.free_bs) g_venc.free_bs(e->enc, &ob);
        return -1;
    }
    if (ob.nSize0) {
        memcpy(dst + n, ob.pData0, ob.nSize0);
        n += ob.nSize0;
    }
    if (ob.nSize1 && ob.pData1) {
        memcpy(dst + n, ob.pData1, ob.nSize1);
        n += ob.nSize1;
    }
    if (g_venc.free_bs) g_venc.free_bs(e->enc, &ob);

    memset(seg, 0, sizeof(*seg));
    seg->size = n;
    seg->bit_offset = 0;
    seg->status = 0;
    seg->reserved = 0;
    seg->buf = dst;
    seg->next = NULL;
    e->frames++;
    {
        /* Optional bitstream dump for offline verification: CEDAR_ENC_DUMP=/path */
        static FILE *dump = NULL;
        static int dump_init = 0;
        if (!dump_init) {
            const char *path = getenv("CEDAR_ENC_DUMP");
            dump = path ? fopen(path, "wb") : NULL;
            dump_init = 1;
        }
        if (dump && n) fwrite(dst, 1, n, dump);
    }
    if (dbg()) fprintf(stderr, "cedar_va: encode frame %d -> %u bytes (idr=%d)\n",
                       e->frames, n, force_idr);
    return (n > 0) ? 0 : -1;
}
