/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * cedar_venc.c - Daemon-hosted hardware encoder (libvencoder.so) and
 * SoC-agnostic VE mode / capability probing.
 */
#define _GNU_SOURCE
#define TINA_LINUX_SUPPORT 1

#include "cedar_vad.h"

#include <dlfcn.h>
#include <glob.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

VencApi g_venc;
int g_ve_mode = VE_MODE_SHARED;
int g_ve_count = 1;
int g_dec_max_w = 1920, g_dec_max_h = 1088;
int g_enc_max_w = 1920, g_enc_max_h = 1088;

static int g_h265_enc_ok = -1;
static pthread_mutex_t enc_lock = PTHREAD_MUTEX_INITIALIZER;

int enc_lock_ms(int ms)
{
    if (g_ve_mode == VE_MODE_FREE) return 0;
    if (g_ve_mode == VE_MODE_SHARED) return cedar_lock_ms(ms);
    return cedar_mutex_lock_ms(&enc_lock, ms);
}

void enc_unlock(void)
{
    if (g_ve_mode == VE_MODE_SHARED) pthread_mutex_unlock(&cedar_lock);
    else if (g_ve_mode == VE_MODE_SPLIT) pthread_mutex_unlock(&enc_lock);
}

void ve_detect_mode(void)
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

static int venc_configure_and_init(VideoEncoder *enc, int codec,
                                   int w, int h, int stride,
                                   int fps, int bitrate, int gop,
                                   struct ScMemOpsS *mo, int tag)
{
    int zero = 0;
    /* Level 5.1 covers >1080p resolutions including 1440p/2K and 4K. */
    int over_1080p = (w > 1920 || h > 1088);
    if (codec == VENC_CODEC_H265) {
        VencH265Param hp;
        memset(&hp, 0, sizeof(hp));
        hp.idr_period = gop;
        hp.sProfileLevel.nProfile = VENC_H265ProfileMain;
        hp.sProfileLevel.nLevel = over_1080p ? VENC_H265Level51 : VENC_H265Level41;
        hp.sQPRange.nMinqp = 20;
        hp.sQPRange.nMaxqp = 50;
        hp.nFramerate = fps;
        hp.nSrcFramerate = fps;
        hp.nBitrate = bitrate;
        hp.nIntraPeriod = gop;
        hp.nGopSize = gop;
        hp.sRcParam.eRcMode = AW_CBR;
        hp.sGopParam.bUseGopCtrlEn = 1;
        hp.sGopParam.eGopMode = AW_NORMALP;
        g_venc.set(enc, VENC_IndexParamH265Param, &hp);
    } else {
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
    }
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
    ve_op_begin(tag);
    int rc = g_venc.init(enc, &base);
    ve_op_end();
    return rc;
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
        if (venc_configure_and_init(t, VENC_CODEC_H264, 3840, 2160, 3840,
                                    30, 8000000, 30, mo, 15) == 0) {
            ok = 1;
            g_venc.uninit(t);
        }
        g_venc.destroy(t);
    }
    if (mo && mo->close) mo->close();
    enc_unlock();
    return ok;
}

void ve_detect_caps(void)
{
    cedar_dt_default_caps(&g_dec_max_w, &g_dec_max_h, NULL, NULL);
    if (g_ve_count >= 2) {
        g_dec_max_w = 3840;
        g_dec_max_h = 2160;
    }
    if (enc_probe_4k()) {
        g_enc_max_w = 3840;
        g_enc_max_h = 2160;
    }
    g_hevc_main10 = cedar_probe_hevc_main10();
    fprintf(stderr, "cedar-vad: detected caps dec_max=%dx%d enc_max=%dx%d hevc_main10=%d\n",
            g_dec_max_w, g_dec_max_h, g_enc_max_w, g_enc_max_h, g_hevc_main10);
}

int enc_probe_codec(int codec)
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

void enc_session_destroy_locked(Session *s)
{
    EncSession *e = &s->enc;
    if (!e->enc) return;
    if (e->frames > 0)
        fprintf(stderr, "cedar-vad: enc session %dx%d done: frames=%d\n", e->w, e->h, e->frames);
    ve_op_begin(12);
    if (e->inited) g_venc.uninit(e->enc);
    g_venc.destroy(e->enc);
    ve_op_end();
    for (int i = 0; i < MAX_REG_SURFS; i++) {
        if (s->reg[i].used) reg_free_phy(s, &s->reg[i]);
    }
    if (e->stage && e->mo && e->mo->pfree) e->mo->pfree(e->stage, NULL, NULL);
    if (e->mo && e->mo->close) e->mo->close();
    free(e->bs_buf);
    memset(e, 0, sizeof(*e));
}

int enc_session_create(Session *s, int codec, int w, int h)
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

void enc_session_seq(Session *s, int bitrate, int fps, int gop)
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

int enc_session_frame_locked(Session *s, RegSurf *sf, int force_idr, uint32_t *out_len)
{
    EncSession *e = &s->enc;
    if (!e->enc || !sf || sf->fd < 0) return -1;
    if (sf->stride) e->stride = (int)sf->stride;
    if (!e->inited) {
        if (venc_configure_and_init(e->enc, e->codec, e->w, e->h, e->stride,
                                    e->fps, e->bitrate, e->gop, e->mo, 13) != 0)
            return -1;
        e->inited = 1;
    }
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
