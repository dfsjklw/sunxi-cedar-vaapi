/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * cedar_vdec.c - CedarX decoder lifecycle, DMA-BUF pool, surface registry,
 * NV12 blit, unified VPU pump, and deferred teardown reaper.
 */
#define _GNU_SOURCE
#define TINA_LINUX_SUPPORT 1

#include "cedar_vad.h"

#include <dlfcn.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>

Cedar cx;
uint64_t g_frame_bytes;
uint32_t g_deferred_count;
uint32_t g_zero_pic_streak;
int g_hevc_main10;

typedef struct Deferred {
    VideoDecoder *dec;
    int inited;
    FrameOut out[MAX_OUT];
    PoolBuf pool[POOL_MAX];
    int pool_n;
    struct ScMemOpsS *mo;
    uint64_t born_ns;
    struct Deferred *next;
} Deferred;

static Deferred *g_deferred;
static pthread_mutex_t deferred_lock = PTHREAD_MUTEX_INITIALIZER;

int cedar_load(void)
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
    *(void **)(&cx.data_size) = dlsym(cx.lib, "VideoStreamDataSize");
    *(void **)(&cx.reset) = dlsym(cx.lib, "ResetVideoDecoder");
    *(void **)(&cx.add_plugin) = must_sym(cx.lib, "AddVDPlugin");
    if (cx.add_plugin) cx.add_plugin();
    void *mlib = dlopen("libMemAdapter.so", RTLD_NOW);
    if (mlib) *(void **)(&cx.memops) = dlsym(mlib, "MemAdapterGetOpsS");
    return 0;
}

static int pool_acquire(Session *s, uint32_t size, int *out_fd, uint8_t **out_map)
{
    for (int i = s->pool_n - 1; i >= 0; i--) {
        if (s->pool[i].size == size && s->pool[i].fd >= 0 && s->pool[i].map) {
            *out_fd = s->pool[i].fd;
            *out_map = s->pool[i].map;
            s->pool[i] = s->pool[--s->pool_n];
            s->pool_hits++;
            return 0;
        }
    }
    int fd = cedar_alloc_dmabuf(size);
    if (fd < 0) return -1;
    uint8_t *map = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (map == MAP_FAILED) { close(fd); return -1; }
    *out_fd = fd;
    *out_map = map;
    s->pool_misses++;
    return 0;
}

static void pool_recycle(Session *s, int fd, uint8_t *map, uint32_t size)
{
    if (fd < 0) return;
    if (map && s->pool_n < POOL_MAX) {
        s->pool[s->pool_n++] = (PoolBuf){ fd, map, size };
        return;
    }
    if (map) munmap(map, size);
    close(fd);
}

void pool_clear(Session *s)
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

RegSurf *find_reg_surf(Session *s, int32_t surface_id)
{
    for (int i = 0; i < MAX_REG_SURFS; i++) {
        if (s->reg[i].used && s->reg[i].surface_id == surface_id)
            return &s->reg[i];
    }
    return NULL;
}

void reg_free_phy(Session *s, RegSurf *sf)
{
    if (!sf || !sf->phy_ok || !sf->phy || sf->fd < 0) return;
    struct ScMemOpsS *mo = s->enc.mo;
    if (mo && mo->free_phy_by_fd)
        mo->free_phy_by_fd(sf->fd, sf->phy);
    sf->phy = 0;
    sf->phy_ok = 0;
}

void reg_remove(Session *s, int32_t surface_id)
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

void reg_clear(Session *s)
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

int reg_add(Session *s, int32_t surface_id, int fd, int width, int height,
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
    s->reg[slot] = (RegSurf){
        .used = 1, .surface_id = surface_id, .fd = fd, .map = map,
        .width = width, .height = height, .size = size,
        .stride = stride, .uv_offset = uv_offset,
    };
    return 0;
}

void tok_surf_record(Session *s, int64_t token, int32_t surface_id)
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

void out_release(Session *s, int i)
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
    s->out[i].fd = -1;
    s->out[i].map = NULL;
    s->out[i].width = 0;
    s->out[i].height = 0;
    s->out[i].token = 0;
    s->out[i].born_ns = 0;
    s->out[i].sent = 0;
    s->out[i].leased = 0;
}

static int alloc_slot(Session *s, uint32_t size)
{
    uint64_t now = cedar_now_ns();
    for (int i = 0; i < MAX_OUT; i++) {
        if (s->out[i].fd < 0 || s->out[i].leased) continue;
        if (s->out[i].born_ns && now - s->out[i].born_ns > (uint64_t)FRAME_TTL_MS * 1000000ull) {
            if (getenv("CEDAR_VAD_DEBUG"))
                fprintf(stderr, "cedar-vad: evict token %lld (ttl)\n",
                        (long long)s->out[i].token);
            out_release(s, i);
            s->evicted++;
        }
    }
    for (;;) {
        int live = 0, victim = -1;
        int64_t oldest = 0;
        for (int i = 0; i < MAX_OUT; i++) {
            if (s->out[i].fd < 0 || s->out[i].leased) continue;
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
            if (s->out[i].fd < 0 || s->out[i].leased) continue;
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
        if (s->out[i].fd < 0) { slot = i; break; }
    }
    if (slot < 0) {
        int64_t oldest = 0;
        for (int i = 0; i < MAX_OUT; i++) {
            if (s->out[i].fd < 0 || s->out[i].leased) continue;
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

static void nv12_to_p010_row(uint16_t *dst, const uint8_t *src, int n)
{
    for (int i = 0; i < n; i++)
        dst[i] = (uint16_t)((uint16_t)src[i] << 8);
}

static int nv12_blit_to_dmabuf(Session *s, VideoPicture *pic,
                               int dst_fd, uint8_t *dst_map,
                               int dst_w, int dst_h, uint32_t dst_size,
                               uint32_t dst_stride, uint32_t dst_uv)
{
    int src_stride = pic->nLineStride;
    int copy_w = pic->nWidth < dst_w ? pic->nWidth : dst_w;
    int copy_h = pic->nHeight < dst_h ? pic->nHeight : dst_h;
    if (copy_w > src_stride) copy_w = src_stride;
    uint32_t max_w = s->p010 ? (dst_stride / 2u) : dst_stride;
    if (copy_w > (int)max_w) copy_w = (int)max_w;
    if (src_stride <= 0 || copy_w <= 0 || copy_h <= 0) {
        s->copy_errors++;
        return -1;
    }
    uint64_t tc = cedar_now_ns();
    cedar_dmabuf_sync(pic->nBufFd, DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ);
    if (s->p010) {
        size_t row_bytes = (size_t)copy_w * 2u;
        for (int r = 0; r < copy_h; r++) {
            size_t off = (size_t)r * dst_stride;
            if (off + row_bytes > dst_size) break;
            nv12_to_p010_row((uint16_t *)(dst_map + off),
                             (const uint8_t *)pic->pData0 + (size_t)r * src_stride,
                             copy_w);
        }
        for (int r = 0; r < copy_h / 2; r++) {
            size_t off = (size_t)dst_uv + (size_t)r * dst_stride;
            if (off + row_bytes > dst_size) break;
            nv12_to_p010_row((uint16_t *)(dst_map + off),
                             (const uint8_t *)pic->pData1 + (size_t)r * src_stride,
                             copy_w);
        }
    } else {
        size_t y_bytes = (size_t)dst_stride * (size_t)copy_h;
        size_t uv_bytes = (size_t)dst_stride * (size_t)(copy_h / 2);
        if (src_stride == (int)dst_stride && y_bytes <= dst_size && dst_uv + uv_bytes <= dst_size) {
            memcpy(dst_map, pic->pData0, y_bytes);
            memcpy(dst_map + dst_uv, pic->pData1, uv_bytes);
        } else {
            for (int r = 0; r < copy_h; r++) {
                size_t off = (size_t)r * dst_stride;
                if (off + (size_t)copy_w > dst_size) break;
                memcpy(dst_map + off, pic->pData0 + (size_t)r * src_stride, (size_t)copy_w);
            }
            for (int r = 0; r < copy_h / 2; r++) {
                size_t off = (size_t)dst_uv + (size_t)r * dst_stride;
                if (off + (size_t)copy_w > dst_size) break;
                memcpy(dst_map + off, pic->pData1 + (size_t)r * src_stride, (size_t)copy_w);
            }
        }
    }
    cedar_dmabuf_sync(pic->nBufFd, DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ);
    s->mem_ns += cedar_now_ns() - tc;

    uint64_t ts = cedar_now_ns();
    cedar_dmabuf_sync(dst_fd, DMA_BUF_SYNC_START | DMA_BUF_SYNC_WRITE);
    cedar_dmabuf_sync(dst_fd, DMA_BUF_SYNC_END | DMA_BUF_SYNC_WRITE);
    s->sync_ns += cedar_now_ns() - ts;
    return 0;
}

static int copy_picture_to_reg(Session *s, VideoPicture *pic, RegSurf *dst)
{
    if (!pic || !dst || !dst->map || dst->fd < 0 ||
        pic->nBufFd < 0 || !pic->pData0 || !pic->pData1) {
        s->copy_errors++;
        return -1;
    }
    uint64_t t0 = cedar_now_ns();
    if (nv12_blit_to_dmabuf(s, pic, dst->fd, dst->map, dst->width, dst->height,
                            dst->size, dst->stride, dst->uv_offset) != 0)
        return -1;
    s->pics_out++;
    s->direct_copied++;
    s->delivered++;
    s->copy_ns += cedar_now_ns() - t0;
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
    uint64_t t0 = cedar_now_ns();
    int stride = pic->nLineStride, w = pic->nWidth, h = pic->nHeight;
    if (stride <= 0 || w <= 0 || h <= 0) { s->copy_errors++; return -1; }
    uint32_t out_stride, uv_off, size;
    if (s->p010) {
        out_stride = (uint32_t)((w + 63) & ~63) * 2u;
        uint32_t ah = (uint32_t)((h + 15) & ~15);
        uv_off = out_stride * ah;
        size = uv_off + out_stride * (ah / 2);
    } else {
        out_stride = (uint32_t)stride;
        uv_off = (uint32_t)((uintptr_t)pic->pData1 - (uintptr_t)pic->pData0);
        if (uv_off < (uint32_t)(stride * h)) uv_off = (uint32_t)(stride * h);
        size = uv_off + (uint32_t)(stride * (h / 2));
    }

    uint64_t ta = cedar_now_ns();
    int fd = -1;
    uint8_t *dst = NULL;
    if (pool_acquire(s, size, &fd, &dst) != 0) {
        s->alloc_ns += cedar_now_ns() - ta;
        fprintf(stderr, "cedar-vad: dma-heap pool acquire failed (%u bytes)\n", size);
        s->copy_errors++;
        return -1;
    }
    s->alloc_ns += cedar_now_ns() - ta;

    if (nv12_blit_to_dmabuf(s, pic, fd, dst, w, h, size, out_stride, uv_off) != 0) {
        pool_recycle(s, fd, dst, size);
        return -1;
    }
    int slot = alloc_slot(s, size);
    if (slot < 0) {
        pool_recycle(s, fd, dst, size);
        s->copy_errors++;
        return -1;
    }
    s->out[slot] = (FrameOut){
        .token = pic->nPts, .born_ns = cedar_now_ns(), .fd = fd, .map = dst,
        .width = w, .height = h, .size = size,
        .stride = out_stride, .uv_offset = uv_off,
    };
    s->queued_bytes += size;
    g_frame_bytes += size;
    s->pics_out++;
    s->copied++;
    int live = 0;
    for (int i = 0; i < MAX_OUT; i++) if (s->out[i].fd >= 0) live++;
    if (live > (int)s->peak_out) s->peak_out = (uint32_t)live;
    s->copy_ns += cedar_now_ns() - t0;
    return 0;
}

static int store_picture(Session *s, VideoPicture *pic)
{
    int r = copy_picture(s, pic);
    cx.ret_pic(s->dec, pic);
    return r;
}

void session_teardown_locked(Session *s)
{
    for (int i = 0; i < MAX_OUT; i++) out_release(s, i);
    pool_clear(s);
    if (s->dec && s->inited) {
        s->no_pic = (s->pics_out == 0 && s->aus_in >= 15) ? 1 : 0;
        if (cx.reset && (s->no_pic || getenv("CEDAR_VAD_RESET_ON_TEARDOWN"))) {
            ve_op_begin(6);
            cx.reset(s->dec);
            ve_op_end();
            fprintf(stderr, "cedar-vad: ResetVideoDecoder done (no_pic=%d)\n", s->no_pic);
        }
        ve_op_begin(4);
        cx.destroy(s->dec);
        ve_op_end();
    }
    s->dec = NULL;
    s->inited = 0;
}

void session_finish_stats(Session *s)
{
    if (s->aus_in || s->pics_out) {
        double secs = s->start_ns ? (double)(cedar_now_ns() - s->start_ns) / 1e9 : 0.0;
        double fps = secs > 0.0 ? (double)s->aus_in / secs : 0.0;
        fprintf(stderr, "cedar-vad: session %dx%d done: fps=%.1f aus=%u pics=%u delivered=%u "
                "copied=%u direct=%u peak_out=%u sync=%u/%u evicted=%u errors=%u rebuilt=%u "
                "calls=%llu dec_ms=%llu copy_ms=%llu "
                "(alloc=%llu map=%llu mem=%llu sync=%llu) pool=%u/%u deferred=%u no_pic=%d\n",
                s->width, s->height, fps, s->aus_in, s->pics_out, s->delivered,
                s->copied, s->direct_copied, s->peak_out, s->sync_calls,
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
    s->copied = s->direct_copied = s->peak_out = 0;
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
    memcpy(d->out, s->out, sizeof(d->out));
    memcpy(d->pool, s->pool, sizeof(d->pool));
    d->pool_n = s->pool_n;
    d->born_ns = cedar_now_ns();
    s->dec = NULL;
    s->inited = 0;
    s->pool_n = 0;
    for (int i = 0; i < MAX_OUT; i++) {
        memset(&s->out[i], 0, sizeof(s->out[i]));
        s->out[i].fd = -1;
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

void *deferred_thread(void *arg)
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
            memcpy(tmp.out, d->out, sizeof(tmp.out));
            memcpy(tmp.pool, d->pool, sizeof(tmp.pool));
            tmp.pool_n = d->pool_n;
            session_teardown_locked(&tmp);
            pthread_mutex_unlock(&cedar_lock);
            fprintf(stderr, "cedar-vad: deferred destroy ok age=%llu ms\n",
                    (unsigned long long)((cedar_now_ns() - d->born_ns) / 1000000));
            free(d);
        } else {
            uint64_t age_ms = (cedar_now_ns() - d->born_ns) / 1000000;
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

int session_clear(Session *s)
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

int cedar_probe_hevc_main10(void)
{
    const char *env = getenv("CEDAR_VAD_HEVC_MAIN10");
    if (env && strcmp(env, "0") == 0) return 0;
    if (env && strcmp(env, "1") == 0) return 1;
    if (!cx.create || !cx.init || !cx.decode || !cx.req_sb ||
        !cx.submit || !cx.req_pic || !cx.ret_pic || !cx.destroy || !cx.memops)
        return 0;

    static const uint8_t probe_idr[] = {
        0x00, 0x00, 0x00, 0x01, 0x40, 0x01, 0x0c, 0x01, 0xff, 0xff, 0x02, 0x20,
        0x00, 0x00, 0x03, 0x00, 0x90, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00,
        0x1e, 0x92, 0x80, 0x90, 0x00, 0x00, 0x00, 0x01, 0x42, 0x01, 0x01, 0x02,
        0x20, 0x00, 0x00, 0x03, 0x00, 0x90, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03,
        0x00, 0x1e, 0xa0, 0x20, 0x81, 0x04, 0xd9, 0x64, 0xa9, 0x24, 0xca, 0xf0,
        0x16, 0x80, 0x80, 0x00, 0x00, 0x03, 0x00, 0x80, 0x00, 0x00, 0x0c, 0x84,
        0x00, 0x00, 0x00, 0x01, 0x44, 0x01, 0xc1, 0x72, 0xb4, 0x22, 0x40, 0x00,
        0x00, 0x01, 0x28, 0x01, 0xaf, 0x1d, 0x80, 0xf7, 0x01, 0x5b, 0xd6, 0xbe,
        0xcc, 0xf0,
        0x00, 0x00, 0x00, 0x01,
    };

    if (cedar_lock_ms(2000) != 0) return 0;
    VideoStreamInfo si;
    VConfig vc;
    memset(&si, 0, sizeof(si));
    memset(&vc, 0, sizeof(vc));
    si.eCodecFormat = VIDEO_CODEC_FORMAT_H265;
    si.nWidth = 64;
    si.nHeight = 64;
    si.nFrameRate = 25;

    vc.eOutputPixelFormat = PIXEL_FORMAT_NV12;
    vc.nFrameBufferNum = 8;
    vc.nDecodeSmoothFrameBufferNum = 4;
    vc.eCtlAfbcMode = DISABLE_AFBC_ALL_SIZE;
    vc.bSupportPallocBufBeforeDecode = 1;
    vc.memops = cx.memops();

    ve_op_begin(16);
    VideoDecoder *dec = cx.create();
    int got = 0;
    if (dec && cx.init(dec, &si, &vc) == 0) {
        char *b0 = NULL, *b1 = NULL;
        int s0 = 0, s1 = 0;
        int len = (int)sizeof(probe_idr);
        if (cx.req_sb(dec, len, &b0, &s0, &b1, &s1, 0) == 0 && b0 && s0 >= len) {
            memcpy(b0, probe_idr, (size_t)len);
            VideoStreamDataInfo di;
            memset(&di, 0, sizeof(di));
            di.pData = b0;
            di.nLength = len;
            di.bIsFirstPart = 1;
            di.bIsLastPart = 1;
            di.bValid = 1;
            di.nPts = 1;
            if (cx.submit(dec, &di, 0) == 0) {
                for (int i = 0; i < 80; i++) {
                    int dr = cx.decode(dec, 1, 0, 0, 0);
                    VideoPicture *pic;
                    while ((pic = cx.req_pic(dec, 0)) != NULL) {
                        if (pic->nBufFd >= 0 && pic->pData0 && pic->pData1)
                            got++;
                        cx.ret_pic(dec, pic);
                    }
                    if (got > 0 || dr < 0 || dr == VDECODE_RESULT_NO_BITSTREAM)
                        break;
                }
            }
        }
    }
    if (dec) cx.destroy(dec);
    ve_op_end();
    pthread_mutex_unlock(&cedar_lock);
    return got > 0 ? 1 : 0;
}

int session_init(Session *s, int codec, int width, int height, int p010)
{
    if (s->inited && s->flushed) session_clear(s);
    if (s->inited && s->codec == codec && s->width == width &&
        s->height == height && s->p010 == p010)
        return 0;
    if (s->inited && session_clear(s) != 0)
        return -2;

    VideoStreamInfo si;
    VConfig vc;
    memset(&si, 0, sizeof(si));
    memset(&vc, 0, sizeof(vc));
    si.eCodecFormat = codec == CEDAR_CODEC_HEVC ? VIDEO_CODEC_FORMAT_H265
                                                : VIDEO_CODEC_FORMAT_H264;
    si.nWidth = width;
    si.nHeight = height;
    si.nFrameRate = 60;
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
    s->p010 = p010;
    s->inited = 1;
    s->mo = vc.memops;
    if (getenv("CEDAR_VAD_DEBUG"))
        fprintf(stderr, "cedar-vad: decoder init codec=%d %dx%d\n", codec, width, height);
    return 0;
}

int pump_loop(Session *s, int mode, int64_t want, RegSurf *dst,
              int64_t *out_tok, int *fallback_queued,
              int max_calls, int budget_ms)
{
    int result = 0;
    int idle = 0;
    int last_data = -1;
    VideoPicture *latest = NULL;
    if (fallback_queued) *fallback_queued = 0;
    uint64_t deadline = cedar_now_ns() + (uint64_t)budget_ms * 1000000ull;
    int vpu_locked = vpu_lock_acquire();
    for (int i = 0; i < max_calls; i++) {
        if (cedar_now_ns() > deadline) break;
        uint64_t td = cedar_now_ns();
        ve_op_begin(1);
        int dr = cx.decode(s->dec, 0, 0, 0, 0);
        ve_op_end();
        s->dec_ns += cedar_now_ns() - td;
        s->dec_calls++;
        VideoPicture *pic;
        int drained = 0;
        while ((pic = cx.req_pic(s->dec, 0)) != NULL) {
            if (mode == PUMP_DIRECT_CUR) {
                if (latest) cx.ret_pic(s->dec, latest);
                latest = pic;
            } else if (mode == PUMP_DIRECT_TOK) {
                int32_t sid = tok_surf_lookup(s, pic->nPts);
                RegSurf *tdst = sid ? find_reg_surf(s, sid) : NULL;
                if (tdst) {
                    if (copy_picture_to_reg(s, pic, tdst) == 0) {
                        if (out_tok) *out_tok = pic->nPts;
                        result++;
                    }
                    cx.ret_pic(s->dec, pic);
                } else {
                    store_picture(s, pic);
                    if (fallback_queued) *fallback_queued = 1;
                }
            } else {
                if (pic->nPts == want) result = 1;
                store_picture(s, pic);
            }
            drained++;
        }
        if (drained) { s->aus_since_pic = 0; s->last_pic_ns = cedar_now_ns(); }
        if (mode == PUMP_POOL && result) break;
        int data = cx.data_size ? cx.data_size(s->dec, 0) : -1;
        if (!drained && dr == VDECODE_RESULT_NO_BITSTREAM && data == last_data) {
            if (++idle >= 4) break;
        } else {
            idle = 0;
        }
        last_data = data;
    }
    if (mode == PUMP_DIRECT_CUR && latest) {
        if (out_tok) *out_tok = latest->nPts;
        if (copy_picture_to_reg(s, latest, dst) == 0) result = 1;
        cx.ret_pic(s->dec, latest);
    }
    vpu_lock_release(vpu_locked);
    return result;
}

static int submit_bytes(Session *s, const uint8_t *data, size_t len, int64_t token)
{
    size_t off = 0;
    while (off < len) {
        char *buf = NULL, *ring = NULL;
        int bsz = 0, rsz = 0;
        int want = (int)(len - off);
        if (cx.req_sb(s->dec, want, &buf, &bsz, &ring, &rsz, 0) != 0 || !buf || bsz <= 0)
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
        if (cx.submit(s->dec, &di, 0) != 0) return -1;
        off += (size_t)n;
    }
    return 0;
}

int submit_au(Session *s, const uint8_t *data, size_t len, int64_t token)
{
    static const uint8_t start_code[4] = { 0x00, 0x00, 0x00, 0x01 };
    if (submit_bytes(s, data, len, token) != 0) return -1;
    return submit_bytes(s, start_code, sizeof(start_code), token);
}

int flush_session(Session *s)
{
    if (!s->inited || s->flushed) return 0;
    static const uint8_t aud_h264[] = { 0x00, 0x00, 0x00, 0x01, 0x09, 0xF0 };
    static const uint8_t aud_hevc[] = { 0x00, 0x00, 0x00, 0x01, 0x46, 0x01, 0x50 };
    const uint8_t *aud = s->codec == CEDAR_CODEC_HEVC ? aud_hevc : aud_h264;
    size_t aud_len = s->codec == CEDAR_CODEC_HEVC ? sizeof(aud_hevc) : sizeof(aud_h264);
    if (submit_au(s, aud, aud_len, s->last_token + 1) != 0)
        fprintf(stderr, "cedar-vad: flush marker submit failed\n");

    int idle = 0;
    uint64_t deadline = cedar_now_ns() + (uint64_t)PUMP_BUDGET_DECODE_MS * 4 * 1000000ull;
    int vpu_locked = vpu_lock_acquire();
    for (int i = 0; i < MAX_FLUSH; i++) {
        if (cedar_now_ns() > deadline) {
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

int find_out(Session *s, int64_t token, int *idx)
{
    for (int i = 0; i < MAX_OUT; i++) {
        if (s->out[i].fd >= 0 && s->out[i].token == token) {
            *idx = i;
            return 0;
        }
    }
    return -1;
}

int find_oldest_undelivered(Session *s, int *idx)
{
    int best = -1;
    int64_t oldest = 0;
    for (int i = 0; i < MAX_OUT; i++) {
        if (s->out[i].fd < 0 || s->out[i].sent || s->out[i].leased)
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

uint32_t count_undelivered(Session *s)
{
    uint32_t n = 0;
    for (int i = 0; i < MAX_OUT; i++) {
        if (s->out[i].fd >= 0 && !s->out[i].sent && !s->out[i].leased)
            n++;
    }
    return n;
}

int count_leased_copy(Session *s)
{
    int n = 0;
    for (int i = 0; i < MAX_OUT; i++) {
        if (s->out[i].fd >= 0 && s->out[i].leased) n++;
    }
    return n;
}
