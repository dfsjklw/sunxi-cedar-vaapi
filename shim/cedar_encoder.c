/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * cedar_encoder.c - VA-API encode IPC proxy to the resident cedar-vad daemon.
 *
 * All libvencoder.so and libMemAdapter.so calls live inside cedar-vad so a
 * wedged VPU encode job cannot crash or hang host processes.
 */
#define _GNU_SOURCE

#include "cedar_encoder.h"
#include "../common/cedar_ipc.h"
#include "../common/cedar_util.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <va/va.h>

static int g_h265_ok = -1;

int enc_supports(int codec, int debug)
{
    if (codec != VENC_CODEC_H265) return 1;
    if (g_h265_ok >= 0) return g_h265_ok;
    int fd = cedar_ipc_connect_hello(NULL, 1500);
    if (fd < 0) { g_h265_ok = 0; return 0; }
    CedarMsg m;
    memset(&m, 0, sizeof(m));
    m.magic = CEDAR_IPC_MAGIC;
    m.version = CEDAR_IPC_VERSION;
    m.op = CEDAR_OP_ENC_PROBE;
    m.codec = CEDAR_CODEC_HEVC;
    CedarReply r;
    if (cedar_ipc_send(fd, &m, sizeof(m), NULL, 0, -1) == 0 &&
        cedar_ipc_recv(fd, &r, sizeof(r), NULL, 0, 1500, NULL) == 0 &&
        r.status == CEDAR_REPLY_OK) {
        g_h265_ok = 1;
    } else {
        g_h265_ok = 0;
    }
    close(fd);
    if (debug) fprintf(stderr, "cedar_va: encode: h265 supported=%d\n", g_h265_ok);
    return g_h265_ok;
}

CedarEnc *enc_create(int w, int h, int bitrate, int fps, int gop, int codec)
{
    int fd = cedar_ipc_connect_hello(NULL, 1500);
    if (fd < 0) {
        fprintf(stderr, "cedar_va: encode: cannot connect to cedar-vad\n");
        return NULL;
    }
    CedarMsg m;
    memset(&m, 0, sizeof(m));
    m.magic = CEDAR_IPC_MAGIC;
    m.version = CEDAR_IPC_VERSION;
    m.op = CEDAR_OP_ENC_CREATE;
    m.codec = (codec == VENC_CODEC_H265) ? CEDAR_CODEC_HEVC : CEDAR_CODEC_H264;
    m.width = w;
    m.height = h;
    CedarReply r;
    if (cedar_ipc_send(fd, &m, sizeof(m), NULL, 0, -1) != 0 ||
        cedar_ipc_recv(fd, &r, sizeof(r), NULL, 0, 2000, NULL) != 0 ||
        r.status != CEDAR_REPLY_OK) {
        fprintf(stderr, "cedar_va: encode: daemon ENC_CREATE failed\n");
        close(fd);
        return NULL;
    }
    CedarEnc *e = calloc(1, sizeof(*e));
    if (!e) { close(fd); return NULL; }
    e->sock = fd;
    e->w = w;
    e->h = h;
    e->codec = codec;
    e->fps = fps > 0 ? fps : 30;
    e->bitrate = bitrate > 0 ? bitrate : 4000000;
    e->gop = gop > 0 ? gop : e->fps;
    e->seq_dirty = 1;
    return e;
}

void enc_destroy(CedarEnc *e)
{
    if (!e) return;
    if (e->sock >= 0) {
        CedarMsg m;
        memset(&m, 0, sizeof(m));
        m.magic = CEDAR_IPC_MAGIC;
        m.version = CEDAR_IPC_VERSION;
        m.op = CEDAR_OP_ENC_DESTROY;
        CedarReply r;
        if (cedar_ipc_send(e->sock, &m, sizeof(m), NULL, 0, -1) == 0)
            (void)cedar_ipc_recv(e->sock, &r, sizeof(r), NULL, 0, 500, NULL);
        close(e->sock);
        e->sock = -1;
    }
    free(e);
}

void enc_update_seq(CedarEnc *e, int bitrate, int fps, int gop)
{
    if (!e) return;
    if (bitrate > 0) e->bitrate = bitrate;
    if (fps > 0) e->fps = fps;
    if (gop > 0) e->gop = gop;
    e->seq_dirty = 1;
}

void enc_unreg_surface(CedarEnc *e, int32_t surf_id)
{
    if (!e || e->sock < 0) return;
    CedarMsg m;
    memset(&m, 0, sizeof(m));
    m.magic = CEDAR_IPC_MAGIC;
    m.version = CEDAR_IPC_VERSION;
    m.op = CEDAR_OP_UNREG_SURFACE;
    m.surface = surf_id;
    CedarReply r;
    if (cedar_ipc_send(e->sock, &m, sizeof(m), NULL, 0, -1) == 0)
        (void)cedar_ipc_recv(e->sock, &r, sizeof(r), NULL, 0, 200, NULL);
}

int enc_frame(CedarEnc *e, int32_t surf_id, int surf_fd,
              int width, int height, uint32_t size, uint32_t stride,
              uint32_t uv_offset, int *reg_sock,
              void *coded_data, uint32_t coded_size,
              int force_idr, int debug)
{
    if (!e || e->sock < 0 || e->dying || surf_fd < 0 || !coded_data || !reg_sock)
        return -1;
    if (coded_size < sizeof(VACodedBufferSegment) + 64) return -1;

    if (*reg_sock != e->sock) {
        CedarSurfaceInfo si = { size, stride, uv_offset };
        CedarMsg rm;
        memset(&rm, 0, sizeof(rm));
        rm.magic = CEDAR_IPC_MAGIC;
        rm.version = CEDAR_IPC_VERSION;
        rm.op = CEDAR_OP_REG_SURFACE;
        rm.surface = surf_id;
        rm.width = width;
        rm.height = height;
        rm.payload_len = (uint32_t)sizeof(si);
        CedarReply rr;
        if (cedar_ipc_send(e->sock, &rm, sizeof(rm), &si, sizeof(si), surf_fd) != 0 ||
            cedar_ipc_recv(e->sock, &rr, sizeof(rr), NULL, 0, 1500, NULL) != 0 ||
            rr.status != CEDAR_REPLY_OK) {
            return -1;
        }
        *reg_sock = e->sock;
    }

    if (e->seq_dirty) {
        CedarEncSeq es = { e->bitrate, e->fps, e->gop };
        CedarMsg sm;
        memset(&sm, 0, sizeof(sm));
        sm.magic = CEDAR_IPC_MAGIC;
        sm.version = CEDAR_IPC_VERSION;
        sm.op = CEDAR_OP_ENC_SEQ;
        sm.payload_len = (uint32_t)sizeof(es);
        CedarReply sr;
        if (cedar_ipc_send(e->sock, &sm, sizeof(sm), &es, sizeof(es), -1) == 0)
            (void)cedar_ipc_recv(e->sock, &sr, sizeof(sr), NULL, 0, 1000, NULL);
        e->seq_dirty = 0;
    }

    VACodedBufferSegment *seg = (VACodedBufferSegment *)coded_data;
    uint8_t *dst = (uint8_t *)coded_data + sizeof(*seg) + 8;
    uint32_t cap = coded_size - (uint32_t)(sizeof(*seg) + 8);

    CedarMsg m;
    memset(&m, 0, sizeof(m));
    m.magic = CEDAR_IPC_MAGIC;
    m.version = CEDAR_IPC_VERSION;
    m.op = CEDAR_OP_ENC_FRAME;
    m.surface = surf_id;
    m.flags = force_idr ? CEDAR_ENC_FLAG_FORCE_IDR : 0;
    CedarReply r;
    int rfd = -1;
    if (cedar_ipc_send(e->sock, &m, sizeof(m), NULL, 0, -1) != 0 ||
        cedar_ipc_recv(e->sock, &r, sizeof(r), dst, cap, 2500, &rfd) != 0 ||
        r.status != CEDAR_REPLY_OK || r.size == 0 || r.size > cap) {
        if (rfd >= 0) close(rfd);
        return -1;
    }
    if (r.reserved[3] & CEDAR_REPLY_PAYLOAD_FD) {
        int rrc = (rfd >= 0) ? cedar_read_fd_exact(rfd, dst, r.size) : -1;
        if (rfd >= 0) { close(rfd); rfd = -1; }
        if (rrc != 0) return -1;
    } else if (rfd >= 0) {
        close(rfd);
    }

    memset(seg, 0, sizeof(*seg));
    seg->size = r.size;
    seg->bit_offset = 0;
    seg->status = 0;
    seg->reserved = 0;
    seg->buf = dst;
    seg->next = NULL;
    e->frames++;
    if (debug) fprintf(stderr, "cedar_va: encode frame %d -> %u bytes (idr=%d)\n",
                       e->frames, r.size, force_idr);
    return 0;
}
