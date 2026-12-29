/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * cedar_encoder.c - VA-API encode IPC proxy to the resident cedar-vad daemon.
 *
 * This file is #included by cedar_drv_video.c.  All libvencoder.so and
 * libMemAdapter.so calls live inside cedar-vad so a wedged VPU encode job
 * cannot crash or hang host processes (Sunshine, FFmpeg, etc.), and the
 * single VE core is arbitrated in-process under cedar_lock.
 */

#include <va/va.h>
#include <va/va_enc_h264.h>
#include <va/va_enc_hevc.h>
#include <errno.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/un.h>

#ifndef VENC_CODEC_H264
#define VENC_CODEC_H264 0
#endif
#ifndef VENC_CODEC_H265
#define VENC_CODEC_H265 1
#endif

typedef struct {
    int sock;
    int w, h;
    int fps, bitrate, gop;
    int seq_dirty;
    int codec;              /* VENC_CODEC_H264 / VENC_CODEC_H265 */
    int frames;
    volatile int dying;
} CedarEnc;

static int enc_ipc_send_fd(int sock, CedarMsg *m, const void *payload, size_t len, int send_fd)
{
    struct iovec iov[2] = {
        { .iov_base = m, .iov_len = sizeof(*m) },
        { .iov_base = (void *)payload, .iov_len = len },
    };
    char cbuf[CMSG_SPACE(sizeof(int))];
    struct msghdr msg;
    memset(&msg, 0, sizeof(msg));
    msg.msg_iov = iov;
    msg.msg_iovlen = len ? 2 : 1;
    if (send_fd >= 0) {
        msg.msg_control = cbuf;
        msg.msg_controllen = sizeof(cbuf);
        struct cmsghdr *c = CMSG_FIRSTHDR(&msg);
        c->cmsg_level = SOL_SOCKET;
        c->cmsg_type = SCM_RIGHTS;
        c->cmsg_len = CMSG_LEN(sizeof(int));
        memcpy(CMSG_DATA(c), &send_fd, sizeof(int));
    }
    while (sendmsg(sock, &msg, MSG_NOSIGNAL) < 0) {
        if (errno == EINTR) continue;
        return -1;
    }
    return 0;
}

static int enc_ipc_recv_to(int sock, CedarReply *r, void *payload, size_t cap,
                           int timeout_ms, int *out_fd)
{
    if (out_fd) *out_fd = -1;
    if (sock < 0) return -1;
    if (timeout_ms >= 0) {
        struct pollfd p = { .fd = sock, .events = POLLIN, .revents = 0 };
        int pr;
        do { pr = poll(&p, 1, timeout_ms); } while (pr < 0 && errno == EINTR);
        if (pr <= 0) return -1;
    }
    struct iovec iov[2] = {
        { .iov_base = r, .iov_len = sizeof(*r) },
        { .iov_base = payload, .iov_len = cap },
    };
    char cbuf[CMSG_SPACE(sizeof(int))];
    struct msghdr msg;
    memset(&msg, 0, sizeof(msg));
    msg.msg_iov = iov;
    msg.msg_iovlen = (payload && cap) ? 2 : 1;
    msg.msg_control = cbuf;
    msg.msg_controllen = sizeof(cbuf);
    ssize_t n;
    while ((n = recvmsg(sock, &msg, 0)) < 0) {
        if (errno == EINTR) continue;
        return -1;
    }
    for (struct cmsghdr *c = CMSG_FIRSTHDR(&msg); c; c = CMSG_NXTHDR(&msg, c)) {
        if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_RIGHTS) {
            int fd = -1;
            memcpy(&fd, CMSG_DATA(c), sizeof(int));
            if (out_fd && *out_fd < 0) *out_fd = fd;
            else if (fd >= 0) close(fd);
        }
    }
    if (n < (ssize_t)sizeof(*r)) {
        if (out_fd && *out_fd >= 0) { close(*out_fd); *out_fd = -1; }
        return -1;
    }
    return 0;
}

static int enc_connect(void)
{
    const char *paths[] = { CEDAR_IPC_SOCKET, CEDAR_IPC_SOCKET_USER };
    for (size_t i = 0; i < sizeof(paths) / sizeof(paths[0]); i++) {
        int fd = socket(AF_UNIX, SOCK_SEQPACKET, 0);
        if (fd < 0) continue;
        int sndbuf = 2 << 20;
        int rcvbuf = 2 << 20;
        setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf));
        setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));
        struct sockaddr_un a;
        memset(&a, 0, sizeof(a));
        a.sun_family = AF_UNIX;
        snprintf(a.sun_path, sizeof(a.sun_path), "%s", paths[i]);
        if (connect(fd, (struct sockaddr *)&a, sizeof(a)) == 0) {
            CedarMsg m;
            memset(&m, 0, sizeof(m));
            m.magic = CEDAR_IPC_MAGIC;
            m.version = CEDAR_IPC_VERSION;
            m.op = CEDAR_OP_HELLO;
            CedarReply r;
            if (enc_ipc_send_fd(fd, &m, NULL, 0, -1) == 0 &&
                enc_ipc_recv_to(fd, &r, NULL, 0, 1500, NULL) == 0 &&
                r.status == CEDAR_REPLY_OK) {
                return fd;
            }
        }
        close(fd);
    }
    return -1;
}

static int g_h265_ok = -1;
static int enc_supports(int codec)
{
    if (codec != VENC_CODEC_H265) return 1;
    if (g_h265_ok >= 0) return g_h265_ok;
    int fd = enc_connect();
    if (fd < 0) { g_h265_ok = 0; return 0; }
    CedarMsg m;
    memset(&m, 0, sizeof(m));
    m.magic = CEDAR_IPC_MAGIC;
    m.version = CEDAR_IPC_VERSION;
    m.op = CEDAR_OP_ENC_PROBE;
    m.codec = CEDAR_CODEC_HEVC;
    CedarReply r;
    if (enc_ipc_send_fd(fd, &m, NULL, 0, -1) == 0 &&
        enc_ipc_recv_to(fd, &r, NULL, 0, 1500, NULL) == 0 &&
        r.status == CEDAR_REPLY_OK) {
        g_h265_ok = 1;
    } else {
        g_h265_ok = 0;
    }
    close(fd);
    if (dbg()) fprintf(stderr, "cedar_va: encode: h265 supported=%d\n", g_h265_ok);
    return g_h265_ok;
}

static CedarEnc *enc_create(int w, int h, int bitrate, int fps, int gop, int codec)
{
    int fd = enc_connect();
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
    if (enc_ipc_send_fd(fd, &m, NULL, 0, -1) != 0 ||
        enc_ipc_recv_to(fd, &r, NULL, 0, 2000, NULL) != 0 ||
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

static void enc_destroy(CedarEnc *e)
{
    if (!e) return;
    if (e->sock >= 0) {
        CedarMsg m;
        memset(&m, 0, sizeof(m));
        m.magic = CEDAR_IPC_MAGIC;
        m.version = CEDAR_IPC_VERSION;
        m.op = CEDAR_OP_ENC_DESTROY;
        CedarReply r;
        if (enc_ipc_send_fd(e->sock, &m, NULL, 0, -1) == 0)
            (void)enc_ipc_recv_to(e->sock, &r, NULL, 0, 500, NULL);
        close(e->sock);
        e->sock = -1;
    }
    free(e);
}

static void enc_update_seq(CedarEnc *e, int bitrate, int fps, int gop)
{
    if (!e) return;
    if (bitrate > 0) e->bitrate = bitrate;
    if (fps > 0) e->fps = fps;
    if (gop > 0) e->gop = gop;
    e->seq_dirty = 1;
}

static int enc_frame(CedarEnc *e, DSurface *sf, DBuffer *coded, int force_idr)
{
    if (!e || e->sock < 0 || e->dying || !sf || sf->fd < 0 || !coded || !coded->data)
        return -1;
    if (coded->size < sizeof(VACodedBufferSegment) + 64) return -1;

    if (sf->enc_reg_sock != e->sock) {
        CedarSurfaceInfo si = { sf->size, sf->stride, sf->uv_offset };
        CedarMsg rm;
        memset(&rm, 0, sizeof(rm));
        rm.magic = CEDAR_IPC_MAGIC;
        rm.version = CEDAR_IPC_VERSION;
        rm.op = CEDAR_OP_REG_SURFACE;
        rm.surface = (int)sf->id;
        rm.width = sf->width;
        rm.height = sf->height;
        rm.payload_len = (uint32_t)sizeof(si);
        CedarReply rr;
        if (enc_ipc_send_fd(e->sock, &rm, &si, sizeof(si), sf->fd) != 0 ||
            enc_ipc_recv_to(e->sock, &rr, NULL, 0, 1500, NULL) != 0 ||
            rr.status != CEDAR_REPLY_OK) {
            return -1;
        }
        sf->enc_reg_sock = e->sock;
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
        if (enc_ipc_send_fd(e->sock, &sm, &es, sizeof(es), -1) == 0)
            (void)enc_ipc_recv_to(e->sock, &sr, NULL, 0, 1000, NULL);
        e->seq_dirty = 0;
    }

    VACodedBufferSegment *seg = (VACodedBufferSegment *)coded->data;
    uint8_t *dst = (uint8_t *)coded->data + sizeof(*seg) + 8;
    uint32_t cap = coded->size - (uint32_t)(sizeof(*seg) + 8);

    CedarMsg m;
    memset(&m, 0, sizeof(m));
    m.magic = CEDAR_IPC_MAGIC;
    m.version = CEDAR_IPC_VERSION;
    m.op = CEDAR_OP_ENC_FRAME;
    m.surface = (int)sf->id;
    m.flags = force_idr ? CEDAR_ENC_FLAG_FORCE_IDR : 0;
    CedarReply r;
    int rfd = -1;
    if (enc_ipc_send_fd(e->sock, &m, NULL, 0, -1) != 0 ||
        enc_ipc_recv_to(e->sock, &r, dst, cap, 2500, &rfd) != 0 ||
        r.status != CEDAR_REPLY_OK || r.size == 0 || r.size > cap) {
        if (rfd >= 0) close(rfd);
        return -1;
    }
    if (r.reserved[3] & CEDAR_REPLY_PAYLOAD_FD) {
        if (rfd < 0) return -1;
        size_t off = 0;
        while (off < r.size) {
            ssize_t got = pread(rfd, dst + off, r.size - off, (off_t)off);
            if (got < 0) {
                if (errno == EINTR) continue;
                close(rfd);
                return -1;
            }
            if (got == 0) {
                close(rfd);
                return -1;
            }
            off += (size_t)got;
        }
        close(rfd);
        rfd = -1;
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
    if (dbg()) fprintf(stderr, "cedar_va: encode frame %d -> %u bytes (idr=%d)\n",
                       e->frames, r.size, force_idr);
    return 0;
}
