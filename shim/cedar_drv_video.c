/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * cedar_drv_video.so - VA-API decode driver for the resident cedar-vad.
 *
 * Standard VA-API objects (config/context/surface/buffer) are kept in this
 * process.  Each vaEndPicture sends one Annex-B access unit to cedar-vad with
 * a unique token; vaSyncSurface waits for exactly that token's frame and
 * vaExportSurfaceHandle hands its dma-buf to the caller.  A private buffer
 * type (CEDAR_VA_PARAM_SETS) carries SPS/PPS/VPS from the patched FFmpeg,
 * because VA-API decode buffers do not include them.
 *
 * There is no "latest frame" or blank-frame fallback: a surface that cannot
 * get its own token returns VA_STATUS_ERROR_TIMEDOUT instead of showing a
 * stale picture.  The only placeholder dma-buf is the one used to probe export
 * support on a surface that has never been decoded.
 */
#define _GNU_SOURCE

#include <errno.h>
#include <fcntl.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#include <poll.h>
#include <time.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <linux/dma-buf.h>
#include <linux/dma-heap.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

#include <va/va.h>
#include <va/va_backend.h>
#include <va/va_drmcommon.h>

#include "../common/cedar_ipc.h"
#include "../common/vpu_lock.h"
#include "cedar_h264_ps.h"
#include "cedar_hevc_ps.h"
#include "cedar_hevc_ps.c"

#define MAX_CONFIGS 16
#define MAX_CONTEXTS 16
/* VA-API clients allocate a DPB plus a few export surfaces; 64 is plenty for
 * the patched FFmpeg (48 is used by the regression harness).  The real memory
 * bound is the daemon frame budget, not this id table. */
#define MAX_SURFACES 256
#define MAX_SURFACES_PER_DISPLAY 64
#define MAX_BUFFERS 512
#define MAX_AU (8u << 20)

typedef struct {
    int used;
    VAProfile profile;
    VAEntrypoint entrypoint;
    int codec;
    int encode;
} DConfig;

typedef struct {
    int used;
    int config;
    int codec;
    int width;
    int height;
    uint8_t *au;
    size_t au_len;
    size_t au_cap;
    int cur_surface;
    int64_t cur_token;
    int pending;
    int encode;
    int params_injected;
    VAProfile profile;
    VAPictureParameterBufferH264 h264_pp;
    VAIQMatrixBufferH264 h264_iq;
    VASliceParameterBufferH264 h264_sp;
    int have_h264_pp;
    int have_h264_iq;
    int have_h264_sp;
    int have_explicit_params;
    int h264_ps_sent;
    int h264_pps_id;
    int h264_l0_minus1;
    int h264_l1_minus1;
    VAPictureParameterBufferHEVC hevc_pp;
    VAIQMatrixBufferHEVC hevc_iq;
    VASliceParameterBufferHEVC hevc_sp;
    int have_hevc_pp;
    int have_hevc_iq;
    int have_hevc_sp;
    int hevc_sps_sent;
    uint8_t hevc_pps_last[8192];
    int hevc_pps_last_len;
    void *enc;
    VABufferID coded_buf;
    int force_idr;
    int has_reordering;
    int have_last_poc;
    int last_poc;
} DContext;

typedef struct {
    int used;
    VASurfaceID id;
    int width;
    int height;
    int format;
    int fd;
    uint32_t size;
    uint32_t stride;
    uint32_t uv_offset;
    uint8_t *map;          /* mmap of fd, for encode input upload */
    unsigned long phy;     /* cached VPU physical address of fd (see enc_phys) */
    int phy_fd;            /* fd the cached phy belongs to, -1 when invalid */
    int phy_ok;            /* 1 when phy is valid for phy_fd */
    int64_t tokens[32];
    int ntokens;
    int ready;
    int exported_early;    /* dma-buf allocated by ExportSurfaceHandle before decode */
    int registered;        /* dma-buf fd pre-registered with cedar-vad for direct copy */
    int enc_reg_sock;      /* encoder IPC socket where sf->fd was registered */
    int64_t leased_token;  /* zero-copy frame still owned by the daemon */
    VABufferID enc_buf;    /* coded buffer of the last asynchronous encode */
} DSurface;

typedef struct {
    int used;
    int64_t token;
    int fd;
    uint32_t size;
    uint32_t stride;
    uint32_t uv_offset;
} DFrame;

typedef struct {
    int used;
    VABufferType type;
    unsigned int size;
    unsigned int num;
    void *data;
    int is_image;
    /* Asynchronous encode state: set by d_end_picture, cleared when the
     * worker has finished writing the bitstream into `data`. */
    int pending;
    int done;
    int status;
} DBuffer;

typedef struct {
    int sock;
    int next_token;
    DConfig configs[MAX_CONFIGS];
    DContext contexts[MAX_CONTEXTS];
    DSurface surfaces[MAX_SURFACES];
    DFrame frames[MAX_SURFACES];
    DBuffer buffers[MAX_BUFFERS];
    int encode_active;
    int sync_fail_run;   /* consecutive vaSyncSurface timeouts */
    /* Set right after a stream reset: the daemon decoder is brand new, so any
     * P/B frame needs reference pictures that no longer exist.  Drop AUs until
     * the next IDR instead of feeding a broken GOP. */
    int await_idr;
    /* Set when the post-reset IDR has been submitted.  Sync calls still queued
     * for dropped (pre-IDR) access units must not count as failures, otherwise
     * they re-trigger the reset before the first new frame can be delivered. */
    int resync_pending;
    int64_t resync_floor;   /* tokens older than this predate the post-reset IDR */
} DState;

static DState *state(VADriverContextP ctx) { return (DState *)ctx->pDriverData; }

/* FFmpeg decodes on one thread and maps/exports frames on another, so every
 * entry point that touches driver state or the daemon socket must be
 * serialised.  The mutex is recursive because some entry points call each
 * other (e.g. vaExportSurfaceHandle -> vaSyncSurface). */
static pthread_mutex_t g_lock;
static pthread_once_t g_lock_once = PTHREAD_ONCE_INIT;

static void lock_init(void)
{
    pthread_mutexattr_t attr;
    pthread_mutexattr_init(&attr);
    pthread_mutexattr_settype(&attr, PTHREAD_MUTEX_RECURSIVE);
    pthread_mutex_init(&g_lock, &attr);
    pthread_mutexattr_destroy(&attr);
}

#define LOCK()   do { pthread_once(&g_lock_once, lock_init); pthread_mutex_lock(&g_lock); } while (0)
#define UNLOCK() pthread_mutex_unlock(&g_lock)
#define RET(x)   do { VAStatus _rc = (x); UNLOCK(); return _rc; } while (0)

static int dbg(void)
{
    static int v = -1;
    if (v < 0) v = getenv("CEDAR_VA_DEBUG") != NULL;
    return v;
}

static int alloc_dmabuf(uint32_t size)
{
    int heap = open("/dev/dma_heap/system", O_RDWR | O_CLOEXEC);
    if (heap < 0) return -1;
    struct dma_heap_allocation_data data;
    memset(&data, 0, sizeof(data));
    data.len = size;
    data.fd_flags = O_RDWR | O_CLOEXEC;
    if (ioctl(heap, DMA_HEAP_IOCTL_ALLOC, &data) < 0) {
        close(heap);
        return -1;
    }
    close(heap);
    return (int)data.fd;
}

#include "cedar_encoder.c"

/* -------------------------------------------------------------------------
 * Asynchronous VPU encode queue.
 *
 * d_end_picture() hands the frame to a worker thread and returns immediately,
 * so FFmpeg can keep converting the next frame while the VPU encodes this one
 * (the two use different hardware). The worker runs the same enc_frame() as
 * before and marks the coded buffer done; vaMapBuffer()/vaSyncSurface() wait
 * for that flag, which is where the VPU latency is finally observed.
 *
 * Falls back to the old synchronous path if the queue cannot be started.
 * ------------------------------------------------------------------------- */
typedef struct {
    CedarEnc *enc;
    DSurface *sf;
    DBuffer *coded;
    int force_idr;
} EncJob;

static struct {
    EncJob jobs[8];
    int head, tail, count;
    int started, stop;
    pthread_mutex_t lock;
    pthread_cond_t work;
    pthread_cond_t done;
    pthread_t thread;
} g_encq = {
    .lock = PTHREAD_MUTEX_INITIALIZER,
    .work = PTHREAD_COND_INITIALIZER,
    .done = PTHREAD_COND_INITIALIZER,
};

static int g_venc_broken;   /* worker stuck in the VPU: refuse new encodes */

static void *enc_worker(void *arg)
{
    (void) arg;
    for (;;) {
        pthread_mutex_lock(&g_encq.lock);
        while (g_encq.count == 0 && !g_encq.stop)
            pthread_cond_wait(&g_encq.work, &g_encq.lock);
        if (g_encq.count == 0 && g_encq.stop) {
            pthread_mutex_unlock(&g_encq.lock);
            break;
        }
        EncJob job = g_encq.jobs[g_encq.head];
        g_encq.head = (g_encq.head + 1) % 8;
        g_encq.count--;
        pthread_mutex_unlock(&g_encq.lock);

        /* cedar-vad arbitrates encode and decode internally under cedar_lock. */
        int rc = enc_frame(job.enc, job.sf, job.coded, job.force_idr);

        pthread_mutex_lock(&g_encq.lock);
        job.coded->status = rc;
        job.coded->done = 1;
        pthread_cond_broadcast(&g_encq.done);
        pthread_mutex_unlock(&g_encq.lock);
    }
    return NULL;
}

static int encq_push(CedarEnc *enc, DSurface *sf, DBuffer *coded, int force_idr)
{
    if (!enc || enc->dying || g_venc_broken) return -1;
    if (!g_encq.started) {
        if (pthread_create(&g_encq.thread, NULL, enc_worker, NULL) != 0) return -1;
        g_encq.started = 1;
    }
    pthread_mutex_lock(&g_encq.lock);
    if (g_encq.count == 8) {
        pthread_mutex_unlock(&g_encq.lock);
        return -1;
    }
    coded->pending = 1;
    coded->done = 0;
    coded->status = -1;
    g_encq.jobs[g_encq.tail] = (EncJob) { enc, sf, coded, force_idr };
    g_encq.tail = (g_encq.tail + 1) % 8;
    g_encq.count++;
    pthread_cond_signal(&g_encq.work);
    pthread_mutex_unlock(&g_encq.lock);
    return 0;
}

static int64_t enc_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

/* How long a client may wait for one VPU encode frame.  Sunshine's session
 * thread must never block forever: the vendor encoder can wedge inside
 * cedardev_ioctl() after a VPU hiccup, and that is what used to show up as
 * "Hang detected! Session failed to terminate in 10 seconds". */
#define ENC_WAIT_MS 3000

static int encq_wait(DBuffer *coded)
{
    if (!coded || !coded->pending) return 0;
    int64_t deadline = enc_ms() + ENC_WAIT_MS;
    int rc = 0;
    pthread_mutex_lock(&g_encq.lock);
    while (!coded->done) {
        int64_t remaining = deadline - enc_ms();
        if (remaining <= 0) { rc = -1; break; }
        struct timespec ts;
        clock_gettime(CLOCK_REALTIME, &ts);
        ts.tv_sec += remaining / 1000;
        ts.tv_nsec += (remaining % 1000) * 1000000L;
        if (ts.tv_nsec >= 1000000000L) { ts.tv_sec++; ts.tv_nsec -= 1000000000L; }
        if (pthread_cond_timedwait(&g_encq.done, &g_encq.lock, &ts) == ETIMEDOUT &&
            enc_ms() >= deadline) {
            rc = -1;
            break;
        }
    }
    pthread_mutex_unlock(&g_encq.lock);
    coded->pending = 0;
    if (rc != 0) {
        fprintf(stderr, "cedar_va: encode wait timed out after %d ms\n", ENC_WAIT_MS);
        return -1;
    }
    return coded->status;
}

/* Stop the encode worker with a deadline.  Returns 0 when it exited cleanly,
 * -1 when it is stuck inside the VPU (the caller must then stop freeing state
 * the worker may still touch). */
static int encq_stop(void)
{
    if (!g_encq.started) return 0;
    int clean = 0;
    pthread_mutex_lock(&g_encq.lock);
    g_encq.stop = 1;
    pthread_cond_broadcast(&g_encq.work);
    pthread_mutex_unlock(&g_encq.lock);

    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    ts.tv_sec += 1;
    if (pthread_timedjoin_np(g_encq.thread, NULL, &ts) == 0) {
        clean = 1;
    } else {
        fprintf(stderr, "cedar_va: encode worker stuck in the VPU, abandoning it\n");
        g_venc_broken = 1;
        pthread_detach(g_encq.thread);
    }

    pthread_mutex_lock(&g_encq.lock);
    if (clean) {
        for (int i = 0; i < g_encq.count; i++) {
            DBuffer *c = g_encq.jobs[(g_encq.head + i) % 8].coded;
            if (c) { c->status = -1; c->done = 1; c->pending = 0; }
        }
        g_encq.head = g_encq.tail = g_encq.count = 0;
    }
    g_encq.stop = 0;
    g_encq.started = 0;
    pthread_cond_broadcast(&g_encq.done);
    pthread_mutex_unlock(&g_encq.lock);
    return clean ? 0 : -1;
}

/* -------------------------------------------------------------------------
 * Encoder retire queue.
 *
 * VideoEncUnInit()/VideoEncDestroy() talk to the VPU and can block forever
 * inside the kernel when the device is busy or wedged.  Destroying a VA
 * context therefore only marks the encoder "dying" and hands it to a janitor
 * thread; Sunshine's session thread returns immediately and its 10 second
 * hang detector never fires.  A watchdog thread restarts the process if a
 * teardown really does wedge, so we degrade to a fast restart instead of a
 * half-dead stream host.
 * ---------------------------------------------------------------------- */
#define ENC_RETIRE_MAX 8
#define ENC_RETIRE_TIMEOUT_MS 3000

static struct {
    pthread_mutex_t lock;
    pthread_cond_t cv;
    CedarEnc *q[ENC_RETIRE_MAX];
    int n;
    int started;
} g_retire = {
    .lock = PTHREAD_MUTEX_INITIALIZER,
    .cv = PTHREAD_COND_INITIALIZER,
};

static void enc_destroy_now(CedarEnc *e)
{
    enc_destroy(e);
}

static void *enc_retire_thread(void *arg)
{
    (void)arg;
    for (;;) {
        pthread_mutex_lock(&g_retire.lock);
        while (g_retire.n == 0) pthread_cond_wait(&g_retire.cv, &g_retire.lock);
        CedarEnc *e = g_retire.q[0];
        g_retire.n--;
        memmove(&g_retire.q[0], &g_retire.q[1], (size_t)g_retire.n * sizeof(g_retire.q[0]));
        pthread_mutex_unlock(&g_retire.lock);
        enc_destroy_now(e);
    }
    return NULL;
}

static void enc_retire(CedarEnc *e)
{
    if (!e) return;
    e->dying = 1;
    if (!g_retire.started) {
        pthread_t th;
        if (pthread_create(&th, NULL, enc_retire_thread, NULL) != 0) {
            enc_destroy_now(e);
            return;
        }
        pthread_detach(th);
        g_retire.started = 1;
    }
    pthread_mutex_lock(&g_retire.lock);
    if (g_retire.n < ENC_RETIRE_MAX) {
        g_retire.q[g_retire.n++] = e;
        pthread_cond_signal(&g_retire.cv);
        pthread_mutex_unlock(&g_retire.lock);
    } else {
        pthread_mutex_unlock(&g_retire.lock);
        enc_destroy_now(e);   /* queue full: last resort */
    }
}

static VAStatus stub(void) { return VA_STATUS_ERROR_UNIMPLEMENTED; }

static int ipc_send(DState *s, CedarMsg *m, const void *payload, size_t len)
{
    struct iovec iov[2] = {
        { .iov_base = m, .iov_len = sizeof(*m) },
        { .iov_base = (void *)payload, .iov_len = len },
    };
    struct msghdr msg;
    memset(&msg, 0, sizeof(msg));
    msg.msg_iov = iov;
    msg.msg_iovlen = len ? 2 : 1;
    while (sendmsg(s->sock, &msg, MSG_NOSIGNAL) < 0) {
        if (errno == EINTR) continue;
        return -1;
    }
    return 0;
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

static int ipc_send_fd(DState *s, CedarMsg *m, const void *payload, size_t len, int send_fd)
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
    while (sendmsg(s->sock, &msg, MSG_NOSIGNAL) < 0) {
        if (errno == EINTR) continue;
        return -1;
    }
    return 0;
}

/* Returns 0 on a reply, -1 on a broken connection, -2 on timeout.  A timeout
 * is what keeps a wedged daemon from blocking the client's decoder thread
 * forever: recvmsg() on a seqpacket socket has no natural deadline. */
static int ipc_recv_to(DState *s, CedarReply *r, int *outfd, int timeout_ms)
{
    if (s->sock < 0) return -1;
    if (outfd) *outfd = -1;
    if (timeout_ms >= 0) {
        struct pollfd p;
        p.fd = s->sock;
        p.events = POLLIN;
        p.revents = 0;
        int pr;
        do { pr = poll(&p, 1, timeout_ms); } while (pr < 0 && errno == EINTR);
        if (pr == 0) return -2;
        if (pr < 0) return -1;
    }
    struct iovec iov = { .iov_base = r, .iov_len = sizeof(*r) };
    char cbuf[CMSG_SPACE(sizeof(int))];
    struct msghdr msg;
    memset(&msg, 0, sizeof(msg));
    msg.msg_iov = &iov;
    msg.msg_iovlen = 1;
    msg.msg_control = cbuf;
    msg.msg_controllen = sizeof(cbuf);
    ssize_t n;
    while ((n = recvmsg(s->sock, &msg, 0)) < 0) {
        if (errno == EINTR) continue;
        return -1;
    }
    if (n < (ssize_t)sizeof(*r)) return -1;
    if (outfd) {
        for (struct cmsghdr *c = CMSG_FIRSTHDR(&msg); c; c = CMSG_NXTHDR(&msg, c)) {
            if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_RIGHTS) {
                memcpy(outfd, CMSG_DATA(c), sizeof(int));
            }
        }
    }
    return 0;
}

static int ipc_recv(DState *s, CedarReply *r, int *outfd)
{
    return ipc_recv_to(s, r, outfd, -1);
}

/* Drop the connection and every frame/surface state tied to it.  The next
 * vaEndPicture reconnects and the daemon rebuilds its decoder, which is the
 * only way out of a stream that mis-decoded (missing IDR / stale tokens). */
static void shim_reset_stream(DState *s)
{
    if (s->sock >= 0) {
        CedarMsg m;
        memset(&m, 0, sizeof(m));
        m.magic = CEDAR_IPC_MAGIC;
        m.version = CEDAR_IPC_VERSION;
        m.op = CEDAR_OP_DESTROY;
        if (ipc_send(s, &m, NULL, 0) == 0) {
            CedarReply r;
            int rfd = -1;
            if (ipc_recv_to(s, &r, &rfd, 100) == 0 && rfd >= 0) close(rfd);
        }
        close(s->sock);
        s->sock = -1;
    }
    for (int i = 0; i < MAX_SURFACES; i++) {
        DFrame *f = &s->frames[i];
        if (f->used && f->fd >= 0) close(f->fd);
        if (f->used) { memset(f, 0, sizeof(*f)); f->fd = -1; }
    }
    for (int i = 0; i < MAX_SURFACES; i++) {
        DSurface *sf = &s->surfaces[i];
        if (!sf->used) continue;
        if (!sf->exported_early && sf->fd >= 0) {
            if (sf->map) { munmap(sf->map, sf->size); sf->map = NULL; }
            close(sf->fd); sf->fd = -1;
        }
        sf->ntokens = 0;
        sf->ready = 0;
        sf->registered = 0;
        sf->leased_token = 0;
    }
    if (!s->await_idr)
        fprintf(stderr, "cedar_va: stream reset; dropping AUs until the next IDR\n");
    s->await_idr = 1;
    s->resync_pending = 0;
    s->sync_fail_run = 0;
}

static int g_caps_probed = 0;
static int g_dec_max_w = 1920, g_dec_max_h = 1088;
static int g_enc_max_w = 1920, g_enc_max_h = 1088;

static void apply_hello_caps(const CedarReply *r)
{
    if (r->width >= 16 && r->width <= 16384 &&
        r->height >= 16 && r->height <= 16384) {
        g_dec_max_w = r->width;
        g_dec_max_h = r->height;
    }
    if (r->reserved[0] >= 16 && r->reserved[0] <= 16384 &&
        r->reserved[1] >= 16 && r->reserved[1] <= 16384) {
        g_enc_max_w = (int)r->reserved[0];
        g_enc_max_h = (int)r->reserved[1];
    }
    g_caps_probed = 1;
}

static void probe_caps_once(void)
{
    if (g_caps_probed) return;
    const char *paths[] = { CEDAR_IPC_SOCKET, CEDAR_IPC_SOCKET_USER };
    for (size_t i = 0; i < sizeof(paths) / sizeof(paths[0]); i++) {
        int fd = socket(AF_UNIX, SOCK_SEQPACKET, 0);
        if (fd < 0) continue;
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
            struct iovec iov = { .iov_base = &m, .iov_len = sizeof(m) };
            struct msghdr msg;
            memset(&msg, 0, sizeof(msg));
            msg.msg_iov = &iov;
            msg.msg_iovlen = 1;
            if (sendmsg(fd, &msg, MSG_NOSIGNAL) >= 0) {
                struct pollfd p = { .fd = fd, .events = POLLIN, .revents = 0 };
                int pr;
                do { pr = poll(&p, 1, 1000); } while (pr < 0 && errno == EINTR);
                if (pr > 0) {
                    CedarReply r;
                    memset(&r, 0, sizeof(r));
                    ssize_t n;
                    while ((n = recv(fd, &r, sizeof(r), 0)) < 0 && errno == EINTR) {}
                    if (n >= (ssize_t)sizeof(r) && r.status == CEDAR_REPLY_OK) {
                        apply_hello_caps(&r);
                        close(fd);
                        return;
                    }
                }
            }
        }
        close(fd);
    }
    /* Fallback when cedar-vad is unreachable: inspect DT compatible. */
    int dfd = open("/proc/device-tree/compatible", O_RDONLY);
    if (dfd >= 0) {
        char buf[512];
        ssize_t r = read(dfd, buf, sizeof(buf) - 1);
        close(dfd);
        if (r > 0) {
            for (ssize_t i = 0; i < r; i++) if (buf[i] == '\0') buf[i] = ' ';
            buf[r] = '\0';
            if (strstr(buf, "sun60i") || strstr(buf, "a733")) {
                g_dec_max_w = 3840; g_dec_max_h = 2160;
                g_enc_max_w = 3840; g_enc_max_h = 2160;
            } else if (strstr(buf, "sun55i") || strstr(buf, "a527") ||
                       strstr(buf, "a523") || strstr(buf, "t527") ||
                       strstr(buf, "sun50i-h616") || strstr(buf, "sun50i-h618")) {
                g_dec_max_w = 3840; g_dec_max_h = 2160;
            }
        }
    }
    g_caps_probed = 1;
}

static int ipc_connect(DState *s)
{
    if (s->sock >= 0) return 0;
    const char *paths[] = { CEDAR_IPC_SOCKET, CEDAR_IPC_SOCKET_USER };
    for (size_t i = 0; i < sizeof(paths) / sizeof(paths[0]); i++) {
        int fd = socket(AF_UNIX, SOCK_SEQPACKET, 0);
        if (fd < 0) continue;
        struct sockaddr_un a;
        memset(&a, 0, sizeof(a));
        a.sun_family = AF_UNIX;
        snprintf(a.sun_path, sizeof(a.sun_path), "%s", paths[i]);
        if (connect(fd, (struct sockaddr *)&a, sizeof(a)) == 0) {
            s->sock = fd;
            CedarMsg m;
            memset(&m, 0, sizeof(m));
            m.magic = CEDAR_IPC_MAGIC;
            m.version = CEDAR_IPC_VERSION;
            m.op = CEDAR_OP_HELLO;
            if (ipc_send(s, &m, NULL, 0) == 0) {
                CedarReply r;
                int rfd = -1;
                if (ipc_recv_to(s, &r, &rfd, 1500) == 0) {
                    if (r.status == 0) {
                        apply_hello_caps(&r);
                        for (int j = 0; j < MAX_SURFACES; j++)
                            s->surfaces[j].registered = 0;
                        return 0;
                    }
                    if (r.status == CEDAR_REPLY_BUSY) {
                        close(fd);
                        s->sock = -1;
                        return -2;   /* admission refused */
                    }
                }
            }
            close(fd);
            s->sock = -1;
        } else {
            close(fd);
        }
    }
    return -1;
}

static DConfig *config(DState *s, VAConfigID id)
{
    if (id < 1 || id > MAX_CONFIGS || !s->configs[id - 1].used) return NULL;
    return &s->configs[id - 1];
}

static DContext *context(DState *s, VAContextID id)
{
    if (id < 1 || id > MAX_CONTEXTS || !s->contexts[id - 1].used) return NULL;
    return &s->contexts[id - 1];
}

static DSurface *surface(DState *s, VASurfaceID id)
{
    if (id < 1 || id > MAX_SURFACES || !s->surfaces[id - 1].used) return NULL;
    return &s->surfaces[id - 1];
}

static VAStatus d_terminate(VADriverContextP ctx)
{
    LOCK();
    DState *s = state(ctx);
    if (s) {
        /* Bounded: a VPU that stopped answering must not keep Sunshine's main
         * thread inside vaTerminate() (the 10 s hang detector would fire). */
        int stuck = encq_stop();
        if (s->sock >= 0) close(s->sock);
        if (!stuck) {
            for (int i = 0; i < MAX_BUFFERS; i++) free(s->buffers[i].data);
        }
        for (int i = 0; i < MAX_CONTEXTS; i++) {
            if (s->contexts[i].enc) {
                enc_retire((CedarEnc *)s->contexts[i].enc);
                s->contexts[i].enc = NULL;
            }
            if (!stuck) free(s->contexts[i].au);
        }
        if (!stuck) {
            for (int i = 0; i < MAX_SURFACES; i++) {
                if (s->surfaces[i].map) munmap(s->surfaces[i].map, s->surfaces[i].size);
                if (s->surfaces[i].fd >= 0) close(s->surfaces[i].fd);
                if (s->frames[i].fd >= 0) close(s->frames[i].fd);
            }
            free(s);
            ctx->pDriverData = NULL;
        }
        /* If the worker is stuck, everything it can still touch is leaked on
         * purpose: the retire watchdog exits the process shortly. */
    } else {
        ctx->pDriverData = NULL;
    }
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_query_profiles(VADriverContextP ctx, VAProfile *list, int *n)
{
    LOCK();
    if (dbg()) fprintf(stderr, "cedar_va: query profiles\n");
    (void)ctx;
    static const VAProfile profiles[] = {
        VAProfileH264ConstrainedBaseline,
        VAProfileH264Main,
        VAProfileH264High,
        VAProfileHEVCMain,
    };
    int count = (int)(sizeof(profiles) / sizeof(profiles[0]));
    /* VA-API: *n is an output count; the caller allocates
     * vaMaxNumProfiles() (8 here) and ignores the input.  GStreamer's va
     * plugin passes *n = 0, so the old "clamp to *n" logic made it see zero
     * profiles and register zero elements (no vah264dec/vah265dec).  Always
     * report the full list. */
    if (list)
        memcpy(list, profiles, (size_t)count * sizeof(profiles[0]));
    *n = count;
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_query_entrypoints(VADriverContextP ctx, VAProfile profile,
                                    VAEntrypoint *list, int *n)
{
    LOCK();
    (void)ctx;
    if (profile != VAProfileH264ConstrainedBaseline && profile != VAProfileH264Main &&
        profile != VAProfileH264High && profile != VAProfileHEVCMain) {
        *n = 0;
        RET(VA_STATUS_SUCCESS);
    }
    int enc = (profile == VAProfileHEVCMain) ? enc_supports(VENC_CODEC_H265) : 1;
    if (list) {
        list[0] = VAEntrypointVLD;
        *n = 1;
        if (enc) { list[1] = VAEntrypointEncSlice; *n = 2; }
    } else {
        *n = enc ? 2 : 1;
    }
    RET(VA_STATUS_SUCCESS);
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

static VAStatus d_get_attributes(VADriverContextP ctx, VAProfile p, VAEntrypoint e,
                                 VAConfigAttrib *attrs, int num)
{
    LOCK();
    (void)ctx; (void)p;
    int max_w = 1920, max_h = 1088;
    get_max_dims(e == VAEntrypointEncSlice, &max_w, &max_h);
    if (dbg()) { for (int i = 0; i < num; i++) fprintf(stderr, "cedar_va: get attr type=0x%x ep=%d\n", attrs[i].type, (int)e); }
    for (int i = 0; i < num; i++) {
        if (e == VAEntrypointEncSlice) {
            switch (attrs[i].type) {
            case VAConfigAttribRTFormat: attrs[i].value = VA_RT_FORMAT_YUV420; break;
            case VAConfigAttribRateControl:
                attrs[i].value = VA_RC_CBR | VA_RC_VBR; break;
            case VAConfigAttribEncPackedHeaders:
                attrs[i].value = VA_ATTRIB_NOT_SUPPORTED; break;
            case VAConfigAttribEncMaxRefFrames:
                /* one L0 reference, no L1: IPPP with a single past frame */
                attrs[i].value = 1; break;
            case VAConfigAttribMaxPictureWidth: attrs[i].value = (uint32_t)max_w; break;
            case VAConfigAttribMaxPictureHeight: attrs[i].value = (uint32_t)max_h; break;
            default: attrs[i].value = VA_ATTRIB_NOT_SUPPORTED; break;
            }
            continue;
        }
        switch (attrs[i].type) {
        case VAConfigAttribRTFormat: attrs[i].value = VA_RT_FORMAT_YUV420; break;
        case VAConfigAttribDecSliceMode: attrs[i].value = VA_DEC_SLICE_MODE_NORMAL; break;
        case VAConfigAttribMaxPictureWidth: attrs[i].value = (uint32_t)max_w; break;
        case VAConfigAttribMaxPictureHeight: attrs[i].value = (uint32_t)max_h; break;
        default: attrs[i].value = VA_ATTRIB_NOT_SUPPORTED; break;
        }
    }
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_create_config(VADriverContextP ctx, VAProfile profile,
                                VAEntrypoint entrypoint, VAConfigAttrib *attrs,
                                int num, VAConfigID *id)
{
    LOCK();
    if (dbg()) fprintf(stderr, "cedar_va: create config profile=%d ep=%d\n", (int)profile, (int)entrypoint);
    (void)attrs; (void)num;
    DState *s = state(ctx);
    if (!s) RET(VA_STATUS_ERROR_INVALID_CONTEXT);
    int codec = (profile == VAProfileHEVCMain) ? CEDAR_CODEC_HEVC : CEDAR_CODEC_H264;
    int is_encode = (entrypoint == VAEntrypointEncSlice);
    if (!is_encode) {
        int cr = ipc_connect(s);
        if (cr == -2) RET(VA_STATUS_ERROR_MAX_NUM_EXCEEDED);
        if (cr < 0) RET(VA_STATUS_ERROR_OPERATION_FAILED);
    } else {
        s->encode_active = 1;
    }
    for (int i = 0; i < MAX_CONFIGS; i++) {
        if (!s->configs[i].used) {
            s->configs[i].used = 1;
            s->configs[i].profile = profile;
            s->configs[i].entrypoint = entrypoint;
            s->configs[i].codec = codec;
            s->configs[i].encode = is_encode;
            *id = (VAConfigID)(i + 1);
            RET(VA_STATUS_SUCCESS);
        }
    }
    RET(VA_STATUS_ERROR_MAX_NUM_EXCEEDED);
}

static VAStatus d_destroy_config(VADriverContextP ctx, VAConfigID id)
{
    LOCK();
    DState *s = state(ctx);
    DConfig *c = s ? config(s, id) : NULL;
    if (!c) RET(VA_STATUS_ERROR_INVALID_CONFIG);
    memset(c, 0, sizeof(*c));
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_query_config(VADriverContextP ctx, VAConfigID id,
                               VAProfile *profile, VAEntrypoint *entrypoint,
                               VAConfigAttrib *attrs, int *num)
{
    LOCK();
    DState *s = state(ctx);
    DConfig *c = s ? config(s, id) : NULL;
    if (!c) RET(VA_STATUS_ERROR_INVALID_CONFIG);
    if (profile) *profile = c->profile;
    if (entrypoint) *entrypoint = c->entrypoint;
    if (attrs) {
        attrs[0].type = VAConfigAttribRTFormat;
        attrs[0].value = VA_RT_FORMAT_YUV420;
    }
    if (num) *num = 1;
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_create_surfaces(VADriverContextP ctx, int width, int height,
                                  int format, int num, VASurfaceID *ids)
{
    LOCK();
    DState *s = state(ctx);
    if (!s || width <= 0 || height <= 0 || num <= 0) RET(VA_STATUS_ERROR_INVALID_PARAMETER);
    int live = 0;
    for (int i = 0; i < MAX_SURFACES; i++) if (s->surfaces[i].used) live++;
    if (live + num > MAX_SURFACES_PER_DISPLAY)
        RET(VA_STATUS_ERROR_MAX_NUM_EXCEEDED);
    for (int n = 0; n < num; n++) {
        int slot = -1;
        for (int i = 0; i < MAX_SURFACES; i++) if (!s->surfaces[i].used) { slot = i; break; }
        if (slot < 0) RET(VA_STATUS_ERROR_MAX_NUM_EXCEEDED);
        DSurface *sf = &s->surfaces[slot];
        memset(sf, 0, sizeof(*sf));
        sf->used = 1;
        sf->id = (VASurfaceID)(slot + 1);
        sf->width = width;
        sf->height = height;
        sf->format = format;
        sf->fd = -1;
        sf->enc_reg_sock = -1;
        sf->stride = (uint32_t)((width + 15) & ~15);
        uint32_t ah = (uint32_t)((height + 15) & ~15);
        sf->uv_offset = sf->stride * ah;
        sf->size = sf->uv_offset + sf->stride * ah / 2;
        ids[n] = (VASurfaceID)(slot + 1);
    }
    RET(VA_STATUS_SUCCESS);
}

static DFrame *find_frame(DState *s, int64_t token)
{
    for (int i = 0; i < MAX_SURFACES; i++)
        if (s->frames[i].used && s->frames[i].token == token) return &s->frames[i];
    return NULL;
}

static void drop_frame(DState *s, int64_t token)
{
    DFrame *f = find_frame(s, token);
    if (!f) return;
    if (f->fd >= 0) close(f->fd);
    memset(f, 0, sizeof(*f));
    f->fd = -1;
}

static DFrame *new_frame(DState *s, int64_t token)
{
    for (int i = 0; i < MAX_SURFACES; i++) {
        if (!s->frames[i].used) {
            s->frames[i].used = 1;
            s->frames[i].token = token;
            s->frames[i].fd = -1;
            return &s->frames[i];
        }
    }
    return NULL;
}

/* Tell the daemon we will never collect this token's frame, then forget any
 * local copy.  Called when a surface is destroyed or reused with a token queue
 * that overflowed, never on the normal sync path. */
static void release_token(DState *s, int64_t token)
{
    if (s->sock >= 0) {
        CedarMsg m;
        memset(&m, 0, sizeof(m));
        m.magic = CEDAR_IPC_MAGIC; m.version = CEDAR_IPC_VERSION;
        m.op = CEDAR_OP_RELEASE; m.token = token;
        if (ipc_send(s, &m, NULL, 0) == 0) {
            CedarReply r; int rfd = -1;
            /* Never block a surface recycle on a wedged daemon. */
            if (ipc_recv_to(s, &r, &rfd, 200) == 0 && rfd >= 0) close(rfd);
        }
    }
    drop_frame(s, token);
}

static int register_surface(DState *s, VASurfaceID id, DSurface *sf)
{
    if (!s || s->sock < 0 || !sf || sf->fd < 0) return -1;
    CedarSurfaceInfo si;
    si.size = sf->size;
    si.stride = sf->stride;
    si.uv_offset = sf->uv_offset;
    CedarMsg m;
    memset(&m, 0, sizeof(m));
    m.magic = CEDAR_IPC_MAGIC;
    m.version = CEDAR_IPC_VERSION;
    m.op = CEDAR_OP_REG_SURFACE;
    m.surface = (int)id;
    m.width = sf->width;
    m.height = sf->height;
    m.payload_len = (uint32_t)sizeof(si);
    if (ipc_send_fd(s, &m, &si, sizeof(si), sf->fd) < 0) return -1;
    CedarReply r; int rfd = -1;
    if (ipc_recv_to(s, &r, &rfd, 1000) < 0) return -1;
    if (rfd >= 0) close(rfd);
    return r.status == CEDAR_REPLY_OK ? 0 : -1;
}

static void unregister_surface(DState *s, VASurfaceID id, DSurface *sf)
{
    if (!s || !sf || !sf->registered) return;
    sf->registered = 0;
    if (s->sock < 0) return;
    CedarMsg m;
    memset(&m, 0, sizeof(m));
    m.magic = CEDAR_IPC_MAGIC;
    m.version = CEDAR_IPC_VERSION;
    m.op = CEDAR_OP_UNREG_SURFACE;
    m.surface = (int)id;
    if (ipc_send(s, &m, NULL, 0) == 0) {
        CedarReply r; int rfd = -1;
        if (ipc_recv_to(s, &r, &rfd, 200) == 0 && rfd >= 0) close(rfd);
    }
}

static void release_surface(DState *s, VASurfaceID id, DSurface *sf)
{
    unregister_surface(s, id, sf);
    if (sf->leased_token) { release_token(s, sf->leased_token); sf->leased_token = 0; }
    for (int i = 0; i < sf->ntokens; i++) release_token(s, sf->tokens[i]);
    sf->ntokens = 0;
    if (sf->map) { munmap(sf->map, sf->size); sf->map = NULL; }
    if (sf->fd >= 0) close(sf->fd);
    sf->fd = -1;
    sf->phy_ok = 0;
    sf->phy_fd = -1;
    sf->ready = 0;
}

static VAStatus d_destroy_surfaces(VADriverContextP ctx, VASurfaceID *ids, int num)
{
    LOCK();
    DState *s = state(ctx);
    if (!s) RET(VA_STATUS_ERROR_INVALID_CONTEXT);
    for (int n = 0; n < num; n++) {
        DSurface *sf = surface(s, ids[n]);
        if (!sf) continue;
        release_surface(s, ids[n], sf);
        memset(sf, 0, sizeof(*sf));
        sf->fd = -1;
    }
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_create_surfaces2(VADriverContextP ctx, unsigned int format,
                                   unsigned int width, unsigned int height,
                                   VASurfaceID *ids, unsigned int num,
                                   VASurfaceAttrib *attrs, unsigned int num_attrs)
{
    LOCK();
    if (dbg() && attrs && num_attrs > 0) {
        for (unsigned int i = 0; i < num_attrs; i++) {
            fprintf(stderr, "cedar_va: create_surfaces2 %ux%u n=%u attr[%u] type=%d val=0x%x\n",
                    width, height, num, i, (int)attrs[i].type,
                    attrs[i].value.type == VAGenericValueTypeInteger ? (unsigned)attrs[i].value.value.i : 0u);
        }
    }
    RET(d_create_surfaces(ctx, (int)width, (int)height, (int)format, (int)num, ids));
}

static VAStatus d_create_context(VADriverContextP ctx, VAConfigID config_id,
                                 int picture_width, int picture_height, int flag,
                                 VASurfaceID *targets, int num_targets,
                                 VAContextID *context_id)
{
    LOCK();
    (void)flag; (void)targets; (void)num_targets;
    DState *s = state(ctx);
    DConfig *c = s ? config(s, config_id) : NULL;
    if (!c) RET(VA_STATUS_ERROR_INVALID_CONFIG);
    for (int i = 0; i < MAX_CONTEXTS; i++) {
        if (!s->contexts[i].used) {
            DContext *dc = &s->contexts[i];
            memset(dc, 0, sizeof(*dc));
            dc->used = 1;
            dc->config = (int)config_id;
            dc->profile = c->profile;
            dc->codec = c->codec;
            dc->width = picture_width;
            dc->height = picture_height;
            dc->cur_surface = 0;
            dc->encode = c->encode;
            dc->h264_pps_id = -1;
            dc->h264_l0_minus1 = 0;
            dc->h264_l1_minus1 = 0;
            if (dbg()) fprintf(stderr, "cedar_va: create context %dx%d encode=%d\n",
                               picture_width, picture_height, c->encode);
            if (c->encode) {
                dc->enc = enc_create(picture_width, picture_height, 0, 0, 0,
                                     c->codec == CEDAR_CODEC_HEVC ? VENC_CODEC_H265
                                                                  : VENC_CODEC_H264);
                if (!dc->enc) RET(VA_STATUS_ERROR_ALLOCATION_FAILED);
            }
            *context_id = (VAContextID)(i + 1);
            RET(VA_STATUS_SUCCESS);
        }
    }
    RET(VA_STATUS_ERROR_MAX_NUM_EXCEEDED);
}

static VAStatus d_destroy_context(VADriverContextP ctx, VAContextID id)
{
    LOCK();
    DState *s = state(ctx);
    DContext *dc = s ? context(s, id) : NULL;
    if (!dc) RET(VA_STATUS_ERROR_INVALID_CONTEXT);
    if (dc->enc) {
        /* Never block the caller (Sunshine's session thread) on the VPU
         * teardown: stop the worker with a deadline, then retire the encoder
         * to the janitor thread. */
        encq_stop();
        enc_retire((CedarEnc *)dc->enc);
        dc->enc = NULL;
    }
    free(dc->au);
    memset(dc, 0, sizeof(*dc));
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_create_buffer(VADriverContextP ctx, VAContextID id, VABufferType type,
                                unsigned int size, unsigned int num, void *data,
                                VABufferID *buf_id)
{
    LOCK();
    (void)id;
    DState *s = state(ctx);
    if (!s || size == 0) RET(VA_STATUS_ERROR_INVALID_PARAMETER);
    for (int i = 0; i < MAX_BUFFERS; i++) {
        if (!s->buffers[i].used) {
            void *copy = malloc(size);
            if (!copy) RET(VA_STATUS_ERROR_ALLOCATION_FAILED);
            if (data) memcpy(copy, data, size);
            else memset(copy, 0, size);
            s->buffers[i].used = 1;
            s->buffers[i].type = type;
            s->buffers[i].size = size;
            s->buffers[i].num = num;
            s->buffers[i].data = copy;
            s->buffers[i].pending = 0;
            s->buffers[i].done = 0;
            s->buffers[i].status = 0;
            *buf_id = (VABufferID)(i + 1);
            RET(VA_STATUS_SUCCESS);
        }
    }
    RET(VA_STATUS_ERROR_MAX_NUM_EXCEEDED);
}

static VAStatus d_buffer_set_num(VADriverContextP ctx, VABufferID id, unsigned int num)
{
    LOCK();
    DState *s = state(ctx);
    if (!s || id < 1 || id > MAX_BUFFERS || !s->buffers[id - 1].used)
        RET(VA_STATUS_ERROR_INVALID_BUFFER);
    s->buffers[id - 1].num = num;
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_map_buffer(VADriverContextP ctx, VABufferID id, void **pbuf)
{
    LOCK();
    DState *s = state(ctx);
    if (!s || id < 1 || id > MAX_BUFFERS || !s->buffers[id - 1].used)
        RET(VA_STATUS_ERROR_INVALID_BUFFER);
    /* The coded buffer is filled by the VPU worker; block until it is done. */
    if (s->buffers[id - 1].pending) {
        DBuffer *b = &s->buffers[id - 1];
        UNLOCK();
        int wrc = encq_wait(b);
        LOCK();
        if (!s->buffers[id - 1].used) RET(VA_STATUS_ERROR_INVALID_BUFFER);
        if (wrc != 0) RET(VA_STATUS_ERROR_ENCODING_ERROR);
    }
    *pbuf = s->buffers[id - 1].data;
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_map_buffer2(VADriverContextP ctx, VABufferID id, void **pbuf, uint32_t flags)
{
    LOCK();
    (void)flags;
    RET(d_map_buffer(ctx, id, pbuf));
}

static VAStatus d_unmap_buffer(VADriverContextP ctx, VABufferID id)
{
    LOCK();
    (void)ctx; (void)id;
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_destroy_buffer(VADriverContextP ctx, VABufferID id)
{
    LOCK();
    DState *s = state(ctx);
    if (!s || id < 1 || id > MAX_BUFFERS || !s->buffers[id - 1].used)
        RET(VA_STATUS_ERROR_INVALID_BUFFER);
    if (s->buffers[id - 1].pending) {
        DBuffer *b = &s->buffers[id - 1];
        UNLOCK();
        (void)encq_wait(b);
        LOCK();
        if (!s->buffers[id - 1].used) RET(VA_STATUS_ERROR_INVALID_BUFFER);
    }
    free(s->buffers[id - 1].data);
    memset(&s->buffers[id - 1], 0, sizeof(s->buffers[id - 1]));
    RET(VA_STATUS_SUCCESS);
}

static int append_au(DContext *dc, const void *data, size_t len, int add_start)
{
    size_t need = dc->au_len + len + (add_start ? 4 : 0);
    if (need > MAX_AU) return -1;
    if (need > dc->au_cap) {
        size_t cap = dc->au_cap ? dc->au_cap : 65536;
        while (cap < need) cap *= 2;
        uint8_t *p = realloc(dc->au, cap);
        if (!p) return -1;
        dc->au = p;
        dc->au_cap = cap;
    }
    if (add_start) {
        dc->au[dc->au_len++] = 0;
        dc->au[dc->au_len++] = 0;
        dc->au[dc->au_len++] = 0;
        dc->au[dc->au_len++] = 1;
    }
    memcpy(dc->au + dc->au_len, data, len);
    dc->au_len += len;
    return 0;
}

static int is_start_code(const uint8_t *p, size_t len)
{
    return len >= 3 && p[0] == 0 && p[1] == 0 && (p[2] == 1 ||
           (len >= 4 && p[2] == 0 && p[3] == 1));
}

/* Does this access unit contain a random-access (IDR) picture?  After
 * shim_reset_stream() the daemon has a brand-new decoder, so P/B frames cannot
 * be decoded until an IDR re-establishes the reference chain.  Only a yes/no
 * answer is needed here, so a plain start-code scan suffices.
 *   H.264: nal_unit_type 5        HEVC: nal_unit_type 19 / 20 */
static int au_has_idr(const uint8_t *au, size_t len, int codec)
{
    for (size_t i = 0; i + 3 < len; i++) {
        if (!(au[i] == 0 && au[i + 1] == 0 && au[i + 2] == 1))
            continue;
        int type = (codec == CEDAR_CODEC_HEVC) ? ((au[i + 3] >> 1) & 0x3F)
                                               : (au[i + 3] & 0x1F);
        if (codec == CEDAR_CODEC_HEVC) {
            if (type == 19 || type == 20) return 1;
        } else if (type == 5) {
            return 1;
        }
    }
    return 0;
}

static VAStatus d_begin_picture(VADriverContextP ctx, VAContextID id, VASurfaceID target)
{
    LOCK();
    DState *s = state(ctx);
    DContext *dc = s ? context(s, id) : NULL;
    DSurface *sf = s ? surface(s, target) : NULL;
    if (!dc || !sf) RET(VA_STATUS_ERROR_INVALID_CONTEXT);
    if (dc->encode) {
        dc->cur_surface = (int)target;
        dc->coded_buf = 0;
        dc->force_idr = 0;
        RET(VA_STATUS_SUCCESS);
    }
    dc->au_len = 0;
    dc->cur_surface = (int)target;
    dc->cur_token = (int64_t)(++s->next_token) + 1000;
    dc->pending = 0;
    dc->have_h264_sp = 0;
    dc->have_hevc_sp = 0;
    dc->have_explicit_params = 0;
    /* A VA-API decode surface holds exactly ONE frame at a time.  If tokens
     * are still queued here, they belong to frames the client dropped: it
     * re-began the surface without ever syncing/exporting them (FFmpeg does
     * exactly this when the renderer skips a late frame).  Keeping such a
     * stale token made the next vaSyncSurface return an OLDER picture than the
     * one the caller just decoded - the image steps backwards and stays a few
     * frames behind.  Release them, then queue the new token. */
    if (!sf->exported_early && sf->fd >= 0) { close(sf->fd); sf->fd = -1; }
    sf->ready = 0;
    /* Releasing a surface means the caller is done with the frame it holds;
     * tell the daemon so it can recycle the vendor picture (zero-copy). */
    if (sf->leased_token) { release_token(s, sf->leased_token); sf->leased_token = 0; }
    if (sf->registered) {
        sf->ntokens = 0;
    } else {
        while (sf->ntokens > 0) {
            release_token(s, sf->tokens[0]);
            memmove(&sf->tokens[0], &sf->tokens[1],
                    (size_t)(sf->ntokens - 1) * sizeof(sf->tokens[0]));
            sf->ntokens--;
        }
    }
    sf->tokens[sf->ntokens++] = dc->cur_token;
    if (dbg()) fprintf(stderr, "cedar_va: begin surf=%u token=%lld ntokens=%d\n",
                       target, (long long)dc->cur_token, sf->ntokens);
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_render_picture(VADriverContextP ctx, VAContextID id,
                                 VABufferID *buffers, int num)
{
    LOCK();
    DState *s = state(ctx);
    DContext *dc = s ? context(s, id) : NULL;
    if (!dc) RET(VA_STATUS_ERROR_INVALID_CONTEXT);
    if (dc->encode) {
        for (int i = 0; i < num; i++) {
            VABufferID bid = buffers[i];
            if (bid < 1 || bid > MAX_BUFFERS || !s->buffers[bid - 1].used) continue;
            DBuffer *b = &s->buffers[bid - 1];
            if (b->type == VAEncSequenceParameterBufferType) {
                unsigned bps = 0, ts = 0, tick = 0;
                int fps = 30, gop = 30;
                if (dc->codec == CEDAR_CODEC_HEVC) {
                    VAEncSequenceParameterBufferHEVC *seq =
                        (VAEncSequenceParameterBufferHEVC *)b->data;
                    bps = seq->bits_per_second;
                    ts = seq->vui_time_scale;
                    tick = seq->vui_num_units_in_tick;
                    if (seq->intra_period) gop = (int)seq->intra_period;
                } else {
                    VAEncSequenceParameterBufferH264 *seq =
                        (VAEncSequenceParameterBufferH264 *)b->data;
                    bps = seq->bits_per_second;
                    ts = seq->time_scale;
                    tick = seq->num_units_in_tick;
                    if (seq->intra_period) gop = (int)seq->intra_period;
                }
                if (ts && tick) fps = (int)(ts / (2 * tick));
                if (dbg()) fprintf(stderr, "cedar_va: enc seq codec=%d bps=%u fps=%d gop=%d\n",
                                   dc->codec, bps, fps, gop);
                enc_update_seq((CedarEnc *)dc->enc, (int)bps, fps, gop);
                dc->force_idr = 1;
            } else if (b->type == VAEncPictureParameterBufferType) {
                if (dc->codec == CEDAR_CODEC_HEVC) {
                    VAEncPictureParameterBufferHEVC *pic =
                        (VAEncPictureParameterBufferHEVC *)b->data;
                    dc->coded_buf = pic->coded_buf;
                    if (pic->pic_fields.bits.idr_pic_flag) dc->force_idr = 1;
                } else {
                    VAEncPictureParameterBufferH264 *pic =
                        (VAEncPictureParameterBufferH264 *)b->data;
                    dc->coded_buf = pic->coded_buf;
                    if (pic->pic_fields.bits.idr_pic_flag) dc->force_idr = 1;
                }
            } else if (b->type == VAEncMiscParameterBufferType) {
                VAEncMiscParameterBuffer *misc = (VAEncMiscParameterBuffer *)b->data;
                if (misc->type == VAEncMiscParameterTypeRateControl) {
                    VAEncMiscParameterRateControl *rc =
                        (VAEncMiscParameterRateControl *)misc->data;
                    if (dbg()) fprintf(stderr, "cedar_va: enc rc bps=%u\n", rc->bits_per_second);
                    if (rc->bits_per_second)
                        enc_update_seq((CedarEnc *)dc->enc, (int)rc->bits_per_second, 0, 0);
                } else if (misc->type == VAEncMiscParameterTypeFrameRate) {
                    VAEncMiscParameterFrameRate *fr =
                        (VAEncMiscParameterFrameRate *)misc->data;
                    /* framerate is (den << 16) | num, not a plain fps value. */
                    int fnum = (int)(fr->framerate & 0xffff);
                    int fden = (int)(fr->framerate >> 16);
                    int fps = (fden > 0 && fnum > 0) ? (fnum / fden) : 0;
                    if (dbg()) fprintf(stderr, "cedar_va: enc fr raw=%u num=%d den=%d fps=%d\n",
                                       fr->framerate, fnum, fden, fps);
                    if (fps > 0 && fps <= 240)
                        enc_update_seq((CedarEnc *)dc->enc, 0, fps, 0);
                }
            }
        }
        RET(VA_STATUS_SUCCESS);
    }
    /* GStreamer's vah264dec/vah265dec parse SPS/PPS themselves and never
     * submit them to VA-API; CedarX is an Annex-B stream decoder and cannot
     * start without them.  The application writes the SPS/PPS/VPS NALs to a
     * file (CEDAR_VA_PARAMS_FILE) before the pipeline starts; prepend them to
     * the first access unit of this context.  Scoped to this process, so it
     * cannot leak into moonlight/FFmpeg sessions. */
    if (!dc->params_injected) {
        const char *ppath = getenv("CEDAR_VA_PARAMS_FILE");
        if (ppath && *ppath) {
            FILE *pf = fopen(ppath, "rb");
            if (pf) {
                long plen = 0;
                if (fseek(pf, 0, SEEK_END) == 0) plen = ftell(pf);
                if (plen > 0 && (size_t)plen <= MAX_AU) {
                    uint8_t *pbuf = malloc((size_t)plen);
                    if (pbuf && fseek(pf, 0, SEEK_SET) == 0 &&
                        fread(pbuf, 1, (size_t)plen, pf) == (size_t)plen) {
                        if (dbg()) fprintf(stderr, "cedar_va: prepend %ld parameter-set bytes\n", plen);
                        append_au(dc, pbuf, (size_t)plen, !is_start_code(pbuf, (size_t)plen));
                        dc->params_injected = 1;
                        dc->have_explicit_params = 1;
                    }
                    free(pbuf);
                }
                fclose(pf);
            }
        }
    }
    for (int i = 0; i < num; i++) {
        VABufferID bid = buffers[i];
        if (bid < 1 || bid > MAX_BUFFERS || !s->buffers[bid - 1].used) continue;
        DBuffer *b = &s->buffers[bid - 1];
        if (b->type == CEDAR_VA_FULL_AU) {
            dc->have_explicit_params = 1;
            if (append_au(dc, b->data, b->size, 0) < 0) RET(VA_STATUS_ERROR_ALLOCATION_FAILED);
        } else if (b->type == CEDAR_VA_PARAM_SETS) {
            dc->have_explicit_params = 1;
            const uint8_t *p = b->data;
            size_t left = b->size;
            uint32_t count = 0;
            if (left < 4) continue;
            memcpy(&count, p, 4); p += 4; left -= 4;
            for (uint32_t k = 0; k < count && left >= 4; k++) {
                uint32_t n = 0;
                memcpy(&n, p, 4); p += 4; left -= 4;
                if (n > left) break;
                if (append_au(dc, p, n, 1) < 0) RET(VA_STATUS_ERROR_ALLOCATION_FAILED);
                p += n; left -= n;
            }
        } else if (b->type == VAPictureParameterBufferType &&
                   dc->codec == CEDAR_CODEC_H264 &&
                   b->size >= sizeof(VAPictureParameterBufferH264)) {
            memcpy(&dc->h264_pp, b->data, sizeof(VAPictureParameterBufferH264));
            dc->have_h264_pp = 1;
        } else if (b->type == VAIQMatrixBufferType &&
                   dc->codec == CEDAR_CODEC_H264 &&
                   b->size >= sizeof(VAIQMatrixBufferH264)) {
            memcpy(&dc->h264_iq, b->data, sizeof(VAIQMatrixBufferH264));
            dc->have_h264_iq = 1;
        } else if (b->type == VASliceParameterBufferType &&
                   dc->codec == CEDAR_CODEC_H264 &&
                   b->size >= sizeof(VASliceParameterBufferH264)) {
            memcpy(&dc->h264_sp, b->data, sizeof(VASliceParameterBufferH264));
            dc->have_h264_sp = 1;
        } else if (b->type == VAPictureParameterBufferType &&
                   dc->codec == CEDAR_CODEC_HEVC &&
                   b->size >= sizeof(VAPictureParameterBufferHEVC)) {
            memcpy(&dc->hevc_pp, b->data, sizeof(VAPictureParameterBufferHEVC));
            dc->have_hevc_pp = 1;
        } else if (b->type == VAIQMatrixBufferType &&
                   dc->codec == CEDAR_CODEC_HEVC &&
                   b->size >= sizeof(VAIQMatrixBufferHEVC)) {
            memcpy(&dc->hevc_iq, b->data, sizeof(VAIQMatrixBufferHEVC));
            dc->have_hevc_iq = 1;
        } else if (b->type == VASliceParameterBufferType &&
                   dc->codec == CEDAR_CODEC_HEVC &&
                   b->size >= sizeof(VASliceParameterBufferHEVC)) {
            memcpy(&dc->hevc_sp, b->data, sizeof(VASliceParameterBufferHEVC));
            dc->have_hevc_sp = 1;
        } else if (b->type == VASliceDataBufferType) {
            if (dc->codec == CEDAR_CODEC_HEVC && dc->have_hevc_pp &&
                !dc->have_explicit_params && b->size > 0) {
                const uint8_t *nal = (const uint8_t *)b->data;
                size_t nal_len = b->size;
                if (nal_len >= 4 && nal[0] == 0 && nal[1] == 0 && nal[2] == 0 && nal[3] == 1) {
                    nal += 4; nal_len -= 4;
                } else if (nal_len >= 3 && nal[0] == 0 && nal[1] == 0 && nal[2] == 1) {
                    nal += 3; nal_len -= 3;
                }
                if (nal_len >= 3) {
                    if (dc->au_len == 0) {
                        int nal_type = (nal[0] >> 1) & 0x3F;
                        int irap = (nal_type >= 16 && nal_type <= 21);
                        int poc = dc->hevc_pp.CurrPic.pic_order_cnt;
                        if (irap) {
                            dc->have_last_poc = 1;
                            dc->last_poc = poc;
                        } else if (dc->have_last_poc) {
                            if (poc < dc->last_poc && (dc->last_poc - poc) <= 64) dc->has_reordering = 1;
                            else dc->last_poc = poc;
                        } else {
                            dc->have_last_poc = 1;
                            dc->last_poc = poc;
                        }
                        int pps_id = hevc_peek_pps_id(nal, nal_len);
                        if (pps_id < 0) pps_id = 0;
                        uint8_t hdr[8192];
                        if (!dc->hevc_sps_sent || irap) {
                            int main10 = dc->hevc_pp.bit_depth_luma_minus8 > 0;
                            int vn = hevc_write_vps(hdr, sizeof(hdr), &dc->hevc_pp, main10);
                            if (vn > 0 && append_au(dc, hdr, (size_t)vn, 0) < 0)
                                RET(VA_STATUS_ERROR_ALLOCATION_FAILED);
                            int sn = hevc_write_sps(hdr, sizeof(hdr), &dc->hevc_pp, main10);
                            if (sn > 0 && append_au(dc, hdr, (size_t)sn, 0) < 0)
                                RET(VA_STATUS_ERROR_ALLOCATION_FAILED);
                            dc->hevc_pps_last_len = 0;
                            dc->hevc_sps_sent = 1;
                            if (dbg()) fprintf(stderr, "cedar_va: synth HEVC VPS(%dB)/SPS(%dB) irap=%d\n", vn, sn, irap);
                        }
                        int iq_ok = dc->have_hevc_iq && hevc_iq_usable(&dc->hevc_iq);
                        int pn = hevc_write_pps(hdr, sizeof(hdr), &dc->hevc_pp, pps_id,
                                                iq_ok ? &dc->hevc_iq : NULL);
                        if (pn <= 0) {
                            dc->hevc_sps_sent = 0;
                            RET(VA_STATUS_ERROR_DECODING_ERROR);
                        }
                        if (pn != dc->hevc_pps_last_len ||
                            memcmp(hdr, dc->hevc_pps_last, (size_t)pn) != 0) {
                            if (append_au(dc, hdr, (size_t)pn, 0) < 0)
                                RET(VA_STATUS_ERROR_ALLOCATION_FAILED);
                            memcpy(dc->hevc_pps_last, hdr, (size_t)pn);
                            dc->hevc_pps_last_len = pn;
                        }
                    }
                    int need_rewrite = (dc->hevc_pp.num_short_term_ref_pic_sets > 0 ||
                                        dc->hevc_pp.num_long_term_ref_pic_sps > 0);
                    if (need_rewrite && dc->have_hevc_sp) {
                        size_t rew_cap = (size_t)dc->hevc_sp.slice_data_byte_offset * 2 + 1024;
                        uint8_t *rew = malloc(rew_cap);
                        if (!rew) RET(VA_STATUS_ERROR_ALLOCATION_FAILED);
                        size_t data_start = 0;
                        int rn = hevc_rewrite_slice_rps(
                            nal, nal_len, &dc->hevc_pp, dc->hevc_sp.RefPicList,
                            dc->hevc_sp.slice_data_byte_offset, rew, rew_cap, &data_start);
                        if (rn > 0) {
                            int rc1 = append_au(dc, rew, (size_t)rn, 1);
                            int rc2 = (rc1 == 0) ? append_au(dc, nal + data_start, nal_len - data_start, 0) : -1;
                            free(rew);
                            if (rc2 < 0) RET(VA_STATUS_ERROR_ALLOCATION_FAILED);
                            continue;
                        }
                        free(rew);
                        if (rn < 0) {
                            if (dbg()) fprintf(stderr, "cedar_va: HEVC slice RPS rewrite failed\n");
                            dc->hevc_sps_sent = 0;
                            RET(VA_STATUS_ERROR_DECODING_ERROR);
                        }
                    }
                }
            }
            if (dc->codec == CEDAR_CODEC_H264 && dc->have_h264_pp &&
                !dc->have_explicit_params && dc->au_len == 0 && b->size > 0) {
                const uint8_t *nal = (const uint8_t *)b->data;
                size_t nal_len = b->size;
                if (nal_len >= 4 && nal[0] == 0 && nal[1] == 0 && nal[2] == 0 && nal[3] == 1) {
                    nal += 4; nal_len -= 4;
                } else if (nal_len >= 3 && nal[0] == 0 && nal[1] == 0 && nal[2] == 1) {
                    nal += 3; nal_len -= 3;
                }
                if (nal_len > 0) {
                    int is_idr = ((nal[0] & 0x1F) == 5);
                    int poc = dc->h264_pp.CurrPic.TopFieldOrderCnt;
                    if (is_idr) {
                        dc->have_last_poc = 1;
                        dc->last_poc = poc;
                    } else if (dc->have_last_poc) {
                        if (poc < dc->last_poc && (dc->last_poc - poc) <= 64) dc->has_reordering = 1;
                        else dc->last_poc = poc;
                    } else {
                        dc->have_last_poc = 1;
                        dc->last_poc = poc;
                    }
                    int pps_id = cedar_h264_peek_pps_id(nal, nal_len);
                    if (pps_id < 0) pps_id = 0;
                    int l0 = dc->h264_l0_minus1;
                    int l1 = dc->h264_l1_minus1;
                    int st5 = -1;
                    if (cedar_h264_peek_ref_override(nal, nal_len, &dc->h264_pp, &st5) == 0 &&
                        dc->have_h264_sp) {
                        l0 = dc->h264_sp.num_ref_idx_l0_active_minus1;
                        if (st5 == 1) l1 = dc->h264_sp.num_ref_idx_l1_active_minus1;
                    }
                    if (!dc->h264_ps_sent || is_idr ||
                        pps_id != dc->h264_pps_id ||
                        l0 != dc->h264_l0_minus1 ||
                        l1 != dc->h264_l1_minus1) {
                        int profile_idc = 100;
                        if (dc->profile == VAProfileH264ConstrainedBaseline) profile_idc = 66;
                        else if (dc->profile == VAProfileH264Main) profile_idc = 77;
                        uint8_t sps[512], pps[1024];
                        int sps_n = cedar_h264_write_sps(sps, sizeof(sps), &dc->h264_pp, profile_idc);
                        int pps_n = cedar_h264_write_pps(
                            pps, sizeof(pps), &dc->h264_pp, pps_id,
                            dc->have_h264_iq ? &dc->h264_iq : NULL,
                            6 * dc->h264_pp.bit_depth_luma_minus8,
                            l0, l1);
                        if (sps_n > 0 && append_au(dc, sps, (size_t)sps_n, 0) < 0)
                            RET(VA_STATUS_ERROR_ALLOCATION_FAILED);
                        if (pps_n > 0 && append_au(dc, pps, (size_t)pps_n, 0) < 0)
                            RET(VA_STATUS_ERROR_ALLOCATION_FAILED);
                        dc->h264_ps_sent = 1;
                        dc->h264_pps_id = pps_id;
                        dc->h264_l0_minus1 = l0;
                        dc->h264_l1_minus1 = l1;
                        if (dbg()) fprintf(stderr, "cedar_va: synth SPS(%dB)/PPS(%dB) pps_id=%d idr=%d l0=%d l1=%d\n",
                                           sps_n, pps_n, pps_id, is_idr, l0, l1);
                    }
                }
            }
            if (append_au(dc, b->data, b->size, !is_start_code(b->data, b->size)) < 0)
                RET(VA_STATUS_ERROR_ALLOCATION_FAILED);
        }
    }
    RET(VA_STATUS_SUCCESS);
}

/* How long vaSyncSurface may wait for its own token.  A VLD client keeps
 * submitting access units while older surfaces are drained, so a healthy
 * stream resolves in well under a millisecond; the timeout only fires for a
 * client that stalled the stream or asked for a frame that cannot exist. */
#define SYNC_TIMEOUT_MS 500
#define SYNC_POLL_US 2000

static int64_t now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static void adopt_frame(DSurface *sf, DFrame *f)
{
    if (sf->exported_early && sf->fd >= 0) {
        uint8_t *src = mmap(NULL, f->size, PROT_READ, MAP_SHARED, f->fd, 0);
        if (!sf->map) {
            uint8_t *m = mmap(NULL, sf->size, PROT_READ | PROT_WRITE, MAP_SHARED, sf->fd, 0);
            sf->map = (m == MAP_FAILED) ? NULL : m;
        }
        uint8_t *dst = sf->map;
        if (src != MAP_FAILED && dst) {
            struct dma_buf_sync sync;
            memset(&sync, 0, sizeof(sync));
            sync.flags = DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ;
            ioctl(f->fd, DMA_BUF_IOCTL_SYNC, &sync);
            size_t y_bytes = (size_t)sf->stride * (size_t)sf->height;
            size_t uv_bytes = (size_t)sf->stride * (size_t)(sf->height / 2);
            if (sf->stride == f->stride &&
                y_bytes <= f->size && y_bytes <= sf->size &&
                f->uv_offset + uv_bytes <= f->size &&
                sf->uv_offset + uv_bytes <= sf->size) {
                memcpy(dst, src, y_bytes);
                memcpy(dst + sf->uv_offset, src + f->uv_offset, uv_bytes);
            } else {
                uint32_t cw = (uint32_t)sf->width;
                if (cw > f->stride) cw = f->stride;
                if (cw > sf->stride) cw = sf->stride;
                for (int r = 0; r < sf->height; r++)
                    memcpy(dst + (size_t)r * sf->stride, src + (size_t)r * f->stride, cw);
                for (int r = 0; r < sf->height / 2; r++)
                    memcpy(dst + sf->uv_offset + (size_t)r * sf->stride,
                           src + f->uv_offset + (size_t)r * f->stride, cw);
            }
            sync.flags = DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ;
            ioctl(f->fd, DMA_BUF_IOCTL_SYNC, &sync);
            memset(&sync, 0, sizeof(sync));
            sync.flags = DMA_BUF_SYNC_START | DMA_BUF_SYNC_WRITE;
            ioctl(sf->fd, DMA_BUF_IOCTL_SYNC, &sync);
            sync.flags = DMA_BUF_SYNC_END | DMA_BUF_SYNC_WRITE;
            ioctl(sf->fd, DMA_BUF_IOCTL_SYNC, &sync);
        }
        if (src != MAP_FAILED) munmap(src, f->size);
        close(f->fd);
        sf->ready = 1;
        f->fd = -1;
        f->used = 0;
        return;
    }
    sf->fd = f->fd;
    sf->size = f->size;
    sf->stride = f->stride;
    sf->uv_offset = f->uv_offset;
    sf->ready = 1;
    f->fd = -1;
    f->used = 0;
}

static void drop_oldest_token(DSurface *sf)
{
    if (sf->ntokens <= 0) return;
    memmove(&sf->tokens[0], &sf->tokens[1],
            (size_t)(sf->ntokens - 1) * sizeof(sf->tokens[0]));
    sf->ntokens--;
}

static VAStatus d_sync_surface(VADriverContextP ctx, VASurfaceID id)
{
    LOCK();
    DState *s = state(ctx);
    DSurface *sf = s ? surface(s, id) : NULL;
    if (!sf) RET(VA_STATUS_ERROR_INVALID_SURFACE);
    /* Asynchronous encode: wait for the VPU job attached to this surface. */
    if (sf->enc_buf >= 1 && sf->enc_buf <= MAX_BUFFERS && s->buffers[sf->enc_buf - 1].used) {
        DBuffer *b = &s->buffers[sf->enc_buf - 1];
        sf->enc_buf = 0;
        UNLOCK();
        int rc = encq_wait(b);
        LOCK();
        if (rc != 0) RET(VA_STATUS_ERROR_ENCODING_ERROR);
        sf = surface(s, id);
        if (!sf) RET(VA_STATUS_ERROR_INVALID_SURFACE);
    }
    /* Nothing queued for this surface: an encode input (or a freshly
     * allocated upload surface) has no frame to wait for. */
    if (sf->ntokens <= 0) RET(VA_STATUS_SUCCESS);
    /* While waiting for the post-reset IDR no frame can appear for any queued
     * token.  Fail fast and do NOT count it as a sync failure: counting would
     * fire the "6 consecutive timeouts" reset again and deadlock the stream. */
    if (s->await_idr) {
        while (sf->ntokens > 0) {
            release_token(s, sf->tokens[0]);
            drop_oldest_token(sf);
        }
        if (sf->ready) {
            if (!sf->exported_early) { close(sf->fd); sf->fd = -1; }
            sf->ready = 0;
        }
        RET(VA_STATUS_ERROR_TIMEDOUT);
    }
    if (s->sock < 0) RET(VA_STATUS_ERROR_INVALID_SURFACE);
    if (sf->ready) {
        if (!sf->exported_early) { close(sf->fd); sf->fd = -1; }
        sf->ready = 0;
    }
    int64_t token = sf->tokens[0];
    if (dbg()) fprintf(stderr, "cedar_va: sync surf=%u token=%lld\n", id, (long long)token);
    DFrame *f = find_frame(s, token);

    if (!f || f->fd < 0) {
        if (s->resync_pending && token < s->resync_floor) {
            /* Stale token from an AU dropped while waiting for the IDR: drop it
             * without a 500 ms wait and without counting a sync failure. */
            release_token(s, token);
            drop_oldest_token(sf);
            RET(VA_STATUS_ERROR_TIMEDOUT);
        }
        int64_t deadline = now_ms() + SYNC_TIMEOUT_MS;
        int poll_us = 1000;
        for (;;) {
            CedarMsg m;
            memset(&m, 0, sizeof(m));
            m.magic = CEDAR_IPC_MAGIC; m.version = CEDAR_IPC_VERSION;
            m.op = CEDAR_OP_SYNC; m.token = token;
            m.flags = CEDAR_FLAG_LEASE;
            if (ipc_send(s, &m, NULL, 0) < 0) {
                close(s->sock);
                s->sock = -1;
                RET(VA_STATUS_ERROR_OPERATION_FAILED);
            }
            CedarReply r; int rfd = -1;
            int64_t left = deadline - now_ms();
            if (left < 0) left = 0;
            int rr = ipc_recv_to(s, &r, &rfd, (int)left);
            if (rr == -2) {
                /* The daemon did not answer before the deadline: treat it like
                 * a missed token so the recovery path below runs. */
                r.status = CEDAR_REPLY_EAGAIN;
                rfd = -1;
            } else if (rr < 0) {
                fprintf(stderr, "cedar_va: control socket lost (surface %u token %lld)\n",
                        id, (long long)token);
                close(s->sock);
                s->sock = -1;
                RET(VA_STATUS_ERROR_OPERATION_FAILED);
            }
            if (r.status == 0 && rfd >= 0) {
                f = find_frame(s, token);
                if (!f) f = new_frame(s, token);
                if (!f) { close(rfd); RET(VA_STATUS_ERROR_ALLOCATION_FAILED); }
                f->fd = rfd;
                f->size = r.size;
                f->stride = r.stride;
                f->uv_offset = r.uv_offset;
                break;
            }
            if (now_ms() > deadline) {
                /* No fallback frame: the exact token does not exist.  Report
                 * it and release the token so the daemon frees the entry. */
                fprintf(stderr, "cedar_va: vaSyncSurface timeout (surface %u token %lld)\n",
                        id, (long long)token);
                release_token(s, token);
                drop_oldest_token(sf);
                /* This surface's frame ordering is now unknown: anything still
                 * queued predates the miss and would be shown later as a
                 * "newer" frame (the backwards-jump symptom).  Drop it. */
                while (sf->ntokens > 0) {
                    release_token(s, sf->tokens[0]);
                    drop_oldest_token(sf);
                }
                if (!s->resync_pending)
                    s->sync_fail_run++;
                if (s->sync_fail_run >= 6) {
                    /* Three misses in a row: the decoder is out of sync with
                     * the stream (post-RFI, missing IDR, stale decoder state).
                     * Drop the session so the next AU rebuilds CedarX instead
                     * of spinning on frames that will never appear. */
                    fprintf(stderr, "cedar_va: %d consecutive sync timeouts, resetting stream session\n",
                            s->sync_fail_run);
                    shim_reset_stream(s);
                    s->sync_fail_run = 0;
                }
                RET(VA_STATUS_ERROR_TIMEDOUT);
            }
            /* Waiting must not hold the driver lock: the decode thread submits
             * the access units that make this token decodable. */
            UNLOCK();
            usleep((useconds_t)poll_us);
            if (poll_us < 10000) {
                poll_us *= 2;
                if (poll_us > 10000) poll_us = 10000;
            }
            LOCK();
            if (!sf->used || sf->ntokens <= 0)
                RET(VA_STATUS_ERROR_INVALID_SURFACE);
            if (sf->tokens[0] != token) {
                /* Another thread re-queued this surface; keep waiting for the
                 * token this call was made for if it is still ours. */
            }
        }
    }
    adopt_frame(sf, f);
    drop_oldest_token(sf);
    sf->leased_token = token;
    s->sync_fail_run = 0;
    s->resync_pending = 0;
    RET(VA_STATUS_SUCCESS);
}

static DSurface *find_surface_by_token(DState *s, int64_t token, int *tok_idx)
{
    for (int i = 0; i < MAX_SURFACES; i++) {
        DSurface *sf = &s->surfaces[i];
        if (!sf->used) continue;
        for (int j = 0; j < sf->ntokens; j++) {
            if (sf->tokens[j] == token) {
                if (tok_idx) *tok_idx = j;
                return sf;
            }
        }
    }
    return NULL;
}

static void remove_token(DSurface *sf, int idx)
{
    if (idx < 0 || idx >= sf->ntokens) return;
    if (idx < sf->ntokens - 1)
        memmove(&sf->tokens[idx], &sf->tokens[idx + 1],
                (size_t)(sf->ntokens - 1 - idx) * sizeof(sf->tokens[0]));
    sf->ntokens--;
}

static void materialize_reply(DState *s, const CedarReply *r, int rfd)
{
    int64_t dtok = (int64_t)((uint64_t)r->reserved[0] | ((uint64_t)r->reserved[1] << 32));
    int tidx = -1;
    DSurface *tsf = find_surface_by_token(s, dtok, &tidx);
    if (tsf && tsf->exported_early) {
        DFrame tmp;
        memset(&tmp, 0, sizeof(tmp));
        tmp.used = 1;
        tmp.token = dtok;
        tmp.fd = rfd;
        tmp.size = r->size;
        tmp.stride = r->stride;
        tmp.uv_offset = r->uv_offset;
        adopt_frame(tsf, &tmp);
        remove_token(tsf, tidx);
        release_token(s, dtok);
        return;
    }
    DFrame *f = find_frame(s, dtok);
    if (!f) f = new_frame(s, dtok);
    if (f) {
        if (f->fd >= 0) close(f->fd);
        f->fd = rfd;
        f->size = r->size;
        f->stride = r->stride;
        f->uv_offset = r->uv_offset;
    } else {
        close(rfd);
    }
}

static VAStatus d_end_picture(VADriverContextP ctx, VAContextID id)
{
    LOCK();
    DState *s = state(ctx);
    DContext *dc = s ? context(s, id) : NULL;
    if (!dc) RET(VA_STATUS_ERROR_INVALID_CONTEXT);
    if (dc->encode) {
        DSurface *sf = surface(s, (VASurfaceID)dc->cur_surface);
        if (!sf || !dc->enc) RET(VA_STATUS_ERROR_INVALID_SURFACE);
        if (dc->coded_buf < 1 || dc->coded_buf > MAX_BUFFERS ||
            !s->buffers[dc->coded_buf - 1].used)
            RET(VA_STATUS_ERROR_INVALID_BUFFER);
        DBuffer *coded = &s->buffers[dc->coded_buf - 1];
        /* Queue the VPU work and return; the wait happens in vaSyncSurface /
         * vaMapBuffer. Falls back to the synchronous path if the worker
         * queue is unavailable (e.g. thread creation failed). */
        sf->enc_buf = dc->coded_buf;
        if (encq_push((CedarEnc *)dc->enc, sf, coded, dc->force_idr) != 0) {
            if (enc_frame((CedarEnc *)dc->enc, sf, coded, dc->force_idr) != 0)
                RET(VA_STATUS_ERROR_ENCODING_ERROR);
        }
        RET(VA_STATUS_SUCCESS);
    }
    if (dc->au_len == 0) RET(VA_STATUS_ERROR_INVALID_PARAMETER);
    DSurface *sf = surface(s, (VASurfaceID)dc->cur_surface);
    if (!sf) RET(VA_STATUS_ERROR_INVALID_SURFACE);
    /* After a reset only an IDR can start a decodable GOP.  Drop everything
     * else: sending P/B frames to the fresh decoder only produces sync
     * timeouts, and those would immediately trigger another reset. */
    if (s->await_idr) {
        if (!au_has_idr(dc->au, dc->au_len, dc->codec))
            RET(VA_STATUS_SUCCESS);
        s->await_idr = 0;
        /* Older surfaces still hold tokens from dropped AUs.  Let their sync
         * calls fail fast and silently until a real frame lands, otherwise
         * six of them immediately re-trigger the reset. */
        s->resync_pending = 1;
        s->resync_floor = dc->cur_token;
        s->sync_fail_run = 0;
        fprintf(stderr, "cedar_va: IDR seen; resuming decode\n");
    }
    /* A reset (see shim_reset_stream) drops the control connection; reconnect
     * here so the daemon creates a fresh decoder for this access unit. */
    if (s->sock < 0 && ipc_connect(s) < 0)
        RET(VA_STATUS_ERROR_OPERATION_FAILED);
    if (sf->exported_early && sf->fd >= 0 && !sf->registered) {
        if (register_surface(s, (VASurfaceID)dc->cur_surface, sf) == 0)
            sf->registered = 1;
    }
    CedarMsg m;
    memset(&m, 0, sizeof(m));
    m.magic = CEDAR_IPC_MAGIC; m.version = CEDAR_IPC_VERSION;
    m.op = CEDAR_OP_DECODE;
    m.codec = dc->codec;
    m.width = dc->width;
    m.height = dc->height;
    m.surface = dc->cur_surface;
    m.token = dc->cur_token;
    if (sf->exported_early && sf->registered) {
        m.flags = dc->has_reordering ? CEDAR_FLAG_DIRECT_TOK : CEDAR_FLAG_DIRECT_CUR;
    } else {
        m.flags = CEDAR_FLAG_LEASE | (sf->exported_early ? CEDAR_FLAG_ANY_READY : 0);
    }
    m.payload_len = (uint32_t)dc->au_len;
    int send_rc;
    if (dc->au_len > CEDAR_IPC_INLINE_MAX) {
        int mfd = make_payload_memfd("cedar-au", dc->au, dc->au_len);
        if (mfd < 0) {
            fprintf(stderr, "cedar_va: decode memfd failed (au=%zu errno=%d)\n", dc->au_len, errno);
            close(s->sock);
            s->sock = -1;
            RET(VA_STATUS_ERROR_OPERATION_FAILED);
        }
        m.flags |= CEDAR_FLAG_PAYLOAD_FD;
        send_rc = ipc_send_fd(s, &m, NULL, 0, mfd);
        int se = errno;
        close(mfd);
        errno = se;
    } else {
        send_rc = ipc_send(s, &m, dc->au, dc->au_len);
    }
    if (send_rc < 0) {
        fprintf(stderr, "cedar_va: decode send failed (au=%zu errno=%d)\n", dc->au_len, errno);
        close(s->sock);
        s->sock = -1;
        RET(VA_STATUS_ERROR_OPERATION_FAILED);
    }
    CedarReply r; int rfd = -1;
    int rr = ipc_recv_to(s, &r, &rfd, 3000);
    if (rr < 0) {
        fprintf(stderr, "cedar_va: decode reply lost (status %d)\n", rr);
        close(s->sock);
        s->sock = -1;
        RET(VA_STATUS_ERROR_OPERATION_FAILED);
    }
    if (dbg()) fprintf(stderr, "cedar_va: end token=%lld au=%zu status=%d fd=%d early=%d reg=%d rflags=0x%x\n",
                       (long long)dc->cur_token, dc->au_len, r.status, rfd, sf->exported_early,
                       sf->registered, r.reserved[3]);
    if (r.status == 0 && (r.reserved[3] & CEDAR_REPLY_DIRECT)) {
        if (rfd >= 0) close(rfd);
        int64_t dtok = (int64_t)((uint64_t)r.reserved[0] | ((uint64_t)r.reserved[1] << 32));
        int tidx = -1;
        DSurface *tsf = find_surface_by_token(s, dtok, &tidx);
        if (tsf) remove_token(tsf, tidx);
        if (!dc->has_reordering) sf->ready = 1;
        dc->pending = 0;
    } else if (r.status == 0 && rfd >= 0) {
        if (sf->exported_early) {
            uint32_t more = r.reserved[2];
            if (!dc->has_reordering) {
                /* Low-latency IPPP stream: Chromium displays sf immediately
                 * after vaEndPicture(sf) returns.  Deliver the freshest ready
                 * frame directly into sf instead of an older already-shown
                 * surface, avoiding a full surface-pool wraparound (~1 s). */
                CedarReply best_r = r;
                int best_fd = rfd;
                while (more-- > 0) {
                    CedarMsg sm;
                    memset(&sm, 0, sizeof(sm));
                    sm.magic = CEDAR_IPC_MAGIC;
                    sm.version = CEDAR_IPC_VERSION;
                    sm.op = CEDAR_OP_SYNC;
                    sm.flags = CEDAR_FLAG_ANY_READY | CEDAR_FLAG_LEASE | CEDAR_FLAG_NONBLOCK;
                    if (ipc_send(s, &sm, NULL, 0) < 0) break;
                    CedarReply dr; int dfd = -1;
                    if (ipc_recv_to(s, &dr, &dfd, 1000) < 0) break;
                    if (dr.status == 0 && dfd >= 0) {
                        int64_t old_tok = (int64_t)((uint64_t)best_r.reserved[0] |
                                                    ((uint64_t)best_r.reserved[1] << 32));
                        int oidx = -1;
                        DSurface *osf = find_surface_by_token(s, old_tok, &oidx);
                        if (osf) remove_token(osf, oidx);
                        release_token(s, old_tok);
                        close(best_fd);
                        best_r = dr;
                        best_fd = dfd;
                    } else {
                        if (dfd >= 0) close(dfd);
                        break;
                    }
                }
                int64_t best_tok = (int64_t)((uint64_t)best_r.reserved[0] |
                                             ((uint64_t)best_r.reserved[1] << 32));
                DFrame tmp;
                memset(&tmp, 0, sizeof(tmp));
                tmp.used = 1;
                tmp.token = best_tok;
                tmp.fd = best_fd;
                tmp.size = best_r.size;
                tmp.stride = best_r.stride;
                tmp.uv_offset = best_r.uv_offset;
                adopt_frame(sf, &tmp);
                int tidx = -1;
                DSurface *tsf = find_surface_by_token(s, best_tok, &tidx);
                if (tsf) remove_token(tsf, tidx);
                release_token(s, best_tok);
            } else {
                materialize_reply(s, &r, rfd);
                while (more-- > 0) {
                    CedarMsg sm;
                    memset(&sm, 0, sizeof(sm));
                    sm.magic = CEDAR_IPC_MAGIC;
                    sm.version = CEDAR_IPC_VERSION;
                    sm.op = CEDAR_OP_SYNC;
                    sm.flags = CEDAR_FLAG_ANY_READY | CEDAR_FLAG_LEASE | CEDAR_FLAG_NONBLOCK;
                    if (ipc_send(s, &sm, NULL, 0) < 0) break;
                    CedarReply dr; int dfd = -1;
                    if (ipc_recv_to(s, &dr, &dfd, 1000) < 0) break;
                    if (dr.status == 0 && dfd >= 0) {
                        materialize_reply(s, &dr, dfd);
                    } else {
                        if (dfd >= 0) close(dfd);
                        break;
                    }
                }
            }
        } else {
            DFrame *f = find_frame(s, dc->cur_token);
            if (!f) f = new_frame(s, dc->cur_token);
            if (f) {
                f->fd = rfd;
                f->size = r.size;
                f->stride = r.stride;
                f->uv_offset = r.uv_offset;
            } else {
                close(rfd);
            }
        }
        dc->pending = 0;
    } else if (r.status == CEDAR_REPLY_EAGAIN) {
        dc->pending = 1;
    } else {
        RET(VA_STATUS_ERROR_DECODING_ERROR);
    }
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_query_status(VADriverContextP ctx, VASurfaceID id, VASurfaceStatus *status)
{
    LOCK();
    DState *s = state(ctx);
    DSurface *sf = s ? surface(s, id) : NULL;
    if (!sf || !status) RET(VA_STATUS_ERROR_INVALID_SURFACE);
    *status = (sf->ready || sf->ntokens == 0) ? VASurfaceReady : VASurfaceRendering;
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_export(VADriverContextP ctx, VASurfaceID id, uint32_t mem_type,
                         uint32_t flags, void *descriptor)
{
    LOCK();
    (void)mem_type; (void)flags;
    DState *s = state(ctx);
    DSurface *sf = s ? surface(s, id) : NULL;
    if (!sf || !descriptor) RET(VA_STATUS_ERROR_INVALID_SURFACE);
    if (!sf->ready && sf->ntokens > 0) {
        VAStatus st = d_sync_surface(ctx, id);
        if (st != VA_STATUS_SUCCESS) RET(st);
    }
    int fd = -1;
    uint32_t size = sf->size;
    if (sf->fd < 0) {
        /* Encode input surface (never decoded) or an export-capability probe.
         * Allocate the dma-buf once and keep it on the surface: the caller
         * (Sunshine) renders the NV12 frame into the exported fd via EGL, and
         * the encoder later reads the *same* buffer through sf->fd. A fresh
         * throw-away dma-buf here would make the encoder encode zeros. */
        uint32_t sz = sf->stride * (uint32_t)((sf->height + 15) & ~15) * 3 / 2;
        if (sz) size = sz;
        sf->fd = alloc_dmabuf(size);
        if (sf->fd < 0) RET(VA_STATUS_ERROR_ALLOCATION_FAILED);
        sf->size = size;
        if (sf->ntokens == 0) sf->exported_early = 1;
    }
    fd = dup(sf->fd);
    if (fd < 0) RET(VA_STATUS_ERROR_OPERATION_FAILED);
    VADRMPRIMESurfaceDescriptor *d = descriptor;
    memset(d, 0, sizeof(*d));
    d->fourcc = VA_FOURCC_NV12;
    d->width = (uint32_t)sf->width;
    d->height = (uint32_t)sf->height;
    d->num_objects = 1;
    d->objects[0].fd = fd;
    d->objects[0].size = size;
    d->objects[0].drm_format_modifier = 0;
    /* VA_EXPORT_SURFACE_SEPARATE_LAYERS: one layer per plane (Sunshine asks for
     * it and rejects the single-layer NV12 descriptor: "expected 2, got 1"). */
    if (flags & 0x0004u) {
        d->num_layers = 2;
        d->layers[0].drm_format = 0x20203852; /* DRM_FORMAT_R8   ('R','8') */
        d->layers[0].num_planes = 1;
        d->layers[0].object_index[0] = 0;
        d->layers[0].offset[0] = 0;
        d->layers[0].pitch[0] = sf->stride;
        d->layers[1].drm_format = 0x38385247; /* DRM_FORMAT_GR88 ('G','R','8','8') */
        d->layers[1].num_planes = 1;
        d->layers[1].object_index[0] = 0;
        d->layers[1].offset[0] = sf->uv_offset;
        d->layers[1].pitch[0] = sf->stride;
    } else {
        d->num_layers = 1;
        d->layers[0].drm_format = 0x3231564e; /* DRM_FORMAT_NV12 */
        d->layers[0].num_planes = 2;
        d->layers[0].object_index[0] = 0;
        d->layers[0].object_index[1] = 0;
        d->layers[0].offset[0] = 0;
        d->layers[0].offset[1] = sf->uv_offset;
        d->layers[0].pitch[0] = sf->stride;
        d->layers[0].pitch[1] = sf->stride;
    }
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_query_surface_attributes(VADriverContextP ctx, VAConfigID config_id,
                                           VASurfaceAttrib *attrs, unsigned int *num)
{
    LOCK();
    DState *s = state(ctx);
    DConfig *c = s ? config(s, config_id) : NULL;
    int max_w = 1920, max_h = 1088;
    get_max_dims(c ? c->encode : 0, &max_w, &max_h);
    unsigned int need = 7;
    if (!attrs || *num < need) {
        *num = need;
        RET(attrs ? VA_STATUS_ERROR_MAX_NUM_EXCEEDED : VA_STATUS_SUCCESS);
    }
    memset(attrs, 0, need * sizeof(*attrs));
    attrs[0].type = VASurfaceAttribPixelFormat;
    attrs[0].flags = VA_SURFACE_ATTRIB_GETTABLE | VA_SURFACE_ATTRIB_SETTABLE;
    attrs[0].value.type = VAGenericValueTypeInteger;
    attrs[0].value.value.i = VA_FOURCC_NV12;
    attrs[1].type = VASurfaceAttribMemoryType;
    attrs[1].flags = VA_SURFACE_ATTRIB_GETTABLE | VA_SURFACE_ATTRIB_SETTABLE;
    attrs[1].value.type = VAGenericValueTypeInteger;
    attrs[1].value.value.i = VA_SURFACE_ATTRIB_MEM_TYPE_VA |
                             VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME |
                             VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2;
    attrs[2].type = VASurfaceAttribUsageHint;
    attrs[2].flags = VA_SURFACE_ATTRIB_GETTABLE | VA_SURFACE_ATTRIB_SETTABLE;
    attrs[2].value.type = VAGenericValueTypeInteger;
    attrs[2].value.value.i = VA_SURFACE_ATTRIB_USAGE_HINT_DECODER |
                             VA_SURFACE_ATTRIB_USAGE_HINT_EXPORT;
    attrs[3].type = VASurfaceAttribMinWidth;
    attrs[3].flags = VA_SURFACE_ATTRIB_GETTABLE;
    attrs[3].value.type = VAGenericValueTypeInteger;
    attrs[3].value.value.i = 16;
    attrs[4].type = VASurfaceAttribMinHeight;
    attrs[4].flags = VA_SURFACE_ATTRIB_GETTABLE;
    attrs[4].value.type = VAGenericValueTypeInteger;
    attrs[4].value.value.i = 16;
    attrs[5].type = VASurfaceAttribMaxWidth;
    attrs[5].flags = VA_SURFACE_ATTRIB_GETTABLE;
    attrs[5].value.type = VAGenericValueTypeInteger;
    attrs[5].value.value.i = max_w;
    attrs[6].type = VASurfaceAttribMaxHeight;
    attrs[6].flags = VA_SURFACE_ATTRIB_GETTABLE;
    attrs[6].value.type = VAGenericValueTypeInteger;
    attrs[6].value.value.i = max_h;
    *num = need;
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_query_subpicture_formats(VADriverContextP ctx, VAImageFormat *list,
                                            unsigned int *flags, unsigned int *n)
{
    LOCK();
    (void)ctx; (void)list;
    if (flags) *flags = 0;
    if (n) *n = 0;
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_query_image_formats(VADriverContextP ctx, VAImageFormat *list, int *n)
{
    LOCK();
    (void)ctx;
    if (list) {
        memset(&list[0], 0, sizeof(list[0]));
        list[0].fourcc = VA_FOURCC_NV12;
        list[0].byte_order = VA_LSB_FIRST;
        list[0].bits_per_pixel = 12;
    }
    *n = 1;
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_buffer_info(VADriverContextP ctx, VABufferID id, VABufferType *type,
                              unsigned int *size, unsigned int *num)
{
    LOCK();
    DState *s = state(ctx);
    if (!s || id < 1 || id > MAX_BUFFERS || !s->buffers[id - 1].used)
        RET(VA_STATUS_ERROR_INVALID_BUFFER);
    if (type) *type = s->buffers[id - 1].type;
    if (size) *size = s->buffers[id - 1].size;
    if (num) *num = s->buffers[id - 1].num;
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_create_image(VADriverContextP ctx, VAImageFormat *format, int width,
                               int height, VAImage *image)
{
    LOCK();
    DState *s = state(ctx);
    if (!s || !format || !image || width <= 0 || height <= 0)
        RET(VA_STATUS_ERROR_INVALID_PARAMETER);
    int stride = (width + 15) & ~15;
    uint32_t size = (uint32_t)stride * (uint32_t)((height + 15) & ~15) * 3 / 2;
    int slot = -1;
    for (int i = 0; i < MAX_BUFFERS; i++) if (!s->buffers[i].used) { slot = i; break; }
    if (slot < 0) RET(VA_STATUS_ERROR_MAX_NUM_EXCEEDED);
    void *p = malloc(size);
    if (!p) RET(VA_STATUS_ERROR_ALLOCATION_FAILED);
    DBuffer *b = &s->buffers[slot];
    memset(b, 0, sizeof(*b));
    b->used = 1;
    b->type = VAImageBufferType;
    b->size = size;
    b->num = 1;
    b->data = p;
    b->is_image = 2;
    memset(image, 0, sizeof(*image));
    image->image_id = (VAImageID)(slot + 1);
    image->buf = (VABufferID)(slot + 1);
    image->format = *format;
    image->width = width;
    image->height = height;
    image->data_size = size;
    image->num_planes = 2;
    image->pitches[0] = stride;
    image->pitches[1] = stride;
    image->offsets[0] = 0;
    image->offsets[1] = (uint32_t)stride * (uint32_t)((height + 15) & ~15);
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_derive_image(VADriverContextP ctx, VASurfaceID id, VAImage *image)
{
    LOCK();
    DState *s = state(ctx);
    DSurface *sf = s ? surface(s, id) : NULL;
    if (!sf || !image) RET(VA_STATUS_ERROR_INVALID_SURFACE);
    if (!sf->ready && sf->ntokens == 0) {
        /* Encode input / upload surface: give it a dma-buf if it has none. */
        if (sf->fd < 0) {
            sf->fd = alloc_dmabuf(sf->size);
            if (sf->fd < 0) RET(VA_STATUS_ERROR_ALLOCATION_FAILED);
        }
    } else if (!sf->ready) {
        VAStatus st = d_sync_surface(ctx, id);
        if (st != VA_STATUS_SUCCESS) RET(st);
    }
    int slot = -1;
    for (int i = 0; i < MAX_BUFFERS; i++) if (!s->buffers[i].used) { slot = i; break; }
    if (slot < 0) RET(VA_STATUS_ERROR_MAX_NUM_EXCEEDED);
    uint8_t *p = mmap(NULL, sf->size, PROT_READ | PROT_WRITE, MAP_SHARED, sf->fd, 0);
    if (p == MAP_FAILED) RET(VA_STATUS_ERROR_OPERATION_FAILED);
    DBuffer *b = &s->buffers[slot];
    memset(b, 0, sizeof(*b));
    b->used = 1;
    b->type = VAImageBufferType;
    b->size = sf->size;
    b->num = 1;
    b->data = p;
    b->is_image = 1;
    memset(image, 0, sizeof(*image));
    image->image_id = (VAImageID)(slot + 1);
    image->buf = (VABufferID)(slot + 1);
    image->format.fourcc = VA_FOURCC_NV12;
    image->format.byte_order = VA_LSB_FIRST;
    image->format.bits_per_pixel = 12;
    image->width = sf->width;
    image->height = sf->height;
    image->data_size = sf->size;
    image->num_planes = 2;
    image->pitches[0] = sf->stride;
    image->pitches[1] = sf->stride;
    image->offsets[0] = 0;
    image->offsets[1] = sf->uv_offset;
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_destroy_image(VADriverContextP ctx, VAImageID id)
{
    LOCK();
    DState *s = state(ctx);
    if (!s || id < 1 || id > MAX_BUFFERS || !s->buffers[id - 1].used)
        RET(VA_STATUS_ERROR_INVALID_IMAGE);
    DBuffer *b = &s->buffers[id - 1];
    if (b->data) {
        if (b->is_image == 1) munmap(b->data, b->size);
        else free(b->data);
    }
    memset(b, 0, sizeof(*b));
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_get_image(VADriverContextP ctx, VASurfaceID surface_id, int x, int y,
                            unsigned int width, unsigned int height, VAImageID image_id)
{
    LOCK();
    DState *s = state(ctx);
    DSurface *sf = s ? surface(s, surface_id) : NULL;
    if (!sf || !s || image_id < 1 || image_id > MAX_BUFFERS || !s->buffers[image_id - 1].used)
        RET(VA_STATUS_ERROR_INVALID_IMAGE);
    if (!sf->ready) {
        VAStatus st = d_sync_surface(ctx, surface_id);
        if (st != VA_STATUS_SUCCESS) RET(st);
    }
    DBuffer *b = &s->buffers[image_id - 1];
    uint8_t *src = mmap(NULL, sf->size, PROT_READ, MAP_SHARED, sf->fd, 0);
    if (src == MAP_FAILED) RET(VA_STATUS_ERROR_OPERATION_FAILED);
    uint8_t *dst = b->data;
    uint32_t stride = sf->stride;
    uint32_t uv = sf->uv_offset;
    for (unsigned int r = 0; r < height && r < (unsigned)sf->height; r++)
        memcpy(dst + (size_t)r * stride, src + (size_t)r * stride, width);
    for (unsigned int r = 0; r < height / 2 && r < (unsigned)sf->height / 2; r++)
        memcpy(dst + uv + (size_t)r * stride, src + uv + (size_t)r * stride, width);
    munmap(src, sf->size);
    (void)x; (void)y;
    RET(VA_STATUS_SUCCESS);
}

static VAStatus d_put_image(VADriverContextP ctx, VASurfaceID surface_id, VAImageID image_id,
                            int src_x, int src_y, unsigned int src_w, unsigned int src_h,
                            int dst_x, int dst_y, unsigned int dst_w, unsigned int dst_h)
{
    LOCK();
    (void)ctx; (void)surface_id; (void)image_id; (void)src_x; (void)src_y;
    (void)src_w; (void)src_h; (void)dst_x; (void)dst_y; (void)dst_w; (void)dst_h;
    DState *s = state(ctx);
    DSurface *sf = s ? surface(s, surface_id) : NULL;
    if (!s || !sf || image_id < 1 || image_id > MAX_BUFFERS || !s->buffers[image_id - 1].used)
        RET(VA_STATUS_ERROR_INVALID_IMAGE);
    if (sf->fd < 0) {
        sf->fd = alloc_dmabuf(sf->size);
        if (sf->fd < 0) RET(VA_STATUS_ERROR_ALLOCATION_FAILED);
    }
    DBuffer *img = &s->buffers[image_id - 1];
    uint8_t *dst = mmap(NULL, sf->size, PROT_READ | PROT_WRITE, MAP_SHARED, sf->fd, 0);
    if (dst == MAP_FAILED) RET(VA_STATUS_ERROR_OPERATION_FAILED);
    struct dma_buf_sync sync;
    memset(&sync, 0, sizeof(sync));
    sync.flags = DMA_BUF_SYNC_START | DMA_BUF_SYNC_WRITE;
    ioctl(sf->fd, DMA_BUF_IOCTL_SYNC, &sync);
    memcpy(dst, img->data, img->size < sf->size ? img->size : sf->size);
    sync.flags = DMA_BUF_SYNC_END | DMA_BUF_SYNC_WRITE;
    ioctl(sf->fd, DMA_BUF_IOCTL_SYNC, &sync);
    munmap(dst, sf->size);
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
    .vaQuerySubpictureFormats = d_query_subpicture_formats,
    .vaCreateImage = d_create_image,
    .vaDeriveImage = d_derive_image,
    .vaDestroyImage = d_destroy_image,
    .vaGetImage = d_get_image,
    .vaPutImage = d_put_image,
    .vaBufferInfo = d_buffer_info,
    .vaMapBuffer2 = d_map_buffer2,
};

/* Private extension (not part of VA-API): drain the vendor reorder window at
 * end of stream so the last 2-3 frames become syncable.  The daemon rebuilds
 * its decoder on the next picture, so a client may flush and keep going. */
VAStatus cedar_va_flush(VADisplay dpy)
{
    LOCK();
    struct VADisplayContext *dc = (struct VADisplayContext *)dpy;
    VADriverContextP ctx = dc ? dc->pDriverContext : NULL;
    DState *s = ctx ? (DState *)ctx->pDriverData : NULL;
    if (!s || s->sock < 0) RET(VA_STATUS_ERROR_INVALID_CONTEXT);
    CedarMsg m;
    memset(&m, 0, sizeof(m));
    m.magic = CEDAR_IPC_MAGIC; m.version = CEDAR_IPC_VERSION;
    m.op = CEDAR_OP_FLUSH;
    if (ipc_send(s, &m, NULL, 0) < 0) RET(VA_STATUS_ERROR_OPERATION_FAILED);
    CedarReply r; int rfd = -1;
    if (ipc_recv(s, &r, &rfd) < 0) RET(VA_STATUS_ERROR_OPERATION_FAILED);
    if (rfd >= 0) close(rfd);
    RET(r.status == 0 ? VA_STATUS_SUCCESS : VA_STATUS_ERROR_OPERATION_FAILED);
}

VAStatus __vaDriverInit_1_22(VADriverContextP ctx)
{
    if (getenv("CEDAR_VA_DEBUG")) fprintf(stderr, "cedar_va: driver init called\n");
    if (!ctx) return VA_STATUS_ERROR_INVALID_CONTEXT;
    DState *s = calloc(1, sizeof(*s));
    if (!s) return VA_STATUS_ERROR_ALLOCATION_FAILED;
    s->sock = -1;
    s->next_token = 0;
    for (int i = 0; i < MAX_SURFACES; i++) {
        s->surfaces[i].fd = -1;
        s->frames[i].fd = -1;
    }
    ctx->pDriverData = s;
    ctx->version_major = VA_MAJOR_VERSION;
    ctx->version_minor = VA_MINOR_VERSION;
    ctx->max_profiles = 8;
    ctx->max_entrypoints = 2;
    ctx->max_attributes = 8;
    ctx->max_image_formats = 1;
    ctx->max_subpic_formats = 1;
    ctx->max_display_attributes = 1;
    ctx->str_vendor = strdup("CedarX A5E resident VA-API");
    ctx->vtable = calloc(1, sizeof(*ctx->vtable));
    if (!ctx->vtable) return VA_STATUS_ERROR_ALLOCATION_FAILED;
    memcpy(ctx->vtable, &vtable, sizeof(vtable));
    /* Fill remaining entry points with a safe unimplemented stub. */
    void **slots = (void **)ctx->vtable;
    for (size_t i = 0; i < sizeof(*ctx->vtable) / sizeof(void *); i++) {
        if (!slots[i]) slots[i] = (void *)stub;
    }
    return VA_STATUS_SUCCESS;
}

VAStatus __vaDriverInit_1_0(VADriverContextP ctx)
    __attribute__((alias("__vaDriverInit_1_22")));
VAStatus vaDriverInit(VADriverContextP ctx)
    __attribute__((alias("__vaDriverInit_1_22")));
