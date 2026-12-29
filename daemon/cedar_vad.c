/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * cedar_vad.c - Resident CedarX VA-API daemon entry point, watchdog, and
 * AF_UNIX SOCK_SEQPACKET request handlers.
 */
#define _GNU_SOURCE
#define TINA_LINUX_SUPPORT 1

#include "cedar_vad.h"

#include <dlfcn.h>
#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

pthread_mutex_t cedar_lock = PTHREAD_MUTEX_INITIALIZER;
int g_sessions;

static volatile uint64_t g_ve_op_ns;
static volatile int g_ve_op_tag;

void *must_sym(void *lib, const char *name)
{
    void *p = dlsym(lib, name);
    if (!p) fprintf(stderr, "cedar-vad: missing %s\n", name);
    return p;
}

void ve_op_begin(int tag)
{
    g_ve_op_tag = tag;
    g_ve_op_ns = cedar_now_ns();
}

void ve_op_end(void)
{
    g_ve_op_ns = 0;
}

int cedar_lock_ms(int ms)
{
    return cedar_mutex_lock_ms(&cedar_lock, ms);
}

static void *watchdog_thread(void *arg)
{
    (void)arg;
    for (;;) {
        usleep(250 * 1000);
        uint64_t t = g_ve_op_ns;
        if (t && cedar_now_ns() - t > (uint64_t)VE_OP_TIMEOUT_MS * 1000000ull) {
            fprintf(stderr,
                    "cedar-vad: WATCHDOG: VE op %d stuck for %llu ms, exiting for restart\n",
                    g_ve_op_tag, (unsigned long long)((cedar_now_ns() - t) / 1000000ull));
            fflush(stderr);
            _exit(3);
        }
    }
    return NULL;
}

int send_reply(int fd, int status, const FrameOut *out, int send_fd, uint32_t more_pending)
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
    int rfd = (send_fd && out && out->fd >= 0) ? out->fd : -1;
    return cedar_ipc_send(fd, &r, sizeof(r), NULL, 0, rfd);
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

static void handle_decode(int fd, Session *s, const CedarMsg *m,
                          const uint8_t *payload, int *in_fd)
{
    uint8_t *fd_buf = NULL;
    const uint8_t *au_ptr = payload;
    if (m->flags & CEDAR_FLAG_PAYLOAD_FD) {
        if (*in_fd < 0 || m->payload_len == 0 || m->payload_len > (8u << 20)) {
            if (*in_fd >= 0) { close(*in_fd); *in_fd = -1; }
            send_reply(fd, CEDAR_REPLY_ERROR, NULL, 0, 0);
            return;
        }
        fd_buf = malloc(m->payload_len);
        int rrc = fd_buf ? cedar_read_fd_exact(*in_fd, fd_buf, m->payload_len) : -1;
        close(*in_fd);
        *in_fd = -1;
        if (rrc != 0) {
            free(fd_buf);
            send_reply(fd, CEDAR_REPLY_ERROR, NULL, 0, 0);
            return;
        }
        au_ptr = fd_buf;
    }
    int ir = session_init(s, m->codec, m->width, m->height,
                          (m->flags & CEDAR_FLAG_P010) != 0);
    if (ir == -2) { free(fd_buf); send_reply(fd, CEDAR_REPLY_EAGAIN, NULL, 0, 0); return; }
    if (ir < 0)   { free(fd_buf); send_reply(fd, CEDAR_REPLY_ERROR, NULL, 0, 0);  return; }

    const char *dump = getenv("CEDAR_VAD_DUMP_AU");
    if (dump && s->aus_in < 6) {
        fprintf(stderr, "cedar-vad: AU[%u] token=%lld len=%u codec=%d %dx%d\n",
                s->aus_in, (long long)m->token, m->payload_len, m->codec,
                m->width, m->height);
        FILE *df = fopen(dump, "ab");
        if (df) {
            uint32_t n32 = m->payload_len;
            fwrite(&n32, 4, 1, df);
            fwrite(au_ptr, 1, m->payload_len, df);
            fclose(df);
        }
    }
    if (cedar_lock_ms(2000) != 0) {
        free(fd_buf);
        send_reply(fd, CEDAR_REPLY_EAGAIN, NULL, 0, 0);
        return;
    }
    int direct_cur = (m->flags & CEDAR_FLAG_DIRECT_CUR) != 0;
    int direct_tok = (m->flags & CEDAR_FLAG_DIRECT_TOK) != 0;
    int direct_wrote = 0;
    int64_t direct_out_tok = 0;
    int fallback_queued = 0;
    RegSurf *direct_dst = direct_cur ? find_reg_surf(s, m->surface) : NULL;
    int r = submit_au(s, au_ptr, m->payload_len, m->token);
    if (r == 0) {
        if (s->aus_in == 0) {
            free(s->first_au);
            s->first_au = malloc(m->payload_len ? m->payload_len : 1);
            if (s->first_au) {
                memcpy(s->first_au, au_ptr, m->payload_len);
                s->first_au_len = m->payload_len;
                s->first_token = m->token;
            }
        }
        free(fd_buf);
        fd_buf = NULL;
        s->aus_in++;
        s->aus_since_pic++;
        s->last_token = m->token;
        if (direct_dst) {
            direct_wrote = pump_loop(s, PUMP_DIRECT_CUR, 0, direct_dst,
                                     &direct_out_tok, NULL, MAX_PUMP, PUMP_BUDGET_DECODE_MS);
        } else if (direct_tok) {
            tok_surf_record(s, m->token, m->surface);
            direct_wrote = pump_loop(s, PUMP_DIRECT_TOK, 0, NULL,
                                     &direct_out_tok, &fallback_queued, MAX_PUMP, PUMP_BUDGET_DECODE_MS);
        } else {
            pump_loop(s, PUMP_POOL, m->token, NULL, NULL, NULL, MAX_PUMP, PUMP_BUDGET_DECODE_MS);
        }
    }
    free(fd_buf);
    if (r == 0 && s->inited && s->aus_since_pic > 180) {
        fprintf(stderr, "cedar-vad: no picture for %u AUs, rebuilding decoder\n",
                s->aus_since_pic);
        session_teardown_locked(s);
        s->rebuilt++;
        s->aus_since_pic = 0;
    }
    pthread_mutex_unlock(&cedar_lock);
    if (r != 0) {
        send_reply(fd, CEDAR_REPLY_ERROR, NULL, 0, 0);
        return;
    }
    if (getenv("CEDAR_VAD_DEBUG"))
        fprintf(stderr, "cedar-vad: decode token=%lld pics=%u data=%d\n",
                (long long)m->token, s->pics_out,
                (s->dec && cx.data_size) ? cx.data_size(s->dec, 0) : -1);
    if (direct_dst || (direct_tok && !fallback_queued)) {
        CedarReply dr;
        memset(&dr, 0, sizeof(dr));
        dr.magic = CEDAR_IPC_MAGIC;
        dr.version = CEDAR_IPC_VERSION;
        if (direct_wrote > 0) {
            dr.status = CEDAR_REPLY_OK;
            dr.reserved[0] = (uint32_t)direct_out_tok;
            dr.reserved[1] = (uint32_t)((uint64_t)direct_out_tok >> 32);
            dr.reserved[3] = CEDAR_REPLY_DIRECT;
        } else {
            dr.status = CEDAR_REPLY_EAGAIN;
        }
        (void)cedar_ipc_send(fd, &dr, sizeof(dr), NULL, 0, -1);
        return;
    }
    deliver(fd, s, m->token, m->flags);
}

static void handle_sync(int fd, Session *s, const CedarMsg *m)
{
    if (m->flags & CEDAR_FLAG_NONBLOCK) {
        deliver(fd, s, m->token, m->flags);
        return;
    }
    int idx = -1;
    s->sync_calls++;
    if (find_out(s, m->token, &idx) != 0) s->sync_misses++;
    if (cedar_lock_ms(2000) != 0) {
        send_reply(fd, CEDAR_REPLY_EAGAIN, NULL, 0, 0);
        return;
    }
    if (!s->flushed && find_out(s, m->token, &idx) != 0)
        pump_loop(s, PUMP_POOL, m->token, NULL, NULL, NULL, MAX_PUMP_SYNC, PUMP_BUDGET_SYNC_MS);
    if (find_out(s, m->token, &idx) != 0 && !s->rescued && !s->flushed &&
        s->aus_in == 1 && s->first_au && m->token == s->first_token) {
        int64_t dup_token = m->token + (1LL << 40);
        if (submit_au(s, s->first_au, s->first_au_len, dup_token) == 0) {
            pump_loop(s, PUMP_POOL, m->token, NULL, NULL, NULL, MAX_PUMP, PUMP_BUDGET_DECODE_MS);
            s->rescued = 1;
            if (getenv("CEDAR_VAD_DEBUG"))
                fprintf(stderr, "cedar-vad: single-frame rescue for token %lld\n",
                        (long long)m->token);
        }
    }
    pthread_mutex_unlock(&cedar_lock);
    if (getenv("CEDAR_VAD_DEBUG")) {
        int newer = 0;
        for (int i = 0; i < MAX_OUT; i++)
            if (s->out[i].fd >= 0 && s->out[i].token > m->token &&
                s->out[i].token < (1LL << 40)) newer = 1;
        fprintf(stderr, "cedar-vad: sync token=%lld found=%d newer=%d aus=%u pics=%u data=%d\n",
                (long long)m->token, find_out(s, m->token, &idx) == 0, newer,
                s->aus_in, s->pics_out,
                (s->dec && cx.data_size) ? cx.data_size(s->dec, 0) : -1);
    }
    deliver(fd, s, m->token, m->flags);
}

static void handle_enc_frame(int fd, Session *s, const CedarMsg *m)
{
    RegSurf *sf = find_reg_surf(s, m->surface);
    uint32_t bs_len = 0;
    int rc = -1;
    if (sf && enc_lock_ms(2000) == 0) {
        int vpu_locked = (g_ve_mode == VE_MODE_SHARED) ? vpu_lock_acquire() : 0;
        rc = enc_session_frame_locked(s, sf, (m->flags & CEDAR_ENC_FLAG_FORCE_IDR) != 0, &bs_len);
        if (g_ve_mode == VE_MODE_SHARED) vpu_lock_release(vpu_locked);
        enc_unlock();
    }
    if (rc != 0 || bs_len == 0 || !s->enc.bs_buf) {
        send_reply(fd, CEDAR_REPLY_ERROR, NULL, 0, 0);
        return;
    }
    CedarReply er;
    memset(&er, 0, sizeof(er));
    er.magic = CEDAR_IPC_MAGIC;
    er.version = CEDAR_IPC_VERSION;
    er.op = CEDAR_OP_ENC_FRAME;
    er.status = CEDAR_REPLY_OK;
    er.size = bs_len;
    int send_rc = -1;
    if (bs_len > CEDAR_IPC_INLINE_MAX) {
        int mfd = cedar_make_memfd("cedar-bs", s->enc.bs_buf, bs_len);
        if (mfd >= 0) {
            er.reserved[3] = CEDAR_REPLY_PAYLOAD_FD;
            send_rc = cedar_ipc_send(fd, &er, sizeof(er), NULL, 0, mfd);
            int se = errno;
            close(mfd);
            errno = se;
        } else {
            fprintf(stderr, "cedar-vad: enc memfd failed (len=%u errno=%d)\n", bs_len, errno);
        }
    } else {
        send_rc = cedar_ipc_send(fd, &er, sizeof(er), s->enc.bs_buf, bs_len, -1);
    }
    if (send_rc < 0) {
        fprintf(stderr, "cedar-vad: enc reply send failed (len=%u errno=%d)\n", bs_len, errno);
        send_reply(fd, CEDAR_REPLY_ERROR, NULL, 0, 0);
    }
}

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
                if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_RIGHTS)
                    memcpy(&in_fd, CMSG_DATA(c), sizeof(int));
            }
        }
        if (n <= 0 || (size_t)n < sizeof(m)) { if (in_fd >= 0) close(in_fd); break; }
        memcpy(&m, rx, sizeof(m));
        if (m.magic != CEDAR_IPC_MAGIC || m.payload_len > (8u << 20) ||
            (!(m.flags & CEDAR_FLAG_PAYLOAD_FD) && (size_t)n < sizeof(m) + m.payload_len)) {
            if (in_fd >= 0) close(in_fd);
            break;
        }
        uint8_t *payload = rx + sizeof(m);
        int keep_fd = (m.op == CEDAR_OP_REG_SURFACE) ||
                      (m.op == CEDAR_OP_DECODE && (m.flags & CEDAR_FLAG_PAYLOAD_FD));
        if (!keep_fd && in_fd >= 0) { close(in_fd); in_fd = -1; }

        if (m.op == CEDAR_OP_HELLO) {
            pthread_mutex_lock(&cedar_lock);
            int busy = g_sessions >= MAX_SESSIONS;
            if (!busy) g_sessions++;
            pthread_mutex_unlock(&cedar_lock);
            if (busy) {
                fprintf(stderr, "cedar-vad: reject session (%d already active)\n", MAX_SESSIONS);
                send_reply(fd, CEDAR_REPLY_BUSY, NULL, 0, 0);
                break;
            }
            s.admitted = 1;
            s.start_ns = cedar_now_ns();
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
            if (g_hevc_main10) hr.reserved[3] |= CEDAR_CAP_HEVC_MAIN10;
            (void)cedar_ipc_send(fd, &hr, sizeof(hr), NULL, 0, -1);
        } else if (m.op == CEDAR_OP_DECODE) {
            handle_decode(fd, &s, &m, payload, &in_fd);
        } else if (m.op == CEDAR_OP_SYNC) {
            handle_sync(fd, &s, &m);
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
            send_reply(fd, enc_probe_codec(m.codec) ? CEDAR_REPLY_OK : CEDAR_REPLY_ERROR, NULL, 0, 0);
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
            handle_enc_frame(fd, &s, &m);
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
    if (s.admitted) {
        pthread_mutex_lock(&cedar_lock);
        if (g_sessions > 0) g_sessions--;
        pthread_mutex_unlock(&cedar_lock);
    }
    close(fd);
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

    vpu_lock_ensure();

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
