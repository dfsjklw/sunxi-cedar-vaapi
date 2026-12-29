/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * cedar_util.h - Shared IPC, memfd, and Device-Tree capability helpers
 * used by both cedar-vad and cedar_drv_video.so.
 */
#ifndef CEDAR_UTIL_H
#define CEDAR_UTIL_H

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdint.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <unistd.h>

static inline int cedar_make_memfd(const char *name, const void *data, size_t len)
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

static inline int cedar_read_fd_exact(int fd, uint8_t *dst, size_t len)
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

static inline int cedar_ipc_send(int sock, const void *hdr, size_t hdr_len,
                                 const void *payload, size_t payload_len,
                                 int send_fd)
{
    struct iovec iov[2] = {
        { .iov_base = (void *)hdr, .iov_len = hdr_len },
        { .iov_base = (void *)payload, .iov_len = payload_len },
    };
    char cbuf[CMSG_SPACE(sizeof(int))];
    struct msghdr msg;
    memset(&msg, 0, sizeof(msg));
    msg.msg_iov = iov;
    msg.msg_iovlen = (payload && payload_len) ? 2 : 1;
    if (send_fd >= 0) {
        msg.msg_control = cbuf;
        msg.msg_controllen = sizeof(cbuf);
        struct cmsghdr *c = CMSG_FIRSTHDR(&msg);
        c->cmsg_level = SOL_SOCKET;
        c->cmsg_type = SCM_RIGHTS;
        c->cmsg_len = CMSG_LEN(sizeof(int));
        memcpy(CMSG_DATA(c), &send_fd, sizeof(int));
    }
    ssize_t n;
    while ((n = sendmsg(sock, &msg, MSG_NOSIGNAL)) < 0) {
        if (errno == EINTR) continue;
        return -1;
    }
    return 0;
}

/* Returns 0 on success, -1 on error/short read, -2 on timeout. */
static inline int cedar_ipc_recv(int sock, void *hdr, size_t hdr_len,
                                 void *payload, size_t payload_cap,
                                 int timeout_ms, int *out_fd)
{
    if (out_fd) *out_fd = -1;
    if (sock < 0) return -1;
    if (timeout_ms >= 0) {
        struct pollfd p = { .fd = sock, .events = POLLIN, .revents = 0 };
        int pr;
        do { pr = poll(&p, 1, timeout_ms); } while (pr < 0 && errno == EINTR);
        if (pr == 0) return -2;
        if (pr < 0) return -1;
    }
    struct iovec iov[2] = {
        { .iov_base = hdr, .iov_len = hdr_len },
        { .iov_base = payload, .iov_len = payload_cap },
    };
    char cbuf[CMSG_SPACE(sizeof(int))];
    struct msghdr msg;
    memset(&msg, 0, sizeof(msg));
    msg.msg_iov = iov;
    msg.msg_iovlen = (payload && payload_cap) ? 2 : 1;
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
    if (n < (ssize_t)hdr_len) {
        if (out_fd && *out_fd >= 0) { close(*out_fd); *out_fd = -1; }
        return -1;
    }
    return 0;
}

static inline void cedar_dt_default_caps(int *dec_w, int *dec_h,
                                         int *enc_w, int *enc_h)
{
    int fd = open("/proc/device-tree/compatible", O_RDONLY);
    if (fd < 0) return;
    char buf[512];
    ssize_t r = read(fd, buf, sizeof(buf) - 1);
    close(fd);
    if (r <= 0) return;
    for (ssize_t i = 0; i < r; i++) {
        if (buf[i] == '\0') buf[i] = ' ';
    }
    buf[r] = '\0';
    if (strstr(buf, "sun60i") || strstr(buf, "a733")) {
        if (dec_w) *dec_w = 3840;
        if (dec_h) *dec_h = 2160;
        if (enc_w) *enc_w = 3840;
        if (enc_h) *enc_h = 2160;
    } else if (strstr(buf, "sun55i") || strstr(buf, "a527") ||
               strstr(buf, "a523") || strstr(buf, "t527") ||
               strstr(buf, "sun50i-h616") || strstr(buf, "sun50i-h618")) {
        if (dec_w) *dec_w = 3840;
        if (dec_h) *dec_h = 2160;
    }
}

#endif /* CEDAR_UTIL_H */
