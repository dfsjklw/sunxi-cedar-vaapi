/* SPDX-License-Identifier: LGPL-2.1-or-later */
#ifndef CEDAR_IPC_H
#define CEDAR_IPC_H

#include <stdint.h>

#define CEDAR_IPC_MAGIC 0x43454458u /* "CEDX" */
#define CEDAR_IPC_VERSION 1
#define CEDAR_IPC_SOCKET "/run/cedar-vad/control.sock"
#define CEDAR_IPC_SOCKET_USER "/tmp/cedar-vad.sock"

/* Private VA buffer types used by the patched FFmpeg/moonlight VA-API path. */
#define CEDAR_VA_PARAM_SETS 0x1000u
#define CEDAR_VA_FULL_AU    0x1001u

/* CedarMsg.flags bits */
#define CEDAR_FLAG_LEASE     (1 << 0) /* Client sends CEDAR_OP_RELEASE when done with copy-out dma-buf */
#define CEDAR_FLAG_ANY_READY (1 << 1) /* Deliver oldest ready frame regardless of requested token */
#define CEDAR_FLAG_NONBLOCK  (1 << 2) /* Do not pump VPU on SYNC; only deliver already-queued frame */

enum cedar_op {
    CEDAR_OP_HELLO = 1,
    CEDAR_OP_DECODE = 2,
    CEDAR_OP_SYNC = 3,
    CEDAR_OP_RELEASE = 4,
    CEDAR_OP_DESTROY = 5,
    /* Drain the decoder with an end-of-stream flush so the last reordered
     * frames become available.  The session cannot decode after this; the
     * daemon rebuilds the decoder on the next CEDAR_OP_DECODE. */
    CEDAR_OP_FLUSH = 6,
};

enum cedar_codec {
    CEDAR_CODEC_H264 = 1,
    CEDAR_CODEC_HEVC = 2,
};

enum cedar_reply {
    CEDAR_REPLY_OK = 0,
    CEDAR_REPLY_EAGAIN = 1,
    CEDAR_REPLY_ERROR = -1,
    /* Admission control: the daemon already runs the maximum number of
     * sessions (MAX_SESSIONS).  The client should fail with a clear VA-API
     * error instead of queueing more work. */
    CEDAR_REPLY_BUSY = 2,
};

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t op;
    uint32_t payload_len;
    int32_t codec;
    int32_t width;
    int32_t height;
    int32_t surface;
    int64_t token;
    int32_t flags;
    int32_t reserved;
} CedarMsg;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t op;
    int32_t status;
    int32_t width;
    int32_t height;
    uint32_t size;
    uint32_t stride;
    uint32_t uv_offset;
    /* reserved[0]: delivered token low 32 bits
     * reserved[1]: delivered token high 32 bits
     * reserved[2]: count of additional undelivered frames still queued */
    uint32_t reserved[4];
} CedarReply;

#endif
