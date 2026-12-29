#ifndef CEDAR_IPC_H
#define CEDAR_IPC_H

#include <stdint.h>

#define CEDAR_IPC_MAGIC 0x43454458u /* "CEDX" */
#define CEDAR_IPC_VERSION 1
#define CEDAR_IPC_SOCKET "/run/cedar-vad/control.sock"
#define CEDAR_IPC_SOCKET_USER "/tmp/cedar-vad.sock"
/* Keep inline SOCK_SEQPACKET messages safely below Linux's default 208 KB
 * net.core.wmem_max limit; larger AUs / encoded frames travel via memfd. */
#define CEDAR_IPC_INLINE_MAX (128u * 1024u)

/* CedarMsg.flags bits */
#define CEDAR_FLAG_LEASE      (1 << 0) /* Client sends CEDAR_OP_RELEASE when done with copy-out dma-buf */
#define CEDAR_FLAG_ANY_READY  (1 << 1) /* Deliver oldest ready frame regardless of requested token */
#define CEDAR_FLAG_NONBLOCK   (1 << 2) /* Do not pump VPU on SYNC; only deliver already-queued frame */
#define CEDAR_FLAG_DIRECT_CUR (1 << 3) /* Copy freshest ready frame directly into registered m.surface */
#define CEDAR_FLAG_DIRECT_TOK (1 << 4) /* Copy each ready frame into registered surface matching its token */
#define CEDAR_FLAG_PAYLOAD_FD (1 << 5) /* Payload of length payload_len is passed via SCM_RIGHTS memfd */
#define CEDAR_FLAG_P010       (1 << 6) /* Decode output format is P010 instead of NV12 */

/* CedarReply.reserved[3] bits */
#define CEDAR_REPLY_DIRECT     (1u << 0) /* Frame written directly into registered client surface (no fd) */
#define CEDAR_REPLY_PAYLOAD_FD (1u << 1) /* Reply payload of length size is passed via SCM_RIGHTS memfd */
#define CEDAR_CAP_HEVC_MAIN10  (1u << 2) /* HELLO capability: HEVC Main10 decode probe passed */

/* CedarMsg.flags bits for CEDAR_OP_ENC_FRAME */
#define CEDAR_ENC_FLAG_FORCE_IDR (1 << 0)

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
    /* Pre-register a client-owned dma-buf (sent via SCM_RIGHTS) so cedar-vad
     * can copy decoded frames directly into it, avoiding a second copy. */
    CEDAR_OP_REG_SURFACE = 7,
    CEDAR_OP_UNREG_SURFACE = 8,
    /* Daemon-hosted hardware encode (isolates libvencoder.so inside cedar-vad). */
    CEDAR_OP_ENC_PROBE = 9,
    CEDAR_OP_ENC_CREATE = 10,
    CEDAR_OP_ENC_SEQ = 11,
    CEDAR_OP_ENC_FRAME = 12,
    CEDAR_OP_ENC_DESTROY = 13,
};

typedef struct {
    int32_t bitrate;
    int32_t fps;
    int32_t gop;
} CedarEncSeq;

typedef struct {
    uint32_t size;
    uint32_t stride;
    uint32_t uv_offset;
} CedarSurfaceInfo;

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
