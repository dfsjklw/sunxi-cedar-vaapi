/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * cedar_vad.h - Shared internal definitions for the cedar-vad daemon.
 */
#ifndef CEDAR_VAD_H
#define CEDAR_VAD_H

#include <pthread.h>
#include <stdint.h>
#include <stddef.h>
#include <sys/stat.h>

#include "vdecoder.h"
#include "vencoder.h"
#include "sc_interface.h"
#include "vbasetype.h"

#include "../common/cedar_ipc.h"
#include "../common/cedar_util.h"
#include "../common/vpu_lock.h"

#define MAX_OUT               256
#define MAX_PUMP              512
#define MAX_FLUSH             512
#define MAX_PUMP_SYNC         8
#define MAX_PUMP_DECODE       64
#define PUMP_BUDGET_DECODE_MS 200
#define PUMP_BUDGET_SYNC_MS   100
#define VE_OP_TIMEOUT_MS      3000
#define MAX_LIVE_FRAMES       128
#define MAX_REG_SURFS         64
#define POOL_MAX              32
#define MAX_LEASED_COPY       48
#define FRAME_TTL_MS          3000
#define MAX_SESSIONS          4

#define FRAME_BUDGET_SESSION  (192ull << 20)
#define FRAME_BUDGET_GLOBAL   (768ull << 20)

enum { VE_MODE_SHARED = 0, VE_MODE_SPLIT = 1, VE_MODE_FREE = 2 };
enum { PUMP_POOL = 0, PUMP_DIRECT_CUR = 1, PUMP_DIRECT_TOK = 2 };

typedef struct {
    int fd;
    uint8_t *map;
    uint32_t size;
} PoolBuf;

typedef struct {
    int used;
    int32_t surface_id;
    int fd;
    uint8_t *map;
    int width;
    int height;
    uint32_t size;
    uint32_t stride;
    uint32_t uv_offset;
    unsigned long phy;
    int phy_ok;
} RegSurf;

typedef struct {
    VideoEncoder *enc;
    struct ScMemOpsS *mo;
    int w, h;
    int stride;
    int fps, bitrate, gop;
    int pending_bitrate;
    int pending_fps;
    int inited;
    int codec;
    int sps_sent;
    int frames;
    VencInputBuffer in;
    void *stage;
    uint32_t stage_size;
    uint8_t *bs_buf;
    size_t bs_cap;
} EncSession;

typedef struct {
    int64_t token;
    int32_t surface_id;
} TokSurf;

typedef struct {
    int64_t token;
    uint64_t born_ns;
    int fd;
    uint8_t *map;
    int width;
    int height;
    uint32_t size;
    uint32_t stride;
    uint32_t uv_offset;
    int sent;
    int leased;
} FrameOut;

typedef struct {
    VideoDecoder *dec;
    int codec;
    int width;
    int height;
    int p010;
    int inited;
    int flushed;
    int admitted;
    uint64_t start_ns;
    uint8_t *first_au;
    uint32_t first_au_len;
    int64_t first_token;
    int rescued;
    int64_t last_token;
    uint32_t aus_in;
    uint32_t pics_out;
    uint32_t delivered;
    uint32_t evicted;
    uint32_t copy_errors;
    uint32_t copied;
    uint32_t peak_out;
    uint32_t aus_since_pic;
    uint32_t rebuilt;
    int no_pic;
    uint64_t last_pic_ns;
    uint32_t sync_calls;
    uint32_t sync_misses;
    struct ScMemOpsS *mo;
    uint64_t queued_bytes;
    uint64_t dec_calls;
    uint64_t dec_ns;
    uint64_t copy_ns;
    uint64_t alloc_ns;
    uint64_t map_ns;
    uint64_t mem_ns;
    uint64_t sync_ns;
    PoolBuf pool[POOL_MAX];
    int pool_n;
    uint32_t pool_hits;
    uint32_t pool_misses;
    uint32_t direct_copied;
    RegSurf reg[MAX_REG_SURFS];
    TokSurf tok_surf[MAX_REG_SURFS];
    int tok_surf_pos;
    EncSession enc;
    FrameOut out[MAX_OUT];
} Session;

typedef struct {
    void *lib;
    VideoDecoder *(*create)(void);
    void (*destroy)(VideoDecoder *);
    int (*init)(VideoDecoder *, VideoStreamInfo *, VConfig *);
    int (*decode)(VideoDecoder *, int, int, int, int64_t);
    int (*req_sb)(VideoDecoder *, int, char **, int *, char **, int *, int);
    int (*submit)(VideoDecoder *, VideoStreamDataInfo *, int);
    VideoPicture *(*req_pic)(VideoDecoder *, int);
    int (*ret_pic)(VideoDecoder *, VideoPicture *);
    int (*data_size)(VideoDecoder *, int);
    void (*reset)(VideoDecoder *);
    void (*add_plugin)(void);
    struct ScMemOpsS *(*memops)(void);
} Cedar;

typedef struct {
    int loaded;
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
} VencApi;

/* Globals owned by cedar_vad.c */
extern pthread_mutex_t cedar_lock;
extern int g_sessions;

/* Globals owned by cedar_vdec.c */
extern Cedar cx;
extern uint64_t g_frame_bytes;
extern uint32_t g_deferred_count;
extern uint32_t g_zero_pic_streak;

/* Globals owned by cedar_venc.c */
extern VencApi g_venc;
extern int g_ve_mode;
extern int g_ve_count;
extern int g_dec_max_w;
extern int g_dec_max_h;
extern int g_enc_max_w;
extern int g_enc_max_h;
extern int g_hevc_main10;

/* cedar_vad.c */
void *must_sym(void *lib, const char *name);
void ve_op_begin(int tag);
void ve_op_end(void);
int cedar_lock_ms(int ms);
int send_reply(int fd, int status, const FrameOut *out, int send_fd, uint32_t more_pending);

/* cedar_venc.c */
int enc_lock_ms(int ms);
void enc_unlock(void);
void ve_detect_mode(void);
void ve_detect_caps(void);
int enc_probe_codec(int codec);
void enc_session_destroy_locked(Session *s);
int enc_session_create(Session *s, int codec, int w, int h);
void enc_session_seq(Session *s, int bitrate, int fps, int gop);
int enc_session_frame_locked(Session *s, RegSurf *sf, int force_idr, uint32_t *out_len);

/* cedar_vdec.c */
int cedar_load(void);
int cedar_probe_hevc_main10(void);
void pool_clear(Session *s);
RegSurf *find_reg_surf(Session *s, int32_t surface_id);
void reg_free_phy(Session *s, RegSurf *sf);
void reg_remove(Session *s, int32_t surface_id);
void reg_clear(Session *s);
int reg_add(Session *s, int32_t surface_id, int fd, int width, int height,
            uint32_t size, uint32_t stride, uint32_t uv_offset);
void tok_surf_record(Session *s, int64_t token, int32_t surface_id);
void out_release(Session *s, int i);
void session_teardown_locked(Session *s);
void session_finish_stats(Session *s);
void *deferred_thread(void *arg);
int session_clear(Session *s);
int session_init(Session *s, int codec, int width, int height, int p010);
int pump_loop(Session *s, int mode, int64_t want, RegSurf *dst,
              int64_t *out_tok, int *fallback_queued,
              int max_calls, int budget_ms);
int flush_session(Session *s);
int submit_au(Session *s, const uint8_t *data, size_t len, int64_t token);
int find_out(Session *s, int64_t token, int *idx);
int find_oldest_undelivered(Session *s, int *idx);
uint32_t count_undelivered(Session *s);
int count_leased_copy(Session *s);

#endif /* CEDAR_VAD_H */
