/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * cedar_encoder.h - VA-API encode IPC proxy to the resident cedar-vad daemon.
 */
#ifndef CEDAR_ENCODER_H
#define CEDAR_ENCODER_H

#include <stdint.h>

#ifndef VENC_CODEC_H264
#define VENC_CODEC_H264 0
#endif
#ifndef VENC_CODEC_H265
#define VENC_CODEC_H265 1
#endif

typedef struct CedarEnc {
    int sock;
    int w, h;
    int fps, bitrate, gop;
    int seq_dirty;
    int codec;              /* VENC_CODEC_H264 / VENC_CODEC_H265 */
    int frames;
    volatile int dying;
} CedarEnc;

int enc_supports(int codec, int debug);
CedarEnc *enc_create(int w, int h, int bitrate, int fps, int gop, int codec);
void enc_destroy(CedarEnc *e);
void enc_update_seq(CedarEnc *e, int bitrate, int fps, int gop);
void enc_unreg_surface(CedarEnc *e, int32_t surf_id);
int enc_frame(CedarEnc *e, int32_t surf_id, int surf_fd,
              int width, int height, uint32_t size, uint32_t stride,
              uint32_t uv_offset, int *reg_sock,
              void *coded_data, uint32_t coded_size,
              int force_idr, int debug);

#endif /* CEDAR_ENCODER_H */
