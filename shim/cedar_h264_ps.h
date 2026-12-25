/*
 * cedar_h264_ps.h — H.264 Annex-B SPS/PPS reconstruction from VA-API structs
 *
 * Adapted from rockchip-vaapi (src/bs.h, src/h264.h, src/h264.c).
 * Copyright (C) 2026 Eduardo García-Mádico Portabella <woodyst@gmail.com>
 * SPDX-License-Identifier: LGPL-2.1-or-later
 */

#ifndef CEDAR_H264_PS_H
#define CEDAR_H264_PS_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <va/va.h>

typedef struct {
    uint8_t *data;
    size_t   capacity;
    size_t   byte_pos;
    int      bit_pos;
} CedarBSWriter;

static inline void cedar_bs_init(CedarBSWriter *bs, uint8_t *buf, size_t cap) {
    bs->data = buf;
    bs->capacity = cap;
    bs->byte_pos = 0;
    bs->bit_pos = 0;
    memset(buf, 0, cap);
}

static inline void cedar_bs_write1(CedarBSWriter *bs, int bit) {
    if (bs->byte_pos >= bs->capacity) return;
    bs->data[bs->byte_pos] |= (uint8_t)((bit & 1) << (7 - bs->bit_pos));
    if (++bs->bit_pos == 8) {
        bs->bit_pos = 0;
        bs->byte_pos++;
    }
}

static inline void cedar_bs_write(CedarBSWriter *bs, uint32_t val, int n) {
    for (int i = n - 1; i >= 0; i--)
        cedar_bs_write1(bs, (int)((val >> i) & 1));
}

static inline void cedar_bs_write_ue(CedarBSWriter *bs, uint32_t val) {
    val++;
    int bits = 0;
    uint32_t tmp = val;
    while (tmp > 1) { tmp >>= 1; bits++; }
    cedar_bs_write(bs, 0, bits);
    cedar_bs_write(bs, val, bits + 1);
}

static inline void cedar_bs_write_se(CedarBSWriter *bs, int32_t val) {
    uint32_t uval = (val <= 0) ? (uint32_t)(-2 * val) : (uint32_t)(2 * val - 1);
    cedar_bs_write_ue(bs, uval);
}

static inline void cedar_bs_rbsp_trailing(CedarBSWriter *bs) {
    cedar_bs_write1(bs, 1);
    while (bs->bit_pos != 0)
        cedar_bs_write1(bs, 0);
}

static inline size_t cedar_bs_bytes(const CedarBSWriter *bs) {
    return bs->byte_pos + (bs->bit_pos > 0 ? 1 : 0);
}

static inline size_t cedar_emulation_prevent(const uint8_t *in, size_t in_sz,
                                             uint8_t *out, size_t out_cap) {
    size_t out_pos = 0;
    int zeros = 0;
    for (size_t i = 0; i < in_sz; i++) {
        if (zeros >= 2 && in[i] <= 3) {
            if (out_pos >= out_cap) return 0;
            out[out_pos++] = 0x03;
            zeros = 0;
        }
        if (out_pos >= out_cap) return 0;
        out[out_pos++] = in[i];
        zeros = (in[i] == 0) ? zeros + 1 : 0;
    }
    return out_pos;
}

static inline int cedar_h264_write_sps(uint8_t *buf, size_t buf_size,
                                       const VAPictureParameterBufferH264 *pp,
                                       int profile_idc) {
    uint8_t raw[512];
    CedarBSWriter bs;
    cedar_bs_init(&bs, raw, sizeof(raw));

    /* NAL header: forbidden_zero=0, nal_ref_idc=3, nal_unit_type=7 */
    cedar_bs_write(&bs, 0x67, 8);
    cedar_bs_write(&bs, (uint32_t)profile_idc, 8);

    int c0 = (profile_idc == 66) ? 1 : 0;
    int c1 = (profile_idc == 66 || profile_idc == 77) ? 1 : 0;
    cedar_bs_write(&bs, (uint32_t)c0, 1);
    cedar_bs_write(&bs, (uint32_t)c1, 1);
    cedar_bs_write(&bs, 0, 1); /* constraint_set2 */
    cedar_bs_write(&bs, 0, 5); /* constraint_set3..5 + reserved_zero_2bits */

    cedar_bs_write(&bs, 51, 8); /* level_idc = 5.1 */
    cedar_bs_write_ue(&bs, 0);  /* seq_parameter_set_id */

    if (profile_idc == 100 || profile_idc == 110 || profile_idc == 122 ||
        profile_idc == 244 || profile_idc == 44  || profile_idc == 83  ||
        profile_idc == 86  || profile_idc == 118 || profile_idc == 128) {
        int cfi = pp->seq_fields.bits.chroma_format_idc;
        cedar_bs_write_ue(&bs, (uint32_t)cfi);
        if (cfi == 3)
            cedar_bs_write(&bs, pp->seq_fields.bits.residual_colour_transform_flag, 1);
        cedar_bs_write_ue(&bs, pp->bit_depth_luma_minus8);
        cedar_bs_write_ue(&bs, pp->bit_depth_chroma_minus8);
        cedar_bs_write(&bs, 0, 1); /* qpprime_y_zero_transform_bypass_flag */
        cedar_bs_write(&bs, 0, 1); /* seq_scaling_matrix_present_flag */
    }

    cedar_bs_write_ue(&bs, pp->seq_fields.bits.log2_max_frame_num_minus4);

    int poc_type = pp->seq_fields.bits.pic_order_cnt_type;
    cedar_bs_write_ue(&bs, (uint32_t)poc_type);
    if (poc_type == 0) {
        cedar_bs_write_ue(&bs, pp->seq_fields.bits.log2_max_pic_order_cnt_lsb_minus4);
    } else if (poc_type == 1) {
        cedar_bs_write(&bs, pp->seq_fields.bits.delta_pic_order_always_zero_flag, 1);
        cedar_bs_write_se(&bs, 0);
        cedar_bs_write_se(&bs, 0);
        cedar_bs_write_ue(&bs, 0);
    }

    cedar_bs_write_ue(&bs, pp->num_ref_frames);
    cedar_bs_write(&bs, pp->seq_fields.bits.gaps_in_frame_num_value_allowed_flag, 1);
    cedar_bs_write_ue(&bs, pp->picture_width_in_mbs_minus1);

    int fmo = pp->seq_fields.bits.frame_mbs_only_flag;
    uint32_t ph_units = fmo ? (uint32_t)pp->picture_height_in_mbs_minus1
                            : ((uint32_t)pp->picture_height_in_mbs_minus1 + 1) / 2 - 1;
    cedar_bs_write_ue(&bs, ph_units);
    cedar_bs_write(&bs, (uint32_t)fmo, 1);
    if (!fmo)
        cedar_bs_write(&bs, pp->seq_fields.bits.mb_adaptive_frame_field_flag, 1);

    cedar_bs_write(&bs, pp->seq_fields.bits.direct_8x8_inference_flag, 1);
    cedar_bs_write(&bs, 0, 1); /* frame_cropping_flag */
    /* ITU-T H.264 Annex E.1.1 VUI parameters: declare max_num_reorder_frames=0
     * so bitstream decoders emit frames eagerly instead of buffering. */
    cedar_bs_write(&bs, 1, 1); /* vui_parameters_present_flag */
    cedar_bs_write(&bs, 0, 1); /* aspect_ratio_info_present_flag */
    cedar_bs_write(&bs, 0, 1); /* overscan_info_present_flag */
    cedar_bs_write(&bs, 0, 1); /* video_signal_type_present_flag */
    cedar_bs_write(&bs, 0, 1); /* chroma_loc_info_present_flag */
    cedar_bs_write(&bs, 0, 1); /* timing_info_present_flag */
    cedar_bs_write(&bs, 0, 1); /* nal_hrd_parameters_present_flag */
    cedar_bs_write(&bs, 0, 1); /* vcl_hrd_parameters_present_flag */
    cedar_bs_write(&bs, 0, 1); /* pic_struct_present_flag */
    cedar_bs_write(&bs, 1, 1); /* bitstream_restriction_flag */
    cedar_bs_write(&bs, 1, 1); /* motion_vectors_over_pic_boundaries_flag */
    cedar_bs_write_ue(&bs, 0); /* max_bytes_per_pic_denom */
    cedar_bs_write_ue(&bs, 0); /* max_bits_per_mb_denom */
    cedar_bs_write_ue(&bs, 16); /* log2_max_mv_length_horizontal */
    cedar_bs_write_ue(&bs, 16); /* log2_max_mv_length_vertical */
    cedar_bs_write_ue(&bs, 0); /* max_num_reorder_frames */
    cedar_bs_write_ue(&bs, pp->num_ref_frames > 0 ? (uint32_t)pp->num_ref_frames : 1u); /* max_dec_frame_buffering */

    cedar_bs_rbsp_trailing(&bs);
    size_t raw_sz = cedar_bs_bytes(&bs);
    if (4 + raw_sz * 2 > buf_size) return -1;

    buf[0] = 0x00; buf[1] = 0x00; buf[2] = 0x00; buf[3] = 0x01;
    size_t ep = cedar_emulation_prevent(raw, raw_sz, buf + 4, buf_size - 4);
    if (!ep) return -1;
    return (int)(4 + ep);
}

static inline int cedar_h264_iq_is_flat(const VAIQMatrixBufferH264 *iq) {
    if (!iq) return 1;
    for (int i = 0; i < 6; i++)
        for (int j = 0; j < 16; j++)
            if (iq->ScalingList4x4[i][j] != 16) return 0;
    for (int i = 0; i < 2; i++)
        for (int j = 0; j < 64; j++)
            if (iq->ScalingList8x8[i][j] != 16) return 0;
    return 1;
}

static inline void cedar_h264_write_scaling_list(CedarBSWriter *bs,
                                                 const uint8_t *raster,
                                                 const uint8_t *zz, int n) {
    int last = 8;
    for (int k = 0; k < n; k++) {
        int v = raster[zz[k]];
        int delta = ((v - last + 128) & 255) - 128;
        cedar_bs_write_se(bs, delta);
        last = v;
    }
}

static inline int cedar_h264_write_pps(uint8_t *buf, size_t buf_size,
                                       const VAPictureParameterBufferH264 *pp,
                                       int pps_id,
                                       const VAIQMatrixBufferH264 *iq,
                                       int init_qp_offset,
                                       int l0_default_minus1,
                                       int l1_default_minus1) {
    static const uint8_t zz4x4[16] = {
        0, 1, 4, 8, 5, 2, 3, 6, 9, 12, 13, 10, 7, 11, 14, 15
    };
    static const uint8_t zz8x8[64] = {
         0,  1,  8, 16,  9,  2,  3, 10, 17, 24, 32, 25, 18, 11,  4,  5,
        12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13,  6,  7, 14, 21, 28,
        35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51,
        58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63
    };

    uint8_t raw[1024];
    CedarBSWriter bs;
    cedar_bs_init(&bs, raw, sizeof(raw));

    /* NAL header: forbidden_zero=0, nal_ref_idc=3, nal_unit_type=8 */
    cedar_bs_write(&bs, 0x68, 8);
    cedar_bs_write_ue(&bs, (uint32_t)(pps_id < 0 ? 0 : pps_id));
    cedar_bs_write_ue(&bs, 0); /* seq_parameter_set_id */
    cedar_bs_write(&bs, pp->pic_fields.bits.entropy_coding_mode_flag, 1);
    cedar_bs_write(&bs, pp->pic_fields.bits.pic_order_present_flag, 1);
    cedar_bs_write_ue(&bs, 0); /* num_slice_groups_minus1 */
    cedar_bs_write_ue(&bs, (uint32_t)(l0_default_minus1 < 0 ? 0 : l0_default_minus1));
    cedar_bs_write_ue(&bs, (uint32_t)(l1_default_minus1 < 0 ? 0 : l1_default_minus1));
    cedar_bs_write(&bs, pp->pic_fields.bits.weighted_pred_flag, 1);
    cedar_bs_write(&bs, pp->pic_fields.bits.weighted_bipred_idc, 2);
    cedar_bs_write_se(&bs, pp->pic_init_qp_minus26 - init_qp_offset);
    cedar_bs_write_se(&bs, pp->pic_init_qs_minus26 - init_qp_offset);
    cedar_bs_write_se(&bs, pp->chroma_qp_index_offset);
    cedar_bs_write(&bs, pp->pic_fields.bits.deblocking_filter_control_present_flag, 1);
    cedar_bs_write(&bs, pp->pic_fields.bits.constrained_intra_pred_flag, 1);
    cedar_bs_write(&bs, pp->pic_fields.bits.redundant_pic_cnt_present_flag, 1);

    const int t8x8 = pp->pic_fields.bits.transform_8x8_mode_flag;
    int usable = iq && !cedar_h264_iq_is_flat(iq);
    if (usable) {
        for (int i = 0; i < 6 && usable; i++)
            for (int j = 0; j < 16; j++)
                if (!iq->ScalingList4x4[i][j]) { usable = 0; break; }
        for (int i = 0; i < 2 && usable; i++)
            for (int j = 0; j < 64; j++)
                if (!iq->ScalingList8x8[i][j]) { usable = 0; break; }
    }
    const int have_lists = usable;
    if (t8x8 || have_lists ||
        pp->second_chroma_qp_index_offset != pp->chroma_qp_index_offset) {
        cedar_bs_write(&bs, (uint32_t)t8x8, 1);
        cedar_bs_write(&bs, (uint32_t)have_lists, 1);
        if (have_lists) {
            const int cfi = pp->seq_fields.bits.chroma_format_idc;
            const int n8 = t8x8 ? ((cfi != 3) ? 2 : 6) : 0;
            for (int i = 0; i < 6; i++) {
                cedar_bs_write(&bs, 1, 1);
                cedar_h264_write_scaling_list(&bs, iq->ScalingList4x4[i], zz4x4, 16);
            }
            for (int i = 0; i < n8; i++) {
                if (i < 2) {
                    cedar_bs_write(&bs, 1, 1);
                    cedar_h264_write_scaling_list(&bs, iq->ScalingList8x8[i], zz8x8, 64);
                } else {
                    cedar_bs_write(&bs, 0, 1);
                }
            }
        }
        cedar_bs_write_se(&bs, pp->second_chroma_qp_index_offset);
    }

    cedar_bs_rbsp_trailing(&bs);
    size_t raw_sz = cedar_bs_bytes(&bs);
    if (4 + raw_sz * 2 > buf_size) return -1;

    buf[0] = 0x00; buf[1] = 0x00; buf[2] = 0x00; buf[3] = 0x01;
    size_t ep = cedar_emulation_prevent(raw, raw_sz, buf + 4, buf_size - 4);
    if (!ep) return -1;
    return (int)(4 + ep);
}

typedef struct { const uint8_t *p; size_t n; size_t pos; } CedarH264BR;

static inline uint32_t cedar_h264_br_u(CedarH264BR *b, int k) {
    uint32_t v = 0;
    for (int i = 0; i < k; i++) {
        size_t byte = b->pos >> 3;
        int bit = (byte < b->n) ? ((b->p[byte] >> (7 - (b->pos & 7))) & 1) : 0;
        v = (v << 1) | (uint32_t)bit;
        b->pos++;
    }
    return v;
}

static inline uint32_t cedar_h264_br_ue(CedarH264BR *b) {
    int lz = 0;
    while (lz < 32 && cedar_h264_br_u(b, 1) == 0) lz++;
    if (lz >= 32) return 0;
    return lz == 0 ? 0 : ((1u << lz) - 1) + cedar_h264_br_u(b, lz);
}

static inline int32_t cedar_h264_br_se(CedarH264BR *b) {
    uint32_t k = cedar_h264_br_ue(b);
    return (k & 1) ? (int32_t)((k + 1) >> 1) : -(int32_t)(k >> 1);
}

static inline size_t cedar_h264_rbsp_unescape(const uint8_t *in, size_t n,
                                              uint8_t *out, size_t cap) {
    size_t o = 0;
    int zeros = 0;
    for (size_t i = 0; i < n && o < cap; i++) {
        uint8_t c = in[i];
        if (zeros >= 2 && c == 0x03) { zeros = 0; continue; }
        out[o++] = c;
        zeros = (c == 0) ? zeros + 1 : 0;
    }
    return o;
}

static inline int cedar_h264_peek_ref_override(const uint8_t *nal, size_t len,
                                               const VAPictureParameterBufferH264 *pp,
                                               int *st5) {
    if (!nal || len < 2 || !pp) return -1;
    const int nal_type = nal[0] & 0x1F;
    if (nal_type != 1 && nal_type != 5) return -1;
    uint8_t tmp[96];
    size_t n = cedar_h264_rbsp_unescape(nal + 1,
                                        len - 1 < sizeof(tmp) ? len - 1 : sizeof(tmp),
                                        tmp, sizeof(tmp));
    CedarH264BR r = { tmp, n, 0 };
    (void)cedar_h264_br_ue(&r); /* first_mb_in_slice */
    uint32_t st = cedar_h264_br_ue(&r) % 5;
    if (st5) *st5 = (int)st;
    if (st != 0 && st != 1 && st != 3) return -1;
    (void)cedar_h264_br_ue(&r); /* pps_id */
    (void)cedar_h264_br_u(&r, pp->seq_fields.bits.log2_max_frame_num_minus4 + 4);
    int field_pic = 0;
    if (!pp->seq_fields.bits.frame_mbs_only_flag) {
        field_pic = (int)cedar_h264_br_u(&r, 1);
        if (field_pic) (void)cedar_h264_br_u(&r, 1);
    }
    if (nal_type == 5) (void)cedar_h264_br_ue(&r); /* idr_pic_id */
    const int poc_type = pp->seq_fields.bits.pic_order_cnt_type;
    if (poc_type == 0) {
        (void)cedar_h264_br_u(&r, pp->seq_fields.bits.log2_max_pic_order_cnt_lsb_minus4 + 4);
        if (pp->pic_fields.bits.pic_order_present_flag && !field_pic)
            (void)cedar_h264_br_se(&r);
    } else if (poc_type == 1 && !pp->seq_fields.bits.delta_pic_order_always_zero_flag) {
        (void)cedar_h264_br_se(&r);
        if (pp->pic_fields.bits.pic_order_present_flag && !field_pic)
            (void)cedar_h264_br_se(&r);
    }
    if (pp->pic_fields.bits.redundant_pic_cnt_present_flag)
        (void)cedar_h264_br_ue(&r);
    if (st == 1) (void)cedar_h264_br_u(&r, 1); /* direct_spatial_mv_pred_flag */
    return (int)cedar_h264_br_u(&r, 1);
}

static inline int cedar_h264_peek_pps_id(const uint8_t *nal, size_t len) {
    if (!nal || len < 2) return -1;
    const int nal_type = nal[0] & 0x1F;
    if (nal_type != 1 && nal_type != 5) return -1;
    uint8_t tmp[32];
    size_t n = cedar_h264_rbsp_unescape(nal + 1,
                                        len - 1 < sizeof(tmp) ? len - 1 : sizeof(tmp),
                                        tmp, sizeof(tmp));
    CedarH264BR r = { tmp, n, 0 };
    (void)cedar_h264_br_ue(&r); /* first_mb_in_slice */
    (void)cedar_h264_br_ue(&r); /* slice_type */
    uint32_t id = cedar_h264_br_ue(&r);
    return id > 255 ? -1 : (int)id;
}

#endif /* CEDAR_H264_PS_H */
