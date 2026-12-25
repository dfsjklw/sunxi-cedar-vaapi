/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Unit tests for H.264 and HEVC Annex-B parameter-set synthesis.
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <va/va.h>
#include <va/va_dec_hevc.h>

#include "cedar_h264_ps.h"
#include "cedar_hevc_ps.h"
#include "cedar_hevc_ps.c"

static void test_h264_sps(void)
{
    VAPictureParameterBufferH264 pp;
    memset(&pp, 0, sizeof(pp));
    pp.seq_fields.bits.chroma_format_idc = 1;
    pp.seq_fields.bits.log2_max_frame_num_minus4 = 0;
    pp.seq_fields.bits.pic_order_cnt_type = 0;
    pp.seq_fields.bits.log2_max_pic_order_cnt_lsb_minus4 = 2;
    pp.seq_fields.bits.frame_mbs_only_flag = 1;
    pp.seq_fields.bits.direct_8x8_inference_flag = 1;
    pp.num_ref_frames = 4;
    pp.picture_width_in_mbs_minus1 = 79;  /* 1280 */
    pp.picture_height_in_mbs_minus1 = 44; /* 720 */

    int profiles[] = { 66, 77, 100 };
    uint8_t buf[512];
    for (size_t i = 0; i < sizeof(profiles) / sizeof(profiles[0]); i++) {
        int n = cedar_h264_write_sps(buf, sizeof(buf), &pp, profiles[i]);
        assert(n > 8);
        assert(buf[0] == 0 && buf[1] == 0 && buf[2] == 0 && buf[3] == 1);
        assert(buf[4] == 0x67);
        assert(buf[5] == (uint8_t)profiles[i]);
    }

    /* Overflow rejection */
    uint8_t tiny[4];
    assert(cedar_h264_write_sps(tiny, sizeof(tiny), &pp, 100) == -1);
}

static void test_h264_pps(void)
{
    VAPictureParameterBufferH264 pp;
    VAIQMatrixBufferH264 iq;
    memset(&pp, 0, sizeof(pp));
    memset(&iq, 16, sizeof(iq));
    pp.seq_fields.bits.chroma_format_idc = 1;
    pp.pic_fields.bits.entropy_coding_mode_flag = 1;
    pp.pic_fields.bits.deblocking_filter_control_present_flag = 1;
    pp.pic_fields.bits.transform_8x8_mode_flag = 1;

    uint8_t buf[1024];
    int n_flat = cedar_h264_write_pps(buf, sizeof(buf), &pp, 0, &iq, 0, 0, 0);
    assert(n_flat > 6);
    assert(buf[0] == 0 && buf[1] == 0 && buf[2] == 0 && buf[3] == 1);
    assert(buf[4] == 0x68);

    iq.ScalingList4x4[0][0] = 20;
    int n_custom = cedar_h264_write_pps(buf, sizeof(buf), &pp, 3, &iq, 0, 2, 1);
    assert(n_custom > n_flat);
    assert(buf[4] == 0x68);

    /* Slice NAL header with first_mb=0 (ue=1), slice_type=0 (ue=1), pps_id=0 (ue=1) */
    uint8_t slice[4] = { 0x65, 0xE0, 0x00, 0x00 };
    assert(cedar_h264_peek_pps_id(slice, sizeof(slice)) == 0);
}

static void test_hevc_ps(void)
{
    VAPictureParameterBufferHEVC pp;
    memset(&pp, 0, sizeof(pp));
    pp.pic_width_in_luma_samples = 1280;
    pp.pic_height_in_luma_samples = 720;
    pp.pic_fields.bits.chroma_format_idc = 1;
    pp.sps_max_dec_pic_buffering_minus1 = 3;
    pp.log2_max_pic_order_cnt_lsb_minus4 = 4;

    uint8_t buf[4096];
    for (int main10 = 0; main10 <= 1; main10++) {
        pp.bit_depth_luma_minus8 = main10 ? 2 : 0;
        pp.bit_depth_chroma_minus8 = main10 ? 2 : 0;

        int vn = hevc_write_vps(buf, sizeof(buf), &pp, main10);
        assert(vn > 8);
        assert(buf[0] == 0 && buf[1] == 0 && buf[2] == 0 && buf[3] == 1);
        assert(buf[4] == 0x40 && buf[5] == 0x01); /* VPS NAL type 32 */

        int sn = hevc_write_sps(buf, sizeof(buf), &pp, main10);
        assert(sn > 10);
        assert(buf[0] == 0 && buf[1] == 0 && buf[2] == 0 && buf[3] == 1);
        assert(buf[4] == 0x42 && buf[5] == 0x01); /* SPS NAL type 33 */

        int pn = hevc_write_pps(buf, sizeof(buf), &pp, 0, NULL);
        assert(pn > 6);
        assert(buf[0] == 0 && buf[1] == 0 && buf[2] == 0 && buf[3] == 1);
        assert(buf[4] == 0x44 && buf[5] == 0x01); /* PPS NAL type 34 */
    }

    /* Non-IRAP HEVC slice segment NAL: first_slice_segment=1, dependent=0, type=1, pps_id=0 */
    uint8_t hevc_slice[4] = { 0x02, 0x01, 0xD0, 0x00 };
    assert(hevc_peek_pps_id(hevc_slice, sizeof(hevc_slice)) == 0);
}

int main(void)
{
    test_h264_sps();
    test_h264_pps();
    test_hevc_ps();
    printf("ALL PS TESTS PASSED\n");
    return 0;
}
