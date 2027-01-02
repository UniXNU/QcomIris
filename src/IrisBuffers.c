/* SPDX-License-Identifier: GPL-2.0-only */
/* The session view the pinned calculator reads, and the iris_utils.c / iris_buffer.c helpers it calls: iris_get_buffer_size is the
 * mainline function with its format size helpers (NV12, QC08C, decoder and encoder bitstream). */
#include "iris_instance.h"
#include "iris_vpu_buffer.h"
#include "QcomIrisBuffers.h"

#define PIXELS_4K 4096
#define Y_STRIDE_ALIGN 128
#define UV_STRIDE_ALIGN 128
#define Y_SCANLINE_ALIGN 32
#define UV_SCANLINE_ALIGN 16
#define UV_SCANLINE_ALIGN_QC08C 32
#define META_STRIDE_ALIGNED 64
#define Y_STRIDE_ALIGN_P010 256
#define UV_STRIDE_ALIGN_P010 256
#define Y_SCANLINE_ALIGN_QC10C 16
#define META_SCANLINE_ALIGNED 16

int iris_get_mbpf(struct iris_inst *inst)
{
    struct v4l2_format *inp_f = inst->fmt_src;
    u32 height = max(inp_f->fmt.pix_mp.height, inst->crop.height);
    u32 width = max(inp_f->fmt.pix_mp.width, inst->crop.width);
    return DIV_ROUND_UP(height, 16) * DIV_ROUND_UP(width, 16);
}

bool iris_split_mode_enabled(struct iris_inst *inst)
{
    u32 f = inst->fmt_dst->fmt.pix_mp.pixelformat;
    if (f == V4L2_PIX_FMT_NV12 || f == V4L2_PIX_FMT_P010)
        return true;
    if (inst->codec == V4L2_PIX_FMT_AV1 && inst->fw_caps[FILM_GRAIN].value)
        return true;
    return false;
}

void qcom_iris_ubwc_layout(uint32_t width, uint32_t height, bool ten_bit, struct qcom_iris_ubwc_layout *out)
{
    if (!out) return;
    __builtin_memset(out, 0, sizeof *out);
    if (!width || !height) return;
    const u32 uv_w = (width + 1u) >> 1;
    const u32 uv_h = (height + 1u) >> 1;
    if (ten_bit) {
        const u32 w192 = ((width + 191u) / 192u) * 192u;
        out->y_stride = ALIGN((w192 * 4u) / 3u, Y_STRIDE_ALIGN_P010);
        out->y_scanline = ALIGN(height, Y_SCANLINE_ALIGN_QC10C);
        out->y_meta_stride = ALIGN(DIV_ROUND_UP(width, 48u), META_STRIDE_ALIGNED);
        out->y_meta_scanline = ALIGN(DIV_ROUND_UP(height, 4u), META_SCANLINE_ALIGNED);
        out->uv_stride = out->y_stride;
        out->uv_scanline = ALIGN(uv_h, UV_SCANLINE_ALIGN);
        out->uv_meta_stride = ALIGN(DIV_ROUND_UP(uv_w, 24u), META_STRIDE_ALIGNED);
        out->uv_meta_scanline = ALIGN(DIV_ROUND_UP(uv_h, 4u), META_SCANLINE_ALIGNED);
    } else {
        out->y_stride = ALIGN(width, Y_STRIDE_ALIGN);
        out->y_scanline = ALIGN(height, Y_SCANLINE_ALIGN);
        out->y_meta_stride = ALIGN(DIV_ROUND_UP(width, META_STRIDE_ALIGNED >> 1), META_STRIDE_ALIGNED);
        out->y_meta_scanline = ALIGN(DIV_ROUND_UP(height, META_SCANLINE_ALIGNED >> 1), META_SCANLINE_ALIGNED);
        out->uv_stride = ALIGN(width, UV_STRIDE_ALIGN);
        out->uv_scanline = ALIGN(uv_h, UV_SCANLINE_ALIGN_QC08C);
        out->uv_meta_stride = ALIGN(DIV_ROUND_UP(uv_w, META_STRIDE_ALIGNED >> 2), META_STRIDE_ALIGNED);
        out->uv_meta_scanline = ALIGN(DIV_ROUND_UP(uv_h, META_SCANLINE_ALIGNED >> 1), META_SCANLINE_ALIGNED);
    }
    out->y_meta_size = ALIGN(out->y_meta_stride * out->y_meta_scanline, PIXELS_4K);
    out->y_plane_size = ALIGN(out->y_stride * out->y_scanline, PIXELS_4K);
    out->uv_meta_size = ALIGN(out->uv_meta_stride * out->uv_meta_scanline, PIXELS_4K);
    out->uv_plane_size = ALIGN(out->uv_stride * out->uv_scanline, PIXELS_4K);
    out->total_size = ALIGN(out->y_meta_size + out->y_plane_size + out->uv_meta_size + out->uv_plane_size, PIXELS_4K);
}

bool is_rotation_90_or_270(struct iris_inst *inst)
{
    return inst->fw_caps[ROTATION].value == 90 || inst->fw_caps[ROTATION].value == 270;
}

static u32 iris_yuv_buffer_size_nv12(struct iris_inst *inst)
{
    u32 y_plane, uv_plane, y_stride, uv_stride, y_scanlines, uv_scanlines;
    struct v4l2_format *f = inst->domain == DECODER ? inst->fmt_dst : inst->fmt_src;
    y_stride = ALIGN(f->fmt.pix_mp.width, Y_STRIDE_ALIGN);
    uv_stride = ALIGN(f->fmt.pix_mp.width, UV_STRIDE_ALIGN);
    y_scanlines = ALIGN(f->fmt.pix_mp.height, Y_SCANLINE_ALIGN);
    uv_scanlines = ALIGN((f->fmt.pix_mp.height + 1) >> 1, UV_SCANLINE_ALIGN);
    y_plane = y_stride * y_scanlines;
    uv_plane = uv_stride * uv_scanlines;
    return ALIGN(y_plane + uv_plane, PIXELS_4K);
}

static void iris_ubwc_dims(struct iris_inst *inst, u32 *w, u32 *h)
{
    if (inst->domain == DECODER) {
        if (inst->fmt_src && inst->fmt_src->fmt.pix_mp.width && inst->fmt_src->fmt.pix_mp.height) {
            *w = inst->fmt_src->fmt.pix_mp.width;
            *h = inst->fmt_src->fmt.pix_mp.height;
            return;
        }
        *w = inst->fmt_dst->fmt.pix_mp.width;
        *h = inst->fmt_dst->fmt.pix_mp.height;
        return;
    }
    if (inst->crop.width && inst->crop.height) {
        *w = inst->crop.width;
        *h = inst->crop.height;
        return;
    }
    *w = inst->fmt_src->fmt.pix_mp.width;
    *h = inst->fmt_src->fmt.pix_mp.height;
}

static u32 iris_yuv_buffer_size_qc08c(struct iris_inst *inst)
{
    u32 w = 0, h = 0;
    struct qcom_iris_ubwc_layout l;
    iris_ubwc_dims(inst, &w, &h);
    qcom_iris_ubwc_layout(w, h, false, &l);
    return l.total_size;
}

/* P010: two bytes a sample, both strides the width x 2 aligned to 256, the luma rows aligned to 32 and the chroma rows to 16. */
static u32 iris_yuv_buffer_size_p010(struct iris_inst *inst)
{
    struct v4l2_format *f = inst->domain == DECODER ? inst->fmt_dst : inst->fmt_src;
    u32 y_stride = ALIGN(f->fmt.pix_mp.width * 2, Y_STRIDE_ALIGN_P010);
    u32 uv_stride = ALIGN(f->fmt.pix_mp.width * 2, UV_STRIDE_ALIGN_P010);
    u32 y_scanlines = ALIGN(f->fmt.pix_mp.height, Y_SCANLINE_ALIGN);
    u32 uv_scanlines = ALIGN((f->fmt.pix_mp.height + 1) >> 1, UV_SCANLINE_ALIGN);
    return ALIGN(y_stride * y_scanlines + uv_stride * uv_scanlines, PIXELS_4K);
}

/* QC10C, the compressed format of P010: the reference pictures of a 10-bit stream (or Combined Mode capture). */
static u32 iris_yuv_buffer_size_qc10c(struct iris_inst *inst)
{
    u32 w = 0, h = 0;
    struct qcom_iris_ubwc_layout l;
    iris_ubwc_dims(inst, &w, &h);
    qcom_iris_ubwc_layout(w, h, true, &l);
    return l.total_size;
}

static u32 iris_dec_bitstream_buffer_size(struct iris_inst *inst)
{
    struct platform_inst_caps *caps = inst->core->iris_platform_data->inst_caps;
    u32 base_res_mbs = NUM_MBS_4K;
    u32 frame_size, num_mbs;
    u32 div_factor = 2;
    num_mbs = iris_get_mbpf(inst);
    if (num_mbs > NUM_MBS_4K) {
        div_factor = 4;
        base_res_mbs = caps->max_mbpf;
    } else if (inst->codec == V4L2_PIX_FMT_VP9 || inst->codec == V4L2_PIX_FMT_AV1) {
        div_factor = 1;
    }
    frame_size = base_res_mbs * (16 * 16) * 3 / 2 / div_factor;
    return ALIGN(frame_size, PIXELS_4K);
}

static u32 iris_enc_bitstream_buffer_size(struct iris_inst *inst)
{
    u32 aligned_width, aligned_height, bitstream_size, yuv_size;
    int bitrate_mode = (int)inst->fw_caps[BITRATE_MODE].value, frame_rc = (int)inst->fw_caps[FRAME_RC_ENABLE].value;
    struct v4l2_format *f = inst->fmt_dst;
    aligned_width = ALIGN(f->fmt.pix_mp.width, 32);
    aligned_height = ALIGN(f->fmt.pix_mp.height, 32);
    bitstream_size = aligned_width * aligned_height * 3;
    yuv_size = (aligned_width * aligned_height * 3) >> 1;
    if (aligned_width * aligned_height > (4096 * 2176))
        bitstream_size = (bitstream_size >> 3);
    else if (aligned_width * aligned_height > (1280 * 720))
        bitstream_size = (bitstream_size >> 2);
    if ((!frame_rc || bitrate_mode == V4L2_MPEG_VIDEO_BITRATE_MODE_CQ) && bitstream_size < yuv_size)
        bitstream_size = (bitstream_size << 1);
    return ALIGN(bitstream_size, 4096);
}

int iris_get_buffer_size(struct iris_inst *inst, enum iris_buffer_type buffer_type)
{
    if (inst->domain == DECODER) {
        const u32 f = inst->fmt_dst->fmt.pix_mp.pixelformat;
        switch (buffer_type) {
        case BUF_INPUT: return (int)iris_dec_bitstream_buffer_size(inst);
        case BUF_OUTPUT:
            if (f == V4L2_PIX_FMT_QC10C) return (int)iris_yuv_buffer_size_qc10c(inst);
            if (f == V4L2_PIX_FMT_QC08C) return (int)iris_yuv_buffer_size_qc08c(inst);
            if (f == V4L2_PIX_FMT_P010) return (int)iris_yuv_buffer_size_p010(inst);
            return (int)iris_yuv_buffer_size_nv12(inst);
        case BUF_DPB:   /* a 10-bit stream's reference pictures are QC10C, an 8-bit one's QC08C */
            if (!iris_split_mode_enabled(inst)) return 0;
            return (int)((f == V4L2_PIX_FMT_P010 || f == V4L2_PIX_FMT_QC10C) ? iris_yuv_buffer_size_qc10c(inst)
                                                                             : iris_yuv_buffer_size_qc08c(inst));
        default: return 0;
        }
    }
    const u32 f = inst->fmt_src->fmt.pix_mp.pixelformat;
    switch (buffer_type) {
    case BUF_INPUT:
        if (f == V4L2_PIX_FMT_QC10C) return (int)iris_yuv_buffer_size_qc10c(inst);
        if (f == V4L2_PIX_FMT_QC08C) return (int)iris_yuv_buffer_size_qc08c(inst);
        if (f == V4L2_PIX_FMT_P010) return (int)iris_yuv_buffer_size_p010(inst);
        return (int)iris_yuv_buffer_size_nv12(inst);
    case BUF_OUTPUT: return (int)iris_enc_bitstream_buffer_size(inst);
    default: return 0;
    }
}

struct view {
    struct iris_inst inst;
    struct iris_core core;
    struct iris_platform_data platform;
    struct platform_inst_caps caps;
    struct v4l2_format src, dst;
};
static void view(struct view *v, const struct qcom_iris_buffer_query *q)
{
    static const u32 codecs[] = {V4L2_PIX_FMT_H264, V4L2_PIX_FMT_HEVC, V4L2_PIX_FMT_VP9, V4L2_PIX_FMT_AV1};
    __builtin_memset(v, 0, sizeof *v);
    v->caps.max_mbpf = q->max_mbpf;
    v->caps.max_frame_width = 8192;   /* platform_inst_cap_sm8550 */
    v->caps.max_frame_height = 8192;
    v->platform.num_vpp_pipe = q->num_vpp_pipe;
    v->platform.inst_caps = &v->caps;
    v->core.iris_platform_data = &v->platform;
    v->inst.core = &v->core;
    v->inst.domain = q->encoder ? ENCODER : DECODER;
    v->inst.codec = (unsigned)q->codec < ARRAY_SIZE(codecs) ? codecs[q->codec] : V4L2_PIX_FMT_H264;
    v->src.fmt.pix_mp.width = q->src_width;
    v->src.fmt.pix_mp.height = q->src_height;
    v->dst.fmt.pix_mp.width = q->dst_width;
    v->dst.fmt.pix_mp.height = q->dst_height;
    if (q->encoder) {
        v->src.fmt.pix_mp.pixelformat = q->ubwc ? (q->ten_bit ? V4L2_PIX_FMT_QC10C : V4L2_PIX_FMT_QC08C)
                                                : (q->ten_bit ? V4L2_PIX_FMT_P010 : V4L2_PIX_FMT_NV12);
        v->dst.fmt.pix_mp.pixelformat = v->inst.codec;
    } else {
        v->src.fmt.pix_mp.pixelformat = v->inst.codec;
        v->dst.fmt.pix_mp.pixelformat = q->ubwc ? (q->ten_bit ? V4L2_PIX_FMT_QC10C : V4L2_PIX_FMT_QC08C)
                                                : (q->ten_bit ? V4L2_PIX_FMT_P010 : V4L2_PIX_FMT_NV12);
    }
    v->inst.fmt_src = &v->src;
    v->inst.fmt_dst = &v->dst;
    v->inst.crop.width = q->crop_width;
    v->inst.crop.height = q->crop_height;
    v->inst.fw_min_count = q->fw_min_count;
    v->inst.buffers[BUF_OUTPUT].min_count = q->output_min_count;
    v->inst.fw_caps[STAGE].value = q->stage;
    v->inst.fw_caps[B_FRAME].value = q->b_frames;
    v->inst.fw_caps[LTR_COUNT].value = q->ltr_count;
    v->inst.fw_caps[BITRATE_MODE].value = q->bitrate_mode;
    v->inst.fw_caps[FRAME_RC_ENABLE].value = q->frame_rc;
    v->inst.fw_caps[ROTATION].value = q->rotation;
    v->inst.fw_caps[DRAP].value = q->drap;
    v->inst.fw_caps[FILM_GRAIN].value = q->film_grain ? 1 : 0;
    v->inst.hfi_rc_type = q->rc_type;
    v->inst.hfi_layer_type = q->layer_type;
    v->inst.hfi_layer_count = q->layer_count;
}

uint32_t qcom_iris_buffer_size(const struct qcom_iris_buffer_query *q, enum qcom_iris_buffer type)
{
    struct view v;
    if (!q || type < QcomIrisBufInput || type >= QcomIrisBufTypeMax) return 0;
    view(&v, q);
    if (!q->ubwc && (q->linear_stride || q->linear_scanline) &&
        ((!q->encoder && type == QcomIrisBufOutput) || (q->encoder && type == QcomIrisBufInput))) {
        const u32 w = q->encoder ? q->src_width : q->dst_width;
        const u32 h = q->encoder ? q->src_height : q->dst_height;
        u32 y_stride = q->ten_bit ? ALIGN(w * 2u, Y_STRIDE_ALIGN_P010) : ALIGN(w, Y_STRIDE_ALIGN);
        u32 y_scan = ALIGN(h, Y_SCANLINE_ALIGN);
        if (q->linear_stride > y_stride) y_stride = q->linear_stride;
        if (q->linear_scanline > y_scan) y_scan = q->linear_scanline;
        const u32 uv_scan = ALIGN((y_scan + 1u) >> 1, UV_SCANLINE_ALIGN);
        return ALIGN(y_stride * y_scan + y_stride * uv_scan, PIXELS_4K);
    }
    if (type == QcomIrisBufInput || type == QcomIrisBufOutput) return (uint32_t)iris_get_buffer_size(&v.inst, (enum iris_buffer_type)type);
    if (type == QcomIrisBufDpb && !q->encoder && !iris_split_mode_enabled(&v.inst)) return 0;
    uint32_t size = q->vpu_gen == 33 ? iris_vpu33_buf_size(&v.inst, (enum iris_buffer_type)type)
                                     : iris_vpu_buf_size(&v.inst, (enum iris_buffer_type)type);
    /* The HEVC decoder's persist buffer of the firmware the device ships (vpu30_4v) also holds 768 bytes of three-dimension
     * user data for each of its 32 pictures, which the pinned formula leaves out: with the smaller buffer that firmware answers
     * the start command with HFI_ERROR_INSUFFICIENT_RESOURCES (run118). Every other decoder size of the pinned formulas is at
     * least what that firmware's own driver gives it. */
    if (!q->encoder && q->codec == QcomIrisCodecHevc && type == QcomIrisBufPersist) size = ALIGN(size + NUM_HW_PIC_BUF * 768, DMA_ALIGNMENT);
    if (q->encoder && q->ten_bit && q->codec == QcomIrisCodecHevc) {
        const u32 lcu = 32u;
        const u32 w = ALIGN(q->dst_width, lcu);
        const u32 h = ALIGN(q->dst_height, lcu);
        const u32 pipes = q->num_vpp_pipe ? q->num_vpp_pipe : 4u;
        if (type == QcomIrisBufLine) {
            /* Exact 10-bit delta over iris_vpu*_enc_line_size(is_ten_bit=false). */
            const u32 lb8 = ALIGN(8u * w + 1024u, 256u) + ALIGN((8u * w + 1024u) >> 1, 256u) * 2u;
            const u32 lb10 = ALIGN(10u * w + 1024u, 256u) + ALIGN((10u * w + 1024u) >> 1, 256u) * 2u;
            const u32 palign = 256u << (pipes - 1u);
            const u32 lpix8 = ALIGN(2u * h + 256u, palign);
            const u32 lpix10 = ALIGN(4u * h + 256u, palign);
            const u32 lmy8 = ALIGN(256u + 64u * (h / 64u), 256u) * pipes;
            const u32 lmy10 = ALIGN(256u + 64u * (h / 32u), 256u) * pipes;
            const u32 lmuv8 = ALIGN(256u + 64u * (h / 32u), 256u) * pipes;
            const u32 lmuv10 = ALIGN(256u + 64u * (h / 16u), 256u) * pipes;
            const u32 rpix8 = ALIGN(2u * w, 256u);
            const u32 rpix10 = ALIGN(3u * w, 256u);
            size += (lb10 - lb8) + (lpix10 - lpix8) + (lmy10 - lmy8) + (lmuv10 - lmuv8) + (rpix10 - rpix8);
        } else if (type == QcomIrisBufScratch2) {
            /* Exact hfi_buffer_scratch2_enc(..., ten_bit=true) formula. */
            const u32 num_ref = q->b_frames + 1u + (q->layer_count > 1u ? q->layer_count - 1u : 0u);
            const u32 ref_h = ALIGN(h, 32u);
            const u32 ref_w192 = ((w + 191u) / 192u) * 192u;
            const u32 ref_stride = ALIGN(4u * (ref_w192 / 3u), 128u);
            const u32 luma_sz = ALIGN(ref_h * ref_stride, 4096u);
            const u32 chroma_h = ALIGN((h + 1u) >> 1, 32u);
            const u32 chroma_sz = ALIGN(ref_stride * chroma_h, 4096u);
            const u32 meta_stride = ALIGN(DIV_ROUND_UP(w, 48u), 64u);
            const u32 meta_h = ALIGN(DIV_ROUND_UP(h, 4u), 16u);
            const u32 meta_sz = ALIGN(meta_stride * meta_h, 4096u);
            const u32 ten_sz = ((luma_sz + chroma_sz + meta_sz * 2u) * (num_ref + 3u)) + 4096u;
            if (ten_sz > size) size = ten_sz;
        }
    }
    return size;
}

uint32_t qcom_iris_buffer_count(const struct qcom_iris_buffer_query *q, enum qcom_iris_buffer type)
{
    struct view v;
    if (!q || type < QcomIrisBufInput || type >= QcomIrisBufTypeMax) return 0;
    view(&v, q);
    if (type == QcomIrisBufDpb && !q->encoder && !iris_split_mode_enabled(&v.inst)) return 0;
    return (uint32_t)iris_vpu_buf_count(&v.inst, (enum iris_buffer_type)type);
}
