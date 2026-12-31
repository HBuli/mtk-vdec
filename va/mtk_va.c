/* mtk_va.c —— 把 MT6991 的 V4L2 stateful H.264 解码器（/dev/video3）包成 libva 驱动。
 *
 * 加载：LIBVA_DRIVER_NAME=mtk_va  LIBVA_DRIVERS_PATH=<这个目录>
 *       驱动文件名需为 mtk_va_drv_video.so
 * 调试：MTKVA_LOG=/path/to/file（或 stderr）
 * 环境：MTKVA_DEV=/dev/video3（默认），MTKVA_NO_REORDER=1 可选
 *
 * 设计要点：
 *   - 每 VAContext 一个 V4L2 fd；vaEndPicture 时把 SPS/PPS(由 VA 参数合成)+各 slice NALU
 *     拼成 Annex-B 的一帧喂进 OUTPUT 队列（timestamp 里带 picture 序号）。
 *   - capture 出来按 timestamp 找回对应 VASurfaceID，M21S -> NV12 拷进 surface 的
 *     dma-buf（/dev/dma_heap/system，linear NV12）。
 *   - VAImage 走 memcpy；vaDeriveImage 借用 surface 内存。
 *   - vaExportSurfaceHandle 导出 DRM_PRIME_2（NV12, linear）。
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <linux/videodev2.h>
#include <linux/dma-heap.h>
#include <va/va.h>
#include <va/va_backend.h>
#include <va/va_drmcommon.h>

#ifndef V4L2_PIX_FMT_MT21S
#define V4L2_PIX_FMT_MT21S v4l2_fourcc('M', '2', '1', 'S')
#endif

#define DEV_PATH "/dev/video3"
#define CID_COMPRESSED_MODE 0x00992013u
#define CID_NO_REORDER      0x0099203Du
#define NUM_OUT 16
#define NUM_CAP 20
#define OUT_SIZEIMAGE (2u << 20)
#define MAX_SURF 512
#define MAX_BUF  2048
#define MAX_CTX  8
#define MAX_CFG  16
#define MAX_IMG  128
#define MAX_SLICE 512
#define MAX_PEND 64
#define ALIGN_UP(x,a) (((x) + ((a)-1)) & ~((a)-1))
#define MIN(a,b) ((a)<(b)?(a):(b))

#if !defined(VA_FOURCC_MT21S)
#define VA_FOURCC_MT21S 0x3132544Du
#endif

/* ------------------------------------------------------------------ 日志 */
static FILE *g_log;
static int   g_log_on;
static void log_init(void)
{
    const char *p = getenv("MTKVA_LOG");
    if (!p || !*p) return;
    if (!strcmp(p, "stderr") || !strcmp(p, "1")) g_log = stderr;
    else g_log = fopen(p, "a");
    if (g_log) { setbuf(g_log, NULL); g_log_on = 1; }
}
static void L(const char *fmt, ...)
{
    if (!g_log_on) return;
    va_list ap; va_start(ap, fmt); vfprintf(g_log, fmt, ap); va_end(ap);
    fflush(g_log);
}

/* ------------------------------------------------------------- 数据结构 */
struct mtk_context;

struct mtk_surface {
    int used;
    unsigned w, h, pitch, uv_off, size;
    int fd;                 /* dma-buf fd，-1 表示只有 malloc 后备 */
    uint8_t *data;
    int pending;
    int failed;
    struct mtk_context *producer;
    uint64_t seq;
};

struct mtk_buffer {
    int used;
    VABufferType type;
    unsigned size, num_elements;
    uint8_t *data;
    int owned;
};

struct mtk_image {
    int used;
    VAImage img;
    int derived;
    int surf;
    int buf_idx;
};

struct mtk_config {
    int used;
    VAProfile profile;
    VAEntrypoint entry;
};

struct mtk_pending { uint64_t seq; VASurfaceID sid; };

struct mtk_context {
    int used;
    VAConfigID config;
    VAProfile profile;
    unsigned width, height;
    int fd;
    int v4l2_ready;
    int src_ready;
    int eos;
    unsigned cw, ch, pw, ph;
    unsigned pixfmt;
    int cap_n; int cap_q[NUM_CAP]; void *cap[NUM_CAP]; size_t cap_len[NUM_CAP];
    int out_n; int out_q[NUM_OUT]; void *out[NUM_OUT]; size_t out_len[NUM_OUT];
    uint64_t next_seq;
    int in_picture;
    VASurfaceID target;
    int have_pp, have_iq, have_sp;
    VAPictureParameterBufferH264 pp;
    VAIQMatrixBufferH264 iq;
    VASliceParameterBufferH264 *sp; unsigned nsp, cap_sp;
    uint8_t *sdata; size_t sdlen, sdcap;
    uint8_t last_sps[256]; size_t last_sps_len;
    uint8_t last_pps[256]; size_t last_pps_len;
    /* HEVC */
    VAPictureParameterBufferHEVC hpp;
    int have_hpp;
    VASliceParameterBufferHEVC *hsp; unsigned nhsp, cap_hsp;
    uint8_t last_vps[512]; size_t last_vps_len;
    uint8_t last_hsps[512]; size_t last_hsps_len;
    uint8_t last_hpps[512]; size_t last_hpps_len;
    int logged_sps;
    uint64_t pics_in, pics_out;
    int pad_enabled;
    uint8_t *last_au; size_t last_au_len, last_au_cap;  /* 最近一帧 AU，用于补帧推挤 */
    uint64_t extra_seq; int extras_pending;            /* 补帧计数（假 seq 高位） */
    int drained;            /* EOS 排空后 DQBUF 返回 EPIPE，不再轮询 */
    int flushed;            /* 已发过 DEC_CMD_STOP，恢复前要先 START */
    int need_csd;           /* flush 之后下一个 AU 要重发 SPS/PPS */
    struct mtk_pending pend[MAX_PEND]; int npend;
};

struct mtk_driver {
    VADriverContextP vactx;
    struct mtk_surface surf[MAX_SURF];
    struct mtk_buffer buf[MAX_BUF];
    struct mtk_context ctx[MAX_CTX];
    struct mtk_config cfg[MAX_CFG];
    struct mtk_image img[MAX_IMG];
};

/* ------------------------------------------------------ 小工具：位写入 */
struct bw { uint8_t *p; size_t cap, bit; int ovf; };
static void bw_init(struct bw *b, uint8_t *p, size_t cap)
{ memset(p, 0, cap); b->p = p; b->cap = cap; b->bit = 0; b->ovf = 0; }
static void bw_bit(struct bw *b, unsigned v)
{
    size_t by = b->bit >> 3;
    if (by >= b->cap) { b->ovf = 1; b->bit++; return; }
    if (v & 1) b->p[by] |= (uint8_t)(1u << (7 - (b->bit & 7)));
    b->bit++;
}
static void bw_bits(struct bw *b, unsigned v, int n)
{ for (int i = n - 1; i >= 0; i--) bw_bit(b, (v >> i) & 1); }
static void bw_ue(struct bw *b, unsigned v)
{
    unsigned x = v + 1; int n = 0;
    while (x >> (n + 1)) n++;
    bw_bits(b, 0, n);
    bw_bits(b, x, n + 1);
}
static void bw_se(struct bw *b, int v)
{ unsigned a = (v <= 0) ? (unsigned)(-2 * v) : (unsigned)(2 * v - 1); bw_ue(b, a); }
static void bw_trailing(struct bw *b)
{ bw_bit(b, 1); while (b->bit & 7) bw_bit(b, 0); }
static size_t bw_bytes(struct bw *b) { return (b->bit + 7) >> 3; }

static size_t rbsp_escape(const uint8_t *in, size_t n, uint8_t *out, size_t cap)
{
    size_t o = 0; int zeros = 0;
    for (size_t i = 0; i < n; i++) {
        uint8_t v = in[i];
        if (zeros == 2 && v <= 3) {
            if (o >= cap) return 0;
            out[o++] = 3; zeros = 0;
        }
        if (o >= cap) return 0;
        out[o++] = v;
        zeros = (v == 0) ? zeros + 1 : 0;
    }
    return o;
}

static size_t emit_nalu(int nri, int type, const uint8_t *rbsp, size_t n,
                        uint8_t *out, size_t cap)
{
    if (cap < 5) return 0;
    out[0] = 0; out[1] = 0; out[2] = 0; out[3] = 1;
    out[4] = (uint8_t)(((nri & 3) << 5) | (type & 0x1f));
    size_t m = rbsp_escape(rbsp, n, out + 5, cap - 5);
    if (m == 0 && n > 0) return 0;
    return 5 + m;
}

/* ------------------------------------------------- H.264 SPS/PPS 合成 */
static unsigned derive_profile_idc(VAProfile profile,
                                   const VAPictureParameterBufferH264 *pp)
{
    unsigned chroma = pp->seq_fields.bits.chroma_format_idc;
    if (chroma != 1 || pp->bit_depth_luma_minus8 || pp->bit_depth_chroma_minus8)
        return 100;
    if (pp->pic_fields.bits.transform_8x8_mode_flag)
        return 100;
    switch (profile) {
    case VAProfileH264ConstrainedBaseline: return 66;
    case VAProfileH264Main: return 77;
    case VAProfileH264High:
    default: return 100;
    }
}

static unsigned derive_level_idc(unsigned mw, unsigned mh)
{
    unsigned fs = mw * mh;
    static const struct { unsigned max_fs, idc; } t[] = {
        { 99, 10 }, { 396, 11 }, { 396, 12 }, { 396, 20 }, { 792, 21 },
        { 1620, 22 }, { 1620, 30 }, { 3600, 31 }, { 5120, 32 }, { 8192, 40 },
        { 8192, 41 }, { 8704, 42 }, { 22080, 50 }, { 36864, 51 },
        { 36864, 52 }, { 139264, 60 },
    };
    for (size_t i = 0; i < sizeof(t) / sizeof(t[0]); i++)
        if (fs <= t[i].max_fs) return t[i].idc;
    return 62;
}

static size_t build_sps_rbsp(const VAPictureParameterBufferH264 *pp,
                             VAProfile profile, unsigned dw, unsigned dh,
                             uint8_t *out, size_t cap)
{
    struct bw bw; bw_init(&bw, out, cap);
    unsigned mw = (unsigned)pp->picture_width_in_mbs_minus1 + 1;
    unsigned mh = (unsigned)pp->picture_height_in_mbs_minus1 + 1;
    unsigned pidc = derive_profile_idc(profile, pp);
    unsigned fmo = pp->seq_fields.bits.frame_mbs_only_flag;

    bw_bits(&bw, pidc, 8);
    unsigned cons = (pidc == 66 && profile == VAProfileH264ConstrainedBaseline) ? 0xC0 : 0;
    bw_bits(&bw, cons, 8);
    bw_bits(&bw, derive_level_idc(mw, mh), 8);
    bw_ue(&bw, 0);

    if (pidc == 100 || pidc == 110 || pidc == 122 || pidc == 244 ||
        pidc == 44 || pidc == 83 || pidc == 86 || pidc == 118 || pidc == 128) {
        bw_ue(&bw, pp->seq_fields.bits.chroma_format_idc);
        if (pp->seq_fields.bits.chroma_format_idc == 3)
            bw_bit(&bw, pp->seq_fields.bits.residual_colour_transform_flag);
        bw_ue(&bw, pp->bit_depth_luma_minus8);
        bw_ue(&bw, pp->bit_depth_chroma_minus8);
        bw_bit(&bw, 0); /* qpprime_y_zero_transform_bypass_flag */
        bw_bit(&bw, 0); /* seq_scaling_matrix_present_flag */
    }

    bw_ue(&bw, pp->seq_fields.bits.log2_max_frame_num_minus4);
    bw_ue(&bw, pp->seq_fields.bits.pic_order_cnt_type);
    if (pp->seq_fields.bits.pic_order_cnt_type == 0) {
        bw_ue(&bw, pp->seq_fields.bits.log2_max_pic_order_cnt_lsb_minus4);
    } else if (pp->seq_fields.bits.pic_order_cnt_type == 1) {
        bw_bit(&bw, pp->seq_fields.bits.delta_pic_order_always_zero_flag);
        bw_se(&bw, 0); bw_se(&bw, 0); bw_ue(&bw, 0);
    }
    bw_ue(&bw, pp->num_ref_frames);
    bw_bit(&bw, pp->seq_fields.bits.gaps_in_frame_num_value_allowed_flag);
    bw_ue(&bw, (unsigned)pp->picture_width_in_mbs_minus1);
    bw_ue(&bw, mh / (fmo ? 1u : 2u) - 1);
    bw_bit(&bw, fmo);
    if (!fmo) bw_bit(&bw, pp->seq_fields.bits.mb_adaptive_frame_field_flag);
    bw_bit(&bw, pp->seq_fields.bits.direct_8x8_inference_flag);

    unsigned cw = mw * 16, chh = mh * 16 * (fmo ? 1 : 2);
    unsigned crop_r = 0, crop_b = 0;
    unsigned chroma = pp->seq_fields.bits.chroma_format_idc;
    unsigned subw = (chroma == 3) ? 1 : 2;
    unsigned subh = (chroma == 1) ? 2 : 1;
    unsigned ux = subw, uy = subh * (fmo ? 1 : 2);
    if (dw > 0 && dw < cw) crop_r = (cw - dw) / ux;
    if (dh > 0 && dh < chh) crop_b = (chh - dh) / uy;
    if (crop_r || crop_b) {
        bw_bit(&bw, 1);
        bw_ue(&bw, 0); bw_ue(&bw, crop_r); bw_ue(&bw, 0); bw_ue(&bw, crop_b);
    } else {
        bw_bit(&bw, 0);
    }

    /* VUI：只写 bitstream_restriction，给解码器一个真实的 reorder 上界 */
    bw_bit(&bw, 1);
    bw_bit(&bw, 0); bw_bit(&bw, 0); bw_bit(&bw, 0); bw_bit(&bw, 0);
    bw_bit(&bw, 0); bw_bit(&bw, 0); bw_bit(&bw, 0); bw_bit(&bw, 0);
    bw_bit(&bw, 1);
    bw_bit(&bw, 1);
    bw_ue(&bw, 0); bw_ue(&bw, 0); bw_ue(&bw, 15); bw_ue(&bw, 15);
    {
        const char *ro = getenv("MTKVA_REORDER");
        /* 关键：写 0。V4L2 解码器据此按解码序出帧（= VA-API 期望的语义），
           不把帧攥在重排 DPB 里等更多输入；显示顺序由 ffmpeg/Chromium 自己重排。 */
        int rr = ro && *ro ? atoi(ro) : 0;
        if (rr < 0) rr = 0;
        if (rr > 16) rr = 16;
        bw_ue(&bw, (unsigned)rr);
    }
    bw_ue(&bw, pp->num_ref_frames);
    bw_trailing(&bw);
    return bw.ovf ? 0 : bw_bytes(&bw);
}

static size_t build_pps_rbsp(const VAPictureParameterBufferH264 *pp,
                             int have_iq, unsigned def_l0, unsigned def_l1,
                             uint8_t *out, size_t cap)
{
    struct bw bw; bw_init(&bw, out, cap);
    bw_ue(&bw, 0);
    bw_ue(&bw, 0);
    bw_bit(&bw, pp->pic_fields.bits.entropy_coding_mode_flag);
    bw_bit(&bw, pp->pic_fields.bits.pic_order_present_flag);
    bw_ue(&bw, 0);
    if (def_l0 > 31) def_l0 = 31;
    if (def_l1 > 31) def_l1 = 31;
    bw_ue(&bw, def_l0);
    bw_ue(&bw, def_l1);
    bw_bit(&bw, pp->pic_fields.bits.weighted_pred_flag);
    bw_bits(&bw, pp->pic_fields.bits.weighted_bipred_idc, 2);
    bw_se(&bw, pp->pic_init_qp_minus26);
    bw_se(&bw, pp->pic_init_qs_minus26);
    bw_se(&bw, pp->chroma_qp_index_offset);
    bw_bit(&bw, pp->pic_fields.bits.deblocking_filter_control_present_flag);
    bw_bit(&bw, pp->pic_fields.bits.constrained_intra_pred_flag);
    bw_bit(&bw, pp->pic_fields.bits.redundant_pic_cnt_present_flag);

    int tail = pp->pic_fields.bits.transform_8x8_mode_flag || have_iq ||
               pp->second_chroma_qp_index_offset != pp->chroma_qp_index_offset;
    if (tail) {
        bw_bit(&bw, pp->pic_fields.bits.transform_8x8_mode_flag);
        bw_bit(&bw, 0);
        bw_se(&bw, pp->second_chroma_qp_index_offset);
    }
    bw_trailing(&bw);
    return bw.ovf ? 0 : bw_bytes(&bw);
}

/* ------------------------------------------- HEVC：由 VA 参数合成 VPS/SPS/PPS
 * VA-API 只给已解析的结构体，不给原始参数集字节；V4L2 解码器要 Annex B 码流，
 * 所以按 H.265 语法把 VPS/SPS/PPS 重新写出来（字段推导见各注释）。
 * 唯一的硬性拒绝条件：num_short_term_ref_pic_sets > 0（VA 只给个数不给内容）。 */
static unsigned hevc_profile_idc(VAProfile profile)
{
    return profile == VAProfileHEVCMain10 ? 2u : 1u;
}
static unsigned hevc_level_idc(unsigned w, unsigned h)
{
    unsigned luma = w * h;
    if (luma <=   36864) return 30;
    if (luma <=  122880) return 60;
    if (luma <=  245760) return 63;
    if (luma <=  552960) return 90;
    if (luma <=  983040) return 93;
    if (luma <= 2228224) return 120;
    if (luma <= 8912896) return 150;
    return 180;
}
static void hevc_put_ptl(struct bw *b, VAProfile profile, unsigned w, unsigned h)
{
    unsigned pidc = hevc_profile_idc(profile);
    bw_bits(b, 0, 2); bw_bit(b, 0); bw_bits(b, pidc, 5);
    for (int i = 0; i < 32; i++) bw_bit(b, i == (int)pidc);
    bw_bit(b, 1); bw_bit(b, 0); bw_bit(b, 0); bw_bit(b, 1);
    bw_bits(b, 0, 22); bw_bits(b, 0, 21); bw_bit(b, 0);
    bw_bits(b, hevc_level_idc(w, h), 8);
}
static size_t build_hevc_vps_rbsp(const VAPictureParameterBufferHEVC *pp,
                                  VAProfile profile, uint8_t *out, size_t cap)
{
    struct bw bw; bw_init(&bw, out, cap);
    bw_bits(&bw, 0, 4); bw_bits(&bw, 3, 2); bw_bits(&bw, 0, 6); bw_bits(&bw, 0, 3);
    bw_bit(&bw, 1); bw_bits(&bw, 0xFFFF, 16);
    hevc_put_ptl(&bw, profile, pp->pic_width_in_luma_samples, pp->pic_height_in_luma_samples);
    bw_bit(&bw, 0);
    bw_ue(&bw, pp->sps_max_dec_pic_buffering_minus1);
    bw_ue(&bw, pp->pic_fields.bits.NoPicReorderingFlag ? 0u
                       : (unsigned)pp->sps_max_dec_pic_buffering_minus1);
    bw_ue(&bw, 0);
    bw_bits(&bw, 0, 6); bw_ue(&bw, 0);
    bw_bit(&bw, 0); bw_bit(&bw, 0);
    bw_trailing(&bw);
    return bw.ovf ? 0 : bw_bytes(&bw);
}
static size_t build_hevc_sps_rbsp(const VAPictureParameterBufferHEVC *pp,
                                  VAProfile profile, uint8_t *out, size_t cap)
{
    struct bw bw; bw_init(&bw, out, cap);
    bw_bits(&bw, 0, 4); bw_bits(&bw, 0, 3); bw_bit(&bw, 1);
    hevc_put_ptl(&bw, profile, pp->pic_width_in_luma_samples, pp->pic_height_in_luma_samples);
    bw_ue(&bw, 0);
    bw_ue(&bw, pp->pic_fields.bits.chroma_format_idc);
    if (pp->pic_fields.bits.chroma_format_idc == 3)
        bw_bit(&bw, pp->pic_fields.bits.separate_colour_plane_flag);
    bw_ue(&bw, pp->pic_width_in_luma_samples);
    bw_ue(&bw, pp->pic_height_in_luma_samples);
    bw_bit(&bw, 0); /* conformance_window_flag：VA 不给裁剪窗口 */
    bw_ue(&bw, pp->bit_depth_luma_minus8);
    bw_ue(&bw, pp->bit_depth_chroma_minus8);
    bw_ue(&bw, pp->log2_max_pic_order_cnt_lsb_minus4);
    bw_bit(&bw, 0);
    bw_ue(&bw, pp->sps_max_dec_pic_buffering_minus1);
    bw_ue(&bw, pp->pic_fields.bits.NoPicReorderingFlag ? 0u
                       : (unsigned)pp->sps_max_dec_pic_buffering_minus1);
    bw_ue(&bw, 0);
    bw_ue(&bw, pp->log2_min_luma_coding_block_size_minus3);
    bw_ue(&bw, pp->log2_diff_max_min_luma_coding_block_size);
    bw_ue(&bw, pp->log2_min_transform_block_size_minus2);
    bw_ue(&bw, pp->log2_diff_max_min_transform_block_size);
    bw_ue(&bw, pp->max_transform_hierarchy_depth_inter);
    bw_ue(&bw, pp->max_transform_hierarchy_depth_intra);
    bw_bit(&bw, pp->pic_fields.bits.scaling_list_enabled_flag);
    if (pp->pic_fields.bits.scaling_list_enabled_flag) bw_bit(&bw, 0);
    bw_bit(&bw, pp->pic_fields.bits.amp_enabled_flag);
    bw_bit(&bw, pp->slice_parsing_fields.bits.sample_adaptive_offset_enabled_flag);
    bw_bit(&bw, pp->pic_fields.bits.pcm_enabled_flag);
    if (pp->pic_fields.bits.pcm_enabled_flag) {
        bw_bits(&bw, pp->pcm_sample_bit_depth_luma_minus1, 4);
        bw_bits(&bw, pp->pcm_sample_bit_depth_chroma_minus1, 4);
        bw_ue(&bw, pp->log2_min_pcm_luma_coding_block_size_minus3);
        bw_ue(&bw, pp->log2_diff_max_min_pcm_luma_coding_block_size);
        bw_bit(&bw, pp->pic_fields.bits.pcm_loop_filter_disabled_flag);
    }
    bw_ue(&bw, pp->num_short_term_ref_pic_sets);
    bw_bit(&bw, pp->slice_parsing_fields.bits.long_term_ref_pics_present_flag);
    if (pp->slice_parsing_fields.bits.long_term_ref_pics_present_flag)
        bw_ue(&bw, pp->num_long_term_ref_pic_sps);
    bw_bit(&bw, pp->slice_parsing_fields.bits.sps_temporal_mvp_enabled_flag);
    bw_bit(&bw, pp->pic_fields.bits.strong_intra_smoothing_enabled_flag);
    bw_bit(&bw, 0); /* vui_parameters_present_flag */
    bw_bit(&bw, 0); /* sps_extension_present_flag */
    bw_trailing(&bw);
    return bw.ovf ? 0 : bw_bytes(&bw);
}
static size_t build_hevc_pps_rbsp(const VAPictureParameterBufferHEVC *pp,
                                  uint8_t *out, size_t cap)
{
    struct bw bw; bw_init(&bw, out, cap);
    bw_ue(&bw, 0); bw_ue(&bw, 0);
    bw_bit(&bw, pp->slice_parsing_fields.bits.dependent_slice_segments_enabled_flag);
    bw_bit(&bw, pp->slice_parsing_fields.bits.output_flag_present_flag);
    bw_bits(&bw, pp->num_extra_slice_header_bits, 3);
    bw_bit(&bw, pp->pic_fields.bits.sign_data_hiding_enabled_flag);
    bw_bit(&bw, pp->slice_parsing_fields.bits.cabac_init_present_flag);
    bw_ue(&bw, pp->num_ref_idx_l0_default_active_minus1);
    bw_ue(&bw, pp->num_ref_idx_l1_default_active_minus1);
    bw_se(&bw, pp->init_qp_minus26);
    bw_bit(&bw, pp->pic_fields.bits.constrained_intra_pred_flag);
    bw_bit(&bw, pp->pic_fields.bits.transform_skip_enabled_flag);
    bw_bit(&bw, pp->pic_fields.bits.cu_qp_delta_enabled_flag);
    if (pp->pic_fields.bits.cu_qp_delta_enabled_flag)
        bw_ue(&bw, pp->diff_cu_qp_delta_depth);
    bw_se(&bw, pp->pps_cb_qp_offset);
    bw_se(&bw, pp->pps_cr_qp_offset);
    bw_bit(&bw, pp->slice_parsing_fields.bits.pps_slice_chroma_qp_offsets_present_flag);
    bw_bit(&bw, pp->pic_fields.bits.weighted_pred_flag);
    bw_bit(&bw, pp->pic_fields.bits.weighted_bipred_flag);
    bw_bit(&bw, pp->pic_fields.bits.transquant_bypass_enabled_flag);
    bw_bit(&bw, pp->pic_fields.bits.tiles_enabled_flag);
    bw_bit(&bw, pp->pic_fields.bits.entropy_coding_sync_enabled_flag);
    if (pp->pic_fields.bits.tiles_enabled_flag) {
        bw_ue(&bw, pp->num_tile_columns_minus1);
        bw_ue(&bw, pp->num_tile_rows_minus1);
        bw_bit(&bw, 0);
        for (int i = 0; i < pp->num_tile_columns_minus1; i++)
            bw_ue(&bw, pp->column_width_minus1[i]);
        for (int i = 0; i < pp->num_tile_rows_minus1; i++)
            bw_ue(&bw, pp->row_height_minus1[i]);
        bw_bit(&bw, pp->pic_fields.bits.loop_filter_across_tiles_enabled_flag);
    }
    bw_bit(&bw, pp->pic_fields.bits.pps_loop_filter_across_slices_enabled_flag);
    int dbf_ctrl = pp->slice_parsing_fields.bits.deblocking_filter_override_enabled_flag ||
                   pp->slice_parsing_fields.bits.pps_disable_deblocking_filter_flag ||
                   pp->pps_beta_offset_div2 || pp->pps_tc_offset_div2;
    bw_bit(&bw, dbf_ctrl);
    if (dbf_ctrl) {
        bw_bit(&bw, pp->slice_parsing_fields.bits.deblocking_filter_override_enabled_flag);
        bw_bit(&bw, pp->slice_parsing_fields.bits.pps_disable_deblocking_filter_flag);
        if (!pp->slice_parsing_fields.bits.pps_disable_deblocking_filter_flag) {
            bw_se(&bw, pp->pps_beta_offset_div2);
            bw_se(&bw, pp->pps_tc_offset_div2);
        }
    }
    bw_bit(&bw, 0); /* pps_scaling_list_data_present_flag */
    bw_bit(&bw, pp->slice_parsing_fields.bits.lists_modification_present_flag);
    bw_ue(&bw, pp->log2_parallel_merge_level_minus2);
    bw_bit(&bw, pp->slice_parsing_fields.bits.slice_segment_header_extension_present_flag);
    bw_bit(&bw, 0); /* pps_extension_present_flag */
    bw_trailing(&bw);
    return bw.ovf ? 0 : bw_bytes(&bw);
}
static size_t emit_hevc_nalu(unsigned type, const uint8_t *rbsp, size_t n,
                             uint8_t *out, size_t cap)
{
    if (!n || cap < 7) return 0;
    out[0] = 0; out[1] = 0; out[2] = 0; out[3] = 1;
    out[4] = (uint8_t)((type & 0x3f) << 1);
    out[5] = 1;
    size_t m = rbsp_escape(rbsp, n, out + 6, cap - 6);
    return m ? 6 + m : 0;
}

/* ------------------------------------------------------------- dma-buf */

/* ------------------------------------------------------------- dma-buf */
static int dma_heap_alloc(size_t size)
{
    int h = open("/dev/dma_heap/system", O_RDWR | O_CLOEXEC);
    if (h < 0) return -1;
    struct dma_heap_allocation_data d;
    memset(&d, 0, sizeof d);
    d.len = size;
    d.fd_flags = O_RDWR | O_CLOEXEC;
    int r = ioctl(h, DMA_HEAP_IOCTL_ALLOC, &d);
    close(h);
    if (r) return -1;
    return (int)d.fd;
}

/* ---------------------------------------------------------- V4L2 基础 */
static int xioctl(int fd, unsigned long req, void *arg)
{
    int r;
    do { r = ioctl(fd, req, arg); } while (r < 0 && errno == EINTR);
    return r;
}

/* ------------------------------------------------------ M21S -> NV12 */
/* 输出 surface 是 NV12：Y 在 [0, pitch*h)，UV 在 [uv_off, ...) */
static void m21s_to_surface(const uint8_t *src, size_t srclen,
                            unsigned cw, unsigned ch,
                            uint8_t *dst, unsigned pitch, unsigned uv_off,
                            unsigned dw, unsigned dh)
{
    if (cw % 16 || ch % 32) return;
    size_t need = (size_t)cw * ch * 3 / 2;
    if (srclen < need) return;
    size_t off = 0;
    unsigned yrows = MIN(ch, dh);
    unsigned ybytes = MIN(cw, dw);
    for (unsigned ty = 0; ty < ch / 32; ty++) {
        for (unsigned tx = 0; tx < cw / 16; tx++) {
            const uint8_t *t = src + off; off += 512;
            unsigned x = tx * 16;
            if (x >= ybytes) continue;
            unsigned len = MIN(16u, ybytes - x);
            for (unsigned r = 0; r < 32; r++) {
                unsigned y = ty * 32 + r;
                if (y >= yrows) break;
                memcpy(dst + (size_t)y * pitch + x, t + r * 16, len);
            }
        }
    }
    unsigned uvrows = MIN(ch / 2, dh / 2);
    unsigned uvbytes = MIN(cw, dw);
    for (unsigned ty = 0; ty < ch / 32; ty++) {
        for (unsigned tx = 0; tx < cw / 16; tx++) {
            const uint8_t *t = src + off; off += 256;
            unsigned x = tx * 16;
            if (x >= uvbytes) continue;
            unsigned len = MIN(16u, uvbytes - x);
            for (unsigned r = 0; r < 16; r++) {
                unsigned y = ty * 16 + r;
                if (y >= uvrows) break;
                memcpy(dst + uv_off + (size_t)y * pitch + x, t + r * 16, len);
            }
        }
    }
}

static void cap_release(struct mtk_context *c)
{
    if (!c->v4l2_ready) return;
    int t = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    xioctl(c->fd, VIDIOC_STREAMOFF, &t);
    for (int i = 0; i < NUM_CAP; i++)
        if (c->cap[i]) { munmap(c->cap[i], c->cap_len[i]); c->cap[i] = NULL; }
    struct v4l2_requestbuffers rb;
    memset(&rb, 0, sizeof rb);
    rb.count = 0; rb.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE; rb.memory = V4L2_MEMORY_MMAP;
    xioctl(c->fd, VIDIOC_REQBUFS, &rb);
    c->cap_n = 0;
}

static int cap_setup(struct mtk_context *c, unsigned w, unsigned h)
{
    struct v4l2_format g;
    memset(&g, 0, sizeof g);
    g.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    g.fmt.pix_mp.width = w; g.fmt.pix_mp.height = h;
    g.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_NV12;
    g.fmt.pix_mp.num_planes = 1;
    g.fmt.pix_mp.plane_fmt[0].sizeimage = (w * h * 3) / 2 + 4096;
    if (xioctl(c->fd, VIDIOC_S_FMT, &g)) { L("S_FMT cap: %s\n", strerror(errno)); return -1; }

    memset(&g, 0, sizeof g);
    g.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    if (xioctl(c->fd, VIDIOC_G_FMT, &g)) { L("G_FMT cap: %s\n", strerror(errno)); return -1; }
    c->cw = g.fmt.pix_mp.width; c->ch = g.fmt.pix_mp.height;
    c->pixfmt = g.fmt.pix_mp.pixelformat;
    c->pw = c->cw; c->ph = c->ch;
    struct v4l2_selection sel;
    memset(&sel, 0, sizeof sel);
    sel.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE; sel.target = V4L2_SEL_TGT_COMPOSE;
    if (!xioctl(c->fd, VIDIOC_G_SELECTION, &sel) && sel.r.width && sel.r.height) {
        c->pw = sel.r.width; c->ph = sel.r.height;
    }
    L("cap fmt %08x %ux%u vis %ux%u\n", c->pixfmt, c->cw, c->ch, c->pw, c->ph);
    if (c->pixfmt != V4L2_PIX_FMT_MT21S && c->pixfmt != V4L2_PIX_FMT_NV12) {
        L("unsupported capture fmt %08x\n", c->pixfmt);
        return -1;
    }

    struct v4l2_requestbuffers rb;
    memset(&rb, 0, sizeof rb);
    rb.count = NUM_CAP; rb.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE; rb.memory = V4L2_MEMORY_MMAP;
    if (xioctl(c->fd, VIDIOC_REQBUFS, &rb)) { L("REQBUFS cap: %s\n", strerror(errno)); return -1; }
    int n = MIN((int)rb.count, NUM_CAP);
    c->cap_n = n;
    for (int i = 0; i < n; i++) {
        struct v4l2_plane pl[1]; struct v4l2_buffer b;
        memset(&b, 0, sizeof b); memset(pl, 0, sizeof pl);
        b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE; b.memory = V4L2_MEMORY_MMAP;
        b.index = i; b.length = 1; b.m.planes = pl;
        if (xioctl(c->fd, VIDIOC_QUERYBUF, &b)) { L("QUERYBUF cap: %s\n", strerror(errno)); return -1; }
        c->cap[i] = mmap(NULL, pl[0].length, PROT_READ | PROT_WRITE, MAP_SHARED,
                         c->fd, pl[0].m.mem_offset);
        c->cap_len[i] = pl[0].length;
        if (c->cap[i] == MAP_FAILED) { c->cap[i] = NULL; return -1; }
        memset(&b, 0, sizeof b); memset(pl, 0, sizeof pl);
        b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE; b.memory = V4L2_MEMORY_MMAP;
        b.index = i; b.length = 1; b.m.planes = pl;
        if (xioctl(c->fd, VIDIOC_QBUF, &b)) { L("QBUF cap: %s\n", strerror(errno)); return -1; }
        c->cap_q[i] = 1;
    }
    int t = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    if (xioctl(c->fd, VIDIOC_STREAMON, &t)) { L("STREAMON cap: %s\n", strerror(errno)); return -1; }
    return 0;
}

static int out_setup(struct mtk_context *c)
{
    struct v4l2_requestbuffers rb;
    memset(&rb, 0, sizeof rb);
    rb.count = NUM_OUT; rb.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE; rb.memory = V4L2_MEMORY_MMAP;
    if (xioctl(c->fd, VIDIOC_REQBUFS, &rb)) { L("REQBUFS out: %s\n", strerror(errno)); return -1; }
    int n = MIN((int)rb.count, NUM_OUT);
    c->out_n = n;
    for (int i = 0; i < n; i++) {
        struct v4l2_plane pl[1]; struct v4l2_buffer b;
        memset(&b, 0, sizeof b); memset(pl, 0, sizeof pl);
        b.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE; b.memory = V4L2_MEMORY_MMAP;
        b.index = i; b.length = 1; b.m.planes = pl;
        if (xioctl(c->fd, VIDIOC_QUERYBUF, &b)) { L("QUERYBUF out: %s\n", strerror(errno)); return -1; }
        c->out[i] = mmap(NULL, pl[0].length, PROT_READ | PROT_WRITE, MAP_SHARED,
                         c->fd, pl[0].m.mem_offset);
        c->out_len[i] = pl[0].length;
        if (c->out[i] == MAP_FAILED) { c->out[i] = NULL; return -1; }
        c->out_q[i] = 0;
    }
    int t = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    if (xioctl(c->fd, VIDIOC_STREAMON, &t)) { L("STREAMON out: %s\n", strerror(errno)); return -1; }
    return 0;
}

static int is_hevc_profile(VAProfile p);

static int v4l2_init(struct mtk_context *c)
{
    if (c->v4l2_ready) return 0;
    const char *dev = getenv("MTKVA_DEV");
    if (!dev || !*dev) dev = DEV_PATH;
    { const char *pd = getenv("MTKVA_PAD"); c->pad_enabled = pd && *pd == '1'; }
    c->fd = open(dev, O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (c->fd < 0) { L("open %s: %s\n", dev, strerror(errno)); return -1; }

    struct v4l2_event_subscription sub;
    memset(&sub, 0, sizeof sub); sub.type = V4L2_EVENT_SOURCE_CHANGE;
    xioctl(c->fd, VIDIOC_SUBSCRIBE_EVENT, &sub);
    memset(&sub, 0, sizeof sub); sub.type = V4L2_EVENT_EOS;
    xioctl(c->fd, VIDIOC_SUBSCRIBE_EVENT, &sub);

    struct v4l2_format fo;
    memset(&fo, 0, sizeof fo);
    fo.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    fo.fmt.pix_mp.width = 0; fo.fmt.pix_mp.height = 0;
    fo.fmt.pix_mp.pixelformat = is_hevc_profile(c->profile) ? V4L2_PIX_FMT_HEVC
                                                           : V4L2_PIX_FMT_H264;
    fo.fmt.pix_mp.num_planes = 1;
    fo.fmt.pix_mp.plane_fmt[0].sizeimage = OUT_SIZEIMAGE;
    if (xioctl(c->fd, VIDIOC_S_FMT, &fo)) { L("S_FMT out: %s\n", strerror(errno)); return -1; }

    struct v4l2_control ctl;
    memset(&ctl, 0, sizeof ctl);
    ctl.id = CID_COMPRESSED_MODE; ctl.value = 2; /* OFF */
    if (xioctl(c->fd, VIDIOC_S_CTRL, &ctl)) L("S_CTRL compressed: %s\n", strerror(errno));
    /* INPUT_SLOT=3 -> mtk_vdec_get_lpw_limit() = min(6, 3-2) = 1：单帧即可起解，
       避免 LPW 攒包等待与上层"sync 后才喂下一帧"互等。 */
    memset(&ctl, 0, sizeof ctl);
    ctl.id = 0x00992058; ctl.value = 3;
    if (xioctl(c->fd, VIDIOC_S_CTRL, &ctl)) L("S_CTRL input_slot: %s\n", strerror(errno));
    else L("input_slot=3 ok\n");

    if (cap_setup(c, 640, 384)) return -1;
    if (out_setup(c)) return -1;
    const char *sf = getenv("MTKVA_SHOW_FIRST");
    if (sf && *sf == '1') {
        memset(&ctl, 0, sizeof ctl);
        ctl.id = 0x0099204e; ctl.value = 1;
        if (xioctl(c->fd, VIDIOC_S_CTRL, &ctl)) L("S_CTRL show_first: %s\n", strerror(errno));
        else L("show_first=1 ok\n");
    }
    const char *nr = getenv("MTKVA_NO_REORDER");
    if (nr && *nr == '1') {
        memset(&ctl, 0, sizeof ctl);
        ctl.id = CID_NO_REORDER; ctl.value = 1;
        if (xioctl(c->fd, VIDIOC_S_CTRL, &ctl)) L("S_CTRL no_reorder (after streamon): %s\n", strerror(errno));
        else L("no_reorder=1 ok\n");
    }
    c->v4l2_ready = 1;
    c->src_ready = 0;
    L("v4l2 ready fd=%d\n", c->fd);
    return 0;
}

static int handle_source_change(struct mtk_context *c)
{
    struct v4l2_format g;
    memset(&g, 0, sizeof g);
    g.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    if (xioctl(c->fd, VIDIOC_G_FMT, &g)) { L("G_FMT after change: %s\n", strerror(errno)); return -1; }
    unsigned w = g.fmt.pix_mp.width, h = g.fmt.pix_mp.height;
    L("SOURCE_CHANGE -> %ux%u\n", w, h);
    cap_release(c);
    if (cap_setup(c, w, h)) return -1;
    c->src_ready = 1;
    return 0;
}

/* 需要 driver 指针来改 surface；用全局单例 */
static struct mtk_driver *G;

static void on_capture(struct mtk_context *c, struct v4l2_buffer *b, struct v4l2_plane *pl)
{
    uint64_t tk = (uint64_t)b->timestamp.tv_sec * 1000000ull +
                  (uint64_t)b->timestamp.tv_usec;
    uint64_t seq = tk / 1000ull;
    int pi = -1;
    for (int i = 0; i < c->npend; i++)
        if (c->pend[i].seq == seq) { pi = i; break; }
    /* EOS 排空吐出来的帧时间戳是 0，按“只剩一个待收”兜底认领 */
    if (pi < 0 && seq == 0 && c->npend == 1) pi = 0;
    if (pi < 0) {
        if (seq >= 900000ull) c->extras_pending--;
        L("cap seq %llu ts %lld.%06ld not pending (npend=%d)\n", (unsigned long long)seq, (long long)b->timestamp.tv_sec, (long)b->timestamp.tv_usec, c->npend);
        goto requeue;
    }
    VASurfaceID sid = c->pend[pi].sid;
    int si = (int)sid - 1;
    if (si >= 0 && si < MAX_SURF && G->surf[si].used && G->surf[si].seq == seq) {
        struct mtk_surface *s = &G->surf[si];
        if (c->pixfmt == V4L2_PIX_FMT_MT21S) {
            m21s_to_surface(c->cap[b->index], pl[0].bytesused, c->cw, c->ch,
                            s->data, s->pitch, s->uv_off, s->w, s->h);
        } else if (c->pixfmt == V4L2_PIX_FMT_NV12) {
            unsigned spitch = c->cw;
            for (unsigned r = 0; r < MIN(c->ch, s->h); r++)
                memcpy(s->data + (size_t)r * s->pitch,
                       c->cap[b->index] + (size_t)r * spitch, MIN(c->cw, s->w));
            for (unsigned r = 0; r < MIN(c->ch / 2, s->h / 2); r++)
                memcpy(s->data + s->uv_off + (size_t)r * s->pitch,
                       c->cap[b->index] + (size_t)(spitch * c->ch) + (size_t)r * spitch,
                       MIN(c->cw, s->w));
        } else {
            L("capture fmt %08x unsupported\n", c->pixfmt);
        }
        s->pending = 0;
        c->pics_out++;
        L("cap PIX seq %llu -> surf %u (bytesused %u)\n", (unsigned long long)seq, sid, pl[0].bytesused);
    } else {
        L("cap seq %llu: surface %u stale\n", (unsigned long long)seq, sid);
    }
    for (int i = pi; i + 1 < c->npend; i++) c->pend[i] = c->pend[i + 1];
    c->npend--;

requeue:
    memset(pl, 0, sizeof(*pl));
    {
        struct v4l2_buffer rb = *b;
        rb.length = 1; rb.m.planes = pl;
        rb.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        rb.memory = V4L2_MEMORY_MMAP;
        if (xioctl(c->fd, VIDIOC_QBUF, &rb)) L("QBUF cap again: %s\n", strerror(errno));
    }
}

/* 返回：1 = 有进展，0 = 超时，-1 = 出错 */
static int drain_v4l2(struct mtk_context *c, int timeout_ms)
{
    if (!c->v4l2_ready) return 0;
    struct pollfd p = { .fd = c->fd, .events = POLLIN | POLLPRI };
    if (c->drained) return 0;
    int r = poll(&p, 1, timeout_ms);
    if (r < 0) return errno == EINTR ? 0 : -1;
    if (r == 0) return 0;
    int got = 0;
    L("poll revents=%x\n", p.revents);

    if (p.revents & POLLPRI) {
        for (;;) {
            struct v4l2_event ev;
            memset(&ev, 0, sizeof ev);
            if (xioctl(c->fd, VIDIOC_DQEVENT, &ev)) break;
            if (ev.type == V4L2_EVENT_SOURCE_CHANGE) {
                handle_source_change(c);
                got = 1;
            } else if (ev.type == V4L2_EVENT_EOS) {
                c->eos = 1; got = 1;
                L("event EOS\n");
            }
        }
    }
    if (p.revents & POLLIN) {
        L("POLLIN processing\n");
        for (;;) {
            struct v4l2_plane pl[1]; struct v4l2_buffer b;
            memset(&b, 0, sizeof b); memset(pl, 0, sizeof pl);
            b.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE; b.memory = V4L2_MEMORY_MMAP;
            b.length = 1; b.m.planes = pl;
            if (xioctl(c->fd, VIDIOC_DQBUF, &b)) {
                if (errno != EAGAIN) L("DQBUF out err: %s\n", strerror(errno));
                break;
            }
            if (b.index < NUM_OUT) c->out_q[b.index] = 0;
            got = 1;
        }
        for (;;) {
            struct v4l2_plane pl[1]; struct v4l2_buffer b;
            memset(&b, 0, sizeof b); memset(pl, 0, sizeof pl);
            b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE; b.memory = V4L2_MEMORY_MMAP;
            b.length = 1; b.m.planes = pl;
            if (xioctl(c->fd, VIDIOC_DQBUF, &b)) {
                if (errno == EPIPE) { c->drained = 1; break; }
                if (errno != EAGAIN) L("DQBUF cap err: %s (idx %u)\n", strerror(errno), b.index);
                break;
            }
            got = 1;
            if ((int)b.index < c->cap_n && c->cap[b.index]) on_capture(c, &b, &pl[0]);
        }
    }
    return got;
}

static int feed_au(struct mtk_context *c, const uint8_t *au, size_t len, uint64_t seq)
{
    if (c->flushed) {
        struct v4l2_decoder_cmd cmd;
        memset(&cmd, 0, sizeof cmd);
        cmd.cmd = V4L2_DEC_CMD_START;
        if (xioctl(c->fd, VIDIOC_DECODER_CMD, &cmd))
            L("DEC_CMD_START: %s\n", strerror(errno));
        c->flushed = 0; c->drained = 0;
    }
    int slot = -1;
    for (int i = 0; i < c->out_n; i++) if (!c->out_q[i]) { slot = i; break; }
    if (slot < 0) return -2;
    if (len > c->out_len[slot]) {
        L("AU too big %zu > %zu (dropped)\n", len, c->out_len[slot]);
        return -1;
    }
    memcpy(c->out[slot], au, len);
    struct v4l2_plane pl[1]; struct v4l2_buffer b;
    memset(&b, 0, sizeof b); memset(pl, 0, sizeof pl);
    b.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE; b.memory = V4L2_MEMORY_MMAP;
    b.index = slot; b.length = 1; b.m.planes = pl;
    pl[0].bytesused = (unsigned)len;
    b.timestamp.tv_sec = (long)(seq / 1000000ull);
    b.timestamp.tv_usec = (long)((seq % 1000000ull) * 1000ull);
    if (xioctl(c->fd, VIDIOC_QBUF, &b)) { L("QBUF out: %s\n", strerror(errno)); return -1; }
    c->out_q[slot] = 1;
    return 0;
}

static int push_extra_au(struct mtk_context *c)
{
    if (!c->last_au || !c->last_au_len) return -1;
    c->extra_seq++;
    int r = feed_au(c, c->last_au, c->last_au_len, 900000ull + c->extra_seq);
    if (r == 0) c->extras_pending++;
    return r;
}

/* ------------------------------------------------------------ 帧组装 */
struct au_buf { uint8_t *p; size_t len, cap; };
static int au_reserve(struct au_buf *a, size_t extra)
{
    if (a->len + extra <= a->cap) return 0;
    size_t nc = a->cap ? a->cap * 2 : 65536;
    while (nc < a->len + extra) nc *= 2;
    uint8_t *np = realloc(a->p, nc);
    if (!np) return -1;
    a->p = np; a->cap = nc;
    return 0;
}
static int au_append(struct au_buf *a, const void *d, size_t n)
{
    if (au_reserve(a, n)) return -1;
    memcpy(a->p + a->len, d, n); a->len += n;
    return 0;
}
static const uint8_t k_sc[4] = { 0, 0, 0, 1 };

static int is_hevc_profile(VAProfile p)
{
    return p == VAProfileHEVCMain || p == VAProfileHEVCMain10;
}

static int build_au_hevc(struct mtk_context *c, struct au_buf *a)
{
    uint8_t rbsp[512], nalu[1024];
    uint8_t vps[1024], sps[1024], pps[1024];
    size_t vn = 0, sn = 0, pn = 0, l;
    l = build_hevc_vps_rbsp(&c->hpp, c->profile, rbsp, sizeof rbsp);
    if (l) { vn = emit_hevc_nalu(32, rbsp, l, nalu, sizeof nalu); if (vn) memcpy(vps, nalu, vn); }
    l = build_hevc_sps_rbsp(&c->hpp, c->profile, rbsp, sizeof rbsp);
    if (l) { sn = emit_hevc_nalu(33, rbsp, l, nalu, sizeof nalu); if (sn) memcpy(sps, nalu, sn); }
    l = build_hevc_pps_rbsp(&c->hpp, rbsp, sizeof rbsp);
    if (l) { pn = emit_hevc_nalu(34, rbsp, l, nalu, sizeof nalu); if (pn) memcpy(pps, nalu, pn); }
    if (!vn || !sn || !pn) L("hevc params build failed vn=%zu sn=%zu pn=%zu\n", vn, sn, pn);

    int is_idr = 0;
    if (c->sdlen) {
        unsigned t = (c->sdata[0] >> 1) & 0x3f;
        is_idr = (t == 19 || t == 20 || t == 21);
    }
    int changed = (vn != c->last_vps_len) || memcmp(vps, c->last_vps, vn) ||
                  (sn != c->last_hsps_len) || memcmp(sps, c->last_hsps, sn) ||
                  (pn != c->last_hpps_len) || memcmp(pps, c->last_hpps, pn);
    int need_params = c->pics_in == 0 || changed || is_idr || c->need_csd;
    if (c->need_csd) c->need_csd = 0;
    if (need_params) {
        if (vn && au_append(a, vps, vn)) return -1;
        if (sn && au_append(a, sps, sn)) return -1;
        if (pn && au_append(a, pps, pn)) return -1;
        if (vn <= sizeof c->last_vps && sn <= sizeof c->last_hsps && pn <= sizeof c->last_hpps) {
            memcpy(c->last_vps, vps, vn); c->last_vps_len = vn;
            memcpy(c->last_hsps, sps, sn); c->last_hsps_len = sn;
            memcpy(c->last_hpps, pps, pn); c->last_hpps_len = pn;
        }
        if (!c->logged_sps) {
            c->logged_sps = 1;
            L("hevc first VPS (%zu) SPS (%zu) PPS (%zu) idr=%d\n", vn, sn, pn, is_idr);
        }
    }
    size_t total = 0;
    for (unsigned i = 0; i < c->nhsp; i++) total += c->hsp[i].slice_data_size;
    if (c->nhsp == 0 || total == 0 || total > c->sdlen) {
        if (au_append(a, k_sc, 4)) return -1;
        if (au_append(a, c->sdata, c->sdlen)) return -1;
        return 0;
    }
    const uint8_t *p = c->sdata;
    for (unsigned i = 0; i < c->nhsp; i++) {
        size_t dl = c->hsp[i].slice_data_size;
        if (au_append(a, k_sc, 4)) return -1;
        if (au_append(a, p, dl)) return -1;
        p += dl;
    }
    return 0;
}

static int build_au(struct mtk_context *c, struct au_buf *a)
{
    a->len = 0;
    if (is_hevc_profile(c->profile)) return build_au_hevc(c, a);
    unsigned mw = (unsigned)c->pp.picture_width_in_mbs_minus1 + 1;
    unsigned mh = (unsigned)c->pp.picture_height_in_mbs_minus1 + 1;
    (void)mw; (void)mh;

    uint8_t rbsp[256]; uint8_t nalu[512];
    size_t sl = build_sps_rbsp(&c->pp, c->profile, c->width, c->height, rbsp, sizeof rbsp);
    size_t spsn = sl ? emit_nalu(3, 7, rbsp, sl, nalu, sizeof nalu) : 0;
    uint8_t sps[512]; memcpy(sps, nalu, spsn);

    unsigned l0, l1;
    int isi = c->nsp && ((c->sp[0].slice_type % 5) == 2);
    if (c->nsp == 0 || isi) {
        l0 = c->pp.num_ref_frames ? c->pp.num_ref_frames - 1 : 0;
        l1 = 0;
    } else {
        l0 = c->sp[0].num_ref_idx_l0_active_minus1;
        l1 = c->sp[0].num_ref_idx_l1_active_minus1;
    }
    size_t pl = build_pps_rbsp(&c->pp, c->have_iq, l0, l1, rbsp, sizeof rbsp);
    size_t ppsn = pl ? emit_nalu(3, 8, rbsp, pl, nalu, sizeof nalu) : 0;
    uint8_t pps[512]; memcpy(pps, nalu, ppsn);

    int is_idr = c->sdlen && ((c->sdata[0] & 0x1f) == 5);
    int changed = (spsn != c->last_sps_len) || memcmp(sps, c->last_sps, spsn) ||
                  (ppsn != c->last_pps_len) || memcmp(pps, c->last_pps, ppsn);
    int need_params = c->pics_in == 0 || changed || is_idr || c->need_csd;
    if (c->need_csd) c->need_csd = 0;

    if (need_params) {
        if (au_append(a, sps, spsn)) return -1;
        if (au_append(a, pps, ppsn)) return -1;
        if (spsn <= sizeof c->last_sps && ppsn <= sizeof c->last_pps) {
            memcpy(c->last_sps, sps, spsn); c->last_sps_len = spsn;
            memcpy(c->last_pps, pps, ppsn); c->last_pps_len = ppsn;
        }
        if (!c->logged_sps) {
            c->logged_sps = 1;
            L("first SPS (%zu) PPS (%zu) is_idr=%d l0=%u l1=%u\n", spsn, ppsn, is_idr, l0, l1);
        }
    }

    /* 拼接 slice：每个 slice param 给的长度切一段，前面补起始码 */
    size_t total = 0;
    for (unsigned i = 0; i < c->nsp; i++) total += c->sp[i].slice_data_size;
    if (c->nsp == 0 || total == 0 || total > c->sdlen) {
        if (au_append(a, k_sc, 4)) return -1;
        if (au_append(a, c->sdata, c->sdlen)) return -1;
        return 0;
    }
    const uint8_t *p = c->sdata;
    for (unsigned i = 0; i < c->nsp; i++) {
        size_t dl = c->sp[i].slice_data_size;
        if (au_append(a, k_sc, 4)) return -1;
        if (au_append(a, p, dl)) return -1;
        p += dl;
    }
    return 0;
}

/* ----------------------------------------------------------- 上下文 */
static void context_reset_picture(struct mtk_context *c)
{
    c->have_pp = 0; c->have_iq = 0; c->have_sp = 0;
    c->nsp = 0; c->sdlen = 0;
    c->have_hpp = 0; c->nhsp = 0;
}

static void context_destroy(struct mtk_context *c)
{
    if (!c->used) return;
    if (c->fd >= 0) {
        if (c->v4l2_ready) {
            int t = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE; xioctl(c->fd, VIDIOC_STREAMOFF, &t);
            t = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE; xioctl(c->fd, VIDIOC_STREAMOFF, &t);
        }
        for (int i = 0; i < NUM_CAP; i++) if (c->cap[i]) munmap(c->cap[i], c->cap_len[i]);
        for (int i = 0; i < NUM_OUT; i++) if (c->out[i]) munmap(c->out[i], c->out_len[i]);
        close(c->fd);
    }
    /* 未完成的 surface 恢复可用，避免上层永远等 */
    for (int i = 0; i < c->npend; i++) {
        int si = (int)c->pend[i].sid - 1;
        if (si >= 0 && si < MAX_SURF && G->surf[si].producer == c)
            G->surf[si].pending = 0;
    }
    free(c->sp); free(c->sdata); free(c->hsp); c->hsp = NULL;
    memset(c, 0, sizeof *c);
    c->fd = -1;
}

/* -------------------------------------------------------- VA 入口函数 */
static VAStatus mtk_terminate(VADriverContextP ctx)
{
    struct mtk_driver *d = (struct mtk_driver *)ctx->pDriverData;
    if (!d) return VA_STATUS_SUCCESS;
    for (int i = 0; i < MAX_CTX; i++) if (d->ctx[i].used) context_destroy(&d->ctx[i]);
    for (int i = 0; i < MAX_SURF; i++) {
        struct mtk_surface *s = &d->surf[i];
        if (!s->used) continue;
        if (s->fd >= 0) close(s->fd);
        free(s->data);
    }
    for (int i = 0; i < MAX_BUF; i++) if (d->buf[i].used && d->buf[i].owned) free(d->buf[i].data);
    if (G == d) G = NULL;
    free(d);
    ctx->pDriverData = NULL;
    return VA_STATUS_SUCCESS;
}

static const VAProfile k_profiles[] = {
    VAProfileH264ConstrainedBaseline, VAProfileH264Main, VAProfileH264High,
    VAProfileHEVCMain,
};
static int profile_ok(VAProfile p)
{
    for (size_t i = 0; i < sizeof(k_profiles) / sizeof(k_profiles[0]); i++)
        if (k_profiles[i] == p) return 1;
    return 0;
}

static VAStatus mtk_query_config_profiles(VADriverContextP ctx, VAProfile *list, int *num)
{
    (void)ctx;
    int n = (int)(sizeof(k_profiles) / sizeof(k_profiles[0]));
    /* VA-API 约定：*num 是输出。调用方（如 Firefox vaapitest）会传 0 进来要总数。 */
    for (int i = 0; i < n; i++) list[i] = k_profiles[i];
    *num = n;
    L("qprof: n=%d\n", n);
    return VA_STATUS_SUCCESS;
}

static VAStatus mtk_query_config_entrypoints(VADriverContextP ctx, VAProfile p,
                                             VAEntrypoint *list, int *num)
{
    (void)ctx;
    L("qep: p=%d\n", (int)p);
    if (!profile_ok(p)) { *num = 0; return VA_STATUS_ERROR_UNSUPPORTED_PROFILE; }
    list[0] = VAEntrypointVLD;
    *num = 1;
    return VA_STATUS_SUCCESS;
}

static VAStatus mtk_get_config_attributes(VADriverContextP ctx, VAProfile p,
                                          VAEntrypoint e, VAConfigAttrib *list, int n)
{
    (void)ctx;
    L("ccfg: p=%d e=%d\n", (int)p, (int)e);
    if (!profile_ok(p)) return VA_STATUS_ERROR_UNSUPPORTED_PROFILE;
    if (e != VAEntrypointVLD) return VA_STATUS_ERROR_UNSUPPORTED_ENTRYPOINT;
    for (int i = 0; i < n; i++) {
        if (list[i].type == VAConfigAttribRTFormat) list[i].value = VA_RT_FORMAT_YUV420;
        else list[i].value = VA_ATTRIB_NOT_SUPPORTED;
    }
    return VA_STATUS_SUCCESS;
}

static VAStatus mtk_create_config(VADriverContextP ctx, VAProfile p, VAEntrypoint e,
                                  VAConfigAttrib *attrs, int n, VAConfigID *id)
{
    struct mtk_driver *d = (struct mtk_driver *)ctx->pDriverData;
    (void)attrs; (void)n;
    L("ccfg: p=%d e=%d\n", (int)p, (int)e);
    if (!profile_ok(p)) return VA_STATUS_ERROR_UNSUPPORTED_PROFILE;
    if (e != VAEntrypointVLD) return VA_STATUS_ERROR_UNSUPPORTED_ENTRYPOINT;
    for (int i = 0; i < MAX_CFG; i++) {
        if (d->cfg[i].used) continue;
        d->cfg[i].used = 1; d->cfg[i].profile = p; d->cfg[i].entry = e;
        *id = (VAConfigID)(i + 1);
        return VA_STATUS_SUCCESS;
    }
    return VA_STATUS_ERROR_ALLOCATION_FAILED;
}

static VAStatus mtk_destroy_config(VADriverContextP ctx, VAConfigID id)
{
    struct mtk_driver *d = (struct mtk_driver *)ctx->pDriverData;
    int i = (int)id - 1;
    if (i < 0 || i >= MAX_CFG || !d->cfg[i].used) return VA_STATUS_ERROR_INVALID_CONFIG;
    d->cfg[i].used = 0;
    return VA_STATUS_SUCCESS;
}

static VAStatus mtk_query_config_attributes(VADriverContextP ctx, VAConfigID id,
                                            VAProfile *p, VAEntrypoint *e,
                                            VAConfigAttrib *list, int *n)
{
    struct mtk_driver *d = (struct mtk_driver *)ctx->pDriverData;
    int i = (int)id - 1;
    if (i < 0 || i >= MAX_CFG || !d->cfg[i].used) return VA_STATUS_ERROR_INVALID_CONFIG;
    *p = d->cfg[i].profile; *e = d->cfg[i].entry;
    if (*n > 0) { list[0].type = VAConfigAttribRTFormat; list[0].value = VA_RT_FORMAT_YUV420; }
    *n = 1;
    return VA_STATUS_SUCCESS;
}

/* ------ surface 生命周期 ------ */
static VAStatus make_surfaces(VADriverContextP ctx, unsigned format,
                              int w, int h, VASurfaceID *ids, int n,
                              VASurfaceAttrib *attrs, unsigned nattrs)
{
    struct mtk_driver *d = (struct mtk_driver *)ctx->pDriverData;
    (void)attrs; (void)nattrs;
    if (w <= 0 || h <= 0 || n <= 0) return VA_STATUS_ERROR_INVALID_PARAMETER;
    if (format && !(format & VA_RT_FORMAT_YUV420)) return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT;
    int made = 0;
    for (int k = 0; k < n; k++) {
        int idx = -1;
        for (int i = 0; i < MAX_SURF; i++) if (!d->surf[i].used) { idx = i; break; }
        if (idx < 0) { for (int j = 0; j < made; j++) d->surf[(int)ids[j] - 1].used = 0; return VA_STATUS_ERROR_ALLOCATION_FAILED; }
        struct mtk_surface *s = &d->surf[idx];
        memset(s, 0, sizeof *s);
        s->used = 1;
        s->w = (unsigned)w; s->h = (unsigned)h;
        s->pitch = ALIGN_UP((unsigned)w, 16);
        s->uv_off = s->pitch * ALIGN_UP((unsigned)h, 2);
        s->size = s->uv_off + s->pitch * (ALIGN_UP((unsigned)h, 2) / 2);
        s->fd = dma_heap_alloc(s->size);
        if (s->fd >= 0) {
            s->data = mmap(NULL, s->size, PROT_READ | PROT_WRITE, MAP_SHARED, s->fd, 0);
            if (s->data == MAP_FAILED) { s->data = NULL; close(s->fd); s->fd = -1; }
            else memset(s->data, 0, s->size); /* 1080p 下避免 UV 全 0 的绿屏观感 */
        }
        if (!s->data) {
            s->data = calloc(1, s->size);
            if (!s->data) return VA_STATUS_ERROR_ALLOCATION_FAILED;
        }
        ids[k] = (VASurfaceID)(idx + 1);
        made++;
    }
    return VA_STATUS_SUCCESS;
}

static VAStatus mtk_create_surfaces2(VADriverContextP ctx, unsigned format,
                                     unsigned w, unsigned h, VASurfaceID *ids,
                                     unsigned n, VASurfaceAttrib *attrs, unsigned na)
{ return make_surfaces(ctx, format, (int)w, (int)h, ids, (int)n, attrs, na); }

static VAStatus mtk_create_surfaces(VADriverContextP ctx, int w, int h, int format,
                                    int n, VASurfaceID *ids)
{ return make_surfaces(ctx, (unsigned)(format & 0xffffffff), w, h, ids, n, NULL, 0); }

static VAStatus mtk_destroy_surfaces(VADriverContextP ctx, VASurfaceID *ids, int n)
{
    struct mtk_driver *d = (struct mtk_driver *)ctx->pDriverData;
    for (int k = 0; k < n; k++) {
        int i = (int)ids[k] - 1;
        if (i < 0 || i >= MAX_SURF) continue;
        struct mtk_surface *s = &d->surf[i];
        if (!s->used) continue;
        if (s->fd >= 0) close(s->fd);
        if (s->data) { if (s->fd >= 0) munmap(s->data, s->size); else free(s->data); }
        memset(s, 0, sizeof *s);
        s->fd = -1;
    }
    return VA_STATUS_SUCCESS;
}

static VAStatus mtk_create_context(VADriverContextP ctx, VAConfigID cfg,
                                   int w, int h, int flag, VASurfaceID *rt,
                                   int nrt, VAContextID *cid)
{
    struct mtk_driver *d = (struct mtk_driver *)ctx->pDriverData;
    (void)flag; (void)rt; (void)nrt;
    int ci = (int)cfg - 1;
    if (ci < 0 || ci >= MAX_CFG || !d->cfg[ci].used) return VA_STATUS_ERROR_INVALID_CONFIG;
    for (int i = 0; i < MAX_CTX; i++) {
        if (d->ctx[i].used) continue;
        struct mtk_context *c = &d->ctx[i];
        memset(c, 0, sizeof *c);
        c->used = 1; c->config = cfg; c->profile = d->cfg[ci].profile;
        c->width = (unsigned)w; c->height = (unsigned)h;
        c->fd = -1;
        c->cap_sp = 64;
        c->sp = calloc(c->cap_sp, sizeof *c->sp);
        *cid = (VAContextID)(i + 1);
        return VA_STATUS_SUCCESS;
    }
    return VA_STATUS_ERROR_ALLOCATION_FAILED;
}

static VAStatus mtk_destroy_context(VADriverContextP ctx, VAContextID id)
{
    struct mtk_driver *d = (struct mtk_driver *)ctx->pDriverData;
    int i = (int)id - 1;
    if (i < 0 || i >= MAX_CTX || !d->ctx[i].used) return VA_STATUS_ERROR_INVALID_CONTEXT;
    context_destroy(&d->ctx[i]);
    return VA_STATUS_SUCCESS;
}

static VAStatus mtk_create_buffer(VADriverContextP ctx, VAContextID cid, VABufferType type,
                                  unsigned size, unsigned num, void *data, VABufferID *id)
{
    struct mtk_driver *d = (struct mtk_driver *)ctx->pDriverData;
    (void)cid;
    int bi = -1;
    for (int i = 0; i < MAX_BUF; i++) if (!d->buf[i].used) { bi = i; break; }
    if (bi < 0) return VA_STATUS_ERROR_ALLOCATION_FAILED;
    struct mtk_buffer *b = &d->buf[bi];
    memset(b, 0, sizeof *b);
    b->used = 1; b->type = type; b->size = size; b->num_elements = num;
    if (size) {
        b->data = calloc(1, size);
        if (!b->data) { b->used = 0; return VA_STATUS_ERROR_ALLOCATION_FAILED; }
        b->owned = 1;
        if (data) memcpy(b->data, data, size);
    }
    *id = (VABufferID)(bi + 1);
    return VA_STATUS_SUCCESS;
}

static struct mtk_buffer *get_buf(struct mtk_driver *d, VABufferID id)
{
    int i = (int)id - 1;
    if (i < 0 || i >= MAX_BUF || !d->buf[i].used) return NULL;
    return &d->buf[i];
}

static VAStatus mtk_buffer_set_num(VADriverContextP ctx, VABufferID id, unsigned n)
{
    struct mtk_buffer *b = get_buf((struct mtk_driver *)ctx->pDriverData, id);
    if (!b) return VA_STATUS_ERROR_INVALID_BUFFER;
    b->num_elements = n;
    return VA_STATUS_SUCCESS;
}

static VAStatus mtk_map_buffer(VADriverContextP ctx, VABufferID id, void **p)
{
    struct mtk_buffer *b = get_buf((struct mtk_driver *)ctx->pDriverData, id);
    if (!b) return VA_STATUS_ERROR_INVALID_BUFFER;
    *p = b->data;
    return VA_STATUS_SUCCESS;
}

static VAStatus mtk_map_buffer2(VADriverContextP ctx, VABufferID id, void **p, uint32_t flags)
{ (void)flags; return mtk_map_buffer(ctx, id, p); }

static VAStatus mtk_unmap_buffer(VADriverContextP ctx, VABufferID id)
{
    (void)ctx; (void)id;
    return VA_STATUS_SUCCESS;
}

static VAStatus mtk_destroy_buffer(VADriverContextP ctx, VABufferID id)
{
    struct mtk_driver *d = (struct mtk_driver *)ctx->pDriverData;
    int i = (int)id - 1;
    if (i < 0 || i >= MAX_BUF || !d->buf[i].used) return VA_STATUS_ERROR_INVALID_BUFFER;
    if (d->buf[i].owned) free(d->buf[i].data);
    memset(&d->buf[i], 0, sizeof d->buf[i]);
    return VA_STATUS_SUCCESS;
}

static VAStatus mtk_buffer_info(VADriverContextP ctx, VABufferID id, VABufferType *type,
                                unsigned *size, unsigned *num)
{
    struct mtk_buffer *b = get_buf((struct mtk_driver *)ctx->pDriverData, id);
    if (!b) return VA_STATUS_ERROR_INVALID_BUFFER;
    *type = b->type; *size = b->size; *num = b->num_elements;
    return VA_STATUS_SUCCESS;
}

static VAStatus mtk_begin_picture(VADriverContextP ctx, VAContextID cid, VASurfaceID sid)
{
    struct mtk_driver *d = (struct mtk_driver *)ctx->pDriverData;
    int ci = (int)cid - 1;
    if (ci < 0 || ci >= MAX_CTX || !d->ctx[ci].used) return VA_STATUS_ERROR_INVALID_CONTEXT;
    int si = (int)sid - 1;
    if (si < 0 || si >= MAX_SURF || !d->surf[si].used) return VA_STATUS_ERROR_INVALID_SURFACE;
    struct mtk_context *c = &d->ctx[ci];
    context_reset_picture(c);
    c->target = sid;
    c->in_picture = 1;
    return VA_STATUS_SUCCESS;
}

static VAStatus mtk_render_picture(VADriverContextP ctx, VAContextID cid,
                                   VABufferID *ids, int n)
{
    struct mtk_driver *d = (struct mtk_driver *)ctx->pDriverData;
    int ci = (int)cid - 1;
    if (ci < 0 || ci >= MAX_CTX || !d->ctx[ci].used) return VA_STATUS_ERROR_INVALID_CONTEXT;
    struct mtk_context *c = &d->ctx[ci];
    for (int k = 0; k < n; k++) {
        struct mtk_buffer *b = get_buf(d, ids[k]);
        if (!b) return VA_STATUS_ERROR_INVALID_BUFFER;
        switch (b->type) {
        case VAPictureParameterBufferType:
            if (is_hevc_profile(c->profile)) {
                if (b->data && b->size >= sizeof(c->hpp)) {
                    memcpy(&c->hpp, b->data, sizeof(c->hpp));
                    c->have_hpp = 1;
                }
            } else if (b->data && b->size >= sizeof(c->pp)) {
                memcpy(&c->pp, b->data, sizeof(c->pp));
                c->have_pp = 1;
            }
            break;
        case VAIQMatrixBufferType:
            if (b->data && b->size >= sizeof(c->iq)) {
                memcpy(&c->iq, b->data, sizeof(c->iq));
                c->have_iq = 1;
            }
            break;
        case VASliceParameterBufferType: {
            unsigned cnt = b->num_elements;
            if (is_hevc_profile(c->profile)) {
                if (cnt == 0 && b->size) cnt = b->size / sizeof(VASliceParameterBufferHEVC);
                if (c->nhsp + cnt > c->cap_hsp) {
                    unsigned nc = c->cap_hsp ? c->cap_hsp : 16;
                    while (nc < c->nhsp + cnt) nc *= 2;
                    VASliceParameterBufferHEVC *np = realloc(c->hsp, nc * sizeof *np);
                    if (!np) return VA_STATUS_ERROR_ALLOCATION_FAILED;
                    c->hsp = np; c->cap_hsp = nc;
                }
                if (cnt) memcpy(c->hsp + c->nhsp, b->data, cnt * sizeof(VASliceParameterBufferHEVC));
                c->nhsp += cnt;
                c->have_sp = 1;
                break;
            }
            if (cnt == 0 && b->size) cnt = b->size / sizeof(VASliceParameterBufferH264);
            if (c->nsp + cnt > c->cap_sp) {
                unsigned nc = c->cap_sp;
                while (nc < c->nsp + cnt) nc *= 2;
                VASliceParameterBufferH264 *np = realloc(c->sp, nc * sizeof *np);
                if (!np) return VA_STATUS_ERROR_ALLOCATION_FAILED;
                c->sp = np; c->cap_sp = nc;
            }
            memcpy(c->sp + c->nsp, b->data, cnt * sizeof(VASliceParameterBufferH264));
            c->nsp += cnt;
            c->have_sp = 1;
            break;
        }
        case VASliceDataBufferType: {
            if (c->sdlen + b->size > c->sdcap) {
                size_t nc = c->sdcap ? c->sdcap * 2 : 65536;
                while (nc < c->sdlen + b->size) nc *= 2;
                uint8_t *np = realloc(c->sdata, nc);
                if (!np) return VA_STATUS_ERROR_ALLOCATION_FAILED;
                c->sdata = np; c->sdcap = nc;
            }
            memcpy(c->sdata + c->sdlen, b->data, b->size);
            c->sdlen += b->size;
            break;
        }
        default:
            break;
        }
    }
    return VA_STATUS_SUCCESS;
}

static VAStatus mtk_end_picture(VADriverContextP ctx, VAContextID cid)
{
    struct mtk_driver *d = (struct mtk_driver *)ctx->pDriverData;
    int ci = (int)cid - 1;
    if (ci < 0 || ci >= MAX_CTX || !d->ctx[ci].used) return VA_STATUS_ERROR_INVALID_CONTEXT;
    struct mtk_context *c = &d->ctx[ci];
    if (!c->in_picture) return VA_STATUS_ERROR_INVALID_CONTEXT;
    c->in_picture = 0;
    if (is_hevc_profile(c->profile)) {
        if (!c->have_hpp || c->hpp.num_short_term_ref_pic_sets > 0) {
            L("end: hevc pp missing or unsupported rps=%u\n", (unsigned)c->hpp.num_short_term_ref_pic_sets);
            return VA_STATUS_ERROR_INVALID_PARAMETER;
        }
    } else if (!c->have_pp) {
        L("end: no picture param\n"); return VA_STATUS_ERROR_INVALID_PARAMETER;
    }

    if (v4l2_init(c)) return VA_STATUS_ERROR_OPERATION_FAILED;

    struct au_buf a = { 0 };
    if (build_au(c, &a)) { free(a.p); return VA_STATUS_ERROR_ALLOCATION_FAILED; }
    if (!a.len) { free(a.p); return VA_STATUS_ERROR_ENCODING_ERROR; }
    size_t aulen = a.len;

    uint64_t seq = ++c->next_seq;
    int waited = 0;
    for (;;) {
        int r = feed_au(c, a.p, a.len, seq);
        if (r == -2) {
            drain_v4l2(c, 20);
            if (++waited > 5000) { free(a.p); return VA_STATUS_ERROR_OPERATION_FAILED; }
            continue;
        }
        if (r < 0) { free(a.p); return VA_STATUS_ERROR_ENCODING_ERROR; }
        break;
    }
    if (a.len > c->last_au_cap) {
        uint8_t *np = realloc(c->last_au, a.len);
        if (np) { c->last_au = np; c->last_au_cap = a.len; }
    }
    if (a.len <= c->last_au_cap) { memcpy(c->last_au, a.p, a.len); c->last_au_len = a.len; }
    free(a.p);

    /* surface 记 pending，capture 用 timestamp 找回 */
    int si = (int)c->target - 1;
    if (si < 0 || si >= MAX_SURF) return VA_STATUS_ERROR_INVALID_SURFACE;
    struct mtk_surface *s = &d->surf[si];
    s->pending = 1; s->failed = 0; s->producer = c; s->seq = seq;
    if (c->npend < MAX_PEND)
        c->pend[c->npend++] = (struct mtk_pending){ seq, c->target };
    c->pics_in++;
    L("END pic %llu surf %u au %zu bytes (pics_in=%llu npend=%d)\n",
      (unsigned long long)seq, (unsigned)c->target, aulen, (unsigned long long)c->pics_in, c->npend);

    if (!c->src_ready) {
        for (int i = 0; i < 100 && !c->src_ready; i++) drain_v4l2(c, 20);
        if (!c->src_ready) L("source change not seen after first picture\n");
    }
    return VA_STATUS_SUCCESS;
}

/* ---- 同步 / 状态 ---- */
static int surface_sync(struct mtk_driver *d, VASurfaceID sid, int64_t timeout_ms)
{
    int si = (int)sid - 1;
    if (si < 0 || si >= MAX_SURF || !d->surf[si].used) return VA_STATUS_ERROR_INVALID_SURFACE;
    struct mtk_surface *s = &d->surf[si];
    L("SYNC sid %u pending %d seq %llu\n", sid, s->pending, (unsigned long long)s->seq);
    if (!s->pending) return VA_STATUS_SUCCESS;
    struct mtk_context *c = s->producer;
    if (!c || !c->used) { s->pending = 0; return VA_STATUS_SUCCESS; }
    int64_t waited = 0, stall = 0;
    uint64_t before = c->pics_in + c->pics_out;
    while (s->pending) {
        int r = drain_v4l2(c, 10);
        if (r > 0) { waited = 0; stall = 0; continue; }
        waited += 10; stall += 10;
        uint64_t now = c->pics_in + c->pics_out;
        if (now != before) { before = now; stall = 0; }
        if ((waited % 500) == 0) {
            int inflight = 0;
            for (int i = 0; i < c->out_n; i++) inflight += c->out_q[i];
            L("sync wait sid %u waited %lld stall %lld r %d inflight %d npend %d\n",
              sid, (long long)waited, (long long)stall, r, inflight, c->npend);
        }
        /* 补帧：解码器把帧攥在重排 DPB 里等更多输入，重发上一帧 AU 推它出帧 */
        if (c->pad_enabled && stall >= 50 && c->extras_pending < 64) {
            int r2 = push_extra_au(c);
            if (r2 == 0) { L("stall %lldms -> push extra AU #%llu\n", (long long)stall, (unsigned long long)c->extra_seq); stall = 0; continue; }
        }
        /* 补帧也不动：发 EOS 兜底 */
        if (stall >= 3000 && !c->flushed) {
            int inflight = 0;
            for (int i = 0; i < c->out_n; i++) inflight += c->out_q[i];
            {
                struct v4l2_decoder_cmd cmd;
                memset(&cmd, 0, sizeof cmd);
                cmd.cmd = V4L2_DEC_CMD_STOP;
                int rr = xioctl(c->fd, VIDIOC_DECODER_CMD, &cmd);
                L("stall %lldms -> DEC_CMD_STOP rc=%d (%s)\n",
                  (long long)stall, rr, rr ? strerror(errno) : "ok");
                if (!rr) { c->flushed = 1; c->need_csd = 1; stall = 0; }
            }
        }
        if (timeout_ms >= 0 && waited >= timeout_ms) return VA_STATUS_ERROR_TIMEDOUT;
        (void)r;
    }
    return VA_STATUS_SUCCESS;
}

static VAStatus mtk_sync_surface(VADriverContextP ctx, VASurfaceID sid)
{
    struct mtk_driver *d = (struct mtk_driver *)ctx->pDriverData;
    return surface_sync(d, sid, 5000);
}

static VAStatus mtk_sync_surface2(VADriverContextP ctx, VASurfaceID sid, uint64_t ns)
{
    struct mtk_driver *d = (struct mtk_driver *)ctx->pDriverData;
    int64_t ms = ns == 0 ? 0 : (int64_t)(ns / 1000000ull);
    if (ns && !ms) ms = 1;
    return surface_sync(d, sid, ns ? ms : -1);
}

static VAStatus mtk_query_surface_status(VADriverContextP ctx, VASurfaceID sid,
                                         VASurfaceStatus *st)
{
    struct mtk_driver *d = (struct mtk_driver *)ctx->pDriverData;
    int si = (int)sid - 1;
    if (si < 0 || si >= MAX_SURF || !d->surf[si].used) return VA_STATUS_ERROR_INVALID_SURFACE;
    struct mtk_surface *s = &d->surf[si];
    if (s->pending) {
        struct mtk_context *c = s->producer;
        if (c && c->used) { for (int i = 0; i < 8 && s->pending; i++) if (!drain_v4l2(c, 0)) break; }
    }
    *st = s->pending ? VASurfaceRendering : (s->failed ? VASurfaceSkipped : VASurfaceReady);
    return VA_STATUS_SUCCESS;
}

static VAStatus mtk_query_surface_error(VADriverContextP ctx, VASurfaceID sid,
                                        VAStatus err, void **info)
{
    (void)ctx; (void)sid; (void)err;
    if (info) *info = NULL;
    return VA_STATUS_SUCCESS;
}

/* ---- 图像 ---- */
static VAStatus mtk_query_image_formats(VADriverContextP ctx, VAImageFormat *fl, int *n)
{
    (void)ctx;
    if (*n > 0) {
        memset(&fl[0], 0, sizeof fl[0]);
        fl[0].fourcc = VA_FOURCC_NV12;
        fl[0].byte_order = VA_LSB_FIRST;
        fl[0].bits_per_pixel = 12;
        fl[0].depth = 12;
    }
    *n = 1;
    return VA_STATUS_SUCCESS;
}

static unsigned nv12_pitch(unsigned w) { return ALIGN_UP(w, 16); }

static VAStatus mtk_create_image(VADriverContextP ctx, VAImageFormat *fmt, int w, int h,
                                 VAImage *img)
{
    struct mtk_driver *d = (struct mtk_driver *)ctx->pDriverData;
    if (fmt->fourcc != VA_FOURCC_NV12) return VA_STATUS_ERROR_INVALID_PARAMETER;
    int ii = -1;
    for (int i = 0; i < MAX_IMG; i++) if (!d->img[i].used) { ii = i; break; }
    if (ii < 0) return VA_STATUS_ERROR_ALLOCATION_FAILED;
    struct mtk_image *im = &d->img[ii];
    memset(im, 0, sizeof *im);
    unsigned pitch = nv12_pitch((unsigned)w);
    unsigned h2 = ALIGN_UP((unsigned)h, 2);
    unsigned size = pitch * h2 + pitch * (h2 / 2);
    VABufferID bid;
    VAStatus st = mtk_create_buffer(ctx, 0, VAImageBufferType, size, 1, NULL, &bid);
    if (st != VA_STATUS_SUCCESS) return st;
    memset(img, 0, sizeof *img);
    img->image_id = (VAImageID)(ii + 1);
    img->format = *fmt;
    img->buf = bid;
    img->width = (uint16_t)w; img->height = (uint16_t)h;
    img->data_size = size;
    img->num_planes = 2;
    img->pitches[0] = pitch; img->pitches[1] = pitch;
    img->offsets[0] = 0; img->offsets[1] = pitch * h2;
    im->used = 1; im->img = *img; im->derived = 0;
    im->buf_idx = (int)bid - 1; im->surf = -1;
    return VA_STATUS_SUCCESS;
}

static VAStatus mtk_derive_image(VADriverContextP ctx, VASurfaceID sid, VAImage *img)
{
    struct mtk_driver *d = (struct mtk_driver *)ctx->pDriverData;
    int si = (int)sid - 1;
    if (si < 0 || si >= MAX_SURF || !d->surf[si].used) return VA_STATUS_ERROR_INVALID_SURFACE;
    struct mtk_surface *s = &d->surf[si];
    int ii = -1;
    for (int i = 0; i < MAX_IMG; i++) if (!d->img[i].used) { ii = i; break; }
    if (ii < 0) return VA_STATUS_ERROR_ALLOCATION_FAILED;

    /* 造一个借用 surface 内存的 buffer */
    int bi = -1;
    for (int i = 0; i < MAX_BUF; i++) if (!d->buf[i].used) { bi = i; break; }
    if (bi < 0) return VA_STATUS_ERROR_ALLOCATION_FAILED;
    struct mtk_buffer *b = &d->buf[bi];
    memset(b, 0, sizeof *b);
    b->used = 1; b->type = VAImageBufferType; b->size = s->size; b->num_elements = 1;
    b->data = s->data; b->owned = 0;

    struct mtk_image *im = &d->img[ii];
    memset(im, 0, sizeof *im);
    memset(img, 0, sizeof *img);
    img->image_id = (VAImageID)(ii + 1);
    img->format.fourcc = VA_FOURCC_NV12;
    img->format.byte_order = VA_LSB_FIRST;
    img->format.bits_per_pixel = 12;
    img->format.depth = 12;
    img->buf = (VABufferID)(bi + 1);
    img->width = (uint16_t)s->w; img->height = (uint16_t)s->h;
    img->data_size = s->size;
    img->num_planes = 2;
    img->pitches[0] = s->pitch; img->pitches[1] = s->pitch;
    img->offsets[0] = 0; img->offsets[1] = s->uv_off;
    im->used = 1; im->img = *img; im->derived = 1; im->buf_idx = bi; im->surf = si;
    return VA_STATUS_SUCCESS;
}

static VAStatus mtk_destroy_image(VADriverContextP ctx, VAImageID id)
{
    struct mtk_driver *d = (struct mtk_driver *)ctx->pDriverData;
    int ii = (int)id - 1;
    if (ii < 0 || ii >= MAX_IMG || !d->img[ii].used) return VA_STATUS_ERROR_INVALID_IMAGE;
    struct mtk_image *im = &d->img[ii];
    if (im->buf_idx >= 0 && im->buf_idx < MAX_BUF) {
        struct mtk_buffer *b = &d->buf[im->buf_idx];
        if (b->used) {
            if (b->owned) free(b->data);
            memset(b, 0, sizeof *b);
        }
    }
    im->used = 0;
    return VA_STATUS_SUCCESS;
}

static VAStatus mtk_set_image_palette(VADriverContextP ctx, VAImageID id, unsigned char *p)
{ (void)ctx; (void)id; (void)p; return VA_STATUS_ERROR_UNIMPLEMENTED; }

static VAStatus mtk_get_image(VADriverContextP ctx, VASurfaceID sid, int x, int y,
                               unsigned w, unsigned h, VAImageID id)
{
    struct mtk_driver *d = (struct mtk_driver *)ctx->pDriverData;
    int si = (int)sid - 1, ii = (int)id - 1;
    if (si < 0 || si >= MAX_SURF || !d->surf[si].used) return VA_STATUS_ERROR_INVALID_SURFACE;
    if (ii < 0 || ii >= MAX_IMG || !d->img[ii].used) return VA_STATUS_ERROR_INVALID_IMAGE;
    struct mtk_surface *s = &d->surf[si];
    struct mtk_image *im = &d->img[ii];
    VAImage *img = &im->img;
    if (s->pending) { VAStatus st = surface_sync(d, sid, 5000); if (st != VA_STATUS_SUCCESS) return st; }
    struct mtk_buffer *b = get_buf(d, img->buf);
    if (!b || !b->data) return VA_STATUS_ERROR_INVALID_BUFFER;

    unsigned sw = MIN(w, s->w), sh = MIN(h, s->h);
    unsigned dw = img->width - (unsigned)x, dh = img->height - (unsigned)y;
    if (sw > dw) sw = dw;
    if (sh > dh) sh = dh;
    for (unsigned r = 0; r < sh; r++)
        memcpy(b->data + (size_t)(y + r) * img->pitches[0] + (size_t)x * 1,
               s->data + (size_t)(r) * s->pitch + x, sw);
    unsigned sw2 = MIN(sw, s->w), sh2 = MIN(sh / 2, s->h / 2);
    for (unsigned r = 0; r < sh2; r++)
        memcpy(b->data + img->offsets[1] + (size_t)(y / 2 + r) * img->pitches[1] + x,
               s->data + s->uv_off + (size_t)r * s->pitch + x, sw2);
    return VA_STATUS_SUCCESS;
}

static VAStatus mtk_put_image(VADriverContextP ctx, VASurfaceID s, VAImageID i,
                               int sx, int sy, unsigned sw, unsigned sh,
                               int dx, int dy, unsigned dw, unsigned dh)
{ (void)ctx; (void)s; (void)i; (void)sx; (void)sy; (void)sw; (void)sh;
  (void)dx; (void)dy; (void)dw; (void)dh; return VA_STATUS_ERROR_UNIMPLEMENTED; }

/* ---- 属性 / 导出 ---- */
static VAStatus mtk_query_surface_attributes(VADriverContextP ctx, VAConfigID cfgid,
                                             VASurfaceAttrib *list, unsigned *n)
{
    (void)ctx;
    if ((int)cfgid - 1 < 0) return VA_STATUS_ERROR_INVALID_CONFIG;
    unsigned need = 8;
    if (!list) { *n = need; return VA_STATUS_SUCCESS; }
    unsigned i = 0;
    unsigned cnt = *n;
    if (i < cnt) { list[i].type = VASurfaceAttribPixelFormat; list[i].flags = VA_SURFACE_ATTRIB_GETTABLE;
        list[i].value.value.i = VA_FOURCC_NV12; i++; }
    if (i < cnt) { list[i].type = VASurfaceAttribMinWidth; list[i].flags = VA_SURFACE_ATTRIB_GETTABLE;
        list[i].value.value.i = 16; i++; }
    if (i < cnt) { list[i].type = VASurfaceAttribMaxWidth; list[i].flags = VA_SURFACE_ATTRIB_GETTABLE;
        list[i].value.value.i = 4096; i++; }
    if (i < cnt) { list[i].type = VASurfaceAttribMinHeight; list[i].flags = VA_SURFACE_ATTRIB_GETTABLE;
        list[i].value.value.i = 16; i++; }
    if (i < cnt) { list[i].type = VASurfaceAttribMaxHeight; list[i].flags = VA_SURFACE_ATTRIB_GETTABLE;
        list[i].value.value.i = 4096; i++; }
    if (i < cnt) { list[i].type = VASurfaceAttribMemoryType; list[i].flags = VA_SURFACE_ATTRIB_GETTABLE;
        list[i].value.value.i = VA_SURFACE_ATTRIB_MEM_TYPE_VA |
                                VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2; i++; }
    if (i < cnt) { list[i].type = VASurfaceAttribAlignmentSize; list[i].flags = VA_SURFACE_ATTRIB_GETTABLE;
        list[i].value.value.i = 16; i++; }
    if (i < cnt) { list[i].type = VASurfaceAttribNone; i++; }
    *n = i;
    return VA_STATUS_SUCCESS;
}

static VAStatus mtk_export_surface_handle(VADriverContextP ctx, VASurfaceID sid,
                                          uint32_t mem_type, uint32_t flags, void *desc)
{
    struct mtk_driver *d = (struct mtk_driver *)ctx->pDriverData;
    (void)flags;
    int si = (int)sid - 1;
    if (si < 0 || si >= MAX_SURF || !d->surf[si].used) return VA_STATUS_ERROR_INVALID_SURFACE;
    if (!(mem_type & VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2))
        return VA_STATUS_ERROR_UNSUPPORTED_MEMORY_TYPE;
    struct mtk_surface *s = &d->surf[si];
    if (s->fd < 0) return VA_STATUS_ERROR_UNIMPLEMENTED;
    VADRMPRIMESurfaceDescriptor *o = (VADRMPRIMESurfaceDescriptor *)desc;
    memset(o, 0, sizeof *o);
    o->fourcc = VA_FOURCC_NV12;
    o->width = s->w; o->height = s->h;
    o->num_objects = 1;
    o->objects[0].fd = dup(s->fd);
    if (o->objects[0].fd < 0) return VA_STATUS_ERROR_OPERATION_FAILED;
    o->objects[0].size = s->size;
    o->objects[0].drm_format_modifier = 0; /* LINEAR */
    /* Firefox 的 ImportPRIMESurfaceDescriptor() 把 num_layers 当作平面数，
       逐层取 layers[i].drm_format/offset[0]/pitch[0]：NV12 要拆成
       R8(Y) + GR88(UV) 两层各一平面，否则它以 NV12 出单平面 EGL attribs
       → EGL_BAD_PARAMETER。 */
    o->num_layers = 2;
    o->layers[0].drm_format = 0x20203852; /* DRM_FORMAT_R8  ('R8  ') */
    o->layers[0].num_planes = 1;
    o->layers[0].object_index[0] = 0;
    o->layers[0].offset[0] = 0;
    o->layers[0].pitch[0] = s->pitch;
    o->layers[1].drm_format = 0x38385247; /* DRM_FORMAT_GR88 ('GR88') */
    o->layers[1].num_planes = 1;
    o->layers[1].object_index[0] = 0;
    o->layers[1].offset[0] = s->uv_off;
    o->layers[1].pitch[0] = s->pitch;
    return VA_STATUS_SUCCESS;
}

static VAStatus mtk_acquire_buffer_handle(VADriverContextP ctx, VABufferID id, VABufferInfo *info)
{ (void)ctx; (void)id; (void)info; return VA_STATUS_ERROR_UNIMPLEMENTED; }
static VAStatus mtk_release_buffer_handle(VADriverContextP ctx, VABufferID id)
{ (void)ctx; (void)id; return VA_STATUS_ERROR_UNIMPLEMENTED; }

/* ---- 其它空壳 ---- */
static VAStatus mtk_unimplemented(void) { return VA_STATUS_ERROR_UNIMPLEMENTED; }
static VAStatus mtk_lock_surface(VADriverContextP c, VASurfaceID s, unsigned *a, unsigned *b,
                                 unsigned *d, unsigned *e, unsigned *f, unsigned *g,
                                 unsigned *h, unsigned *i, void **j)
{ (void)c;(void)s;(void)a;(void)b;(void)d;(void)e;(void)f;(void)g;(void)h;(void)i;(void)j;
  return VA_STATUS_ERROR_UNIMPLEMENTED; }
static VAStatus mtk_unlock_surface(VADriverContextP c, VASurfaceID s)
{ (void)c;(void)s; return VA_STATUS_SUCCESS; }
static VAStatus mtk_query_display_attribs(VADriverContextP c, VADisplayAttribute *a, int *n)
{ (void)c;(void)a; *n = 0; return VA_STATUS_SUCCESS; }
static VAStatus mtk_get_display_attribs(VADriverContextP c, VADisplayAttribute *a, int n)
{ (void)c;(void)a;(void)n; return VA_STATUS_SUCCESS; }
static VAStatus mtk_set_display_attribs(VADriverContextP c, VADisplayAttribute *a, int n)
{ (void)c;(void)a;(void)n; return VA_STATUS_ERROR_UNIMPLEMENTED; }

/* ---- subpicture 空壳（libva init 强制要求非 NULL） ---- */
static VAStatus mtk_query_subpicture_formats(VADriverContextP ctx, VAImageFormat *fl,
                                             unsigned *flags, unsigned *num)
{ (void)ctx; (void)fl; if (flags) *flags = 0; if (num) *num = 0; return VA_STATUS_SUCCESS; }
static VAStatus mtk_create_subpicture(VADriverContextP ctx, VAImageID id, VASubpictureID *sp)
{ (void)ctx; (void)id; if (sp) *sp = VA_INVALID_ID; return VA_STATUS_ERROR_UNIMPLEMENTED; }
static VAStatus mtk_destroy_subpicture(VADriverContextP ctx, VASubpictureID sp)
{ (void)ctx; (void)sp; return VA_STATUS_ERROR_UNIMPLEMENTED; }
static VAStatus mtk_set_subpicture_image(VADriverContextP ctx, VASubpictureID sp, VAImageID id)
{ (void)ctx; (void)sp; (void)id; return VA_STATUS_ERROR_UNIMPLEMENTED; }
static VAStatus mtk_set_subpicture_chromakey(VADriverContextP ctx, VASubpictureID sp,
                                             unsigned a, unsigned b, unsigned c)
{ (void)ctx; (void)sp; (void)a; (void)b; (void)c; return VA_STATUS_ERROR_UNIMPLEMENTED; }
static VAStatus mtk_set_subpicture_alpha(VADriverContextP ctx, VASubpictureID sp, float a)
{ (void)ctx; (void)sp; (void)a; return VA_STATUS_ERROR_UNIMPLEMENTED; }
static VAStatus mtk_associate_subpicture(VADriverContextP ctx, VASubpictureID sp,
                                          VASurfaceID *ts, int ns,
                                          short sx, short sy, unsigned short sw, unsigned short sh,
                                          short dx, short dy, unsigned short dw, unsigned short dh,
                                          unsigned flags)
{ (void)ctx;(void)sp;(void)ts;(void)ns;(void)sx;(void)sy;(void)sw;(void)sh;(void)dx;(void)dy;(void)dw;(void)dh;(void)flags;
  return VA_STATUS_ERROR_UNIMPLEMENTED; }
static VAStatus mtk_deassociate_subpicture(VADriverContextP ctx, VASubpictureID sp,
                                           VASurfaceID *ts, int ns)
{ (void)ctx;(void)sp;(void)ts;(void)ns; return VA_STATUS_ERROR_UNIMPLEMENTED; }

/* ---- 初始化 ---- */
static VAStatus mtk_init_driver(VADriverContextP ctx)
{
    struct mtk_driver *d = calloc(1, sizeof *d);
    if (!d) return VA_STATUS_ERROR_ALLOCATION_FAILED;
    d->vactx = ctx;
    G = d;
    ctx->pDriverData = d;
    for (int i = 0; i < MAX_CTX; i++) d->ctx[i].fd = -1;
    for (int i = 0; i < MAX_SURF; i++) d->surf[i].fd = -1;

    ctx->max_profiles = 4;
    ctx->max_entrypoints = 2;
    ctx->max_attributes = 8;
    ctx->max_image_formats = 2;
    ctx->max_subpic_formats = 1;
    ctx->max_display_attributes = 1;
    ctx->str_vendor = "MediaTek MT6991 V4L2 stateful H.264 (mtk_va)";

    struct VADriverVTable *vt = ctx->vtable;
    vt->vaTerminate = mtk_terminate;
    vt->vaQueryConfigProfiles = mtk_query_config_profiles;
    vt->vaQueryConfigEntrypoints = mtk_query_config_entrypoints;
    vt->vaGetConfigAttributes = mtk_get_config_attributes;
    vt->vaCreateConfig = mtk_create_config;
    vt->vaDestroyConfig = mtk_destroy_config;
    vt->vaQueryConfigAttributes = mtk_query_config_attributes;
    vt->vaCreateSurfaces = mtk_create_surfaces;
    vt->vaDestroySurfaces = mtk_destroy_surfaces;
    vt->vaCreateSurfaces2 = mtk_create_surfaces2;
    vt->vaCreateContext = mtk_create_context;
    vt->vaDestroyContext = mtk_destroy_context;
    vt->vaCreateBuffer = mtk_create_buffer;
    vt->vaBufferSetNumElements = mtk_buffer_set_num;
    vt->vaMapBuffer = mtk_map_buffer;
    vt->vaMapBuffer2 = mtk_map_buffer2;
    vt->vaUnmapBuffer = mtk_unmap_buffer;
    vt->vaDestroyBuffer = mtk_destroy_buffer;
    vt->vaBufferInfo = mtk_buffer_info;
    vt->vaBeginPicture = mtk_begin_picture;
    vt->vaRenderPicture = mtk_render_picture;
    vt->vaEndPicture = mtk_end_picture;
    vt->vaSyncSurface = mtk_sync_surface;
    vt->vaSyncSurface2 = mtk_sync_surface2;
    vt->vaQuerySurfaceStatus = mtk_query_surface_status;
    vt->vaQuerySurfaceError = mtk_query_surface_error;
    vt->vaQueryImageFormats = mtk_query_image_formats;
    vt->vaCreateImage = mtk_create_image;
    vt->vaDeriveImage = mtk_derive_image;
    vt->vaDestroyImage = mtk_destroy_image;
    vt->vaSetImagePalette = mtk_set_image_palette;
    vt->vaGetImage = mtk_get_image;
    vt->vaPutImage = mtk_put_image;
    vt->vaQuerySurfaceAttributes = mtk_query_surface_attributes;
    vt->vaExportSurfaceHandle = mtk_export_surface_handle;
    vt->vaAcquireBufferHandle = mtk_acquire_buffer_handle;
    vt->vaReleaseBufferHandle = mtk_release_buffer_handle;
    vt->vaLockSurface = mtk_lock_surface;
    vt->vaUnlockSurface = mtk_unlock_surface;
    vt->vaQuerySubpictureFormats = mtk_query_subpicture_formats;
    vt->vaCreateSubpicture = mtk_create_subpicture;
    vt->vaDestroySubpicture = mtk_destroy_subpicture;
    vt->vaSetSubpictureImage = mtk_set_subpicture_image;
    vt->vaSetSubpictureChromakey = mtk_set_subpicture_chromakey;
    vt->vaSetSubpictureGlobalAlpha = mtk_set_subpicture_alpha;
    vt->vaAssociateSubpicture = mtk_associate_subpicture;
    vt->vaDeassociateSubpicture = mtk_deassociate_subpicture;
    vt->vaQueryDisplayAttributes = mtk_query_display_attribs;
    vt->vaGetDisplayAttributes = mtk_get_display_attribs;
    vt->vaSetDisplayAttributes = mtk_set_display_attribs;
    vt->vaPutSurface = (VAStatus (*)(VADriverContextP, VASurfaceID, void *, short, short,
                                     unsigned short, unsigned short, short, short,
                                     unsigned short, unsigned short, VARectangle *,
                                     unsigned int, unsigned int))mtk_unimplemented;
    (void)vt;
    log_init();
    L("mtk_va init ok (libva %d.%d) dev=%s\n", ctx->version_major, ctx->version_minor,
      getenv("MTKVA_DEV") ? getenv("MTKVA_DEV") : DEV_PATH);
    return VA_STATUS_SUCCESS;
}

VAStatus __vaDriverInit_1_24(VADriverContextP ctx) { return mtk_init_driver(ctx); }
VAStatus __vaDriverInit_1_23(VADriverContextP ctx) __attribute__((alias("__vaDriverInit_1_24")));
VAStatus __vaDriverInit_1_22(VADriverContextP ctx) __attribute__((alias("__vaDriverInit_1_24")));
VAStatus __vaDriverInit_1_21(VADriverContextP ctx) __attribute__((alias("__vaDriverInit_1_24")));
VAStatus __vaDriverInit_1_20(VADriverContextP ctx) __attribute__((alias("__vaDriverInit_1_24")));
VAStatus __vaDriverInit_1_19(VADriverContextP ctx) __attribute__((alias("__vaDriverInit_1_24")));
VAStatus __vaDriverInit_1_18(VADriverContextP ctx) __attribute__((alias("__vaDriverInit_1_24")));
VAStatus __vaDriverInit_1_17(VADriverContextP ctx) __attribute__((alias("__vaDriverInit_1_24")));
VAStatus __vaDriverInit_1_16(VADriverContextP ctx) __attribute__((alias("__vaDriverInit_1_24")));
VAStatus __vaDriverInit_1_15(VADriverContextP ctx) __attribute__((alias("__vaDriverInit_1_24")));
VAStatus __vaDriverInit_1_14(VADriverContextP ctx) __attribute__((alias("__vaDriverInit_1_24")));
