/*
 * mtkdec - MediaTek V4L2 stateful decoder demo (MT6991 / mtk-vcodec v2)
 *
 * 用法: mtkdec [-d /dev/video3] input.h264 out.y4m
 *
 * 关键点:
 *  - 压缩输出默认开启 (N12H / HyFBC)，必须在 OUTPUT S_FMT 之后把
 *    V4L2_CID_VDEC_COMPRESSED_MODE (0x00992013) 设为 2 (OFF)，
 *    驱动才会输出未压缩的 M21S (MM21 单平面分块) 帧。
 *  - M21S: Y 为 16x32 tile，UV 为 16x16 tile，逐个按光栅顺序排列。
 *    这里直接转换成 NV12 再写 Y4M。
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#include <linux/videodev2.h>

#ifndef V4L2_PIX_FMT_MT21S
#define V4L2_PIX_FMT_MT21S v4l2_fourcc('M', '2', '1', 'S')
#endif
#ifndef V4L2_PIX_FMT_MM21
#define V4L2_PIX_FMT_MM21 v4l2_fourcc('M', 'M', '2', '1')
#endif

#define CID_COMPRESSED_MODE 0x00992013u /* V4L2_CTRL_CLASS_CODEC|0x2000|19 */

#define NCAP 6
#define NOUT 4

static struct {
    int fd;
    void *cap[NCAP]; size_t caplen[NCAP];
    void *out[NOUT]; size_t outlen[NOUT];
    int outq[NOUT];
    unsigned cw, ch;            /* capture 尺寸 (对齐后) */
    unsigned pw, ph;            /* 原始可见尺寸 */
    unsigned pixfmt;
} D;

static int xioctl(int fd, unsigned long req, void *arg)
{
    int r;
    do { r = ioctl(fd, req, arg); } while (r == -1 && errno == EINTR);
    return r;
}

static void fourcc_str(unsigned f, char s[5])
{
    s[0] = f; s[1] = f >> 8; s[2] = f >> 16; s[3] = f >> 24; s[4] = 0;
}

/* ---------- Annex-B 切帧（按 VCL NAL: 类型 1 或 5 划分帧） ---------- */
struct frame { unsigned char *p; size_t len; };

static int split_frames(unsigned char *d, size_t n, struct frame *fr, int max)
{
    int nf = 0;
    int have_vcl = 0;
    size_t cur = (size_t)-1;
    size_t i = 0;
    while (i + 3 < n) {
        size_t sc = 0;
        if (d[i] == 0 && d[i+1] == 0 && d[i+2] == 1) sc = 3;
        else if (i + 4 <= n && d[i] == 0 && d[i+1] == 0 && d[i+2] == 0 && d[i+3] == 1) sc = 4;
        if (!sc) { i++; continue; }
        if (cur == (size_t)-1) cur = i;
        unsigned t = d[i + sc] & 0x1f;
        int vcl = (t == 1 || t == 5);
        if (vcl && have_vcl) {
            if (nf < max) { fr[nf].p = d + cur; fr[nf].len = i - cur; nf++; }
            cur = i; have_vcl = 0;
        }
        if (vcl) have_vcl = 1;
        i += sc + 1;
    }
    if (cur != (size_t)-1 && cur < n && nf < max) {
        fr[nf].p = d + cur; fr[nf].len = n - cur; nf++;
    }
    return nf;
}

/* ---------- V4L2 初始化 ---------- */
static int out_setup(void)
{
    struct v4l2_requestbuffers rb;
    memset(&rb, 0, sizeof rb);
    rb.count = NOUT; rb.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE; rb.memory = V4L2_MEMORY_MMAP;
    if (xioctl(D.fd, VIDIOC_REQBUFS, &rb)) { perror("REQBUFS out"); return -1; }
    unsigned n = rb.count < NOUT ? rb.count : NOUT;
    for (unsigned i = 0; i < n; i++) {
        struct v4l2_plane pl[1]; struct v4l2_buffer b;
        memset(&b, 0, sizeof b); memset(pl, 0, sizeof pl);
        b.type = rb.type; b.memory = V4L2_MEMORY_MMAP; b.index = i; b.length = 1; b.m.planes = pl;
        if (xioctl(D.fd, VIDIOC_QUERYBUF, &b)) { perror("QUERYBUF out"); return -1; }
        D.out[i] = mmap(NULL, pl[0].length, PROT_READ|PROT_WRITE, MAP_SHARED, D.fd, pl[0].m.mem_offset);
        D.outlen[i] = pl[0].length; D.outq[i] = 0;
    }
    int t = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    if (xioctl(D.fd, VIDIOC_STREAMON, &t)) { perror("STREAMON out"); return -1; }
    return 0;
}

static int cap_stop_release(void)
{
    int t = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    xioctl(D.fd, VIDIOC_STREAMOFF, &t);
    for (int i = 0; i < NCAP; i++) {
        if (D.cap[i]) { munmap(D.cap[i], D.caplen[i]); D.cap[i] = NULL; D.caplen[i] = 0; }
    }
    struct v4l2_requestbuffers r0;
    memset(&r0, 0, sizeof r0);
    r0.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE; r0.memory = V4L2_MEMORY_MMAP;
    xioctl(D.fd, VIDIOC_REQBUFS, &r0);
    for (int i = 0; i < NCAP; i++) D.cap[i] = NULL;
    return 0;
}

static int cap_setup(unsigned w, unsigned h)
{
    struct v4l2_format fc;
    memset(&fc, 0, sizeof fc);
    fc.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    fc.fmt.pix_mp.width = w; fc.fmt.pix_mp.height = h;
    fc.fmt.pix_mp.num_planes = 1;
    fc.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_NV12;
    if (xioctl(D.fd, VIDIOC_S_FMT, &fc)) { perror("S_FMT cap"); return -1; }

    struct v4l2_format g;
    memset(&g, 0, sizeof g);
    g.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    if (xioctl(D.fd, VIDIOC_G_FMT, &g) == 0) {
        D.cw = g.fmt.pix_mp.width;
        D.ch = g.fmt.pix_mp.height;
        D.pixfmt = g.fmt.pix_mp.pixelformat;
    }
    char s[5]; fourcc_str(D.pixfmt, s);
    D.pw = D.cw; D.ph = D.ch;
    struct v4l2_selection sel;
    memset(&sel, 0, sizeof sel);
    sel.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    sel.target = V4L2_SEL_TGT_COMPOSE;
    if (!xioctl(D.fd, VIDIOC_G_SELECTION, &sel) && sel.r.width && sel.r.height) {
        D.pw = sel.r.width; D.ph = sel.r.height;
    }
    fprintf(stderr, "  capture %s %ux%u (visible %ux%u)\n", s, D.cw, D.ch, D.pw, D.ph);

    struct v4l2_requestbuffers rb;
    memset(&rb, 0, sizeof rb);
    rb.count = NCAP; rb.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE; rb.memory = V4L2_MEMORY_MMAP;
    if (xioctl(D.fd, VIDIOC_REQBUFS, &rb)) { perror("REQBUFS cap"); return -1; }
    unsigned n = rb.count < NCAP ? rb.count : NCAP;
    for (unsigned i = 0; i < n; i++) {
        struct v4l2_plane pl[1]; struct v4l2_buffer b;
        memset(&b, 0, sizeof b); memset(pl, 0, sizeof pl);
        b.type = rb.type; b.memory = V4L2_MEMORY_MMAP; b.index = i; b.length = 1; b.m.planes = pl;
        if (xioctl(D.fd, VIDIOC_QUERYBUF, &b)) { perror("QUERYBUF cap"); return -1; }
        D.cap[i] = mmap(NULL, pl[0].length, PROT_READ|PROT_WRITE, MAP_SHARED, D.fd, pl[0].m.mem_offset);
        D.caplen[i] = pl[0].length;
        memset(&b, 0, sizeof b); memset(pl, 0, sizeof pl);
        b.type = rb.type; b.memory = V4L2_MEMORY_MMAP; b.index = i; b.length = 1; b.m.planes = pl;
        if (xioctl(D.fd, VIDIOC_QBUF, &b)) { perror("QBUF cap"); return -1; }
    }
    int t = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    if (xioctl(D.fd, VIDIOC_STREAMON, &t)) { perror("STREAMON cap"); return -1; }
    return 0;
}

/* ---------- M21S (MM21 分块, 单平面) -> NV12 ---------- */
static int m21s_to_nv12(const unsigned char *src, size_t srclen, unsigned char *dst)
{
    unsigned W = D.cw, H = D.ch;
    size_t need = (size_t)W * H * 3 / 2;
    if (srclen < need) return -1;
    if (W % 16 || H % 32) return -1;
    size_t off = 0;
    for (unsigned ty = 0; ty < H / 32; ty++) {
        for (unsigned tx = 0; tx < W / 16; tx++) {
            const unsigned char *t = src + off; off += 512;
            for (unsigned r = 0; r < 32; r++)
                memcpy(dst + (size_t)(ty * 32 + r) * W + tx * 16, t + r * 16, 16);
        }
    }
    /* chroma: 每个 tile 16 行 × 16 字节(8 个 UV 对)，覆盖 16x32 像素,
     * 与 luma tile 数量一致 (libyuv MM21->NV12 的做法) */
    for (unsigned ty = 0; ty < H / 32; ty++) {
        for (unsigned tx = 0; tx < W / 16; tx++) {
            const unsigned char *t = src + off; off += 256;
            for (unsigned r = 0; r < 16; r++)
                memcpy(dst + (size_t)W * H + (size_t)(ty * 16 + r) * W + tx * 16, t + r * 16, 16);
        }
    }
    return 0;
}

static FILE *y4m;
static unsigned long frames_out;
static int y4m_header;

static void write_y4m_frame(const unsigned char *nv12)
{
    if (!y4m) return;
    unsigned W = D.cw, H = D.ch, pw = D.pw, ph = D.ph;
    if (!y4m_header) {
        fprintf(y4m, "YUV4MPEG2 W%u H%u F30:1 Ip A0:0 C420jpeg\n", pw, ph);
        y4m_header = 1;
    }
    fwrite("FRAME\n", 1, 6, y4m);
    for (unsigned r = 0; r < ph; r++)
        fwrite(nv12 + (size_t)r * W, 1, pw, y4m);
    /* UV interleaved -> planar U then V (只看可见区) */
    size_t n = (size_t)(pw / 2) * (ph / 2);
    unsigned char *u = malloc(n), *v = malloc(n);
    if (!u || !v) { free(u); free(v); return; }
    const unsigned char *uv = nv12 + (size_t)W * H;
    size_t k = 0;
    for (unsigned r = 0; r < ph / 2; r++) {
        const unsigned char *row = uv + (size_t)r * W;
        for (unsigned c = 0; c < pw / 2; c++) { u[k] = row[c*2]; v[k] = row[c*2+1]; k++; }
    }
    fwrite(u, 1, n, y4m);
    fwrite(v, 1, n, y4m);
    free(u); free(v);
    frames_out++;
}

int main(int argc, char **argv)
{
    const char *dev = "/dev/video3";
    const char *inpath = NULL, *outpath = NULL;
    int ai = 1;
    while (ai < argc) {
        if (!strcmp(argv[ai], "-d") && ai + 1 < argc) { dev = argv[++ai]; ai++; }
        else if (argv[ai][0] == '-') { fprintf(stderr, "unknown option %s\n", argv[ai]); return 1; }
        else if (!inpath) inpath = argv[ai++];
        else if (!outpath) outpath = argv[ai++];
        else ai++;
    }
    if (!inpath) { fprintf(stderr, "usage: %s [-d dev] in.h264 out.y4m\n", argv[0]); return 1; }

    struct stat st;
    if (stat(inpath, &st)) { perror("stat"); return 1; }
    FILE *f = fopen(inpath, "rb");
    if (!f) { perror("open input"); return 1; }
    unsigned char *data = malloc(st.st_size);
    if (fread(data, 1, st.st_size, f) != (size_t)st.st_size) { perror("read"); return 1; }
    fclose(f);

    struct frame *fr = malloc(sizeof(*fr) * 4096);
    int nf = split_frames(data, st.st_size, fr, 4096);
    fprintf(stderr, "input %ld bytes, %d frames\n", (long)st.st_size, nf);
    if (nf <= 0) return 1;

    D.fd = open(dev, O_RDWR | O_NONBLOCK);
    if (D.fd < 0) { perror("open device"); return 1; }

    struct v4l2_event_subscription sub;
    memset(&sub, 0, sizeof sub); sub.type = V4L2_EVENT_SOURCE_CHANGE;
    xioctl(D.fd, VIDIOC_SUBSCRIBE_EVENT, &sub);
    memset(&sub, 0, sizeof sub); sub.type = V4L2_EVENT_EOS;
    xioctl(D.fd, VIDIOC_SUBSCRIBE_EVENT, &sub);

    /* OUTPUT: 0x0 也行，驱动自己按 SPS 更新 */
    struct v4l2_format fo;
    memset(&fo, 0, sizeof fo);
    fo.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    fo.fmt.pix_mp.width = 0; fo.fmt.pix_mp.height = 0;
    fo.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_H264;
    fo.fmt.pix_mp.num_planes = 1;
    fo.fmt.pix_mp.plane_fmt[0].sizeimage = 1 << 20;
    if (xioctl(D.fd, VIDIOC_S_FMT, &fo)) { perror("S_FMT out"); return 1; }

    /* 关键: S_FMT 之后关掉解码器压缩输出 (设早了无效) */
    struct v4l2_control ctl;
    memset(&ctl, 0, sizeof ctl);
    ctl.id = CID_COMPRESSED_MODE; ctl.value = 2; /* OFF */
    if (xioctl(D.fd, VIDIOC_S_CTRL, &ctl)) perror("set compressed OFF");

    /* capture 初值随便给, 事件后会重配 */
    if (cap_setup(640, 384)) return 1;
    if (out_setup()) return 1;

    if (outpath) {
        y4m = fopen(outpath, "wb");
        if (!y4m) { perror("open output"); return 1; }
    }

    int next = 0, reinit = 0, eos = 0;
    int q_full_warned = 0;
    long idle_loops = 0;

    for (;;) {
        /* 喂帧 */
        while (next < nf) {
            int slot = -1;
            for (int i = 0; i < NOUT; i++) if (!D.outq[i]) { slot = i; break; }
            if (slot < 0) break;
            if (reinit == 0 && next > 0) break; /* 等第一次 SOURCE_CHANGE 重配后再继续 */
            struct v4l2_plane pl[1]; struct v4l2_buffer b;
            memset(&b, 0, sizeof b); memset(pl, 0, sizeof pl);
            b.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE; b.memory = V4L2_MEMORY_MMAP;
            b.index = slot; b.length = 1; b.m.planes = pl;
            size_t l = fr[next].len < D.outlen[slot] ? fr[next].len : D.outlen[slot];
            memcpy(D.out[slot], fr[next].p, l);
            pl[0].bytesused = l;
            if (xioctl(D.fd, VIDIOC_QBUF, &b)) { perror("QBUF out"); break; }
            D.outq[slot] = 1; next++;
        }
        /* 全部喂完了且没有输出缓冲在跑 -> 停 */
        int pending = 0;
        for (int i = 0; i < NOUT; i++) pending += D.outq[i];
        if (next >= nf && pending == 0) { idle_loops++; if (idle_loops > 3) break; }
        else idle_loops = 0;
        if (!eos && next >= nf && pending == 0) {
            struct v4l2_decoder_cmd cmd;
            memset(&cmd, 0, sizeof cmd); cmd.cmd = V4L2_DEC_CMD_STOP;
            xioctl(D.fd, VIDIOC_DECODER_CMD, &cmd);
            eos = 1;
        }

        struct pollfd p = { .fd = D.fd, .events = POLLIN | POLLPRI };
        int r = poll(&p, 1, 2000);
        if (r < 0) { perror("poll"); break; }
        if (r == 0) {
            if (next >= nf) break;
            if (!q_full_warned) { fprintf(stderr, "timeout, no output\n"); q_full_warned = 1; }
            continue;
        }
        if (p.revents & POLLPRI) {
            struct v4l2_event ev;
            memset(&ev, 0, sizeof ev);
            if (!xioctl(D.fd, VIDIOC_DQEVENT, &ev)) {
                if (ev.type == V4L2_EVENT_SOURCE_CHANGE) {
                    reinit++;
                    struct v4l2_format g;
                    cap_stop_release();
                    memset(&g, 0, sizeof g);
                    g.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
                    if (xioctl(D.fd, VIDIOC_G_FMT, &g)) perror("G_FMT");
                    char s[5]; fourcc_str(g.fmt.pix_mp.pixelformat, s);
                    fprintf(stderr, "SOURCE_CHANGE -> G_FMT %s %ux%u\n", s,
                            g.fmt.pix_mp.width, g.fmt.pix_mp.height);
                    if (cap_setup(g.fmt.pix_mp.width, g.fmt.pix_mp.height)) break;
                }
            }
        }
        if (p.revents & POLLIN) {
            /* drain OUTPUT */
            for (;;) {
                struct v4l2_plane pl[1]; struct v4l2_buffer b;
                memset(&b, 0, sizeof b); memset(pl, 0, sizeof pl);
                b.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE; b.memory = V4L2_MEMORY_MMAP;
                b.length = 1; b.m.planes = pl;
                if (xioctl(D.fd, VIDIOC_DQBUF, &b)) { if (errno != EAGAIN) perror("DQBUF out"); break; }
                D.outq[b.index] = 0;
            }
            /* drain CAPTURE */
            for (;;) {
                struct v4l2_plane pl[1]; struct v4l2_buffer b;
                memset(&b, 0, sizeof b); memset(pl, 0, sizeof pl);
                b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE; b.memory = V4L2_MEMORY_MMAP;
                b.length = 1; b.m.planes = pl;
                if (xioctl(D.fd, VIDIOC_DQBUF, &b)) { if (errno != EAGAIN) perror("DQBUF cap"); break; }
                if (b.index < NCAP && D.cap[b.index]) {
                    if (D.pixfmt == V4L2_PIX_FMT_MT21S) {
                        unsigned char *nv12 = malloc((size_t)D.cw * D.ch * 3 / 2);
                        if (nv12 && m21s_to_nv12(D.cap[b.index], pl[0].bytesused, nv12) == 0)
                            write_y4m_frame(nv12);
                        free(nv12);
                    }
                    if (xioctl(D.fd, VIDIOC_QBUF, &b)) perror("QBUF cap again");
                }
            }
        }
    }

    if (y4m) fclose(y4m);
    fprintf(stderr, "done: fed %d/%d frames, output %lu frames, reinit %d\n",
            next, nf, frames_out, reinit);
    return frames_out ? 0 : 1;
}
