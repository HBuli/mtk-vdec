# mtkdec — MT6991 (mtk-vcodec v2) V4L2 硬件解码 + VA-API 驱动

> 完整的实现过程、思路、产物、效果与全部踩坑记录：[`docs/implementation.md`](docs/implementation.md)

2026-12-31。在平板容器里用 `/dev/video3`（stateful decoder）硬解 H.264 Annex-B → Y4M。

## 现状
- `mtkdec` 解 640x360 的 30 帧流，输出 30 帧 **640x360 Y4M**；可见区与 ffmpeg 软解**逐字节一致**。
- 编译（平板上）：`gcc -O2 -o mtkdec mtkdec.c`
- 使用：`./mtkdec [-d /dev/video3] in.h264 out.y4m`
- 实测：`./mtkdec samples/test_640x360_30f.h264 out.y4m` → 30 帧 640x360；可见区与 ffmpeg 软解逐字节一致。

## 仓库内容
- `mtkdec.c` —— 唯一源码，单文件 CLI
- `samples/test_640x360_30f.h264` —— 30 帧测试流（ffmpeg testsrc, libx264）
- `tools/mt21s2nv12.py` —— 早期用来校验 M21S tile 布局的 Python 版转换
- `docs/frame10.png` —— 硬解出的第 10 帧（经本程序转换）
- `docs/implementation.md` —— 整个项目的实现过程、思路与踩坑全记录

## 踩过的关键点（顺序很重要）
1. **解码器默认输出压缩帧 N12H（HyFBC）**。必须在 `OUTPUT S_FMT` **之后**把
   `V4L2_CID_VDEC_COMPRESSED_MODE = 0x00992013` 设为 `2`（OFF）。
   在 open 后立刻设无效（S_FMT 会重置），之后 `G_FMT` 返回 **M21S**（= MM21 单平面）。
2. **M21S 布局**：亮度 16x32 tile；色度每个 tile 为 16 行 × 16 字节（8 个 UV 对，覆盖 16x32 像素），
   tile 按光栅顺序排列；色度起点 = `bytesperline * 对齐高度`。tile 数与亮度相同。
3. **可见区**：`G_SELECTION(target=COMPOSE)` 给 640x360，`G_FMT` 给 640x384（对齐）。
   输出按 compose 矩形裁剪；384 底部 24 行是填充（驱动填 0，ffmpeg 填 128）。
4. **分辨率变化**：`VIDIOC_SUBSCRIBE_EVENT(SOURCE_CHANGE)` → `STREAMOFF(CAP)` → `REQBUFS(0)` →
   `S_FMT(CAP)` 重配 → `REQBUFS` → `QBUF` → `STREAMON`。
   初始 CAP S_FMT 传 640x384（头解析前驱动自己落在 64x64），事件后再用 G_FMT 的尺寸。
5. **切 H.264 帧**：按 VCL NAL（1/5）划分帧；哨兵不能用 0（第一个起始码就在 offset 0，用 0 当
   "未开始"会丢 SPS → 之后所有帧 `need_seq_header=1, fail=-1`）。
6. OUTPUT S_FMT 的 width/height 传 0x0 也可以，驱动按 SPS 自己更新。

## VA-API 驱动（`va/`）

`va/mtk_va.c` 单文件 VA-API 驱动，把 `/dev/video3` 的 V4L2 stateful 解码包成 VA-API
（H.264 VLD + HEVC Main VLD + AV1 Main VLD）。ffmpeg `-hwaccel vaapi` 解 1080p/640p 与软解 **NV12 逐字节一致**，Firefox/Zen 播三种格式均硬解。
用法、踩坑与浏览器现状见 [`va/README.md`](va/README.md)。

```sh
gcc -O2 -fPIC -shared -o mtk_va_drv_video.so va/mtk_va.c
LIBVA_DRIVER_NAME=mtk_va LIBVA_DRIVERS_PATH=$PWD ffmpeg -hwaccel vaapi -hwaccel_device /dev/dri/card0 -i in.h264 -f rawvideo -pix_fmt nv12 out.yuv
```

## 尚未做
- GStreamer 插件：`gst v4l2h264dec` 不认识 N12H / M21S，且 `extra-controls` 下发的时机偏早。
- VP9、HEVC Main10（10bit / P010H）。
- 直接给 Mali 采样 tile（省掉 CPU 重排）。

## 相关资料
- 下载的驱动源码：`~/_tmp_debug/mtkvcodec/`（mtk_vcodec_dec.c / vdec_fmt_* 等）
- 迭代测试程序：`~/_tmp_debug/vdec_test*.c`
- 转换脚本（Python 校验版）：`~/_tmp_debug/mt21s2nv12.py`
