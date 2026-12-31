# va/mtk_va.c — MT6991 V4L2 stateful → VA-API 驱动

单文件 VA-API 驱动：把 `/dev/video3`（`mtk-vcodec-dec`，stateful H.264）包成 VA-API，
供 ffmpeg / mpv 等 VA-API 客户端使用。H.264 VLD 可用；HEVC/VP9/AV1 未做。

## 编译

```sh
gcc -O2 -fPIC -shared -o mtk_va_drv_video.so mtk_va.c
```

`LIBVA_DRIVER_NAME=mtk_va LIBVA_DRIVERS_PATH=$HOME/mtk-va` 即可加载
（libva 找 `mtk_va_drv_video.so`；也可按需改名为 `*_drv_video.so` 并放 `/usr/lib/dri/`）。

## 验证

```sh
# 输出 NV12 与软解逐字节比对（1080p 60 帧一致，md5 fca396d0…）
LIBVA_DRIVER_NAME=mtk_va LIBVA_DRIVERS_PATH=$HOME/mtk-va \
ffmpeg -v error -y -hwaccel vaapi -hwaccel_device /dev/dri/card0 \
  -i t1080.h264 -f rawvideo -pix_fmt nv12 va.yuv
ffmpeg -v error -y -c:v h264 -i t1080.h264 -f rawvideo -pix_fmt nv12 sw.yuv
md5sum va.yuv sw.yuv
```

注意比对时两端都用 `-pix_fmt nv12`；如果 VA 端转 `yuv420p`，ffmpeg 的 nv12→yuv420p
转换与软解 yuv420p 输出并不逐字节相同（不是驱动问题）。

## 调试

`MTKVA_LOG=/tmp/mtkva.log`（或 `stderr`）打开驱动日志。

## 踩过的坑（按重要性）

1. **SPS 里 VUI 的 `max_num_reorder_frames` 必须写 0**。写 `num_ref_frames` 时，
   解码器会把帧攒在 DPB 里等更多输入，而 ffmpeg 调 `vaSyncSurface` 等首帧 → 互相等待，
   3 秒后只能 `DEC_CMD_STOP` 硬冲，冲一次参考链就毁，最后一两帧错。
   改成 0：解码器按解码序出帧，显示重排交给上层。
2. **VA 的 `*num` 参数是输出语义**。`vaQueryConfigProfiles/Entrypoints` 调用方可能传
   0 进来要总数（Firefox 的 `vaapitest` 就这么干），不能把 `*num` 当缓冲区容量。
3. **EOS 排水**：`DEC_CMD_STOP` 之后 `DQBUF` 可能返回 `EPIPE`，且最后一帧时间戳可能为 0；
   要能兜底把最后一帧归给唯一 pending 的 surface，并停止重复尝试 DQBUF。
4. 帧时长/时间戳要用调用方 surface 的 seq 映射（内部 seq 递增，时间戳只作身份）。
5. `vaQueryConfigProfiles` 只暴露 H.264（ConstrainedBaseline / Main / High），
   entrypoint 只有 VLD。

## 浏览器现状（2026-12-31 平板实测）

| 浏览器 | 结论 |
|---|---|
| Arch chromium 159 | 该包 `use_vaapi=false` 编译，二进制里没有 VA-API 代码，走不了本驱动 |
| Firefox/Zen | `mfxtest vaapi` 探针经本驱动返回 `VAAPI_SUPPORTED TRUE`。默认 pref 里 `gfx.webrender.software=true` 会把合成钉在软件 WebRender → `FFMPEG: Hardware WebRender is off, VAAPI is disabled`。把 `gfx.webrender.software=false` + `gfx.webrender.all=true` 后 about:support 变 `Compositing: WebRender`（硬件），FFmpeg 真的来调本驱动（驱动日志有 `END pic ... cap PIX`）。**新卡点**：`CreateImageVAAPI(): failed to get VideoFrameSurface`，GFX 日志 `DMABufSurface::UseDmaBufGL(): no EXT_image_dma_buf_import.` —— virgl 的 EGL 没有 dma-buf 导入扩展，FFmpeg 拿不到可用的 DMABufSurface，退回软件解码 |

在 Zen 上做过的临时绕过（临时 profile，不影响正常浏览）：
- 用 python 包装 `/opt/zen-browser/gfxtest`（备份原文件为 `gfxtest.real`）把 `glxtest`
  输出的 `MESA_ACCELERATED` 改成 `TRUE` 并补 `DRM_RENDERDEVICE=/dev/dri/card0`；
- 启动时带 `LIBVA_DRIVER_NAME=mtk_va LIBVA_DRIVERS_PATH=~/mtk-va MOZ_DISABLE_RDD_SANDBOX=1`。
- 结果仍被软件 WebRender 的硬件解码门槛挡住（`about:support` → Compositing: WebRender (Software)）。
