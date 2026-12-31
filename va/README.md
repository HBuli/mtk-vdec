# va/mtk_va.c — MT6991 V4L2 stateful → VA-API 驱动

单文件 VA-API 驱动：把 `/dev/video3`（`mtk-vcodec-dec`，stateful H.264/HEVC/AV1）包成 VA-API，
供 ffmpeg / mpv / Firefox 等 VA-API 客户端使用。H.264、HEVC Main、AV1 Main VLD 可用；VP9、HEVC Main10 未做。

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
5. `vaQueryConfigProfiles` 暴露 H.264（ConstrainedBaseline / Main / High）和
   HEVC Main，entrypoint 只有 VLD。HEVC 的 VPS/SPS/PPS 是驱动按
   `VAPictureParameterBufferHEVC` 重新合成的（VA 不给原始参数集字节）；
   `num_short_term_ref_pic_sets > 0` 时直接拒（VA 只给个数不给内容）。

## 浏览器现状（2026-12-31 平板实测）

| 浏览器 | 结论 |
|---|---|
| Arch chromium 159 | 该包 `use_vaapi=false` 编译，二进制里没有 VA-API 代码，走不了本驱动 |
| Firefox/Zen 1.26b | **硬解跑通**（见下） |

### Firefox（Zen）+ 本驱动的打通配方（临时 profile，未写进系统默认）

环境：
- `LIBVA_DRIVER_NAME=mtk_va` `LIBVA_DRIVERS_PATH=$HOME/mtk-va` `MOZ_DISABLE_RDD_SANDBOX=1`
- `GALLIUM_DRIVER=llvmpipe`：virgl 的 EGL 没有 `EGL_EXT_image_dma_buf_import`，
  FFmpeg 的 `CreateImageVAAPI → DMABufSurfaceYUV::CreateTexture` 必须它；
  llvmpipe 有。代价是 GL 变软件，得靠下面的 gfxtest 包装骗过 gfxInfo 的
  `mIsAccelerated` 判定（`RENDERER` 里带 `llvmpipe` / `softpipe` 会被判成 false）。
- 包装 `/opt/zen-browser/gfxtest`（`gfxtest.real` 是原件）：glx 子命令输出里
  `MESA_ACCELERATED→TRUE`、`RENDERER→Mesa -- virgl (Mali-G925-Immortalis MC12)`、
  `DRI_DRIVER→virgl`、`DRM_RENDERDEVICE→/dev/dri/card0`；
  否则 `HARDWARE_VIDEO_DECODING` 被 `FEATURE_FAILURE_VIDEO_DECODING_TEST_FAILED` 屏蔽。
- user.js：
  `media.ffmpeg.vaapi.enabled=true`、`media.hardware-video-decoding.enabled=true`、
  `media.hardware-video-decoding.force-enabled=true`、
  `widget.dmabuf.enabled=true`、`widget.dmabuf.force-enabled=true`、
  `gfx.webrender.all=true`、`gfx.webrender.software=false`
  （`gfx.webrender.software=true` 会把合成钉在软件 WebRender →
  `Hardware WebRender is off, VAAPI is disabled`）。

驱动侧必须导出的描述符形状（Firefox 的 `ImportPRIMESurfaceDescriptor` 把
`num_layers` 当平面数、每层只取 `offset[0]/pitch[0]`）：NV12 要拆成
**两层** `layers[0].drm_format=DRM_FORMAT_R8(0x20203852) offset 0`、
`layers[1].drm_format=DRM_FORMAT_GR88(0x38385247) offset uv_off`，各 1 平面、
同一个 object fd（linear，modifier 0）。若按常规 VA 写法出 1 层 NV12 两平面，
Firefox 会以 NV12 出单平面 EGL attribs → `EGLImageKHR creation failed,
EGL bad parameter` → `CreateImageVAAPI(): failed to get VideoFrameSurface`。

验证（`MOZ_LOG=FFmpegVideo:5,Dmabuf:5`，日志模块名就是 `Dmabuf`）：
- `FFmpegVideoDecoder, init, IsHardwareAccelerated=true` 且**没有**第二条
  `IsHardwareAccelerated=false`；驱动日志 `/tmp/mtkva_zen.log` 的 `cap PIX seq`
  持续推进；
- `Dmabuf` 日志出现 `ImportSurfaceDescriptor ... plane 0 fd ... format 20203852 /
  plane 1 ... format 38385247`，无 EGL 报错。


## HEVC（H.265）支持

解码管线和 H.264 共用（V4L2 状态解码 `/dev/video3`、dmabuf surface、Firefox
两层 R8/GR88 描述符导出）。差异只有两处：

- `v4l2_init` 的 `S_FMT` 像素格式按 profile 切到 `V4L2_PIX_FMT_HEVC`；
- 码流组装：从 `VAPictureParameterBufferHEVC` 合成 VPS/SPS/PPS（nal 类型 32/33/34）
  再拼 slice；keyframe 或参数变化时重发参数集。`VASliceParameterBufferHEVC` 的
  `slice_data_size` 切 slice 数据。

已验证（平板，ffmpeg `-hwaccel vaapi`）：
- 640x360 30 帧 Main（x265，B 帧）与软解 NV12 逐字节一致（md5 35e79c2b…）；
- 1920x1080 30 帧 Main 与软解一致（md5 e6be1560…），驱动日志 `END pic` 计数 30。

**HEVC 也要把 `sps_max_num_reorder_pics` 写 0**（与 H.264 的 VUI 同理）：写 DPB 上界时
Firefox 解完一两帧就 `vaSyncSurface` 等首帧，而解码器还在 DPB 里攒帧 → 互等 3 秒后
`DEC_CMD_STOP`，日志全是 `sync wait ... stall`，vaAPI 报 `vaSyncSurface failed`。
写 0 后 ffmpeg 逐字节比对仍一致（x265 含 B 帧流 md5 35e79c2b…），Firefox 播 HEVC
`IsHardwareAccelerated=true`、无 stall（344 帧 `END pic`）。

限制：只暴露 HEVC Main（8bit 4:2:0）；Main10 需要 10bit capture 格式转换，未做；
`num_short_term_ref_pic_sets > 0` 的码流会拒绝（回落软解）。

## AV1 支持

- profile：`VAProfileAV1Profile0`；entrypoint 只有 VLD。`ctx->max_profiles` 必须同步改成 5，否则 Firefox 的 vaapitest 拿到 n=5 却只查前 4 个，AV1 拿不到 `CODEC_HW_DEC_AV1` 位（VAAPI_HWCODECS=4112 而不是 5136），FFmpegVideoDecoder 选 `IsHardwareAccelerated=false`。V4L2 侧 `S_FMT` 像素格式用
  **`V4L2_PIX_FMT_AV1` 的 MTK 取值 `AV10`（0x30315641）** —— 主线 videodev2.h 的
  `AV01`（0x31305641）驱动不认，`G_FMT` 回读会静默变成 H.264。
- 码流合成：从 `VADecPictureParameterBufferAV1` 合成 sequence header（KEY 帧时）+
  OBU_FRAME（帧头 + tile group），tile 数据来自 `VASliceDataBufferType` 累积缓冲，
  按 `VASliceParameterBufferAV1.slice_data_offset/size` 定位。
- DPB 刷新用两趟：像素趟 refresh 写 0、`disable_frame_end_update_cdf` 强制 1 送出；
  下一帧 EndPicture 开头先用「本帧 ref_frame_map 与上一帧的差分」反算出上一帧真实
  refresh，重发上一帧（DPB 趟）并还原 endupd 真值，然后才送本帧像素趟。
  修复趟必须在 build 本帧之后、送本帧像素之前（照 dmd `decode.c` 的时序）。
- 全刷帧（KEY+show_frame / SWITCH）没有 refresh 字段，构建时要**清掉上一帧的
  `last_refresh_bitpos`**，否则 stale 偏移会在 KEY 帧头里乱改 8 位，表现为首个 GOP
  正确、第二个 KEY 帧起全部画面错。
- 验证：`ffmpeg -hwaccel vaapi -hwaccel_device /dev/dri/card0 -i t640_av1.obu
  -f rawvideo -pix_fmt nv12 va.yuv` 与软解逐字节一致（640x360 30 帧 md5
  8da0e658…）。Firefox/Zen 播 AV1：`IsHardwareAccelerated=true`，驱动日志 END av1 持续增长。
