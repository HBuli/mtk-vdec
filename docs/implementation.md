# MT6991 V4L2 硬件解码 → VA-API 驱动：实现过程与踩坑全记录

> 2026-12-31，MediaTek MT6991 平板（Arch Linux 容器）上从零写出一个可用的 VA-API 驱动。
> 本文记录**思路、实现、产物、效果和所有踩过的坑**，给后来的一条捷径。

## 0. 结果速览

| 项目 | 状态 |
|---|---|
| V4L2 stateful 硬解（`/dev/video3`） | H.264 / HEVC / AV1 跑通，640×360 与 1080p |
| VA-API 驱动（`va/mtk_va.c`，单文件） | H.264（ConstrainedBaseline/Main/High）、HEVC Main、AV1 Main VLD |
| ffmpeg `-hwaccel vaapi` | 与软解 **NV12 逐字节一致**（md5 见 §6） |
| Firefox / Zen 浏览器 | **硬解跑通**：H.264、HEVC、AV1 都能 `IsHardwareAccelerated=true` |
| Chromium | 走不通（Arch 打包 `use_vaapi=false`），已卸载 |

## 1. 背景与目标

设备：MT6991（MediaTek 旗舰 SoC）平板，Arch Linux 容器环境（ARM64）。

- 内核有 MTK 的 `mtk-vcodec` 驱动，暴露一个 **V4L2 stateful decoder**，设备节点 `/dev/video3`。
  - 名字的 `.card = platform:mt6991`，驱动 `mtk-vcodec-dec`。
  - OUTPUT 队列（输入码流）接受 H.264 / HEVC / VP9 / AV1。
  - CAPTURE 队列（解码输出）默认给 **N12H**（HyFBC 压缩帧），可以切到 **M21S**（MM21 单平面）、NV12 等。
- 容器里**没有 `/dev/dri/renderD128`**，只有一个要自己 `mknod` 出来的 `/dev/dri/card0`。
- 系统里 libva / ffmpeg / Firefox 都有，但**没有可用的 VA-API 驱动**。
- 目标：自己写一个 VA-API 驱动，把 `/dev/video3` 包成标准 VA-API，让 ffmpeg / 浏览器能硬解。

为什么值得做：MTK 的硬件解码器本身完整（支持 4K、多种格式），只是没有开源 VA-API
驱动。V4L2 stateful 接口又足够通用，理论上可以包成任何上层 API。

## 2. 思路：两条路线，一步步来

1. **先把 V4L2 跑通**：写一个最小 CLI（`mtkdec.c`），H.264 Annex-B 进 → Y4M 出，
   与 ffmpeg 软解逐字节对比。这一步验证了硬件真的能解、输出格式怎么处理。
2. **包成 VA-API**：`va/mtk_va.c`，把 VA-API 的调用序列翻译成 V4L2 的 ioctl。
   这是真正让 ffmpeg / Firefox 能用的东西。

## 3. 阶段一：最小 V4L2 解码器（`mtkdec.c`）

CLI：`mtkdec [-d /dev/video3] in.h264 out.y4m`，输出 Y4M（YCbCr 4:2:0）。

### 3.1 关键数据通路

```
open /dev/video3
  → S_FMT OUTPUT (H264)
  → S_FMT CAPTURE (NV12 先请求)
  → G_CTRL 查询 / S_CTRL 设置
  → REQBUFS(QBUF) OUTPUT + CAPTURE → STREAMON
  → 喂码流 → poll → DQBUF + QBUF 循环
```

### 3.2 这块硬件的格式坑（**非常重要，顺序不能乱**）

1. **CAPTURE 默认是压缩格式 N12H（HyFBC）**。
   必须在 `OUTPUT S_FMT` **之后**把
   `V4L2_CID_VDEC_COMPRESSED_MODE = 0x00992013` 设为 `2`（OFF）。
   在 `open()` 后立刻设无效（`S_FMT` 会把它重置）。
   之后 `G_FMT` 返回 **M21S**（= MM21 单平面），而不是 NV12。

2. **M21S 的布局**：亮度是 16×32 的 tile；色度每个 tile 是 16 行 × 16 字节
   （8 个 UV 对，覆盖 16×32 像素）；tile 按光栅顺序排列；
   **色度起点 = bytesperline × 对齐高度**；tile 数与亮度相同。
   写了个 Python 校验版 `tools/mt21s2nv12.py`，又写了个 C 版
   `m21s_to_surface()`，两者结果一致后才信。

3. **可见区**：`G_SELECTION(target=COMPOSE)` 给 640×360，
   `G_FMT` 给 640×384（对齐高度）。输出按 compose 矩形裁剪；
   384 底部 24 行是填充（驱动填 0，ffmpeg 填 128，不必管）。

4. **分辨率变化**：`VIDIOC_SUBSCRIBE_EVENT(SOURCE_CHANGE)` →
   `STREAMOFF(CAP)` → `REQBUFS(0)` → `S_FMT(CAP)` 重配 → `REQBUFS` →
   `QBUF` → `STREAMON`。初始 CAP `S_FMT` 传 640×384
   （头解析前驱动自己落在 64×64），事件后再用 `G_FMT` 的真实尺寸。

5. **切 H.264 帧**：按 VCL NAL（1/5）切帧；**哨兵不能用 0**——
   第一个起始码就在 offset 0，用 0 当“未开始”就会丢 SPS →
   之后所有帧 `need_seq_header=1, fail=-1`。

6. OUTPUT `S_FMT` 的 width/height 传 0×0 也可以，驱动按 SPS 自己更新。

### 3.3 结果

`./mtkdec samples/test_640x360_30f.h264 out.y4m` → 30 帧 640×360 Y4M，
可见区与 ffmpeg 软解逐字节一致。`docs/frame10.png` 是硬解出的第 10 帧。

## 4. 阶段二：VA-API 驱动（`va/mtk_va.c`）

单文件，4900+ 行（含 HEVC/AV1 的码流合成）。编译：

```sh
gcc -O2 -fPIC -shared -o mtk_va_drv_video.so va/mtk_va.c
```

加载：`LIBVA_DRIVER_NAME=mtk_va LIBVA_DRIVERS_PATH=$HOME/mtk-va`，
驱动文件名必须是 `mtk_va_drv_video.so`。

### 4.1 架构

```
libva 客户端 (ffmpeg / Firefox)
   │  vaBeginPicture / vaRenderPicture / vaEndPicture / vaSyncSurface / vaExportSurfaceHandle
   ▼
mtk_va.c
   ├─ 每个 VAContext 一个 /dev/video3（stateful decoder）
   ├─ 每帧：VA 参数 → 合成 Annex-B / OBU 码流 → 喂 V4L2 OUTPUT
   ├─ capture 回帧：按 timestamp 里的 seq 找回对应的 VASurfaceID
   │   → M21S 转 NV12 → 拷进 surface 的 dma-buf（/dev/dma_heap/system）
   └─ vaExportSurfaceHandle → DRM_PRIME_2（NV12, linear）
```

要点：

- **surface 内存**用 `/dev/dma_heap/system` 分配（`dma_heap_alloc()`），
  mmap 出来自己读写，同时留 fd 给导出。
- **VAImage** 走 memcpy；`vaDeriveImage` 借用 surface 内存。
- **vaSyncSurface**：poll V4L2；等不到就 `DEC_CMD_STOP` 硬冲（后再重建）。
- **驱动初始化符号**：`__vaDriverInit_1_24`（libva 2.24），
  并为 1_14 ~ 1_23 设了 alias，方便旧 libva。
- libva 加载驱动时会调 `vaGetDriverNames()`，KMS 认证失败也无妨
  （`vaGetDriverNames() failed with operation failed` 这条日志可以忽略）。

### 4.2 数据通路时间线（H.264）

`vaRenderPicture` 收集四类 buffer：
`VAPictureParameterBufferH264`、`VASliceParameterBufferH264`、
`VASliceDataBufferType`、`VAIQMatrixBufferH264`。

`vaEndPicture` 时：

1. 从 `VAPictureParameterBufferH264` **合成 SPS / PPS**（VA 不给原始参数集字节！）。
2. 参数集变化或关键帧时重发 SPS/PPS，再拼各 slice 的 NALU（Annex-B 起始码）。
3. 整帧作为一个 AU 喂进 V4L2 OUTPUT 队列，**timestamp 里塞 seq**。
4. 把 surface 标成 pending：`seq ↔ surface id`。

capture 出来时：

5. 按 timestamp 解出 seq → 找到 pending 的 surface → `M21S → NV12` 拷进去。
6. `vaSyncSurface` 等它完成。

### 4.3 H.264 参数集合成

VA 的 `VAPictureParameterBufferH264` 给了 `seq_parameter_set_id`、profile、
多维尺寸、`frame_mbs_only_flag`、`chroma_format_idc` 等，但**没有** SPS/PPS 的原始字节。
所以驱动必须自己写 bit writer 合成：

- SPS：profile/level、尺寸、`log2_max_frame_num`、`pic_order_cnt_type`、DPB 大小……
- **VUI 的 `max_num_reorder_frames` 必须写 0**（以及 `bitstream_restriction_flag` 等）。
  这是本驱动**最重要的坑之一**：
  - 写 `num_ref_frames` 时，V4L2 解码器会把帧攒在内部 DPB 里等更多输入；
  - 而 ffmpeg 调 `vaSyncSurface` 等首帧 → 互相等待；
  - 3 秒超时后只能 `DEC_CMD_STOP` 硬冲，冲一次参考链就毁，最后一两帧错。
  - 写 0：解码器按**解码序**出帧，显示重排交给上层（VA 本身没有 reorder 需求）。

### 4.4 HEVC（Main）

`08bd50a`：在 H.264 管线上扩：

- `S_FMT` 的 OUTPUT 像素格式按 profile 切 `V4L2_PIX_FMT_HEVC`。
- VPS / SPS / PPS 由 `VAPictureParameterBufferHEVC` 合成（nal 类型 32/33/34），
  在关键帧或参数变化时重发；`VASliceParameterBufferHEVC.slice_data_size` 切 slice 数据。
- `num_short_term_ref_pic_sets > 0` 的码流直接拒（VA 只给个数不给内容）→ 回落软解。
- **`sps_max_num_reorder_pics` 也写 0**（`9f400e8`）：同 H.264 的 VUI，写 DPB 上界时
  Firefox 解完一两帧就 `vaSyncSurface` 等首帧 → `sync wait ... stall` → 报
  `vaSyncSurface failed`。写 0 后 ffmpeg 逐字节比对仍一致，Firefox 播 HEVC 无 stall。

### 4.5 AV1（Main）

`2ef121c` + `d7dded2`，最费劲的一块。做法：

- **码流合成**：从 `VADecPictureParameterBufferAV1` 合成
  sequence header（KEY 帧时）+ `OBU_FRAME`（帧头 + tile group）。
  tile 数据来自累积的 `VASliceDataBufferType`，用
  `VASliceParameterBufferAV1` 的 `slice_data_offset / slice_data_size` 定位。
  这部分位流合成代码来自开源项目 **dmd**（Apache-2.0），经裁剪合并进单文件。
- **V4L2 像素格式是 MTK 私有 fourcc**：**`AV10`（0x30315641）**。
  主线 `videodev2.h` 里的 `V4L2_PIX_FMT_AV1 = AV01`（0x31305641）MTK 驱动不认，
  `S_FMT` 返回 0 但 `G_FMT` 回读会静默变成 H.264 → 日志里全是 H264 解码实例。
- **DPB 刷新两趟**（照 dmd 的做法）：
  - **像素趟**：refresh 写 0，`disable_frame_end_update_cdf` 强制 1 送出；
  - **DPB 趟**：下一帧 `vaEndPicture` 开头，用“本帧 `ref_frame_map` 与上一帧的差分”
    反算出上一帧真实的 refresh，重发上一帧并还原 endupd 真值。
  - 顺序：**先 build 本帧 → 再发上一帧的修复趟 → 最后送本帧像素趟**。
    反了会丢帧（前期症状：帧对不上、refs not resolvable）。
- **全刷帧（KEY+show / SWITCH）没有 refresh 字段**：构建时要清
  `dpb->last_refresh_bitpos = -1`，否则 stale 偏移会在 KEY 帧头里乱改 8 位。
  症状很典型：**第一个 GOP 全对，从第二个 KEY 帧起所有帧都错**（我们这里是第 20 帧起）。
- **`ctx->max_profiles` 要改 5**。驱动 `vaQueryConfigProfiles` 返回 5 个 profile，
  但 `ctx->max_profiles` 还是 4 时，Firefox 的 `vaapitest` 只查了前 4 个 → AV1 拿不到
  `CODEC_HW_DEC_AV1` 位（`VAAPI_HWCODECS=4112` 而非 `5136`）→
  `FFmpegVideoDecoder` 选 `IsHardwareAccelerated=false`。

### 4.6 时序与 EOS 排水

- **EOS 排水**：`DEC_CMD_STOP` 之后 `DQBUF` 可能返回 `EPIPE`，
  且最后一帧时间戳可能为 0；要能兜底把最后一帧归给唯一 pending 的 surface，
  并停止重复尝试 DQBUF（否则死循环）。
- **seq 映射**：内部 seq 递增，时间戳只用来当身份，不用来算时间。
- `vaSyncSurface` 里如果 3 秒没回帧 → `DEC_CMD_STOP` 硬冲（并记日志）。

### 4.7 两个容易踩的 API 细节

- **VA 的 `*num` 参数是输出语义**。`vaQueryConfigProfiles / vaQueryConfigEntrypoints`
  的调用方可能传 0 进来要总数（Firefox 的 `vaapitest` 就这么干），
  不能把 `*num` 当缓冲区容量。
- 比对输出时，**两端都要用 `-pix_fmt nv12`**。如果 VA 端转 `yuv420p`，
  ffmpeg 的 nv12→yuv420p 转换与软解 yuv420p 输出并不逐字节相同（不是驱动的问题）。

## 5. 浏览器接入（Firefox / Zen）

这是从「ffmpeg 能用」到「浏览器能用」的最后一公里，门控层层叠叠：

### 5.1 必须过的门

| 门 | 症状 | 解法 |
|---|---|---|
| 软件 WebRender | `Hardware WebRender is off, VAAPI is disabled` | `gfx.webrender.all=true` + `gfx.webrender.software=false` |
| 加速判定 | `HARDWARE_VIDEO_DECODING` 被 `FEATURE_FAILURE_VIDEO_DECODING_TEST_FAILED` 屏蔽 | 包装 `/opt/zen-browser/gfxtest`（原件 `gfxtest.real`）：glx 子命令输出 `MESA_ACCELERATED→TRUE`、`RENDERER→Mesa -- virgl (Mali-G925-Immortalis MC12)`、`DRI_DRIVER→virgl`、`DRM_RENDERDEVICE→/dev/dri/card0` |
| EGL dma-buf 导入 | `DMABufSurface::UseDmaBufGL(): no EXT_image_dma_buf_import.` → `CreateImageVAAPI(): failed to get VideoFrameSurface` | `GALLIUM_DRIVER=llvmpipe`（Mesa llvmpipe 的 EGL 有这个扩展，virgl 没有） |
| 导出描述符形状 | `EGLImageKHR creation failed, EGL error EGL_BAD_PARAMETER` | `vaExportSurfaceHandle` 把 NV12 拆成**两层**：layer0 `DRM_FORMAT_R8`(0x20203852, offset 0)、layer1 `DRM_FORMAT_GR88`(0x38385247, offset uv_off)，共用一个 fd，linear/modifier 0 |
| profile 上报 | AV1 不生效 | `ctx->max_profiles = 5`（见 §4.5） |

### 5.2 环境与 prefs

```sh
export LIBVA_DRIVER_NAME=mtk_va
export LIBVA_DRIVERS_PATH=$HOME/mtk-va
export GALLIUM_DRIVER=llvmpipe
export MOZ_DISABLE_RDD_SANDBOX=1
```

`user.js`：
```
media.ffmpeg.vaapi.enabled=true
media.hardware-video-decoding.enabled=true
media.hardware-video-decoding.force-enabled=true
widget.dmabuf.enabled=true
widget.dmabuf.force-enabled=true
gfx.webrender.all=true
gfx.webrender.software=false
```

### 5.3 验证方法

- 日志模块名：`MOZ_LOG=FFmpegVideo:5,Dmabuf:5`（**就是 `Dmabuf`**，不是 DMABuf）。
- 出现 `FFmpegVideoDecoder, init, IsHardwareAccelerated=true` 且**没有**第二条
  `IsHardwareAccelerated=false`。
- 驱动日志 `MTKVA_LOG=/tmp/mtkva_zen.log` 里 `END pic` / `END av1` 持续增长。
- `Dmabuf` 日志出现 `plane 0 ... format 20203852 / plane 1 ... format 38385247`，
  无 EGL 报错。

> 注意：上面的 `gfxtest` 包装、环境变量、user.js 都在**临时 profile**里（`/tmp/zen_start.sh`、
> `/tmp/zenprof`），不是系统默认。平板重启后 `/tmp` 会清空，要重来一遍。

## 6. 验证结果

平台：MT6991 平板，libva 2.24，ffmpeg，Zen 1.26b（Firefox）。

| 格式 | 流 | 结果 |
|---|---|---|
| H.264 | 640×360 30 帧（ffmpeg/libx264） | VA-API 与软解 NV12 逐字节一致（md5 `14886916a51efa094b6f6f53740d4ca3`） |
| H.264 | 1920×1080 60 帧 | 一致（md5 `fca396d0ce35bee75bc2046067c2e8a1`） |
| HEVC Main | 640×360 30 帧 x265 | 一致（md5 `35e79c2b…`） |
| HEVC Main | 1920×1080 30 帧 x265 | 一致（md5 `e6be15608a09c43a42e467880dc8c224`） |
| AV1 Main | 640×360 30 帧 libaom | 一致（md5 `8da0e65877bd71bd6e8b1635a07a1420`） |

Firefox/Zen：
- H.264 / HEVC / AV1 都是 `IsHardwareAccelerated=true`，驱动 `END`/`END av1` 日志持续增长。
- AV1 在 Zen 里实播画面正常（用户确认）。

## 7. 踩坑总表（现象 → 原因 → 解法）

| # | 现象 | 原因 | 解法 |
|---|---|---|---|
| 1 | CAPTURE 全是压缩帧，直接读出来是垃圾 | 默认输出 N12H（HyFBC） | OUTPUT S_FMT 之后 `VIDIOC_S_CTRL V4L2_CID_VDEC_COMPRESSED_MODE=2`（OFF） |
| 2 | 解码输出格式不对/花屏 | M21S（MM21）有 tile 布局 | 按 16×32 tile 转换，色度起点 `bytesperline*对齐高度`；Python 校验后在 C 里实现 |
| 3 | 画面底部多出 24 行、右侧脏 | 忘了按 `G_SELECTION(COMPOSE)` 裁剪 | 按 compose 矩形裁剪可见区 |
| 4 | 分辨率变化后卡死 | 没处理 SOURCE_CHANGE 事件 | 订阅事件，STREAMOFF→REQBUFS(0)→S_FMT→REQBUFS→QBUF→STREAMON |
| 5 | 从第一帧起就 `need_seq_header=1, fail=-1` | 帧切分的哨兵用了 0，但首个起始码就在 offset 0 | 用 -1 之类非 0 哨兵 |
| 6 | ffmpeg 卡在 `vaSyncSurface`，3 秒后 `DEC_CMD_STOP`，尾帧错 | SPS VUI `max_num_reorder_frames` 写成了 `num_ref_frames`，解码器在 DPB 里攒帧 | 写 0（解码序输出，重排交给上层） |
| 7 | `vaQueryConfigProfiles` 调用方传 0 结果不对 | 把 `*num` 当缓冲区容量了 | `*num` 一律是输出语义 |
| 8 | 最后一帧丢/超时 | `DEC_CMD_STOP` 后 DQBUF 返回 `EPIPE`，末帧时间戳为 0 | 兜底把最后一帧归给唯一 pending surface，停止重复 DQBUF |
| 9 | HEVC 花屏/报错 | 按 H.264 思路合成的参数集；DPB 上界用源流值 | 合成 VPS/SPS/PPS；`sps_max_num_reorder_pics=0`；`num_short_term_ref_pic_sets>0` 直接拒绝 |
| 10 | 浏览器 `vaapitest` 说没有硬解 | 未伪造 glxtest 输出 → gfxInfo `mIsAccelerated=false` | 包装 `gfxtest`，伪造 `MESA_ACCELERATED=TRUE`、`RENDERER`、`DRI_DRIVER`、`DRM_RENDERDEVICE` |
| 11 | Firefox 解了一两帧就失败 | virgl EGL 缺 `EGL_EXT_image_dma_buf_import` | `GALLIUM_DRIVER=llvmpipe`（但要用 10 的包装骗过加速判定） |
| 12 | `EGLImageKHR creation failed, EGL error EGL_BAD_PARAMETER` | Firefox 把 `num_layers` 当作平面数，单层 NV12 两层平面不行 | 导出两层 `R8` + `GR88`，各 1 平面、同一个 fd |
| 13 | AV1 完全解不了，日志里是 H.264 实例 | 用了主线 `V4L2_PIX_FMT_AV1` = `AV01`，MTK 驱动不认 | 用 MTK 私有 `AV10`（0x30315641） |
| 14 | AV1 帧序/画面从第二帧起错 | DPB 刷新与修复趟的时序不对 | 先 build 本帧 → 上一帧修复趟 → 送本帧像素趟 |
| 15 | AV1 第一个 GOP 对、第二个 KEY 起全错 | 全刷帧没有 refresh 字段，stale 的 `last_refresh_bitpos` 被拿来改 8 位 | 全刷帧构建时清 `last_refresh_bitpos = -1` |
| 16 | Firefox 里 AV1 仍显示软解 | `max_profiles=4` 只遍历了 4 个 profile，AV1 位丢失 | `ctx->max_profiles=5` |
| 17 | 比对总是不一致 | VA 端转成 yuv420p 了 | 两端都 `-pix_fmt nv12` 再比 md5 |
| 18 | Chromium 不调驱动 | Arch 打包 `use_vaapi=false`，二进制里没有 VA-API 代码 | 无解，已卸载 Chromium |

## 8. 复现步骤

```sh
# 1) 编译驱动
gcc -O2 -fPIC -shared -o mtk_va_drv_video.so va/mtk_va.c
mkdir -p ~/mtk-va && cp mtk_va_drv_video.so ~/mtk-va/

# 2) ffmpeg 验证
export LIBVA_DRIVER_NAME=mtk_va LIBVA_DRIVERS_PATH=$HOME/mtk-va
ffmpeg -v error -y -hwaccel vaapi -hwaccel_device /dev/dri/card0 \
  -i t640.h264 -f rawvideo -pix_fmt nv12 va.yuv
ffmpeg -v error -y -c:v h264 -i t640.h264 -f rawvideo -pix_fmt nv12 sw.yuv
md5sum va.yuv sw.yuv

# 3) 浏览器（Firefox/Zen）见 §5
```

调试：`MTKVA_LOG=/tmp/mtkva.log`（或 `stderr`）打开驱动日志。
设备：`MTKVA_DEV=/dev/video3`（默认）。

## 9. 仓库内容

| 路径 | 说明 |
|---|---|
| `mtkdec.c` | 最小 V4L2 stateful 解码 CLI（H.264 → Y4M） |
| `va/mtk_va.c` | 单文件 VA-API 驱动（H.264 / HEVC / AV1） |
| `va/README.md` | 驱动用法、踩坑与浏览器配方 |
| `docs/implementation.md` | 本文 |
| `docs/frame10.png` | 硬解出的第 10 帧（mtkdec 转换后） |
| `samples/test_640x360_30f.h264` | 30 帧 H.264 测试流 |
| `tools/mt21s2nv12.py` | 早期 M21S tile 布局的 Python 校验版 |

## 10. 已知限制与后续

- **未做**：VP9、HEVC Main10（需要 10bit capture 格式转换）、`vaPutSurface`。
- GStreamer 插件：`gst v4l2h264dec` 不认识 N12H/M21S，且 `extra-controls` 下发时机偏早。
- 直接给 Mali 采样 tile（省掉 CPU 重排）。
- 浏览器配方是全临时（`/tmp`），重启需重建；没写进系统默认。
- AV1 位流合成代码来自 dmd（Apache-2.0），仅覆盖 Main profile 的常见码流；
  `num_short_term_ref_pic_sets > 0` 等罕见特性会拒绝（回落软解）。

## 11. 提交历史

```
d7dded2 va: bump max_profiles to 5 so avapitest reports AV1 HW decode
2ef121c va: add AV1 Main VLD decode (OBU synthesis + DPB refresh two-pass); use MTK AV10 fourcc
9f400e8 va: HEVC SPS max_num_reorder_pics=0 — avoids Firefox vaSyncSurface deadlock
08bd50a va: add HEVC Main VLD decode (VPS/SPS/PPS synthesis from VA picture params; V4L2 FMT_HEVC)
050cf4e va: export NV12 as two DRM layers (R8+GR88) for Firefox DMABufSurfaceYUV; document working Firefox recipe
eae6d9d va/README: 补 Firefox 实测：关掉 gfx.webrender.software 后硬解被调用，卡在 virgl 缺 EGL_EXT_image_dma_buf_import
436b2ed va: 单文件 VA-API 驱动（V4L2 stateful → VA-API, H.264）；query 计数改输出语义
6f4a81a mtkdec: MT6991 V4L2 hardware H.264 decoder demo (MT21S->NV12, Y4M output)
```

## 12. 致谢与许可

- AV1 OBU / 位流合成部分基于 **dmd** 项目（Apache-2.0）。
- 其余代码为本项目原创，仅作参考；硬件、内核「按现状提供」，使用风险自负。
