# Real-Device Verification & Benchmarks (Radxa Cubie A5E)

Test environment:
- **Board**: Radxa Cubie A5E (Allwinner A527 / sun55i, 8× Cortex-A55, Mali-G57 MC1, 3.8 GiB RAM, no swap)
- **OS**: Debian 13 (Trixie) arm64
- **Kernel**: `6.6.98-2-aw2607` (Radxa official BSP kernel, `sunxi_ve` + `panfrost`)
- **Mesa**: `25.0.7-2+deb13u1` (GLES 3.1 / EGL 1.5)
- **Vendor package**: `libcedarc-dev 1.0.5`
- **libva**: `2.22.0-3` (VA-API 1.22)

## 1. Official Unmodified Debian Chromium 156 (`156.0.8078.159`)

Flags: `/etc/chromium.d/sunxi-cedar-vaapi` (`--ozone-platform=wayland --use-gl=angle --use-angle=gles --ignore-gpu-blocklist --enable-gpu-rasterization --enable-zero-copy --enable-features=VaapiVideoDecodeLinuxGL --disable-features=Vulkan`)

### H.264 720p30/60 playback (`test_720p.mp4`)
- **WebGL2 renderer**: `ANGLE (Mesa, Mali-G57 (Panfrost), OpenGL ES 3.1)`
- **CDP `<video>` + `<canvas>` pixel check**: `1280x720`, `totalFrames=228`, `droppedFrames=2`, sampled RGB bars `[0,0,255]`, `[255,0,0]`, `[0,255,255]` (full color, no green screen).
- **`cedar-vad` journal**:
  ```text
  cedar-vad: ResetVideoDecoder done (no_pic=0)
  cedar-vad: session 1280x720 done: fps=60.0 aus=267 pics=265 delivered=265 zerocopy=0 copied=265 peak_held=0 peak_out=5 sync=0/0 evicted=0 errors=0 rebuilt=0 calls=1480 dec_ms=1672 copy_ms=268 (alloc=3 map=0 mem=258 sync=1) pool=260/5 deferred=0 no_pic=0
  ```
  - **265 / 265** decoded frames delivered (`sync=0/0`, `errors=0`, `evicted=0`)
  - dma-heap buffer pool hit rate: **98.1%** (`260/5`)

### HEVC (H.265) 720p30 playback (`test_hevc_720p.mp4`, `libx265`, `-tag:v hvc1`)
- **CDP `<video>` + `<canvas>` pixel check**: `1280x720`, `totalFrames=125`, `droppedFrames=3`, sampled RGB bars `[255,255,0]`, `[255,0,0]`, `[255,255,255]`, `[62,255,2]`, `[255,28,0]` (full color, no green screen).
- **`cedar-vad` journal**:
  ```text
  cedar-vad: ResetVideoDecoder done (no_pic=0)
  cedar-vad: session 1280x720 done: fps=32.5 aus=145 pics=144 delivered=144 zerocopy=0 copied=144 peak_held=0 peak_out=2 sync=0/0 evicted=0 errors=0 rebuilt=0 calls=780 dec_ms=422 copy_ms=139 (alloc=1 map=0 mem=134 sync=1) pool=142/2 deferred=0 no_pic=0
  ```
  - **144 / 144** decoded frames delivered (`sync=0/0`, `errors=0`, `evicted=0`)
  - dma-heap buffer pool hit rate: **98.6%** (`142/2`)

## 2. Stock Unpatched Debian FFmpeg 7.1.6 (`h264_720p.h264`, 90 frames)

| Mode | Wall Time | Client User CPU | Client Sys CPU | `cedar-vad` Result |
| --- | --- | --- | --- | --- |
| Software decode (`ffmpeg -i ... -f null -`) | 0.806 s | 1.793 s | 0.174 s | N/A |
| Hardware decode (`-hwaccel vaapi`) | 2.067 s* | **0.707 s** (**2.5× less CPU**) | 0.267 s | `aus=90 pics=88 delivered=88`, `pool=77/11`, `errors=0` |

*\*Includes the ~500 ms EOS `vaSyncSurface` timeout on the final reordered frame (`token 1090`), because stock FFmpeg does not call the private `cedar_va_flush` helper.*

- **Stock FFmpeg HEVC 720p30** (`test_hevc_720p.mp4`, 90 frames): `fps=77.5 aus=90 pics=89 delivered=89`, `pool=76/13`, `errors=0`.

## 3. Per-Frame Decode Regression (`va_client_frames`)

```text
ref frames=90 test frames=90 frame=1280x720
OK 90/90 frames byte-identical
cedar-vad: session 1280x720 done: fps=61.8 aus=90 pics=90 delivered=90 zerocopy=0 copied=90 peak_held=0 peak_out=24 sync=90/0 evicted=0 errors=0 rebuilt=0 calls=499 dec_ms=551 copy_ms=121 (alloc=14 map=0 mem=105 sync=0) pool=66/24 deferred=0 no_pic=0
```

### dma-heap Buffer Pool Impact (90-frame 720p H.264)

| Metric | Without pool (per-frame alloc/mmap) | With pre-mapped pool |
| --- | --- | --- |
| `copy_ms` | 250 ms (`alloc=43`, `map=13`, `sync=30`) | **109–121 ms** (`alloc=14`, `map=0`, `sync=0`) |
| Speedup | 1.0× | **~2.2× faster copy-out** |

## 4. `v0.1.5` Direct-Write, Daemon-Hosted Encode & ABI Checks

### Chromium 156 live H.264 720p60 (`SCM_RIGHTS` single-copy direct-write)
```text
cedar-vad: ResetVideoDecoder done (no_pic=0)
cedar-vad: session 1280x720 done: fps=37.6 aus=348 pics=173 delivered=173 zerocopy=0 copied=0 direct=173 peak_held=0 peak_out=0 sync=0/0 evicted=0 errors=0 rebuilt=0 calls=1913 dec_ms=1710 copy_ms=190 (alloc=0 map=0 mem=174 sync=15) pool=0/0 deferred=0 no_pic=0
```
- **Single-copy confirmed**: `direct=173`, `copied=0`, `pool=0/0`, `alloc=0`, `map=0`, `errors=0`, `evicted=0`
- **1080p NV12 single-copy microbenchmark**: `1.40 ms/frame` (CPU `memcpy`) vs `g2d_sunxi` failing with `G2D irq pending flag timeout` (`105 ms`, `rc=-1`).

### Daemon-hosted H.264 hardware encode (`cedar_drv_video.so` vendor-free)
- `ldd` / `strings` check on `cedar_drv_video.so`: **0** references to `libvencoder.so`, `libvdecoder.so`, or `libMemAdapter.so`.
- `ffmpeg -c:v h264_vaapi` 720p30 2s: `108 KB`, **`60/60`** valid H.264 frames (`ffprobe` + `ffmpeg` decode OK).
- Live 1080p encode session journal: `cedar-vad: enc session 1920x1088 done: frames=825`.
- **IOMMU churn stress test** (`free_phy_by_fd()` cleanup): **`200/200`** consecutive fresh dma-buf allocate / register / encode / unregister / close cycles, **0** `iommu` or `ion_alloc_get_phy` errors in `dmesg`.

### `libcedarc-dev` ABI check (`1.0.1` vs `1.0.5`)
- Extracted `libcedarc-dev 1.0.1` from official `a527-bullseye` repo: `vdecoder.h`, `sc_interface.h`, and `vbasetype.h` have **0 lines of diff** vs `1.0.5`; `vencoder.h` only adds 2 unused extension entries.
- `cedar_vad_v2.c` compiles cleanly with `-Wall -Wextra` against `1.0.1` headers (`COMPILE_101_OK`).
- Host unit tests (`make test`): `ALL PS TESTS PASSED`.

## 5. Additional Client Matrix (`mpv`, `Firefox ESR`, `VLC`)

### `mpv 0.40.0` (Wayland / Sway)
- **HEVC `--hwdec=vaapi`** (`VO: [gpu] 1280x720 vaapi[nv12]`):
  ```text
  cedar-vad: session 1280x720 done: fps=27.6 aus=92 pics=91 delivered=91 zerocopy=0 copied=91 direct=0 peak_held=0 peak_out=4 sync=91/0 evicted=0 errors=0 rebuilt=0 calls=482 dec_ms=331 copy_ms=126 (alloc=2 map=0 mem=121 sync=1) pool=87/4 deferred=0 no_pic=0
  ```
- **H.264 `--hwdec=vaapi-copy`** (`VO: [gpu] 1280x720 nv12`):
  ```text
  cedar-vad: session 1280x720 done: fps=28.6 aus=94 pics=92 delivered=92 zerocopy=0 copied=92 direct=0 peak_held=0 peak_out=2 sync=114/110 evicted=0 errors=0 rebuilt=0 calls=732 dec_ms=622 copy_ms=114 (alloc=1 map=0 mem=111 sync=0) pool=90/2 deferred=0 no_pic=0
  ```
- **HEVC `--hwdec=vaapi-copy`** (`VO: [gpu] 1280x720 nv12`):
  ```text
  cedar-vad: session 1280x720 done: fps=28.2 aus=94 pics=93 delivered=92 zerocopy=0 copied=93 direct=0 peak_held=0 peak_out=4 sync=92/0 evicted=0 errors=0 rebuilt=0 calls=493 dec_ms=322 copy_ms=127 (alloc=2 map=0 mem=122 sync=0) pool=89/4 deferred=0 no_pic=0
  ```
- *Note*: H.264 `--hwdec=vaapi` (zero-copy EGL) stalls on `vaSyncSurface` (`aus=10 pics=7 delivered=3 sync=108/106`); use `hwdec=vaapi-copy` for both H.264 and HEVC out of the box.

### `Firefox ESR 153.9.0esr`
- With `MOZ_ENABLE_WAYLAND=1 MOZ_DISABLE_RDD_SANDBOX=1` and `media.ffmpeg.vaapi.enabled=true`, Firefox loads `cedar_drv_video.so` in its RDD process and decodes the first 2 frames:
  ```text
  cedar_va: vaSyncSurface timeout (surface 2 token 1002)
  cedar-vad: session 1280x720 done: fps=3.1 aus=2 pics=2 delivered=1 zerocopy=0 copied=2 direct=0 peak_held=0 peak_out=2 sync=53/53 evicted=0 errors=0 rebuilt=0 calls=276 dec_ms=11 copy_ms=4 (alloc=1 map=0 mem=3 sync=0) pool=0/2 deferred=0 no_pic=0
  ```
- Root cause: Firefox runs strictly synchronous 1-frame-in / `vaSyncSurface`-out decode, which hits CedarX's inherent 1–2 frame H.264 byte-stream lag and falls back to software decode.

### `VLC 3.0.24` (Wayland / Sway)
- Even with `qtwayland5` installed, VLC reaches `avcodec decoder debug: trying format vaapi` but fails in `vout display` (`gl/gles2/xcb vout display error: parent window not available`) before opening `cedar_drv_video.so` on Sway.

## 6. `v0.1.7` – `v0.1.12`: 4K Auto-Detect, `memfd` Large Frames, Non-Standard Widths & HEVC Main10

### Startup capability auto-detection (`cedar-vad` journal)
```text
cedar-vad: detected 1 VE device(s), ve_mode=shared
cedar-vad: detected caps dec_max=3840x2160 enc_max=3840x2160 hevc_main10=1
```
- **4K (`3840×2160`) zero-env**: HEVC Main decode and H.264 encode both work without setting `CEDAR_VA_MAX_WIDTH/HEIGHT`.
- Split overrides: `CEDAR_VA_DEC_MAX_WIDTH/HEIGHT` and `CEDAR_VA_ENC_MAX_WIDTH/HEIGHT` verified on A5E.

### Large-frame `memfd` IPC (>208 KB default `SOCK_SEQPACKET` limit)
- Payloads **>128 KB** in both directions travel via `memfd_create` + `SCM_RIGHTS` (`CEDAR_FLAG_PAYLOAD_FD` / `CEDAR_REPLY_PAYLOAD_FD`), with an 8 MB daemon decode limit and `Level 5.1` auto-selected above 1080p.
- **1080p Constrained Baseline decode** (~450 KB/frame CAVLC IDR): **`29/30`** frames, `errors=0` (previously `0/5` with `Failed to end picture decode issue: 1`).
- **1080p 25M H.264 encode**: **`15/15`** frames with packets up to **`1.81 MB`** (previously timed out after 2000 ms on replies >208 KB).

### Non-standard width encode (`64`-byte stride alignment)
- Root cause: Allwinner's `libvencoder.so` hangs with `h264 encoder wait interrupt overtime` whenever **`nStride % 64 == 32`** (e.g. `672`, `800`, `1312`, `1376`, `1440`, and `1366`/`1368` rounded to `1376`).
- Fixed by aligning VA surface and image stride to 64 bytes (`(width + 63) & ~63`).
- Direct `libvencoder.so` matrix on A5E: `800×600`, `1366×768`, `1368×768`, `1376×768`, `1440×768`, and `1280×720` all encode **`12/12`** cleanly.
- `ffmpeg -c:v h264_vaapi -b:v 2M` at **`1366×768`**: **`10/10`** valid H.264 High frames (`speed=4.17x`, `169 KiB`).

### HEVC Main10 (10-bit → `P010`) auto-probed hardware decode
- `libcedarc 1.0.5` on A527 rejects `PIXEL_FORMAT_P010_UV (22)` (`pixel format incorrect, ePixelFormat=22`), so `cedar-vad` runs an embedded 98-byte `64×64` HEVC Main10 IDR probe at startup, decodes to 8-bit MSB `NV12`, and expands to standard `P010` (`val8 << 8`).
- `vainfo` exposes `VAProfileHEVCMain10 : VAEntrypointVLD` (no `EncSlice`); `CEDAR_VA_HEVC_MAIN10=0 vainfo` hides it cleanly so unsupported SoCs fall back to software decode.
- **`640×360` Main10 (`yuv420p10le`, no B-frames)**: **`9/10`** frames decoded (tail frame in reorder window), pixel diff vs SW `ffmpeg` `p010le`: **`Y8_MAE=0.000`, `Y8_MAX=0`, `UV8_MAE=0.000`, `UV8_MAX=0`**.
- **`1280×720` Main10 (`yuv420p10le`, with B-frames)**: **`18/20`** frames decoded, `0` decode errors.

### Dynamic surface churn (persistent encoder context)
- **`100/100`** fresh surface allocate / encode / `vaDestroySurfaces` (`enc_unreg_surface`) cycles on a single persistent encoder context; **`0`** IOMMU errors in `dmesg`.


