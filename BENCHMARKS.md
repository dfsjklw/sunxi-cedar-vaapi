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

