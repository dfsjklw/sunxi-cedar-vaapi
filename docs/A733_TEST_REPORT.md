# A733 (Orange Pi 4 Pro) Compatibility Test Report

- **Date**: 2026-12-27
- **Tester**: [myxxr](https://github.com/myxxr)
- **Tested commit**: `main` @ `6dafd69` (Auto-detect Wayland vs X11 ozone platform in chromium flags)
- **Overall result**: **Works** — builds cleanly and FFmpeg VA-API H.264/HEVC decode + H.264/HEVC encode verified on Orange Pi 4 Pro (Allwinner A733 / `sun60iw2`). Chromium / mpv zero-copy paths were not tested.

## Test environment

| Item | Value |
| --- | --- |
| Board | Orange Pi 4 Pro (Allwinner A733 / `sun60iw2`) |
| OS | Ubuntu 26.04 Resolute (aarch64) |
| Kernel | `6.6.98-sun60iw2 #1.1.0 SMP PREEMPT` (vendor BSP kernel) |
| Vendor package | `libcedarc-dev-2.0.0-arm64 1.0.7` (Cedar Codec `stable_v1.3.0_common`, commit `02914e20`) |
| libva | runtime 2.23.0 / `vainfo` 2.22.0 (VA-API 1.23 runtime, driver `__vaDriverInit_1_22` loaded) |
| Compiler | gcc 15.2.0 |
| FFmpeg | 8.0.1 (`h264_vaapi` / `hevc_vaapi` encoders present) |
| GPU / DRM | PowerVR (no Panfrost), `/dev/dri/card0` only — **no `/dev/dri/renderD128`** |
| CedarX nodes | `/dev/cedar_dev`, `/dev/cedar_dev_ve2`, `/dev/dma_heap/system`, `/dev/dma_heap/reserved` |
| Mesa | 26.0.3 |

## Build & driver load

```bash
sudo apt-get install -y gcc make libva-dev vainfo   # on Ubuntu 26.04, vainfo is a standalone package (not libva-utils)
git clone --depth 1 https://github.com/dfsjklw/sunxi-cedar-vaapi.git
cd sunxi-cedar-vaapi
make        # builds cedar-vad and cedar_drv_video.so; only one -Wunused-function warning
make test   # ALL PS TESTS PASSED
```

`make install` was **not** run for this test. The daemon was started manually:

```bash
sudo mkdir -p /run/cedar-vad
sudo ./build/cedar-vad /run/cedar-vad/control.sock &

LIBVA_DRIVER_NAME=cedar LIBVA_DRIVERS_PATH=$PWD/build \
  vainfo --display drm --device /dev/dri/card0
```

`vainfo` reports `Driver version: CedarX A5E resident VA-API` and lists:

- `H264ConstrainedBaseline / H264Main / H264High`: `VLD`, `EncSlice`
- `HEVCMain`: `VLD`, `EncSlice`

`cedar-vad` log confirms `open /dev/cedar_dev fd = 7`, `/dev/dma_heap/system`, and `ic_version = 0x3331000021320`.

## FFmpeg VA-API results

Test streams were generated on the board with FFmpeg (`testsrc2`), except where noted.

| Test | Result |
| --- | --- |
| H.264 720p30 decode, 3 s / 90 frames | **OK**: `pics=89 delivered=89 errors=0`, `fps=84.2`. Full 90-frame run hits the known final-frame EOS `vaSyncSurface timeout` (token 1090); with `-frames:v 80` the command exits `0` |
| HEVC 720p30 decode, 3 s / 90 frames | **OK**: `pics=89 delivered=89 errors=0`, `fps=82.8`; same known final-frame EOS timeout, exits `0` with `-frames:v 80` |
| H.264 1080p decode (locally generated ultrafast / medium, 40 frames each) | **OK**: `rc=0`, `fps≈89 / 68.6`, `errors=0` |
| Pre-existing `/usr/local/test.mp4` (Constrained Baseline 1080p, 6.6 Mbps) | **Failed**: after ~9 frames `Failed to end picture decode issue: 1` (`pics=0`), reproducible; needs investigation (locally generated 1080p H.264 streams decode fine) |
| H.264 720p30 encode (`h264_vaapi`, 60 frames) | **OK**: `rc=0`, High 1280×720 60 frames, output decodes cleanly with software decoder |
| HEVC 720p30 encode (`hevc_vaapi`, 60 frames) | **OK**: `rc=0`, Main 1280×720 60 frames, output decodes cleanly; daemon logs `enc session 1280x720 done: frames=60` |
| Short-clip CPU comparison (720p H.264, 80 frames) | Software decode `user 0.738s`; VA-API decode `user 0.232s` (wall-clock affected by initialization on such a short clip) |

Repro commands:

```bash
# Decode
LIBVA_DRIVER_NAME=cedar LIBVA_DRIVERS_PATH=$PWD/build \
  ffmpeg -hide_banner -init_hw_device vaapi=va:/dev/dri/card0 \
  -hwaccel vaapi -hwaccel_device va -i test_h264.mp4 -frames:v 80 -f null -

# Encode (H.264; use hevc_vaapi for HEVC)
LIBVA_DRIVER_NAME=cedar LIBVA_DRIVERS_PATH=$PWD/build \
  ffmpeg -y -vaapi_device /dev/dri/card0 \
  -f lavfi -i testsrc2=size=1280x720:rate=30:duration=2 \
  -vf "format=nv12,hwupload" -c:v h264_vaapi -b:v 2M enc_h264.mp4
```

## Notes / differences vs A527

1. **HEVC encode appears to work on A733**: the README notes A527 hardware/vendor library does not support HEVC encoding (`H265EncOpen` unsupported, `ic 12011`). On this A733 with `libcedarc-dev 1.0.7`, `vainfo` advertises `HEVCMain: VAEntrypointEncSlice` and `hevc_vaapi` successfully encoded 60 frames of 720p HEVC that decodes cleanly. Only this resolution/frame count was tested.
2. **No `/dev/dri/renderD128`**: A733 uses a PowerVR GPU (no Panfrost). FFmpeg must be pointed at `/dev/dri/card0` (`-init_hw_device vaapi=va:/dev/dri/card0 ...` or `-vaapi_device /dev/dri/card0`), and `vainfo` needs `--device /dev/dri/card0`. The `panfrost_drv_video.so` symlink, `install-chromium` flags and zero-copy Chromium/mpv paths were **not** tested on A733.
3. **Same FFmpeg final-frame EOS timeout**: stock FFmpeg does not call the private `cedar_va_flush`; the last reordered frame triggers `vaSyncSurface timeout` on A733 as documented for A5E. Using `-frames:v N` avoids it.
4. **Vendor library version**: tested with `libcedarc-dev 1.0.7`, newer than the `1.0.5` verified by the author. It builds and runs, but no long-duration stress test was performed.
5. **One stream-specific decode failure**: `/usr/local/test.mp4` (Constrained Baseline 1080p) fails consistently with `Failed to end picture decode issue: 1` while locally generated 1080p streams succeed. Root cause unknown; may be worth checking with the original file.
6. **Board state**: the test was non-invasive — no `make install`; `libva-dev` and `vainfo` were installed via apt; test videos and encoded outputs remain in `/home/myxxr/`.
