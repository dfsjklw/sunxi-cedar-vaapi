# sunxi-cedar-vaapi

A standard **VA-API 1.22** compatibility layer for **Allwinner A523 / A527 / T527 (sun55i)** boards (tested on **Radxa Cubie A5E**, Debian 13 Trixie, BSP kernel `6.6.98-2-aw2607` with `sunxi_ve` + `panfrost`).

It bridges standard VA-API clients (**unmodified Chromium, FFmpeg, Moonlight, Sunshine**) to Allwinner's proprietary CedarX libraries (`libvdecoder.so` / `libvencoder.so`) via `dlopen` — **no vendor blobs are bundled in this repository**.

## Architecture

```text
Standard VA-API Clients (Chromium, FFmpeg, Moonlight, Sunshine)
        │  VA-API 1.22 (H.264 / HEVC VLD, H.264 EncSlice)
        ▼
cedar_drv_video.so  (panfrost_drv_video.so symlink)
  ├─ Decode: H.264 SPS/PPS & HEVC VPS/SPS/PPS + slice RPS reconstruction
  │          export-before-decode surface materialization
  │          │  AF_UNIX SOCK_SEQPACKET (dma-buf SCM_RIGHTS)
  │          ▼
  │       cedar-vad  (isolated resident daemon, 3s VE watchdog)
  │          └─ dlopen(libvdecoder.so) -> /dev/cedar_dev
  │             per-session pre-mapped dma-heap buffer pool
  └─ Encode: in-process dlopen(libvencoder.so) -> /dev/cedar_dev
             zero-copy physical address via MemAdapter get_phy_by_fd()

Single VE core arbitration: frame-level flock (/run/cedar-vad/vpu.lock)
```

## Verified Matrix (Radxa Cubie A5E, Debian 13, Mesa 25.0.7)

| Client | Codec | Status |
| --- | --- | --- |
| Chromium 156 (stock Debian) | H.264 720p60 VLD | **Verified** (full color, 60 fps, `265/265` delivered, 98.1% pool hit rate) |
| Chromium 156 (stock Debian) | HEVC (H.265) 720p30 VLD | **Verified** (full color, `144/144` delivered, `sync=0/0`, 98.6% pool hit rate) |
| FFmpeg 7.1.6 (stock Debian) | H.264 VLD | **Verified** (bit-exact pixel output) |
| FFmpeg 7.1.6 (stock Debian) | HEVC (H.265) VLD | **Verified** (77.5 fps, `89/90` frames, `errors=0`) |
| `va_client_frames` regression | H.264 720p pipe | **Verified** (90/90 frames byte-identical) |
| Sunshine (VA-API encode) | H.264 1080p EncSlice | **Verified** (zero-copy physical input) |
| Moonlight-qt (VA-API decode) | H.264 / HEVC VLD | **Verified** |

See [BENCHMARKS.md](BENCHMARKS.md) for detailed real-device logs and SW vs HW comparisons.

## Hardware & ABI Notes

- **Required vendor package**: `libcedarc-dev` (tested with `1.0.5`, compiled with `-DTINA_LINUX_SUPPORT=1`).
- **HEVC encoding is not supported** by the A527 hardware/vendor library (`ic 12011`: `H265EncOpen` returns unsupported). `vaQueryConfigEntrypoints` advertises `EncSlice` for H.264 only.
- **No mainline V4L2 M2M/Stateless driver**: this targets the Radxa/Allwinner BSP kernel exposing `/dev/cedar_dev` and `/dev/dma_heap/system`.
- **Vulkan / WebGPU**: not supported on Mali-G57 (Valhall v9 / JM) under Mesa 25.0 PanVK; Chromium uses ANGLE GLES 3.1 on Wayland.

## Build & Install

```sh
# 1. Install build dependencies and vendor CedarX headers/runtime
sudo apt-get install -y gcc make libva-dev libcedarc-dev

# 2. Create the dedicated unprivileged service user (once)
sudo useradd -r -s /usr/sbin/nologin -G video cedar-vad || true

# 3. Build and install
make
sudo make install
sudo systemctl restart cedar-vad

# 4. (Optional) Enable GPU rendering + VA-API H.264/HEVC in stock Debian Chromium
sudo make install-chromium
```

## Build a Debian Package (`.deb`)

```sh
sudo apt-get install -y debhelper libva-dev libcedarc-dev
dpkg-buildpackage -us -uc -b
sudo apt-get install ../sunxi-cedar-vaapi_*.deb
```

## Verify

```sh
systemctl is-active cedar-vad
LIBVA_DRIVER_NAME=cedar LIBVA_DRIVERS_PATH=/usr/lib/aarch64-linux-gnu/dri \
    vainfo --display drm --device /dev/dri/renderD128
```

## Credits & License

Licensed under **LGPL-2.1-or-later**. See [LICENSE](LICENSE) and [NOTICE](NOTICE).

H.264 and HEVC parameter-set bitstream reconstruction (`shim/cedar_h264_ps.h`, `shim/cedar_hevc_ps.{h,c}`) is adapted from [rockchip-vaapi](https://github.com/woodyst/rockchip-vaapi) / [defcom5-rockchip/rockchip-vaapi](https://github.com/defcom5-rockchip/rockchip-vaapi) (LGPL-2.1-or-later).
