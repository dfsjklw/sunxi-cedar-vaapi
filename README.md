# sunxi-cedar-vaapi

A standard **VA-API 1.22** compatibility layer for **Allwinner A523 / A527 / T527 (`sun55i`)** boards (tested on **Radxa Cubie A5E**, Debian 13 Trixie, BSP kernel `6.6.98-2-aw2607` with `sunxi_ve` + `panfrost`).

It bridges standard VA-API clients (**unmodified Chromium, FFmpeg, Moonlight, Sunshine**) to Allwinner's proprietary CedarX libraries (`libvdecoder.so` / `libvencoder.so`) via `dlopen` inside an isolated resident daemon — **no vendor blobs are bundled in this repository**, and `cedar_drv_video.so` itself has **zero vendor library dependencies**.

![Radxa Cubie A5E Chromium 156 VA-API Demo](docs/a5e_chromium_vaapi_demo.png)

> **Looking for lower-overhead / zero-copy performance, or running Allwinner A733?**
> - **A527 / Radxa Cubie A5E (daemon-less zero-copy):** See branch [`feat/a5e-fbm-zerocopy`](https://github.com/dfsjklw/sunxi-cedar-vaapi/tree/feat/a5e-fbm-zerocopy) (`inproc/`) — a single-`.so`, no-daemon backend using Allwinner's public `bGpuBufValid=1` / `SetVideoFbmBufAddress` API for true **0-copy** linear NV12 DMA-BUF decode (`58/58` H.264 & HEVC zero-copy on A5E), trading off `cedar-vad` process isolation.
> - **Allwinner A733 (Cubie A7A / CedarC 2.0):** See [`CodeChenL/libva-cedarc`](https://github.com/CodeChenL/libva-cedarc) by Jiali Chen — a pure Rust VA-API backend built specifically for A733 (`VE0` decode / `VE2` encode, `libfbm.so` zero-copy hook).

## Architecture (`v0.1.12`)

```text
Standard VA-API Clients (Chromium, FFmpeg, Moonlight, Sunshine)
        │  VA-API 1.22 (H.264 / HEVC Main & Main10 VLD, H.264 EncSlice)
        ▼
cedar_drv_video.so  (panfrost_drv_video.so symlink — 100% vendor-free!)
  ├─ Decode: H.264 SPS/PPS (+ VUI) & HEVC VPS/SPS/PPS + slice RPS reconstruction
  │          SCM_RIGHTS pre-registered dma-buf direct-write (single copy)
  │          auto-probed HEVC Main10 (P010) & max dec/enc resolution via HELLO
  └─ Encode: lightweight IPC proxy (64-byte aligned stride, no _exit watchdog)
        │
        │  AF_UNIX SOCK_SEQPACKET (dma-buf SCM_RIGHTS; memfd for payloads >128 KB)
        ▼
cedar-vad  (isolated resident daemon, 3s VE watchdog, in-process cedar_lock)
  ├─ dlopen(libvdecoder.so) -> /dev/cedar_dev (direct-write + dma-heap pool + P010 expand)
  └─ dlopen(libvencoder.so) -> /dev/cedar_dev (zero-copy phy + free_phy_by_fd)
```

## Verified Matrix (Radxa Cubie A5E, Debian 13, Mesa 25.0.7)

| Client | Codec | Status |
| --- | --- | --- |
| Chromium 156 (stock Debian) | H.264 720p60 VLD | **Verified** (full color, direct-write `direct=173 copied=0 pool=0/0`, `errors=0`) |
| Chromium 156 (stock Debian) | HEVC (H.265) 720p30 VLD | **Verified** (full color, `144/144` delivered, `sync=0/0`, `errors=0`) |
| mpv 0.40.0 | H.264 / HEVC VLD | **Verified** (HEVC `--hwdec=vaapi`: `91/92`, `sync=91/0`; H.264/HEVC `--hwdec=vaapi-copy`: `92/94` & `92/94`, `errors=0`) |
| FFmpeg 7.1.6 (stock Debian) | H.264 / HEVC Main & Main10 (10-bit) VLD | **Verified** (~2.5× lower user CPU vs SW; Main10 auto-probed to `P010`: `640×360` `Y8_MAE=0.000`, `UV8_MAE=0.000`; `1280×720` B-frames `18/20`, `errors=0`) |
| FFmpeg 7.1.6 (stock Debian) | 4K (`3840×2160`) HEVC VLD / H.264 EncSlice | **Verified** (zero-env auto-detected `dec_max=3840x2160 enc_max=3840x2160`) |
| Large-frame `memfd` IPC (>208 KB) | 1080p Baseline VLD / 25M H.264 EncSlice | **Verified** (`450 KB/frame` decode `29/30`, `errors=0`; `1.81 MB/frame` encode `15/15`) |
| Non-standard width encode | `800×600`, `1366/1368/1376×768`, `1440×768` H.264 | **Verified** (`64`-byte stride alignment avoids `libvencoder.so` `nStride % 64 == 32` IRQ timeout; `1366×768` `h264_vaapi -b:v 2M`: `10/10`, `4.17×`) |
| FFmpeg 7.1.6 (stock Debian) | H.264 `h264_vaapi` EncSlice | **Verified** (daemon-hosted: `60/60` 720p + `825` frames 1080p) |
| IOMMU churn stress test | H.264 720p EncSlice | **Verified** (`200/200` create/encode/unregister/destroy + `100/100` persistent-encoder-context churn, 0 `dmesg` errors) |
| `va_client_frames` regression | H.264 720p pipe | **Verified** (`90/90` frames byte-identical) |
| Sunshine / Moonlight-qt | H.264 enc / H.264+HEVC dec | **Verified** |
| Firefox ESR 153 | H.264 VLD | **Known Limitation** (loads driver with `MOZ_DISABLE_RDD_SANDBOX=1`, but synchronous 1-frame `vaSyncSurface` stalls on CedarX H.264 byte-stream lag and falls back to SW) |
| VLC 3.0.24 (Wayland/Sway) | H.264 / HEVC VLD | **Blocked by VLC vout** (VLC 3.x `gl`/`gles2` vout fails before opening VA-API on Sway) |

See [BENCHMARKS.md](BENCHMARKS.md) for detailed real-device logs and SW vs HW comparisons.

## Community Test Reports

- **Orange Pi 4 Pro (Allwinner A733 / `sun60iw2`)** — Ubuntu 26.04, BSP `6.6.98-sun60iw2`, `libcedarc-dev 1.0.7`: builds cleanly, `make test` passes, FFmpeg VA-API H.264/HEVC decode and H.264/HEVC encode verified (Chromium/mpv untested; no `/dev/dri/renderD128`). See [docs/A733_TEST_REPORT.md](docs/A733_TEST_REPORT.md).
- For a **dedicated A733 zero-copy backend**, see [`CodeChenL/libva-cedarc`](https://github.com/CodeChenL/libva-cedarc) (Jiali Chen), which targets A733 CedarC 2.0 directly.


## Hardware & ABI Notes

- **Required vendor package**: `libcedarc-dev` (compiled with `-DTINA_LINUX_SUPPORT=1`). Header, symbol, and compilation compatibility are verified against **both** `a527-trixie-test` (`1.0.5`, identical to `a733-trixie`) and official `a527-bullseye` (`1.0.1`).
- **HEVC Main10 (10-bit) decode**: auto-probed at `cedar-vad` startup using an embedded 64×64 Main10 IDR and exposed as `VAProfileHEVCMain10` (`P010` output) only when supported by the SoC's `libawh265.so` (override with `CEDAR_VA_HEVC_MAIN10=0|1` or `CEDAR_VAD_HEVC_MAIN10=0|1`). On unsupported SoCs it cleanly falls back to software decoding.
- **Runtime capability overrides**: `CEDAR_VA_DEC_MAX_WIDTH/HEIGHT`, `CEDAR_VA_ENC_MAX_WIDTH/HEIGHT` (on top of `CEDAR_VA_MAX_WIDTH/HEIGHT`), `CEDAR_VA_HEVC_MAIN10=0|1`, `CEDAR_VAD_HEVC_MAIN10=0|1`, and `CEDAR_VAD_VE_MODE=shared|split|free`.
- **HEVC encoding is not supported** by the A527 hardware/vendor library (`ic 12011`: `H265EncOpen` returns unsupported). `vaQueryConfigEntrypoints` advertises `EncSlice` for H.264 only.
- **No mainline V4L2 M2M/Stateless driver**: this targets the Radxa/Allwinner BSP kernel exposing `/dev/cedar_dev` and `/dev/dma_heap/system`.
- **Allwinner `/dev/g2d`**: on Radxa BSP `6.6.98-2-aw2607`, `g2d_sunxi` fails with `mbus clock get failed` / `G2D irq pending flag timeout`, so `cedar-vad` uses a single direct CPU `memcpy` (`1.40 ms` per 1080p NV12 frame).
- **Vulkan / WebGPU**: not supported on Mali-G57 (Valhall v9 / JM) under Mesa 25.0 PanVK; Chromium uses ANGLE GLES 3.1 on Wayland.

## Build, Test & Install

```sh
# 1. Install build dependencies and vendor CedarX headers/runtime
sudo apt-get install -y gcc make libva-dev libcedarc-dev

# 2. Create the dedicated unprivileged service user (once)
sudo useradd -r -s /usr/sbin/nologin -G video cedar-vad || true

# 3. Build, run parameter-set unit tests, and install
make
make test
sudo make install
sudo systemctl restart cedar-vad

# 4. (Optional) Enable GPU rendering + VA-API H.264/HEVC in stock Debian Chromium
sudo make install-chromium

# 5. (Optional) Recommended mpv config (~/.config/mpv/mpv.conf) for H.264 & HEVC
printf "hwdec=vaapi-copy\nvo=gpu\n" > ~/.config/mpv/mpv.conf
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

## Client Usage Tips

### `mpv` (Recommended Local Video Player)
For reliable out-of-the-box hardware decoding of **both H.264 and HEVC**, add the following to `~/.config/mpv/mpv.conf` (or `/etc/mpv/mpv.conf`):

```ini
hwdec=vaapi-copy
vo=gpu
```

- For **HEVC-only** playback with direct EGL DMA-BUF rendering:
  ```sh
  mpv --hwdec=vaapi --vo=gpu --gpu-context=wayland <video.mp4>
  ```
- Avoid `--hwdec=vaapi` for H.264 in `mpv` (it stalls on `vaSyncSurface` due to CedarX's byte-stream pipeline lag); `hwdec=vaapi-copy` handles both codecs cleanly.
- `LIBVA_DRIVER_NAME=cedar` is auto-selected via the `panfrost_drv_video.so` symlink on Panfrost/Wayland.

### `Firefox ESR` (Use Chromium for Hardware Video Decode)
Firefox VA-API is **not recommended** on CedarX today for two reasons:
1. Firefox's RDD seccomp sandbox blocks access to `/run/cedar-vad/control.sock` unless `MOZ_DISABLE_RDD_SANDBOX=1` is set.
2. Firefox uses a strictly synchronous 1-frame-in / `vaSyncSurface`-out decode loop, which hits CedarX's inherent 1–2 frame H.264 byte-stream lag (`vaSyncSurface timeout` on frame 2) and falls back to software decoding.

**Recommendation:** Use **stock Debian Chromium** (`sudo make install-chromium`) for hardware-accelerated web video, WebGL2, and low-latency WebRTC streaming on Cubie A5E. If you prefer Firefox for browsing, leave video decoding on its default software path (no extra flags needed).

## Credits & License

Licensed under **LGPL-2.1-or-later**. See [LICENSE](LICENSE) and [NOTICE](NOTICE).

H.264 and HEVC parameter-set bitstream reconstruction (`shim/cedar_h264_ps.h`, `shim/cedar_hevc_ps.{h,c}`) is adapted from [rockchip-vaapi](https://github.com/woodyst/rockchip-vaapi) / [defcom5-rockchip/rockchip-vaapi](https://github.com/defcom5-rockchip/rockchip-vaapi) (LGPL-2.1-or-later).
