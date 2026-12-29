# `inproc/` — In-Process Zero-Copy FBM Backend (Branch `feat/a5e-fbm-zerocopy`)

This branch implements the **A733-style single-`.so`, daemon-less, zero-copy DMA-BUF VA-API architecture** on **Radxa Cubie A5E (Allwinner A527 `sun55i`, BSP `6.6.98-2-aw2607`, `libcedarc-dev 1.0.5`)**, kept separate from `main` (the daemon-backed `cedar-vad` architecture).

## Key Difference vs A733 (`CodeChenL/libva-cedarc`)

Both designs achieve the same architectural goal:
- Single VA-API driver `.so` loaded directly inside the client process (no `cedar-vad` daemon, no `AF_UNIX` IPC).
- Decoded frames land directly inside linear NV12 DMA-BUFs allocated from `/dev/dma_heap/system` and are exported via `PRIME2` with **0 CPU `memcpy`**.

How they bind the DMA-BUFs differs:
- **A733 (`libva-cedarc`, CedarC 2.0)**: Uses private `libfbm.so` symbol interposition (`fbm_hook`) via an anchor DSO (`sizeof(VConfig) == 0xe0`, `TINA_LINUX_SUPPORT=0`).
- **A5E (`feat/a5e-fbm-zerocopy`, CedarC 1.0.5)**: Uses Allwinner's **public** `vdecoder.h` external-buffer API (`vc.bGpuBufValid = 1`, `GetVideoFbmBufInfo()`, `SetVideoFbmBufAddress()`), avoiding fragile private `libfbm.so` symbol hooking (`sizeof(VConfig) == 0xc8`, `TINA_LINUX_SUPPORT=1`).

## Build & Run (Side-by-Side, Does Not Replace `main`)

```sh
cd inproc
make
LIBVA_DRIVER_NAME=cedar_inproc LIBVA_DRIVERS_PATH="$PWD" vainfo
```

Optional override:
- `LIBVA_CEDARC_ZEROCOPY=0` — disable external FBM DMA-BUF zero-copy and fall back to internal buffer copy (`pool`).
- `CEDAR_VA_MAX_WIDTH` / `CEDAR_VA_MAX_HEIGHT` — override both decode and encode limits.
- `CEDAR_VA_DEC_MAX_WIDTH` / `CEDAR_VA_DEC_MAX_HEIGHT` & `CEDAR_VA_ENC_MAX_WIDTH` / `CEDAR_VA_ENC_MAX_HEIGHT` — split overrides (default is auto-detected via `common/cedar_util.h` DT + `VideoEncInit(3840x2160)` probe, with `VENC_H264Level51` for `>1080p`).

Synced with `main` (`v0.1.10`): reuses `common/cedar_util.h` and links `../shim/cedar_hevc_ps.c` as a separate translation unit.

## A5E Verification Results (`1280x720`, `6.6.98-2-aw2607`, `libcedarc-dev 1.0.5`)

- `vainfo`: VA-API 1.22, H.264 CB/Main/High (`VLD` + `EncSlice`), HEVC Main (`VLD`).
- H.264 720p decode (zero-copy default): `aus=60 pics=58 zc=58 direct=0 pool=0` (`3.62x`).
- HEVC 720p decode (zero-copy default): `aus=60 pics=58 zc=58 direct=0 pool=0` (`1.41x`, `42 fps`).
- H.264 720p encode: `frames=30` (`ffprobe`: `h264 1280x720 nb_frames=30`).
- H.264 720p decode (`LIBVA_CEDARC_ZEROCOPY=0` fallback): `aus=60 pics=57 zc=0 direct=0 pool=57` (`2.97x`).

## Compatibility Boundaries

1. **SoC / CedarC ABI**
   - Verified **only** on A527 (`libcedarc-dev 1.0.5`, `sizeof(VideoPicture) == 0x140`, `sizeof(VConfig) == 0xc8`, `VE_SUPPORT_DECODER_LBC_MODE == 0`, `TINA_LINUX_SUPPORT=1`).
   - **Not** binary-compatible with A733 CedarC 2.0 (`sizeof(VConfig) == 0xe0`, `TINA_LINUX_SUPPORT=0`, separate `VE0`/`VE2` nodes).
   - Cannot be used as a drop-in replacement for `libfbm.so` ABI mismatches where `pMetaData` capacity differs across SDK versions.
2. **Process Isolation & Crash Scope**
   - `libvdecoder.so`, `libvencoder.so`, and `libMemAdapter.so` run **inside the client process**. A hang or crash inside closed-source CedarX blobs affects the host process directly (unlike `main`'s `cedar-vad` daemon isolation).
   - Requires the client process itself to have read/write access to `/dev/cedar_dev` and `/dev/dma_heap/system` (and `/tmp/cedar-vpu.lock` for cross-process serialization on single-VE A527).
3. **Zero-Copy vs `exported_early` Fallback**
   - **True 0-copy (`zc`)** applies when a surface is exported/synced **after** decode (e.g., FFmpeg `-hwaccel vaapi -hwaccel_output_format vaapi`, post-sync `PRIME2` export).
   - Clients that call `vaExportSurfaceHandle` **before** decode completes (`exported_early`, e.g., Chromium pre-exported swapchains) already hold the prior DMA-BUF fd and safely fall back to single-copy (`direct`).
4. **Codecs & Resolution Limits**
   - Advertised and verified subset: H.264 CB/Main/High 8-bit decode & encode, HEVC Main 8-bit decode (max `1920x1088` default).
   - Not supported / not advertised: 10-bit HEVC/H.264, AV1, VP9/VP8/MPEG-2/JPEG, HEVC encode, AFBC/LBC compressed output, and untimed B-frame reordering guarantees beyond sequential IPPP.
5. **Single-VE Serialization**
   - A527 has a single VE core shared by decode and encode via `/tmp/cedar-vpu.lock` (`flock`). Concurrent decode+encode in-process is serialized by design on A527.

## References & Acknowledgements

Thanks to the following projects and contributors whose work informed this branch:

- **[`CodeChenL/libva-cedarc`](https://github.com/CodeChenL/libva-cedarc)** (Jiali Chen) — A733 / Cubie A7A Rust VA-API backend. Inspired the single-`.so` daemon-less architecture and zero-copy linear NV12 DMA-BUF / `PRIME2` export design, and provided the A733 `VE0`/`VE2` hardware-block and ABI reference documentation (`docs/A733-SPEC-PERFORMANCE.md`, `docs/CAPABILITIES.md`, `native/fbm_hook.h`). No code was copied from it; A5E uses Allwinner's public `bGpuBufValid = 1` / `SetVideoFbmBufAddress` API instead of private `libfbm.so` symbol hooking.
- **Community PR #1 (`myxxr`)** — Orange Pi 4 Pro (A733) test report that helped clarify the A527 vs A733 compatibility boundaries and drove the `v0.1.6` VE-node detection changes.
- **Allwinner `libcedarc`** — Public vendor headers (`vdecoder.h`, `vencoder.h`, `sc_interface.h`, `vbasetype.h`) shipped in `libcedarc-dev 1.0.5` on Radxa Cubie A5E.
- **Rockchip community VA-API work** — Earlier reference for H.264 SPS/PPS Annex-B reconstruction and `vaQuerySurfaceAttributes` handling shared via `../shim/`.
