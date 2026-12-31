# Linux AppImage packaging

`build_appimage.sh` builds a self-contained x86_64 AppImage from the release
binary and packages the desktop entry, icon, licence and third-party notices.

## Local build

Prerequisites (Debian/Ubuntu names):

```sh
sudo apt install build-essential pkg-config libasound2-dev \
  libavcodec-dev libavutil-dev libswscale-dev libavfilter-dev \
  patchelf squashfs-tools file desktop-file-utils
```

Download the pinned packaging tools into this directory (GitHub CI downloads
the same releases and verifies these SHA-256 checksums):

```sh
curl -fL -o packaging/linuxdeploy-x86_64.AppImage \
  https://github.com/linuxdeploy/linuxdeploy/releases/download/1-alpha-20251107-1/linuxdeploy-x86_64.AppImage
curl -fL -o packaging/appimagetool-x86_64.AppImage \
  https://github.com/AppImage/appimagetool/releases/download/1.9.1/appimagetool-x86_64.AppImage
sha256sum -c <<'SUMS'
c20cd71e3a4e3b80c3483cef793cda3f4e990aca14014d23c544ca3ce1270b4d  packaging/linuxdeploy-x86_64.AppImage
ed4ce84f0d9caff66f50bcca6ff6f35aae54ce8135408b3fa33abfc3cb384eb0  packaging/appimagetool-x86_64.AppImage
SUMS
chmod +x packaging/*.AppImage
```

Then:

```sh
cargo build --release --locked
VERSION=0.1.2 packaging/build_appimage.sh
# -> dist/sdrstudio-0.1.2-x86_64.AppImage
```

`LINUXDEPLOY` / `APPIMAGETOOL` can point at extracted helper binaries instead of
AppImages; `OUT_DIR`, `SDRSTUDIO_BIN`, `ARCH` and `VERSION` override defaults.
The script runs AppImage tools with `--appimage-extract-and-run`, so FUSE is
not required on the build machine.

## Runtime behaviour and licensing

- The AppImage expects a Linux desktop with ALSA, a working GL/Vulkan graphics
  stack and standard Wayland/X11 libraries on the host. ALSA and GPU driver
  libraries are not bundled.
- FFmpeg libraries are bundled from the build runner (Ubuntu 22.04 packages)
  so DVB video tiles work without requiring a matching host FFmpeg. Ubuntu's
  FFmpeg is GPL-enabled; the project is GPL-3.0-or-later and the AppDir
  includes `LICENSE`, `THIRD_PARTY_NOTICES.md` and
  `usr/share/doc/sdrstudio/APPIMAGE-BUILD-INFO.txt` with the package versions
  and source locations. Keep that information with any redistribution.
- Optional runtime libraries are not bundled: SDRplay API (proprietary, user
  installs separately), `librtlsdr`, `libhackrf`, `mbelib`, `libcodec2`,
  `libmpg123`, `libfdk-aac`. The app still starts without them and reports
  unavailable features.
- Build on the oldest glibc target you intend to support (the workflow uses
  Ubuntu 22.04 to provide glibc 2.35 compatibility and broader distro support).
- On systems without FUSE, run the AppImage with
  `--appimage-extract-and-run`.
