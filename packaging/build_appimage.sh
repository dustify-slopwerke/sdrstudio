#!/usr/bin/env bash
# Build a Linux x86_64 AppImage for SDR Studio.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BIN="${SDRSTUDIO_BIN:-$ROOT/target/release/sdrstudio}"
OUT_DIR="${OUT_DIR:-$ROOT/dist}"
VERSION="${VERSION:-$(git -C "$ROOT" describe --tags --always 2>/dev/null || echo 0.1.0)}"
VERSION="${VERSION#v}"
ARCH="${ARCH:-x86_64}"
LINUXDEPLOY="${LINUXDEPLOY:-$ROOT/packaging/linuxdeploy-x86_64.AppImage}"
APPIMAGETOOL="${APPIMAGETOOL:-$ROOT/packaging/appimagetool-x86_64.AppImage}"

if [[ ! -x "$BIN" ]]; then
  echo "error: $BIN is not executable; run 'cargo build --release --locked' first" >&2
  exit 2
fi
for tool in "$LINUXDEPLOY" "$APPIMAGETOOL"; do
  if [[ ! -x "$tool" ]]; then
    echo "error: missing executable tool $tool (see packaging/README.md)" >&2
    exit 2
  fi
done

run_tool() {
  local tool="$1"; shift
  if [[ "$tool" == *.AppImage ]]; then
    "$tool" --appimage-extract-and-run "$@"
  else
    "$tool" "$@"
  fi
}

mkdir -p "$OUT_DIR"
APPDIR="$OUT_DIR/sdrstudio.AppDir"
rm -rf "$APPDIR"
mkdir -p "$APPDIR/usr/share/doc/sdrstudio"

install -m644 "$ROOT/LICENSE" "$APPDIR/usr/share/doc/sdrstudio/LICENSE"
install -m644 "$ROOT/THIRD_PARTY_NOTICES.md" "$APPDIR/usr/share/doc/sdrstudio/THIRD_PARTY_NOTICES.md"
{
  echo "SDR Studio AppImage"
  echo "Version: $VERSION"
  echo "Architecture: $ARCH"
  echo
  echo "Built from https://github.com/dustify-slopwerke/sdrstudio under GPL-3.0-or-later."
  echo "Bundled libraries retain their upstream licences; see THIRD_PARTY_NOTICES.md."
  echo
  echo "Bundled FFmpeg libraries (libavcodec/libavutil/libswscale/libavfilter and"
  echo "dependencies) are dynamically linked for DVB video decoding. Their licence"
  echo "and corresponding-source information:"
  if command -v dpkg-query >/dev/null 2>&1; then
    dpkg-query -W -f='  ${Package} ${Version}\n' \
      'libavcodec*' 'libavutil*' 'libswscale*' 'libavfilter*' 2>/dev/null || true
  fi
  echo "  Source: https://ffmpeg.org/download.html and the corresponding Ubuntu source packages"
  echo "  (https://launchpad.net/ubuntu/+source/ffmpeg)."
  echo
  echo "Optional runtime libraries not bundled: SDRplay API, librtlsdr, libhackrf,"
  echo "mbelib, libcodec2, libmpg123, libfdk-aac. Install them on the host if needed."
} > "$APPDIR/usr/share/doc/sdrstudio/APPIMAGE-BUILD-INFO.txt"

# Deploy the binary, desktop entry, icon and non-system shared libraries.
# ALSA, GPU driver/loader and CUDA libraries stay on the host.
run_tool "$LINUXDEPLOY" \
  --appdir "$APPDIR" \
  --executable "$BIN" \
  --desktop-file "$ROOT/packaging/sdrstudio.desktop" \
  --icon-file "$ROOT/packaging/sdrstudio.png" \
  --exclude-library 'libasound.so*' \
  --exclude-library 'libcuda.so*' \
  --exclude-library 'libnvidia-*.so*'

OUT="$OUT_DIR/sdrstudio-${VERSION}-${ARCH}.AppImage"
rm -f "$OUT"
ARCH="$ARCH" VERSION="$VERSION" run_tool "$APPIMAGETOOL" --no-appstream "$APPDIR" "$OUT"
chmod +x "$OUT"
echo "$OUT"
