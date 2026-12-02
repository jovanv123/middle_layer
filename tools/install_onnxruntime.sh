#!/usr/bin/env bash
# Downloads the prebuilt ONNX Runtime (CPU, linux-x64) into third_party/onnxruntime,
# where forrest_core's CMake looks for it. Tries the GitHub release first, then NuGet.
#   usage: tools/install_onnxruntime.sh [version]   (default 1.32.0)
set -euo pipefail

VERSION="${1:-1.32.0}"
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DEST="$ROOT/third_party/onnxruntime-linux-x64-$VERSION"
LINK="$ROOT/third_party/onnxruntime"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT

if [[ -f "$DEST/lib/libonnxruntime.so" ]]; then
  echo "ONNX Runtime $VERSION already installed in $DEST"
else
  mkdir -p "$ROOT/third_party"
  GH="https://github.com/microsoft/onnxruntime/releases/download/v$VERSION/onnxruntime-linux-x64-$VERSION.tgz"
  NUGET="https://api.nuget.org/v3-flatcontainer/microsoft.ml.onnxruntime/$VERSION/microsoft.ml.onnxruntime.$VERSION.nupkg"

  if curl -fsSL "$GH" -o "$TMP/ort.tgz"; then
    echo "Downloaded from GitHub"
    tar -xzf "$TMP/ort.tgz" -C "$TMP"
    rm -rf "$DEST" && mv "$TMP/onnxruntime-linux-x64-$VERSION" "$DEST"
  else
    echo "GitHub release not available, using NuGet"
    curl -fsSL "$NUGET" -o "$TMP/ort.nupkg"
    mkdir -p "$TMP/pkg" && (cd "$TMP/pkg" && python3 -m zipfile -e ../ort.nupkg .)
    mkdir -p "$DEST/include" "$DEST/lib"
    cp "$TMP/pkg/build/native/include/"* "$DEST/include/"
    cp "$TMP/pkg/runtimes/linux-x64/native/"*.so "$DEST/lib/"
    cp "$TMP/pkg/LICENSE"* "$TMP/pkg/ThirdPartyNotices.txt" "$DEST/" 2>/dev/null || true
  fi
fi

# The loader needs the SONAME link (NuGet doesn't ship it).
if [[ ! -e "$DEST/lib/libonnxruntime.so.1" ]]; then
  ln -s libonnxruntime.so "$DEST/lib/libonnxruntime.so.1"
fi
ln -sfn "$(basename "$DEST")" "$LINK"
echo "ONNX Runtime $VERSION ready: $LINK -> $(readlink "$LINK")"
