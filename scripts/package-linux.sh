#!/usr/bin/env bash
# Build and package a self-contained minimal Linux x86_64 zip for dskymatic-studio.
#
# Usage:
#   scripts/package-linux.sh [--version 1.0.0] [--build-dir build-release] [--out-dir dist]
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
VERSION=""
BUILD_DIR="${REPO_ROOT}/build-release"
OUT_DIR="${REPO_ROOT}/dist"

while [[ $# -gt 0 ]]; do
    case "$1" in
        --version)   VERSION="$2"; shift 2 ;;
        --build-dir) BUILD_DIR="$2"; shift 2 ;;
        --out-dir)   OUT_DIR="$2"; shift 2 ;;
        -h|--help)
            sed -n '2,6p' "$0"
            exit 0
            ;;
        *)
            echo "Unknown option: $1" >&2
            exit 2
            ;;
    esac
done

if [[ -z "$VERSION" ]]; then
    VERSION="$(sed -n 's/^project(DSKYmatic VERSION \([^ )]*\).*/\1/p' "${REPO_ROOT}/CMakeLists.txt" | head -n1)"
    VERSION="${VERSION:-1.0.0}"
fi
VERSION="${VERSION#v}"

mkdir -p "${OUT_DIR}"
OUT_DIR="$(cd "${OUT_DIR}" && pwd)"
if [[ "${BUILD_DIR}" != /* ]]; then
    BUILD_DIR="${REPO_ROOT}/${BUILD_DIR}"
fi

PKG_NAME="dskymatic-studio-${VERSION}-linux-x86_64"
STAGE_PARENT="$(mktemp -d)"
STAGE_DIR="${STAGE_PARENT}/${PKG_NAME}"
trap 'rm -rf "$STAGE_PARENT"' EXIT

echo "==> Configuring dskymatic-studio ${VERSION} (${BUILD_DIR})"
cmake -S "${REPO_ROOT}" -B "${BUILD_DIR}" \
    -DCMAKE_BUILD_TYPE=Release

echo "==> Building dskymatic-studio"
cmake --build "${BUILD_DIR}" --target dskymatic-studio -j"$(nproc)"

echo "==> Staging runtime layout into ${STAGE_DIR}"
cmake --install "${BUILD_DIR}" --prefix "${STAGE_DIR}"

# Bundle non-system shared libraries into lib/ (resolved via RPATH $ORIGIN/lib).
# Leave base OS, libc/libstdc++, X11, ALSA, and GPU GL driver libs to the host.
mkdir -p "${STAGE_DIR}/lib"
BUNDLE_PATTERNS=(
    'libglut\.so'
    'libGLU\.so'
    'libopenal\.so'
    'libsndio\.so'
    'libbsd\.so'
    'libmd\.so'
)
BUNDLE_REGEX="^($(IFS='|'; echo "${BUNDLE_PATTERNS[*]}"))"

echo "==> Bundling runtime shared libraries"
while read -r line; do
    libname="$(awk '{print $1}' <<<"$line")"
    libpath="$(awk '{print $3}' <<<"$line")"
    if [[ "$libname" =~ $BUNDLE_REGEX ]] && [[ -f "$libpath" ]]; then
        cp -L "$libpath" "${STAGE_DIR}/lib/${libname}"
        echo "    bundled ${libname} <- ${libpath}"
    fi
done < <(ldd "${STAGE_DIR}/dskymatic-studio" | grep '=> /')

# Iteratively bundle transitive deps of bundled libs (e.g. libopenal -> libsndio -> libbsd -> libmd)
while true; do
    added=0
    for so in "${STAGE_DIR}"/lib/*.so*; do
        [[ -f "$so" ]] || continue
        while read -r line; do
            libname="$(awk '{print $1}' <<<"$line")"
            libpath="$(awk '{print $3}' <<<"$line")"
            if [[ "$libname" =~ $BUNDLE_REGEX ]] && [[ -f "$libpath" ]] && [[ ! -f "${STAGE_DIR}/lib/${libname}" ]]; then
                cp -L "$libpath" "${STAGE_DIR}/lib/${libname}"
                echo "    bundled ${libname} <- ${libpath} (transitive)"
                added=1
            fi
        done < <(ldd "$so" | grep '=> /')
    done
    [[ "$added" -eq 0 ]] && break
done

# Strip binary symbols for a smaller archive (optional, non-fatal)
if command -v strip >/dev/null 2>&1; then
    strip --strip-unneeded "${STAGE_DIR}/dskymatic-studio" || true
fi

echo "==> Verifying RPATH and dynamic linkage"
readelf -d "${STAGE_DIR}/dskymatic-studio" | grep -E 'RPATH|RUNPATH' || true
ldd "${STAGE_DIR}/dskymatic-studio"

mkdir -p "${OUT_DIR}"
ZIP_PATH="${OUT_DIR}/${PKG_NAME}.zip"
rm -f "${ZIP_PATH}"

echo "==> Creating ${ZIP_PATH}"
(
    cd "${STAGE_PARENT}"
    if command -v zip >/dev/null 2>&1; then
        zip -q -r -y "${ZIP_PATH}" "${PKG_NAME}"
    else
        python3 - "${PKG_NAME}" "${ZIP_PATH}" <<'PY'
import os, sys, zipfile
root, out_zip = sys.argv[1], sys.argv[2]
with zipfile.ZipFile(out_zip, "w", zipfile.ZIP_DEFLATED, compresslevel=6) as zf:
    for dirpath, _, filenames in os.walk(root):
        for fn in sorted(filenames):
            full = os.path.join(dirpath, fn)
            zf.write(full, full)
PY
    fi
)

ls -lh "${ZIP_PATH}"
sha256sum "${ZIP_PATH}"
