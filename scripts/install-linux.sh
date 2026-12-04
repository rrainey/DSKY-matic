#!/usr/bin/env bash
# Download and unpack the minimal Linux x86_64 release of dskymatic-studio.
#
# Usage:
#   curl -fsSL https://raw.githubusercontent.com/rrainey/DSKY-matic/master/scripts/install-linux.sh | bash
#   curl -fsSL ... | bash -s -- --version v1.0.0 --dir "$HOME/dskymatic-studio"
set -euo pipefail

REPO="${DSKYMATIC_REPO:-rrainey/DSKY-matic}"
VERSION="latest"
INSTALL_DIR="${HOME}/.local/opt/dskymatic-studio"
BIN_DIR="${HOME}/.local/bin"
CREATE_SYMLINK=1

while [[ $# -gt 0 ]]; do
    case "$1" in
        --version)    VERSION="$2"; shift 2 ;;
        --dir)        INSTALL_DIR="$2"; shift 2 ;;
        --bin-dir)    BIN_DIR="$2"; shift 2 ;;
        --no-symlink) CREATE_SYMLINK=0; shift ;;
        -h|--help)
            cat <<EOF
Install dskymatic-studio (Linux x86_64) from GitHub Releases.

Options:
  --version TAG   Release tag to install (e.g. v1.0.0). Default: latest.
  --dir PATH      Installation directory. Default: \$HOME/.local/opt/dskymatic-studio
  --bin-dir PATH  Directory for launcher symlink. Default: \$HOME/.local/bin
  --no-symlink    Skip creating a symlink in --bin-dir.
EOF
            exit 0
            ;;
        *)
            echo "Unknown option: $1" >&2
            exit 2
            ;;
    esac
done

ARCH="$(uname -m)"
if [[ "$(uname -s)" != "Linux" || "$ARCH" != "x86_64" ]]; then
    echo "Error: this installer targets Linux x86_64 (detected $(uname -s) ${ARCH})." >&2
    exit 1
fi

if ! command -v curl >/dev/null 2>&1; then
    echo "Error: curl is required." >&2
    exit 1
fi

if [[ "$VERSION" == "latest" ]]; then
    FINAL_URL="$(curl -fsSLI -o /dev/null -w '%{url_effective}' "https://github.com/${REPO}/releases/latest")"
    TAG="${FINAL_URL##*/}"
    if [[ -z "$TAG" || "$TAG" == "releases" || "$TAG" == "latest" ]]; then
        echo "Error: could not resolve latest release tag for ${REPO}." >&2
        exit 1
    fi
else
    TAG="$VERSION"
fi

VER="${TAG#v}"
ASSET="dskymatic-studio-${VER}-linux-x86_64.zip"
URL="https://github.com/${REPO}/releases/download/${TAG}/${ASSET}"

TMP_DIR="$(mktemp -d)"
trap 'rm -rf "$TMP_DIR"' EXIT

echo "==> Downloading ${ASSET} (${TAG})..."
curl -fL --progress-bar "$URL" -o "${TMP_DIR}/${ASSET}"

echo "==> Unpacking into ${INSTALL_DIR}..."
if command -v unzip >/dev/null 2>&1; then
    unzip -q "${TMP_DIR}/${ASSET}" -d "${TMP_DIR}/extract"
elif command -v python3 >/dev/null 2>&1; then
    python3 -m zipfile -e "${TMP_DIR}/${ASSET}" "${TMP_DIR}/extract"
else
    echo "Error: unzip or python3 is required to unpack the archive." >&2
    exit 1
fi

EXTRACTED_DIR="${TMP_DIR}/extract/dskymatic-studio-${VER}-linux-x86_64"
if [[ ! -d "$EXTRACTED_DIR" ]]; then
    EXTRACTED_DIR="$(find "${TMP_DIR}/extract" -mindepth 1 -maxdepth 1 -type d | head -n1)"
fi

mkdir -p "$(dirname "$INSTALL_DIR")"
rm -rf "$INSTALL_DIR"
mv "$EXTRACTED_DIR" "$INSTALL_DIR"
chmod +x "${INSTALL_DIR}/dskymatic-studio"

if [[ "$CREATE_SYMLINK" -eq 1 ]]; then
    mkdir -p "$BIN_DIR"
    ln -sf "${INSTALL_DIR}/dskymatic-studio" "${BIN_DIR}/dskymatic-studio"
    echo "==> Linked ${BIN_DIR}/dskymatic-studio -> ${INSTALL_DIR}/dskymatic-studio"
fi

echo ""
echo "Installed dskymatic-studio ${VER} to ${INSTALL_DIR}"
if [[ "$CREATE_SYMLINK" -eq 1 && ":${PATH}:" == *":${BIN_DIR}:"* ]]; then
    echo "Run with:"
    echo "  dskymatic-studio --resume"
else
    echo "Run with:"
    echo "  ${INSTALL_DIR}/dskymatic-studio --resume"
    if [[ "$CREATE_SYMLINK" -eq 1 ]]; then
        echo "(Tip: add ${BIN_DIR} to your PATH to invoke 'dskymatic-studio' directly.)"
    fi
fi
