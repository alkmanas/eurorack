#!/bin/bash
# Installs everything needed to build the Monsoon (Clouds) firmware on macOS.
# Safe to run again: each step is skipped if it is already done.
#
#   devtools/setup.sh
#
# Installs:
#   - GCC ARM Embedded 4.8-2013q4 (4.8.3) into ~/opt   (the compiler the official
#     Monsoon release was built with: it reproduces it byte for byte)
#   - a Python 2.7 env with numpy/scipy/matplotlib into ~/opt/monsoon-py27
#     (the MI resource compiler and the WAV encoder are Python 2 only)
#   - open-ocd and micromamba from Homebrew
#   - the stmlib and stm_audio_bootloader submodules (with both stmlib remotes,
#     because the parasites branch pins a commit from mqtthiqs/stmlib)

set -euo pipefail

# Not from devtools/env.sh: that also puts the Python 2.7 shim on PATH, which
# must not be in the way while the tools below are installed.
export MONSOON_TOOLCHAIN="${MONSOON_TOOLCHAIN:-$HOME/opt/gcc-arm-none-eabi-4_8-2013q4}"
export MONSOON_PY27="${MONSOON_PY27:-$HOME/opt/monsoon-py27}"
export MAMBA_ROOT_PREFIX="${MAMBA_ROOT_PREFIX:-$HOME/opt/micromamba}"

GCC_URL="https://launchpad.net/gcc-arm-embedded/4.8/4.8-2013-q4-major/+download/gcc-arm-none-eabi-4_8-2013q4-20131218-mac.tar.bz2"
GCC_SHA256="1f158f2fd0ca14ff22933693dc5b4047b95663b070725313d1a9f7c9ede0ff82"
GCC_DIRNAME="gcc-arm-none-eabi-4_8-2013q4"

# Versions known to work together (newer numpy breaks the WAV encoder, newer
# libcxx breaks the osx-64 scipy build).
PY27_SPECS=(python=2.7.15 numpy=1.11.3 scipy=1.2.1 matplotlib=2.2.3 libcxx=11.1.0)

ROOT="$(git -C "$(dirname "$0")" rev-parse --show-toplevel)"
cd "$ROOT"

step() { printf '\n==> %s\n' "$*"; }

step "Checking platform"
[ "$(uname -s)" = Darwin ] || { echo "This script is for macOS." >&2; exit 1; }
if [ "$(uname -m)" = arm64 ]; then
  # GCC 4.8 and the Python 2.7 env are x86_64 builds and run under Rosetta 2.
  if ! arch -x86_64 /usr/bin/true 2>/dev/null; then
    echo "Rosetta 2 is required. Install it with: softwareupdate --install-rosetta" >&2
    exit 1
  fi
  echo "Apple Silicon with Rosetta 2: ok"
fi
command -v brew >/dev/null || { echo "Homebrew is required: https://brew.sh" >&2; exit 1; }

step "Homebrew packages (open-ocd, micromamba)"
for pkg in open-ocd micromamba; do
  if brew list --formula "$pkg" >/dev/null 2>&1; then
    echo "$pkg: already installed"
  else
    brew install "$pkg"
  fi
done

step "ARM toolchain ($GCC_DIRNAME)"
if [ -x "$MONSOON_TOOLCHAIN/bin/arm-none-eabi-gcc" ]; then
  echo "already at $MONSOON_TOOLCHAIN"
else
  tmp="$(mktemp -d)"
  trap 'rm -rf "$tmp"' EXIT
  echo "downloading $GCC_URL"
  curl -fL --progress-bar -o "$tmp/gcc.tar.bz2" "$GCC_URL"
  echo "$GCC_SHA256  $tmp/gcc.tar.bz2" | shasum -a 256 -c -
  mkdir -p "$tmp/x"
  tar -xjf "$tmp/gcc.tar.bz2" -C "$tmp/x"
  mkdir -p "$(dirname "$MONSOON_TOOLCHAIN")"
  mv "$tmp/x/$GCC_DIRNAME" "$MONSOON_TOOLCHAIN"
fi

step "Python 2.7 env ($MONSOON_PY27)"
if [ -x "$MONSOON_PY27/bin/python" ]; then
  echo "already present"
else
  micromamba create -y -p "$MONSOON_PY27" --platform osx-64 -c conda-forge "${PY27_SPECS[@]}"
fi

step "Git submodules (stmlib, stm_audio_bootloader)"
# Only these two are needed for Clouds/Monsoon. monsoon-parasites has no
# others; the stock and jkammerl branches also list AVR ones, skipped here.
git submodule update --init stmlib stm_audio_bootloader
if ! git -C stmlib remote | grep -qx mqtthiqs; then
  git -C stmlib remote add mqtthiqs https://github.com/mqtthiqs/stmlib.git
fi
git -C stmlib fetch -q origin
git -C stmlib fetch -q mqtthiqs
# The parasites branch's .gitmodules uses an SSH URL for stmlib; let HTTPS stand
# in for that one URL only (other SSH remotes you add are left alone).
git config url."https://github.com/mqtthiqs/stmlib.git".insteadOf "git@github.com:mqtthiqs/stmlib.git"

# Also checks the compiler and the Python env installed above.
step "Checking the environment"
make --no-print-directory doctor

printf '\nAll set. Try: make            (builds the current variant)\n'
