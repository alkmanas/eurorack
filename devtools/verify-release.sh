#!/bin/bash
# Checks that the local toolchain reproduces the official Monsoon firmware
# (boourns/eurorack release "monsoon_firmwares_v1") byte for byte.
#
#   make verify-release          (builds first, then runs this)
#
# Only meaningful on an unmodified monsoon-* branch: once you change the code
# the app region is expected to differ.

set -euo pipefail

ROOT="$(git -C "$(dirname "$0")" rev-parse --show-toplevel)"
cd "$ROOT"

TOOLCHAIN_PATH="${TOOLCHAIN_PATH:-$HOME/opt/gcc-arm-none-eabi-4_8-2013q4/}"
OBJCOPY="${TOOLCHAIN_PATH}bin/arm-none-eabi-objcopy"
RELEASE_URL="https://github.com/boourns/eurorack/releases/download/monsoon_firmwares_v1"

branch="$(git branch --show-current)"
case "$branch" in
  monsoon-stock)     zip=monsoon_stock_build_4.zip;          hex=monsoon_stock_combo_build_4.hex ;;
  monsoon-parasites) zip=monsoon_parasites_v201_build_4.zip; hex=monsoon_parasites_v201_combo_build_4.hex ;;
  monsoon-jkammerl)  zip=monsoon_jkammerl_v042_build_4.zip;  hex=monsoon_jkammerl_combo_v042_build_4.hex ;;
  *) echo "verify-release: on '$branch'; switch to a monsoon-* branch first" >&2; exit 2 ;;
esac

ours="build/clouds/clouds_bootloader_combo.bin"
[ -f "$ours" ] || { echo "verify-release: $ours missing (run make combo)" >&2; exit 2; }

ref_dir="build/release-ref"
mkdir -p "$ref_dir"
if [ ! -f "$ref_dir/$zip" ]; then
  echo "downloading $zip"
  curl -fsSL -o "$ref_dir/$zip" "$RELEASE_URL/$zip"
fi
unzip -o -q "$ref_dir/$zip" "$hex" -d "$ref_dir"
ref="$ref_dir/${hex%.hex}.bin"
"$OBJCOPY" -I ihex -O binary "$ref_dir/$hex" "$ref"

# Flash layout: bootloader 0x08000000-0x08004000, app from 0x08008000.
status=0
if cmp -s <(head -c 16384 "$ours") <(head -c 16384 "$ref"); then
  echo "bootloader: identical to release"
else
  echo "bootloader: DIFFERS from release"; status=1
fi
if cmp -s <(tail -c +32769 "$ours") <(tail -c +32769 "$ref"); then
  echo "app:        identical to release ($(( $(wc -c < "$ours") - 32768 )) bytes)"
else
  echo "app:        DIFFERS from release (expected if you changed the code)"; status=1
fi
[ -n "$(git status --porcelain --untracked-files=no)" ] && echo "(working tree has uncommitted changes)"
exit $status
