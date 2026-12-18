#!/bin/bash
# READ-ONLY: copies the module's whole flash (bootloader + firmware + saved
# settings/buffers) to backups/ through an ST-Link on the SWD header.
# Do this once before flashing anything, so the firmware that came on the
# module can be put back later. It does not write to the module.
#
#   make backup-flash
#
# Not tested on real hardware yet. If the factory enabled flash read-out
# protection, the read fails and there is nothing that can be backed up.

set -euo pipefail

ROOT="$(git -C "$(dirname "$0")" rev-parse --show-toplevel)"
cd "$ROOT"

INTERFACE="${PGM_INTERFACE:-stlink}"     # interface/<name>.cfg from OpenOCD
FLASH_SIZE="${FLASH_SIZE:-0x100000}"     # STM32F405RG: 1 MiB

command -v openocd >/dev/null || { echo "openocd not found (run devtools/setup.sh)" >&2; exit 1; }

mkdir -p backups
out="backups/monsoon-flash-$(date +%Y%m%d-%H%M%S).bin"

openocd \
  -f "interface/$INTERFACE.cfg" \
  -f target/stm32f4x.cfg \
  -c "init" \
  -c "halt" \
  -c "dump_image $out 0x08000000 $FLASH_SIZE" \
  -c "resume" \
  -c "shutdown"

size=$(wc -c < "$out" | tr -d ' ')
if [ "$size" -eq $((FLASH_SIZE)) ]; then
  echo "Saved $out ($size bytes)"
  shasum -a 256 "$out"
else
  echo "Backup looks incomplete: $out is $size bytes, expected $((FLASH_SIZE))" >&2
  exit 1
fi
