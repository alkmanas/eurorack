#!/bin/bash
# Checks that the Monsoon firmware build environment is complete.  `make doctor`

ROOT="$(git -C "$(dirname "$0")" rev-parse --show-toplevel)"
cd "$ROOT"

MONSOON_TOOLCHAIN="${MONSOON_TOOLCHAIN:-$HOME/opt/gcc-arm-none-eabi-4_8-2013q4}"
fail=0
ok()   { printf '  ok    %s\n' "$*"; }
warn() { printf '  warn  %s\n' "$*"; }
bad()  { printf '  FAIL  %s\n' "$*"; fail=1; }

echo "Monsoon firmware environment"

gcc="$MONSOON_TOOLCHAIN/bin/arm-none-eabi-gcc"
if [ -x "$gcc" ]; then
  v="$("$gcc" -dumpversion 2>/dev/null)"
  if [ "$v" = "4.8.3" ]; then ok "arm-none-eabi-gcc $v ($MONSOON_TOOLCHAIN)"
  else warn "arm-none-eabi-gcc $v: builds won't match the official release (expects 4.8.3)"; fi
else
  bad "no toolchain at $MONSOON_TOOLCHAIN (run devtools/setup.sh)"
fi

if py="$(MPLBACKEND=Agg devtools/bin/python -c 'import sys, numpy, scipy.signal, pylab; print("%s numpy %s scipy %s" % (sys.version.split()[0], numpy.__version__, scipy.__version__))' 2>&1)"; then
  case "$py" in
    2.7*"numpy 1.11"*) ok "python $py" ;;
    2.7*) warn "python $py: numpy >= 1.12 breaks the WAV encoder (wants 1.11.x)" ;;
    *) bad "python $py: Python 2.7 is required" ;;
  esac
else
  bad "Python 2.7 env not usable: $(echo "$py" | tail -1) (run devtools/setup.sh)"
fi

if command -v openocd >/dev/null; then ok "$(openocd --version 2>&1 | head -1) (only needed for an ST-Link)"
else warn "openocd not installed (only needed for an ST-Link)"; fi

branch="$(git branch --show-current)"
case "$branch" in
  monsoon-stock|monsoon-parasites|monsoon-jkammerl) ok "branch $branch" ;;
  *) warn "branch '$branch' is not one of monsoon-stock/parasites/jkammerl" ;;
esac

while read -r line; do
  [ -z "$line" ] && continue
  name="$(echo "$line" | awk '{print $2}')"
  sha="$(echo "$line" | awk '{print $1}' | tr -d '+U-')"
  case "$line" in
    -*) bad "submodule $name not initialised (run devtools/setup.sh)" ;;
    +*) bad "submodule $name is not at the commit this branch pins (run: git submodule update $name)" ;;
    U*) bad "submodule $name has merge conflicts" ;;
    *)  ok "submodule $name at ${sha:0:10}" ;;
  esac
done < <(git submodule status stmlib stm_audio_bootloader 2>&1)

exit $fail
