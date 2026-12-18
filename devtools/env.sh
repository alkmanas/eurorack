# Source this from inside the repo to run the Mutable Instruments makefiles by hand:
#
#   source devtools/env.sh
#   make -f clouds/makefile
#
# The top-level Makefile sets all of this up itself; you only need this file
# when you call make -f clouds/... directly.

MONSOON_ROOT="$(git rev-parse --show-toplevel 2>/dev/null)"
if [ -z "$MONSOON_ROOT" ] || [ ! -f "$MONSOON_ROOT/devtools/env.sh" ]; then
  echo "devtools/env.sh: source this from inside the Monsoon repo" >&2
  return 1 2>/dev/null || exit 1
fi

export MONSOON_TOOLCHAIN="${MONSOON_TOOLCHAIN:-$HOME/opt/gcc-arm-none-eabi-4_8-2013q4}"
export MONSOON_PY27="${MONSOON_PY27:-$HOME/opt/monsoon-py27}"

# stmlib's makefile appends "bin/" directly, so the trailing slash matters.
export TOOLCHAIN_PATH="$MONSOON_TOOLCHAIN/"
# Only `python` is shadowed (by devtools/bin/python), nothing else.
case ":$PATH:" in
  *":$MONSOON_ROOT/devtools/bin:"*) ;;
  *) export PATH="$MONSOON_ROOT/devtools/bin:$PATH" ;;
esac
# The resource scripts import pylab; keep matplotlib headless.
export MPLBACKEND=Agg
# encoder.py does `from stm_audio_bootloader import ...`
export PYTHONPATH="$MONSOON_ROOT${PYTHONPATH:+:$PYTHONPATH}"
