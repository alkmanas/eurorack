#!/bin/bash
# Switches the checkout to one of the three Monsoon firmware variants.
#
#   devtools/switch-variant.sh stock       # Clouds 1.31        (branch monsoon-stock)
#   devtools/switch-variant.sh parasites   # Clouds Parasites   (branch monsoon-parasites)
#   devtools/switch-variant.sh jkammerl    # Kammerl Beat Repeat (branch monsoon-jkammerl)
#
# Each branch pins a different stmlib commit, so a plain `git checkout` is not
# enough: this also moves the submodules and clears the build directory.

set -euo pipefail

ROOT="$(git -C "$(dirname "$0")" rev-parse --show-toplevel)"
cd "$ROOT"

variant="${1:-}"
case "$variant" in
  stock|parasites|jkammerl) branch="monsoon-$variant" ;;
  *)
    echo "usage: $0 stock|parasites|jkammerl" >&2
    echo "current branch: $(git branch --show-current)" >&2
    exit 2 ;;
esac

if ! git diff --quiet || ! git diff --cached --quiet; then
  echo "You have uncommitted changes on $(git branch --show-current)." >&2
  echo "Commit or stash them first (git stash), then switch." >&2
  exit 1
fi

git checkout "$branch"
git submodule update --init stmlib stm_audio_bootloader
rm -rf build/clouds build/clouds_bootloader
echo "Now on $branch. Build with: make"
