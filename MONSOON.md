# Monsoon firmware development

Monsoon is Mutable Instruments Clouds with its own knob and CV input for each of
the four "blend" parameters (wet/dry, stereo spread, feedback, reverb).

| Part | Where it comes from |
|---|---|
| Hardware (schematics, Gerbers) | [jakplugg/Monsoon](https://github.com/jakplugg/Monsoon) (not in this repo) |
| Firmware (this repo) | [boourns/eurorack](https://github.com/boourns/eurorack), Tom Burns' fork of [pichenettes/eurorack](https://github.com/pichenettes/eurorack) |
| Official builds | [release `monsoon_firmwares_v1`](https://github.com/boourns/eurorack/releases/tag/monsoon_firmwares_v1) |

This is a full clone of the Mutable Instruments repository. Only `clouds/`,
`stmlib/` and `stm_audio_bootloader/` matter for Monsoon. The other module
folders can be ignored.

## Quick start

```sh
devtools/setup.sh          # once per machine (idempotent)
make                       # build the current variant
make help                  # all targets
```

## Firmware variants = branches

| Variant | Branch | Tracks | stmlib pin |
|---|---|---|---|
| Clouds 1.31 (stock) | `monsoon-stock` | `boourns/master` | pichenettes/stmlib `fcef586` |
| Clouds Parasites 2.01 | `monsoon-parasites` | `boourns/parasites` | mqtthiqs/stmlib `8ab2aae` |
| Kammerl Beat Repeat 0.42 | `monsoon-jkammerl` | `boourns/jkammerl` | pichenettes/stmlib `27b3904` |

The firmware holds only one variant at a time. Switch with:

```sh
make switch V=parasites    # checks out the branch, moves the submodules, cleans build/
```

Use this rather than a plain `git checkout`, because each branch pins a different
`stmlib` commit.

Remotes: `boourns` (the Monsoon fork) and `mutable` (upstream Mutable
Instruments). Nothing is configured to push anywhere.

### Where the Monsoon-specific code is

Tom Burns' commits on each branch change the same handful of files:

- `clouds/drivers/adc.h`, `adc.cc`: read the four blend pots/CVs as separate ADC channels
- `clouds/cv_scaler.h`, `cv_scaler.cc`: feed those channels into the blend parameters
- `clouds/ui.h`, `ui.cc`: the old blend button now toggles the LEDs between input level and blend amounts
- `clouds/settings.h`, `settings.cc`: blend settings no longer stored

See them with `git log --author=Burns -- clouds`.

## Toolchain

`devtools/setup.sh` installs these outside the repo:

| Tool | Location | Why this version |
|---|---|---|
| GCC ARM Embedded 4.8-2013q4 (4.8.3) | `~/opt/gcc-arm-none-eabi-4_8-2013q4` | The compiler the official release was built with. For all three variants the bootloader and firmware binaries (`.hex`/`.bin`) are **byte-identical** to the release (`make verify-release`). |
| Python 2.7.15 + numpy 1.11.3, scipy 1.2.1, matplotlib 2.2.3 | `~/opt/monsoon-py27` (micromamba, osx-64) | The MI resource compiler and WAV encoder are Python 2. numpy ≥ 1.12 breaks the encoder. |
| OpenOCD 0.12 | Homebrew | Only for an ST-Link on the SWD header. |

On Apple Silicon the GCC and Python binaries are x86_64 and run under Rosetta 2.

Newer GCC (for example the 13.3 in `~/opt/arm-gnu-toolchain-13.3...`) is not used.
The MI makefiles build with `-Werror`, and the output would no longer match the
release, so you couldn't tell a code change from a compiler change. To try one
anyway: `make MONSOON_TOOLCHAIN=/path/to/toolchain`.

To run the MI makefiles directly: `source devtools/env.sh`, then
`make -f clouds/makefile`.

## Build outputs

| File | Use |
|---|---|
| `build/clouds/clouds.wav` | Audio firmware update: the normal way to flash |
| `build/clouds/clouds.hex`, `.bin` | Application only (flash address `0x08008000`) |
| `build/clouds_bootloader/clouds_bootloader.hex` | Audio bootloader (`0x08000000`) |
| `build/clouds/clouds_bootloader_combo.hex`, `.bin` | Bootloader + application, for ST-Link only |
| `build/dist/monsoon-<variant>-<commit>[-dirty-<hash>].*` | Copies made by `make dist`, kept across variant switches. Builds with uncommitted changes add a hash of the .wav, so they don't overwrite each other |

## Flashing

### Audio update (no programmer needed)

The `.wav` this repo builds carries the same firmware bytes as the release, but
the audio is not bit-identical. About 8% of samples differ by ±1 LSB near full
scale, which is floating-point rounding in a different numpy. A self-built WAV
has **not yet been played into a real module**. For a first flash of an
unmodified variant, the release's own `.wav` is the safer choice.

1. `make wav`
2. Connect the computer's audio output to the module's **left input** with a
   cable. Turn off any audio effects or "enhancements".
3. Hold the **Freeze** button while powering the rack on. This is the button
   that toggles freeze in normal use: the bootloader reads the same switch
   (`switches.pressed_immediate(2)`, PB8). The Freeze LED blinks.
4. Play `build/clouds/clouds.wav` loudly. The Freeze LED flickers and the LED
   bar shows the level. All four LEDs turn green while each block is written.
5. The module restarts into the new firmware on its own.
6. If all four LEDs blink red, the transfer failed. Press Freeze, adjust the
   volume, and play the file again from the start.

This only rewrites the application. The bootloader stays, so a bad flash can
always be fixed by flashing again.

### Before the first flash

The firmware that shipped on the module (Big T Music) is not published. Any
flash replaces it. It is also unconfirmed that Big T's hardware is wired exactly
like the jakplugg design these builds target. If it isn't, knobs may control the
wrong parameters. `monsoon-stock` restores stock Clouds 1.31, but that may not
be what Big T installed.

With an ST-Link V2 on the SWD header, take a backup first:

```sh
make backup-flash          # READ-ONLY: dumps 1 MiB of flash to backups/
```

`backups/` is excluded from git, so dumps of the factory firmware don't end up
in a commit. This has not been tested on hardware yet. If the module's flash is
read-protected, the read fails and no backup is possible.

### ST-Link (SWD)

> **Untested:** nothing in this section, including `make backup-flash`, has
> been run against a real module or programmer yet.

There is deliberately no `make upload`. The MI makefile's default upload target
is `upload_combo_jtag_erase_first`. It erases the first 32 KB of flash, then
writes the bootloader and the firmware over whatever was there. If you need it
(for example a module with no working bootloader), call it explicitly after
taking a backup:

```sh
source devtools/env.sh
make -f clouds/makefile upload_combo_jtag_erase_first PGM_INTERFACE=stlink
```

To restore a backup (writes the whole flash):

```sh
openocd -f interface/stlink.cfg -f target/stm32f4x.cfg \
  -c "program backups/<file>.bin 0x08000000 verify reset exit"
```

## Gotchas

- `make -j` at the top level is ignored on purpose (`.NOTPARALLEL`). Use
  `make JOBS=12` to change parallelism inside each sub-build. The parasites
  `stmlib` has a race that breaks `-j` builds of the `hex` target.
- `clouds/resources.cc` is generated from `clouds/resources/*.py` and is
  committed. If you change the tables, run `make resources` and commit both.
- `devtools/`, `Makefile` and this file are not on any upstream branch. They
  are committed on `monsoon-parasites` only, so switching to another branch
  (also with `devtools/switch-variant.sh`) removes them from the checkout.
  To keep them there too, `git cherry-pick` the commit that adds them onto
  that branch. To get back from a branch without them:
  `git checkout monsoon-parasites && git submodule update --init stmlib stm_audio_bootloader && rm -rf build/clouds build/clouds_bootloader`.
- stmlib only regenerates an object's `.d` dependency file when its `.cc`
  changes. When a header starts including a new header, objects that include
  it indirectly were not rebuilt, so two objects could disagree on a class
  layout. `make app` now deletes the `.d` files before each build to avoid
  this; if you call `clouds/makefile` directly, run `make clean` after
  changing includes.
- RAM is almost full (about 1.5 KB left for the stack). Put large new state
  in the processor's workspace (see the shimmer in
  `GranularProcessor::Prepare`), not in class members or on the stack.
