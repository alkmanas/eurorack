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

`monsoon-parasites` keeps only what this firmware builds from: `clouds/`, the
`stmlib` and `stm_audio_bootloader` submodules, and `devtools/`. The folders of
the other Mutable Instruments modules (Braids, Rings, Warps, ...), `tools/`
and the AVR submodules were removed from it. The other two branches still
have them, and so does the history.

Remotes: `boourns` (the Monsoon fork), `mutable` (upstream Mutable
Instruments) and `alkmanas` (your fork, where `monsoon-parasites` is pushed).
`monsoon-parasites` still tracks `boourns/parasites`, so `git status` counts
commits against that.

### Where the Monsoon-specific code is

Tom Burns' commits on each branch change the same handful of files:

- `clouds/drivers/adc.h`, `adc.cc`: read the four blend pots/CVs as separate ADC channels
- `clouds/cv_scaler.h`, `cv_scaler.cc`: feed those channels into the blend parameters
- `clouds/ui.h`, `ui.cc`: the old blend button now toggles the LEDs between input level and blend amounts
- `clouds/settings.h`, `settings.cc`: blend settings no longer stored

See them with `git log --author=Burns -- clouds`.

### Additions on `monsoon-parasites`

- TUNE gives only -24, -12, 0, +12, +24 semitones (`clouds/tune_quantizer.h`).
- Looping delay: the Freeze LED blinks once per delay time; SIZE sets the
  reverb decay; TUNE drives a shimmer in the reverb instead of shifting the
  echoes (`clouds/dsp/fx/shimmer_shifter.h`). There TUNE is not stepped:
  the shimmer moves gradually as the knob turns, fading in from 0 to +-12
  and crossfading the octaves between +-12 and +-24, with a flat spot at
  each step. In % of the knob's travel, from noon outwards: 0 for 4 % on
  each side, the fade-in over 18 %, +-12 for 5.5 %, the crossfade over
  12.5 %, then +-24 for the last 10 % (`TuneQuantizer::Blend()`). The +-12
  spots sit inside the stepped +-12 zones of the other modes, so freezing
  (where TUNE sets the loop's speed in steps) keeps the same octave.
  The shimmer's level starts slowly along the fade-in. In the type fed back
  from the reverb's output, the amount of feedback grows with the square of
  the distance along it: the first octave is about 25 dB below its full
  level after a fifth of the fade-in and 10 dB below half way, and the
  octaves after it follow later.
- The shimmer's grains are long (about 150 to 180 ms, four overlapping in
  each of two clouds), so the shifted notes swell rather than flutter: its
  delay line is stored at 16 kHz to hold them. Fed back from the reverb's
  output, each grain is detuned by up to +-3 cents.
- Shimmer below 0 (-12, -24): no grain clouds there, as their random starts
  spread each note over about 9 Hz, 1.4 semitones at 110 Hz. Two heads take
  turns every 125 ms instead, and each starts where the stored signal best
  matches what the other one is playing, so the notes stay steady. At -24 a
  -12 copy, 8 dB quieter, is mixed in to make the notes easier to hear, and a
  low cut on the shifted sound (200 Hz at -12, 100 Hz at -24, 12 dB per
  octave, again on every pass) keeps the lowest octaves from piling up. Both
  shimmer types use it. With V/OCT, a step below 0 and one above it meet at
  silence between them.
- Looping delay, two delay times: POSITION sets the left channel's and
  DENSITY the right one's (each from 0 to the whole memory; with a clock,
  each picks a multiple or division of it, from the same table). While
  frozen they set where each side's loop starts, and SIZE the length of
  both. STER sets the smear (the diffusion DENSITY used to set); its old job
  there, stereo to mono echoes and swapped sides, is gone. DENSITY is
  smoothed like POSITION in this mode (less than in the others).
- Looping delay, changing a delay time (`clouds/dsp/looping_sample_player.h`):
  it crossfades (40 ms) to a second playback position at the new time, again
  and again while the slider moves, so the echoes keep their pitch. Hold Write
  while moving POSITION or DENSITY to slide there instead, as Clouds does: the
  pitch bends like a tape delay. A slide still under way when Write is let go
  finishes. Movements under 0.2 % of the slider's travel do not jump; they are
  made up slowly (3.5 cents at most). With a clock the times jump from one
  multiple to the next, and a slider resting on the edge between two keeps the
  one heard, with Write held too. They jump to a new tempo at its second pulse
  (with Write held they slide to it); pulses a few ms early or late don't move
  them, and a swung clock gives its average. CV on the delay times jumps too.
- Looping delay, Write pressed briefly: ping-pong on or off (a 32 ms fade).
  The LEDs show it for 1.5 s: LEDs 1 and 4 green = ping-pong, LEDs 2 and 3
  green = normal. It is saved once left alone for 1.5 s (each save writes
  the flash). Normal: each side repeats on its own, at its own time.
  Ping-pong: the new input is mixed to mono and sent into the right side,
  and the feedback is crossed, so every repeat changes sides: right after
  DENSITY's time, left after POSITION's time more, and so on. A sound in one
  input only, with the other one silent, gives echoes 6 dB quieter there
  (the mono mix halves it).
- Looping delay, Write held: only slides the delay times (above). Letting go
  after less than 1 s switches the ping-pong, unless POSITION or DENSITY moved
  meanwhile; a tap under 0.3 s always does (their CV inputs may never rest).
  Save and Load can't be reached from Looping delay. To save a recording made
  there, step back to Stretch (Mode, once, in the mode menu) and hold Write;
  to load one, load it in Granular or Stretch and step to Looping delay with
  Write. Both keep the recording, except on LED 2, where entering or leaving
  Looping delay clears it: recordings made there can't be saved any more.
  Older saves made on LED 2 still load, and switch to Looping delay by
  themselves.
- Looping delay on LED 4 (one mono memory): the inputs are mixed (STER no
  longer picks one; a sound in one input, with the other one plugged in and
  silent, is 6 dB quieter). Both sides play the memory at their own times, and
  both are fed back at half level: different times fill in into a
  multi-tap pattern rather than two separate rhythms. Closer than 50 ms the
  right side's share of the feedback fades out (the two would only
  comb-filter), so equal times give the mono delay of Clouds. Ping-pong
  works too: the left side then plays at DENSITY's time plus POSITION's,
  and only it is fed back.
- Hold Freeze for 2.5 s to switch the shimmer type. The four LEDs show it
  for 3 s: LED 1 green = fed by the reverb's input (each note shifted once),
  LED 2 green = fed back from the reverb's output (each pass climbs again).
  The choice is saved. Reverse toggles at 1 s while you hold and is undone
  at 2.5 s.
- Quality setting 2 (hold Mode for 1 s, then tap Mode until LED 2 is lit): in
  Looping delay it is stereo, with the delay memory stored as 10-bit block
  floating point (`RESOLUTION_10_BIT_BLOCK_FLOAT` in
  `clouds/dsp/audio_buffer.h`): 1.59 s of delay, against 1.02 s for 16-bit
  stereo and the 1.86 s of the 16-bit mono it replaces there. Noise measures
  54-58 dB below the signal, about 50 dB after 50 repeats of high feedback.
  The other modes keep 16-bit mono on this setting, so entering or leaving
  Looping delay on it clears the recording. Saves made with it load back into
  Looping delay; 16-bit mono saves from this setting load into Granular.
- Mode and Write pressed together (`clouds/ui.cc`): the playback-mode menu
  opens as before, and both buttons then do nothing more until they are let
  go, however long they are held (the menu closes 3 s after the release).
  Upstream ignored the next two releases instead: held for over a second,
  the buttons sent other events, and the count left over swallowed the next
  one or two Mode or Write presses. Write held at power-up (calibration) is
  handled the same way: holding it past 2.5 s used to do the first
  calibration step by itself.
- Rack Link on the TRIG jack (`clouds/link_clock.h`, `racklink.c`, `racklink.h`:
  copies of the files in `shared/racklink` of the Custom_eurorack repo; change
  them there). The link is a 24-pulses-a-beat clock whose pulse widths carry
  the instrument's key and scene. Once a whole frame has come in (two to four
  beats), the four LEDs light up together for a second and TRIG gives one
  trigger a beat, on the beat, in every mode, with a gate of 6 ms. Until then,
  and with any other clock or gate, the jack works as before: every pulse
  counts, so the delay follows the fast clock for those first beats.
  A stop keeps the link. After the link, another clock with over 126 ms
  between pulses is taken at its second pulse, a faster one after 168 pulses
  at most.
  The key and scene are received (`LinkClock::state()`) but nothing uses them
  yet.
- Looping delay clock input (`clouds/dsp/looping_sample_player.h`): a clock
  slower than the delay memory used to make the delay jump on every pulse
  (upstream measured it as its period minus the memory). Now the whole period
  is measured, up to 16 s; one longer than the memory is divided by 2, 4, ...
  until it fits, and POSITION, DENSITY and SIZE pick multiples and divisions
  of that.
  Sync starts on the second pulse and ends after two periods without one (at
  least the longest delay). The synced delay also settles on the clock period
  now, where it used to stop up to 3 ms short.
  The period can only be counted in whole 1 ms blocks, so a steady clock reads
  a block long or short now and then, and a real clock jitters as well. Each
  reading used to move the delay times a little, which bent the echoes' pitch:
  up to 3.5 cents at every pulse, and with Write held 20 to 60 cents with a
  steady clock and hundreds with a jittery one. Now the tempo is worked out at
  each pulse whatever Write and Freeze do, and what is left of its corrections
  is made up over about a second, never faster than 3.5 cents. A slide (Write
  held) goes on until it is within half a sample, then that takes over. With
  a clock the distance left is kept apart from the delay time and the read
  positions are worked out in fixed point: at long delays (LED 4) a float
  cannot hold the small steps, which moved in steps of 13.6 cents and stopped
  up to 8 samples short. On the computer (the Typhoon's
  `devtools/compare/clock_monsoon.cc`), once locked, Write held or not: at most
  about 2 cents of bend with a steady clock and 4 with +-2 ms of jitter, and on
  average within 0.2 ms of the clock. Without a clock nothing changed.
  Frozen, a beat that falls within the 64 samples of the loop's own restart no
  longer starts it a second time: that cut its crossfade off and clicked
  (2026-12-31; Clouds does it too).
  Going in and out of Freeze, and turning a frozen loop round, what was playing
  goes on for 64 samples and fades out under the new, instead of a jump; a loop
  in reverse fades out backwards at its restart. Tested on the computer
  (`shared/racklink/test_freeze.cc` of the superproject), not yet flashed. A Freeze shorter
  than 8 ms still clicks when its recording comes round, as in Clouds.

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
- RAM is almost full (about 1400 bytes left for the stack). Put large new state
  in the processor's workspace (see the shimmer in
  `GranularProcessor::Prepare`), not in class members or on the stack. The
  level meter and the debug port sit in the CCM (`clouds/clouds.cc`) to make
  room for the delay's clock state; 96 bytes of it are left. The CCM is not
  cleared at reset and DMA cannot reach it.
