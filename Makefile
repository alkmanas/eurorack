# Monsoon firmware: development entry point. Run `make help`.
#
# Wraps the Mutable Instruments makefiles (clouds/makefile and
# clouds/bootloader/makefile) with the toolchain and Python 2.7 env that
# devtools/setup.sh installs. Nothing here writes to the module: flashing is
# done with the .wav file (see MONSOON.md).

MONSOON_TOOLCHAIN ?= $(HOME)/opt/gcc-arm-none-eabi-4_8-2013q4
MONSOON_PY27      ?= $(HOME)/opt/monsoon-py27

export MONSOON_TOOLCHAIN
export MONSOON_PY27
# stmlib appends "bin/" to this, so it needs the trailing slash.
export TOOLCHAIN_PATH := $(MONSOON_TOOLCHAIN)/
# Puts devtools/bin/python (Python 2.7) in front of any other `python`.
export PATH := $(CURDIR)/devtools/bin:$(PATH)
export MPLBACKEND := Agg
export PYTHONPATH := $(CURDIR)

JOBS    ?= 8
APP_MK  := clouds/makefile
BL_MK   := clouds/bootloader/makefile
SUBMAKE  = $(MAKE) --no-print-directory

BUILD   := build/clouds
APP_ELF := $(BUILD)/clouds.elf
BL_ELF  := build/clouds_bootloader/clouds_bootloader.elf
WAV     := $(BUILD)/clouds.wav
COMBO   := $(BUILD)/clouds_bootloader_combo.hex
SIZE    := $(MONSOON_TOOLCHAIN)/bin/arm-none-eabi-size

BRANCH  := $(shell git branch --show-current 2>/dev/null)
VARIANT := $(patsubst monsoon-%,%,$(BRANCH))

# The sub-makes share build/; never run two of them at once (use JOBS=n instead of -j).
.NOTPARALLEL:

.PHONY: all help app bootloader combo wav size resources clean dist \
        doctor switch verify-release backup-flash upload flash program

all: wav combo size
	@echo
	@echo "Built $(VARIANT):"
	@echo "  $(WAV)    <- play into the module to update it (see MONSOON.md)"
	@echo "  $(COMBO)  <- bootloader + firmware, for an ST-Link only"

help:
	@echo "Monsoon firmware (current branch: $(BRANCH))"
	@echo
	@echo "  make                 build bootloader, firmware, combo hex and update .wav"
	@echo "  make app             build the firmware only (build/clouds/clouds.hex)"
	@echo "  make bootloader      build the bootloader only"
	@echo "  make wav             build the audio update file (build/clouds/clouds.wav)"
	@echo "  make combo           build bootloader + firmware in one .hex/.bin"
	@echo "  make size            flash/RAM usage"
	@echo "  make resources       regenerate clouds/resources.cc from clouds/resources/*.py"
	@echo "  make dist            copy the .wav and combo .hex to build/dist/ with variant + commit in the name"
	@echo "  make clean           remove build/clouds and build/clouds_bootloader"
	@echo
	@echo "  make switch V=stock|parasites|jkammerl   change firmware variant (branch + submodules)"
	@echo "  make doctor          check the toolchain, Python env and submodules"
	@echo "  make verify-release  check the build matches the official Monsoon release byte for byte"
	@echo "  make backup-flash    READ the module's flash over ST-Link into backups/ (writes nothing)"
	@echo
	@echo "There is deliberately no upload target. See MONSOON.md before flashing."

# The build dirs are created first: some stmlib versions (parasites) race on
# them under -j and print spurious "opening dependency file" errors.
# The .d files are deleted every time: stmlib only regenerates one when its
# .cc changes, so a header that starts including a new header would otherwise
# leave stale dependencies (objects not rebuilt, mismatched class layouts).
bootloader:
	@mkdir -p build/clouds_bootloader
	@find build/clouds_bootloader -name '*.d' -delete
	$(SUBMAKE) -j$(JOBS) -f $(BL_MK)

app:
	@mkdir -p $(BUILD)
	@find $(BUILD) -name '*.d' -delete
	$(SUBMAKE) -j$(JOBS) -f $(APP_MK)

combo: bootloader app
	$(SUBMAKE) -f $(APP_MK) $(BUILD)/clouds_bootloader_combo.bin

wav: app
	$(SUBMAKE) -f $(APP_MK) wav

size: bootloader app
	@$(SIZE) $(BL_ELF) $(APP_ELF)

# Full path: macOS's make 3.81 looks up its own recipes on the original PATH.
resources:
	devtools/bin/python stmlib/tools/resources_compiler.py clouds/resources/resources.py

clean:
	rm -rf build/clouds build/clouds_bootloader

# Builds from uncommitted changes get "-dirty-" plus a hash of the update file,
# so a later dirty build of the same commit doesn't overwrite an earlier one.
dist: wav combo
	@mkdir -p build/dist
	@name="monsoon-$(VARIANT)-$$(git rev-parse --short HEAD)$$(test -z "$$(git status --porcelain --untracked-files=no)" || echo -dirty-$$(shasum -a 256 $(WAV) | cut -c1-8))"; \
	cp $(WAV) "build/dist/$$name.wav"; \
	cp $(COMBO) "build/dist/$$name-combo.hex"; \
	echo "build/dist/$$name.wav"; echo "build/dist/$$name-combo.hex"

doctor:
	@devtools/doctor.sh

switch:
	@devtools/switch-variant.sh $(V)

verify-release: combo
	@devtools/verify-release.sh

backup-flash:
	@devtools/backup-flash.sh

upload flash program:
	@echo "No upload target on purpose."
	@echo "Normal update: make wav, then play build/clouds/clouds.wav into the module (MONSOON.md)."
	@echo "The MI makefile's 'upload' erases and rewrites the bootloader and the firmware the"
	@echo "module shipped with. Run 'make backup-flash' before any ST-Link write."
	@exit 1
