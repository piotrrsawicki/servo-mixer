# AVR Two-Channel RC Servo Mixer (Elevon / V-Tail)
# Usage: make [target] [MCU=attiny45|attiny2313] [PROGRAMMER=usbasp] [BITCLOCK=200]

.DEFAULT_GOAL := all
.DELETE_ON_ERROR:

# --- Project & Target Configuration ---
TARGET    := servo_mixer
SRCS      := servo_mixer.c
BUILD_DIR := build

MCU       ?= attiny45
F_CPU     ?= 8000000UL

# --- Per-MCU Defaults (avrdude part ID & 8 MHz internal RC + 2.7 V BOD fuses) ---
ifeq ($(MCU),attiny45)
  AVRDUDE_MCU ?= t45
  # ATtiny45 fuses:
  #   LFUSE = 0xe2 : 8 MHz internal RC, CKDIV8 = 1 (unprogrammed), 64 ms startup
  #   HFUSE = 0xdd : BODLEVEL = 101 (2.7 V brown-out detection), SPIEN = 0, RSTDISBL = 1
  LFUSE       ?= 0xe2
  HFUSE       ?= 0xdd
else ifeq ($(MCU),attiny2313)
  AVRDUDE_MCU ?= t2313
  # ATtiny2313 fuses:
  #   LFUSE = 0xe4 : 8 MHz internal RC, CKDIV8 = 1 (unprogrammed), 64 ms startup
  #   HFUSE = 0xdb : BODLEVEL = 101 (2.7 V brown-out detection), SPIEN = 0, RSTDISBL = 1
  LFUSE       ?= 0xe4
  HFUSE       ?= 0xdb
else
  $(error Unsupported MCU '$(MCU)'. Supported targets: attiny45, attiny2313)
endif

# --- Programmer Configuration ---
PROGRAMMER   ?= usbasp
BITCLOCK     ?= 200
AVRDUDE_PORT ?=

# --- Toolchain ---
CC       := avr-gcc
OBJCOPY  := avr-objcopy
OBJDUMP  := avr-objdump
SIZE     := avr-size
AVRDUDE  := avrdude
HOST_CC  := gcc

# --- Compiler & Linker Flags ---
CFLAGS := \
	-std=gnu99 \
	-mmcu=$(MCU) \
	-DF_CPU=$(F_CPU) \
	-Os -g -flto \
	-ffreestanding \
	-funsigned-char \
	-funsigned-bitfields \
	-fpack-struct \
	-fshort-enums \
	-ffunction-sections \
	-fdata-sections \
	-Wall -Wextra -pedantic -Wstrict-prototypes -Wundef -Werror \
	-MMD -MP

LDFLAGS := \
	-mmcu=$(MCU) \
	-Os -flto \
	-Wl,--relax,--gc-sections

AVRDUDE_FLAGS := -p $(AVRDUDE_MCU) -c $(PROGRAMMER) -B $(BITCLOCK)
ifneq ($(strip $(AVRDUDE_PORT)),)
	AVRDUDE_FLAGS += -P $(AVRDUDE_PORT)
endif

# --- Build Artifacts ---
MCU_BUILD_DIR := $(BUILD_DIR)/$(MCU)
OBJS          := $(patsubst %.c,$(MCU_BUILD_DIR)/%.o,$(SRCS))
DEPS          := $(OBJS:.o=.d)
ELF           := $(MCU_BUILD_DIR)/$(TARGET).elf
HEX           := $(MCU_BUILD_DIR)/$(TARGET).hex
LSS           := $(MCU_BUILD_DIR)/$(TARGET).lss
TEST_BIN      := $(BUILD_DIR)/test
SIM_BIN       := $(BUILD_DIR)/sim_mixer
SIM_INC       ?= /usr/include/simavr
SIM_ARGS      ?=

.PHONY: all all-mcus attiny45 attiny2313 size disasm test sim sim-all flash upload fuses read-fuses clean help

# --- Build Targets ---
all: $(HEX) size

attiny45:
	$(MAKE) MCU=attiny45 all

attiny2313:
	$(MAKE) MCU=attiny2313 all

all-mcus: attiny45 attiny2313

$(BUILD_DIR) $(MCU_BUILD_DIR):
	mkdir -p $@

$(MCU_BUILD_DIR)/%.o: %.c | $(MCU_BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(ELF): $(OBJS)
	$(CC) $(LDFLAGS) $^ -o $@

$(HEX): $(ELF)
	$(OBJCOPY) -O ihex -R .eeprom $< $@

size: $(ELF)
	$(SIZE) --mcu=$(MCU) -C $<

disasm: $(LSS)

$(LSS): $(ELF)
	$(OBJDUMP) -h -S $< > $@

# --- Host Unit Tests ---
$(TEST_BIN): test.c mixer_core.h | $(BUILD_DIR)
	$(HOST_CC) -std=c99 -Wall -Wextra -pedantic -Wstrict-prototypes -Wundef -Werror $< -o $@

test: $(TEST_BIN)
	./$<

# --- simavr Firmware Simulation ---
$(SIM_BIN): sim/sim_mixer.c | $(BUILD_DIR)
	$(HOST_CC) -std=c99 -O2 -Wall -Wextra -Werror -I$(SIM_INC) $< -o $@ -lsimavr -lm

sim: $(ELF) $(SIM_BIN)
	./$(SIM_BIN) --mcu $(MCU) --elf $(ELF) $(SIM_ARGS)

sim-all:
	$(MAKE) MCU=attiny45 sim
	$(MAKE) MCU=attiny2313 sim

# --- Programming Targets ---
flash: $(HEX)
	$(AVRDUDE) $(AVRDUDE_FLAGS) -U flash:w:$<:i

upload: flash

fuses:
	$(AVRDUDE) $(AVRDUDE_FLAGS) -U lfuse:w:$(LFUSE):m -U hfuse:w:$(HFUSE):m

read-fuses:
	$(AVRDUDE) $(AVRDUDE_FLAGS) -U lfuse:r:-:h -U hfuse:r:-:h -U efuse:r:-:h

# --- Maintenance ---
clean:
	rm -rf $(BUILD_DIR)

help:
	@printf "Targets:\n"
	@printf "  all         Build firmware (%s) and print memory usage (default)\n" "$(HEX)"
	@printf "  all-mcus    Build firmware for both attiny45 and attiny2313\n"
	@printf "  attiny45    Build firmware for ATtiny45\n"
	@printf "  attiny2313  Build firmware for ATtiny2313\n"
	@printf "  flash       Build and flash firmware to %s (alias: upload)\n" "$(MCU)"
	@printf "  fuses       Program LFUSE (%s) and HFUSE (%s) for %s\n" "$(LFUSE)" "$(HFUSE)" "$(MCU)"
	@printf "  read-fuses  Read current MCU fuses\n"
	@printf "  size        Show Flash and SRAM usage for %s\n" "$(MCU)"
	@printf "  disasm      Generate disassembly listing (%s)\n" "$(LSS)"
	@printf "  test        Build and run host unit tests (test.c)\n"
	@printf "  sim         Build firmware & run simavr testbench for %s (pass SIM_ARGS=... to customize)\n" "$(MCU)"
	@printf "  sim-all     Build & run simavr testbench for both attiny45 and attiny2313\n"
	@printf "  clean       Remove %s/\n" "$(BUILD_DIR)"
	@printf "\nOverridable variables:\n"
	@printf "  MCU=%s AVRDUDE_MCU=%s F_CPU=%s\n" "$(MCU)" "$(AVRDUDE_MCU)" "$(F_CPU)"
	@printf "  PROGRAMMER=%s BITCLOCK=%s AVRDUDE_PORT=<port>\n" "$(PROGRAMMER)" "$(BITCLOCK)"
	@printf "  LFUSE=%s HFUSE=%s\n" "$(LFUSE)" "$(HFUSE)"

-include $(DEPS)
