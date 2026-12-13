# P300-ESP32 mainboard, U7 (AVR128DA48) firmware
#   make            build build/p300-avr.hex
#   make test       host tests of the portable library (../lib)
#   make flash      SerialUPDI with pymcuprog (PORT=/dev/ttyUSB0), also sets the fuses, see README.md

MCU     = avr128da48
F_CPU   = 24000000UL
PORT   ?= /dev/ttyUSB0
TARGET  = build/p300-avr

LIB = ../lib
SRC = $(wildcard src/*.c) $(LIB)/co2_baseline.c $(LIB)/crc.c $(LIB)/modbus_rtu.c $(LIB)/ntc.c $(LIB)/p300_remote.c $(LIB)/proto.c $(LIB)/sensirion_gas_index_algorithm.c
OBJ = $(patsubst %.c,build/%.o,$(notdir $(SRC)))
vpath %.c src $(LIB)

CC      = avr-gcc
OBJCOPY = avr-objcopy
SIZE    = avr-size
GIT_HASH  := $(shell git rev-parse --short=8 HEAD 2>/dev/null || echo 0)
GIT_DIRTY := $(shell git diff --quiet HEAD -- . ../lib ../VERSION 2>/dev/null && echo 0 || echo 1)
# firmware/VERSION (X.Y.Z), the same for AVR and XIAO
FW_VER    := $(subst ., ,$(shell cat ../VERSION))
# optional functions (lib/protocol.h), off in releases: make KINDLE=1
KINDLE    ?= 0
CFLAGS  = -mmcu=$(MCU) -DF_CPU=$(F_CPU) -DFW_BUILD=0x$(GIT_HASH)UL -DFW_DIRTY=$(GIT_DIRTY) -DP300_KINDLE=$(KINDLE) \
          -DFW_MAJOR=$(word 1,$(FW_VER)) -DFW_MINOR=$(word 2,$(FW_VER)) -DFW_PATCH=$(word 3,$(FW_VER)) -Os -std=gnu11 -Wall -Wextra -Wno-unused-parameter -Isrc -I$(LIB) \
          -ffunction-sections -fdata-sections -flto
LDFLAGS = -mmcu=$(MCU) -Wl,--gc-sections -flto -lm

all: $(TARGET).hex $(TARGET).img size

build/%.o: %.c src/*.h $(LIB)/*.h | build
	$(CC) $(CFLAGS) -c $< -o $@

$(TARGET).elf: $(OBJ)
	$(CC) $(OBJ) $(LDFLAGS) -o $@

$(TARGET).hex: $(TARGET).elf
	$(OBJCOPY) -O ihex -R .eeprom $< $@

# compact image for the XIAO (embedded into its firmware, flashed over UPDI): ../lib/avr_image.h
$(TARGET).img: $(TARGET).hex ../tools/avrimg.py
	python3 ../tools/avrimg.py $< $@

# the image must leave the two settings pages at the end of the flash free (STORE_PAGE_A, lib/protocol.h)
size: $(TARGET).elf
	$(SIZE) $<
	@end=$$(avr-nm $< | awk '/ __rodata_load_end$$/ {print $$1}'); \
	 if [ $$((0x$$end)) -gt $$((0x1FC00)) ]; then echo "image reaches the settings pages (0x1FC00)"; exit 1; fi

build:
	mkdir -p build

test:
	$(MAKE) -C $(LIB) test

# --erase also clears the EEPROM and the settings pages; then the fuses for the settings in the flash
# (BOOTSIZE 0xFE, CODESIZE 0x00, lib/protocol.h STORE_FUSE_*; fuse offsets 7 and 8)
flash: $(TARGET).hex
	pymcuprog write -t uart -u $(PORT) -d $(MCU) -f $(TARGET).hex --erase --verify
	pymcuprog write -t uart -u $(PORT) -d $(MCU) -m fuses -o 7 -l 0x00 0xFE

clean:
	rm -rf build

.PHONY: all size test flash clean
