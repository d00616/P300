# Portable firmware library (AVR and ESP32): host tests
#   make test     build and run test/test_lib.c with the host compiler

CC     ?= cc
CFLAGS  = -std=c99 -Wall -Wextra -Werror -O1 -g -I.
SRC     = co2_baseline.c crc.c avr_image.c updi.c modbus_rtu.c p300_gateway.c p300_import.c p300_remote.c proto.c ntc.c sensirion_gas_index_algorithm.c

test: build/test_lib
	./build/test_lib

build/test_lib: test/test_lib.c $(SRC) *.h | build
	$(CC) $(CFLAGS) test/test_lib.c $(SRC) -lm -o $@

build:
	mkdir -p build

clean:
	rm -rf build

.PHONY: test clean
