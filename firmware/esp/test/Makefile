# Host tests of the platform independent parts of the XIAO firmware
#   make test
CC     ?= cc
CFLAGS  = -std=c99 -Wall -Wextra -Werror -O1 -g -I../main -I../../lib
SRC     = ../main/ha.c ../main/json_util.c ../main/update_manifest.c ../main/notify_fmt.c

test: build/test_esp
	./build/test_esp build/json.txt
	python3 -c 'import json,sys; [json.loads(l) for l in open("build/json.txt")]; print("json ok:", sum(1 for _ in open("build/json.txt")), "documents")'

build/test_esp: test_esp.c $(SRC) ../main/*.h | build
	$(CC) $(CFLAGS) test_esp.c $(SRC) -o $@

build:
	mkdir -p build

clean:
	rm -rf build

.PHONY: test clean
