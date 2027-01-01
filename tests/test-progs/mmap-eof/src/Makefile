CROSS_COMPILE ?= riscv64-linux-gnu-
CC = $(CROSS_COMPILE)gcc
CFLAGS = -static -O2 -Wall -Werror
OUT = ../bin/riscv/linux/mmap-eof

.PHONY: all clean

all: $(OUT)

$(OUT): mmap-eof.c
	mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -o $@ $<

clean:
	rm -f $(OUT)
