# SPDX-License-Identifier: GPL-3.0-only
CC      ?= gcc
CFLAGS  ?= -O2 -std=gnu11 -Wall -Wextra -Werror
LDFLAGS ?= -lpthread

.PHONY: all test clean

all: test_liba10fec a10_fec_dma_test

test_liba10fec: test_liba10fec.c liba10fec.c liba10fec.h
	$(CC) $(CFLAGS) -o $@ test_liba10fec.c liba10fec.c $(LDFLAGS)

a10_fec_dma_test: a10_fec_dma_test.c a10_fec_golden.h
	$(CC) $(CFLAGS) -o $@ a10_fec_dma_test.c $(LDFLAGS)

test: test_liba10fec
	./test_liba10fec

clean:
	rm -f test_liba10fec a10_fec_dma_test
