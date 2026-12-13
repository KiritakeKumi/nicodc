# SPDX-License-Identifier: GPL-2.0
# Copyright (c) 2026 Kiritake Kumi
# Out-of-tree Kbuild Makefile for nicodc DRM/KMS driver & userspace test tools

obj-m := nicodc.o
nicodc-y := nicodc_drv.o nicodc_core_kms.o nicodc_pci.o nicodc_platform.o

KDIR ?= /lib/modules/$(shell uname -r)/build
PWD  := $(shell pwd)

CC      ?= gcc
CFLAGS  ?= -O2 -Wall -Wextra -std=gnu11

.PHONY: all module test unit-test clean

all: module test unit-test

module:
	$(MAKE) -C $(KDIR) M=$(PWD) modules

test: nicodc_kms_test

unit-test: test_cru_calc
	./test_cru_calc

nicodc_kms_test: nicodc_kms_test.c nicodc_regs.h
	$(CC) $(CFLAGS) -o $@ nicodc_kms_test.c

test_cru_calc: test_cru_calc.c nicodc_ics55_hw.h nicodc_regs.h
	$(CC) $(CFLAGS) -Werror -o $@ test_cru_calc.c

clean:
	$(MAKE) -C $(KDIR) M=$(PWD) clean
	rm -f nicodc_kms_test test_cru_calc test_cru_calc.exe
