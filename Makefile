SDK_DEMO_PATH ?= .
BL_SDK_BASE ?= ../bouffalo_sdk
TANG_BOARD ?= console138k

export BL_SDK_BASE

PATH := $(shell realpath ../toolchain_gcc_t-head_linux/bin):$(PATH)

export PATH

CHIP ?= bl616
BOARD ?= bl616dk
CROSS_COMPILE ?= riscv64-unknown-elf-
COMX ?= COM13

cmake_definition+=-DTANG_BOARD=$(TANG_BOARD)

include $(BL_SDK_BASE)/project.build
