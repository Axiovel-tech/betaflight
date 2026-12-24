# TI C29x toolchain and F29H85x SDK
#
# This file is included by every build, so it only sets variables and targets.
# The compiler has a TI licence that each user must accept. For this reason there
# is no install target: install it by hand and set C29_CGT_PATH.

PLATFORM_SDKS += f29_sdk
PLATFORM_SDK_f29_sdk_SUBMODULE  := lib/modules/f29h85x-sdk
PLATFORM_SDK_f29_sdk_HYDRATE    := f29_sdk
PLATFORM_SDK_f29_sdk_TOOLS      :=
PLATFORM_SDK_f29_sdk_CC_INSTALL := c29_tools_install

F29_SDK_STAMP := $(ROOT_DIR)/lib/modules/f29h85x-sdk/.git

C29_CGT_PATH  ?= $(lastword $(sort $(wildcard $(TOOLS_DIR)/ti-cgt-c29_*)))
C29_TOOLS_BIN := $(if $(C29_CGT_PATH),$(C29_CGT_PATH)/bin/)

PLATFORM_SDK_f29_sdk_CC := $(C29_TOOLS_BIN)c29clang

## f29_sdk            : Hydrate TI F29H85x SDK submodule
.PHONY: f29_sdk
f29_sdk: $(F29_SDK_STAMP)

$(F29_SDK_STAMP):
	@echo "Hydrating f29h85x-sdk submodule"
	$(V1) git submodule update --init --checkout --depth 1 -- lib/modules/f29h85x-sdk || { echo "Failed to update f29h85x-sdk"; exit 1; }

## c29_tools_install  : Show how to install the TI C29x compiler
.PHONY: c29_tools_install
c29_tools_install:
	@echo "Download TI C29 Clang from https://www.ti.com/tool/C29-CGT, accept its licence, and set C29_CGT_PATH."
	@exit 1
