# Tests of the drivers in src/platform/F29 with a model of the F29H85x peripherals.
# The drivers and TI's driverlib are the real ones, so the tests need the submodule.
#
# GCC only: hw_hook.h replaces the register macros, and for that the C files are compiled
# as C++, with -fpermissive. -fsanitize=thread only adds the hooks that model.cc defines.
# The drivers keep addresses in 32 bits, hence -no-pie and an x86-64 host.

F29_TEST_DIR   := f29h85x
F29_OBJECT_DIR := $(OBJECT_DIR)/f29h85x
F29_SDK_DIR    := $(ROOT)/lib/modules/f29h85x-sdk/source/driverlib
F29_CC         ?= gcc
F29_CXX        ?= g++
F29_OBJCOPY    ?= objcopy

F29_TESTS := spi uart system

F29_CXX_SRC := \
            ../platform/F29/adc_f29.c \
            ../platform/F29/bus_spi_f29.c \
            ../platform/F29/dma_f29.c \
            ../platform/F29/exti_f29.c \
            ../platform/F29/interrupt_f29.c \
            ../platform/F29/light_ws2811strip_f29.c \
            ../platform/F29/persistent.c \
            ../platform/F29/serial_uart_f29.c \
            ../platform/F29/system.c \
            $(F29_SDK_DIR)/interrupt.c \
            $(F29_SDK_DIR)/rtdma.c \
            $(F29_SDK_DIR)/spi.c \
            $(F29_SDK_DIR)/sysctl.c \
            $(F29_SDK_DIR)/uart.c

F29_C_SRC := \
            $(USER_DIR)/common/printf.c \
            $(USER_DIR)/common/typeconversion.c \
            $(USER_DIR)/drivers/bus_spi.c \
            $(USER_DIR)/drivers/dma.c \
            $(USER_DIR)/drivers/resource.c \
            $(USER_DIR)/drivers/serial.c \
            $(USER_DIR)/drivers/serial_uart.c \
            $(USER_DIR)/io/serial_resource.c

F29_FIRMWARE_OBJS := $(addprefix $(F29_OBJECT_DIR)/firmware/,$(notdir $(F29_CXX_SRC:=.o) $(F29_C_SRC:=.o)))
F29_MODEL_OBJS    := $(addprefix $(F29_OBJECT_DIR)/,model.o firmware.o gtest-all.o gtest_main.o)

F29_INCLUDE_DIRS := \
            $(F29_TEST_DIR) \
            $(USER_DIR) \
            ../platform/F29/target/F29H85X \
            ../platform/F29/include \
            ../platform/F29 \
            ../platform/common/motor_link \
            $(MAVLINK_LIB_DIR)

F29_FLAGS := -O1 -g -MMD -MP -ffunction-sections -no-pie -fno-pie -fexceptions \
            $(addprefix -I,$(F29_INCLUDE_DIRS)) -isystem $(F29_SDK_DIR) -isystem $(GTEST_DIR)/inc \
            -DF29H85X -DTARGET_FLASH_SIZE=1024 -DUSE_LED_STRIP \
            -DF29_LED_STRIP_SPI_DEVICE=SPIDEV_4 -DF29_XINT1_PIN=PA26 -DF29_XINT2_PIN=PA27 \
            '-DF29_ADC_VBAT={ ADCCRESULT_BASE, ADC_SOC_NUMBER1 }'
F29_CXX_FLAGS := $(F29_FLAGS) -std=gnu++20
F29_FIRMWARE_FLAGS := -w -fsanitize=thread

vpath %.c $(sort $(dir $(F29_CXX_SRC) $(F29_C_SRC)))

# The model does the work of the start-up code, so it must find the variables of the firmware
define f29-firmware-sections
	$(V1) $(F29_OBJCOPY) --rename-section .data=f29_data --rename-section .bss=f29_bss $@
endef

$(addprefix $(F29_OBJECT_DIR)/firmware/,$(notdir $(F29_CXX_SRC:=.o))): $(F29_OBJECT_DIR)/firmware/%.c.o: %.c $(F29_TEST_DIR)/driver.cc $(F29_TEST_DIR)/hw_hook.h $(F29_TEST_DIR)/f29h85x.mk
	@echo "compiling $<" "$(STDOUT)"
	$(V1) mkdir -p $(dir $@)
	$(V1) $(F29_CXX) $(F29_CXX_FLAGS) $(F29_FIRMWARE_FLAGS) -fpermissive -include $(F29_TEST_DIR)/hw_hook.h \
                '-DF29_SOURCE="$(abspath $<)"' -c $(F29_TEST_DIR)/driver.cc -o $@
	$(f29-firmware-sections)

$(addprefix $(F29_OBJECT_DIR)/firmware/,$(notdir $(F29_C_SRC:=.o))): $(F29_OBJECT_DIR)/firmware/%.c.o: %.c $(F29_TEST_DIR)/f29h85x.mk
	@echo "compiling $<" "$(STDOUT)"
	$(V1) mkdir -p $(dir $@)
	$(V1) $(F29_CC) $(F29_FLAGS) $(F29_FIRMWARE_FLAGS) -std=gnu17 -D_GNU_SOURCE -c $< -o $@
	$(f29-firmware-sections)

$(F29_OBJECT_DIR)/%.o: $(F29_TEST_DIR)/%.cc $(F29_TEST_DIR)/f29h85x.mk
	@echo "compiling $<" "$(STDOUT)"
	$(V1) mkdir -p $(dir $@)
	$(V1) $(F29_CXX) $(F29_CXX_FLAGS) -O2 -Wall -Wextra -Wno-missing-field-initializers -include $(F29_TEST_DIR)/hw_hook.h -c $< -o $@

$(F29_OBJECT_DIR)/gtest%.o: $(GTEST_DIR)/src/gtest%.cc
	$(V1) mkdir -p $(dir $@)
	$(V1) $(F29_CXX) $(F29_CXX_FLAGS) -w -I$(GTEST_DIR) -c $< -o $@

$(F29_OBJECT_DIR)/%_unittest: $(F29_OBJECT_DIR)/%_unittest.o $(F29_MODEL_OBJS) $(F29_FIRMWARE_OBJS)
	@echo "linking $@" "$(STDOUT)"
	$(V1) $(F29_CXX) -no-pie -Wl,--gc-sections $^ -o $@

-include $(wildcard $(F29_OBJECT_DIR)/*.d $(F29_OBJECT_DIR)/firmware/*.d)

.PHONY: test-f29 $(F29_TESTS:%=test_f29_%)
.PRECIOUS: $(F29_OBJECT_DIR)/%.o

$(F29_TESTS:%=test_f29_%): test_f29_%: $(F29_OBJECT_DIR)/%_unittest
	$(V1) $< $(EXEC_OPTS) "$(STDOUT)" && echo "running $@: PASS"

## test-f29    : Build and run the tests of the F29 drivers with a model of the chip
ifneq ($(wildcard $(F29_SDK_DIR)/spi.h),)
test-f29: $(F29_TESTS:%=test_f29_%)
else
test-f29:
	@echo "test-f29: SKIPPED, the submodule lib/modules/f29h85x-sdk is missing (git submodule update --init --checkout -- lib/modules/f29h85x-sdk)"
endif
