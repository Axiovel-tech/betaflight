#
# TI F29H85x (C29x) CPU3 Make file include
#

DEFAULT_OUTPUT := elf

PLATFORM_SDK       := f29_sdk
PLATFORM_SDK_STAMP := $(F29_SDK_STAMP)

F29_DRIVERLIB_DIR = $(LIB_MODULES_DIR)/f29h85x-sdk/source/driverlib

CROSS_CC  = $(CCACHE) $(C29_TOOLS_BIN)c29clang
CROSS_CXX = $(CROSS_CC)
OBJCOPY   = $(C29_TOOLS_BIN)c29objcopy
OBJDUMP   = $(C29_TOOLS_BIN)c29objdump
READELF   = $(C29_TOOLS_BIN)c29readelf
SIZE      = $(C29_TOOLS_BIN)c29size

# c29clang has no GCC link-time optimisation and does not know this GCC warning
LTO             := no
CFLAGS_DISABLED += -Wunsafe-loop-optimizations

# Clang gives these warnings for shared code that GCC accepts. The atomic
# built-ins become calls to F29/atomic_f29.c, which is intended.
DEVICE_FLAGS += -Wno-atomic-alignment -Wno-constant-conversion -Wno-missing-field-initializers

SRC_CFLAGS_interrupt.c := -Wno-bitwise-op-parentheses
SRC_CFLAGS_sysctl.c    := -Wno-unused-but-set-variable

# c29clang rejects -Ofast and names -O3 -ffast-math as the same thing.
# common/explog_approx.c uses INFINITY. With finite maths only, clang calls that
# undefined behaviour.
ifneq ($(DEBUG),GDB)
OPTIMISE_DEFAULT := -O2 -fno-finite-math-only
OPTIMISE_SPEED   := -O3 -ffast-math -fno-finite-math-only
OPTIMISE_SIZE    := -Os -fno-finite-math-only
endif

INCLUDE_DIRS += \
            $(TARGET_PLATFORM_DIR) \
            $(TARGET_PLATFORM_DIR)/include \
            $(PLATFORM_DIR)/common/motor_link

SYS_INCLUDE_DIRS += $(F29_DRIVERLIB_DIR)

# -fshort-enums: src/main stores enums in packed structures and expects the size
# that the Arm EABI gives them.
ARCH_FLAGS = -mcpu=c29.c0 -mfpu=f64 -fshort-enums

# common/maths.c and other shared files do not include platform.h first, so the
# declarations that TI's C library lacks must come from the command line.
DEVICE_FLAGS += -include $(TARGET_PLATFORM_DIR)/include/platform/libc_compat.h

MCU_FLASH_SIZE ?= 1024

# Named .ld because the shared link command takes %.ld out of the list of inputs.
LD_SCRIPT ?= $(LINKER_DIR)/f29h85x_cpu3.ld

STARTUP_SRC = F29/start_f29h85x.S

LD_FLAGS = $(ARCH_FLAGS) \
              $(DEBUG_FLAGS) \
              -Wl,--map_file=$(TARGET_MAP) \
              $(LD_SCRIPT) \
              $(EXTRA_LD_FLAGS)

MCU_COMMON_SRC = \
            drivers/adc.c \
            drivers/bus_spi_config.c \
            drivers/light_ws2811strip.c \
            drivers/serial_pinconfig.c \
            common/motor_link/av32_link.c \
            common/motor_link/dshot_motor_link.c \
            F29/adc_f29.c \
            F29/atomic_f29.c \
            F29/bus_i2c_f29.c \
            F29/bus_spi_f29.c \
            F29/debug_f29.c \
            F29/dma_f29.c \
            F29/exti_f29.c \
            F29/interrupt_f29.c \
            F29/io_f29.c \
            F29/libc_compat.c \
            F29/light_ws2811strip_f29.c \
            F29/persistent.c \
            F29/pwm_motor_f29.c \
            F29/serial_uart_f29.c \
            F29/system.c

DEVICE_STDPERIPH_SRC = \
            f29h85x-sdk/source/driverlib/interrupt.c \
            f29h85x-sdk/source/driverlib/rtdma.c \
            f29h85x-sdk/source/driverlib/spi.c \
            f29h85x-sdk/source/driverlib/sysctl.c \
            f29h85x-sdk/source/driverlib/uart.c

MCU_EXCLUDES =
