include $(TARGET_PLATFORM_DIR)/target/SITL/target.mk

INCLUDE_DIRS += $(PLATFORM_DIR)/common/motor_link

TARGET_SRC += \
            SIMULATOR/motor_link_file.c \
            common/motor_link/av32_link.c \
            common/motor_link/dshot_motor_link.c
