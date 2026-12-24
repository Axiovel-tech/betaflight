/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * Betaflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

#ifndef TARGET_BOARD_IDENTIFIER
#define TARGET_BOARD_IDENTIFIER "F29H"
#endif

#ifndef USBD_PRODUCT_STRING
#define USBD_PRODUCT_STRING     "Betaflight F29H85X"
#endif

#define USE_UART1
#define USE_UART2
#define USE_UART3
#define USE_UART4
#define USE_UART5
#define USE_UART6
#define UARTHARDWARE_MAX_PINS   1

#define USE_SPI
#define SPIDEV_COUNT            5
#define USE_SPI_DEVICE_1
#define USE_SPI_DEVICE_2
#define USE_SPI_DEVICE_3
#define USE_SPI_DEVICE_4
#define USE_SPI_DEVICE_5
#define USE_SPI_DMA_ENABLE_LATE
#define MAX_SPI_PIN_SEL         1

#define USE_I2C
#define I2CDEV_COUNT            2
#define USE_I2C_DEVICE_1
#define USE_I2C_DEVICE_2

// The crystal that CPU1 uses for the PLL
#ifndef SYSTEM_HSE_MHZ
#define SYSTEM_HSE_MHZ          25
#endif

// The motor control program limits the power and reports it
#define ENABLE_MOTOR_POWER_STATUS 1
#define USE_MOTOR_LINK

// The telemetry comes with every message of that program
#ifndef DEFAULT_DSHOT_TELEMETRY
#define DEFAULT_DSHOT_TELEMETRY DSHOT_TELEMETRY_ON
#endif

#define USE_EXTI
#define USE_ADC

// The controller must be the one that CPU1 gives to CPU3.
#ifndef F29_DMA_CONTROLLER
#define F29_DMA_CONTROLLER      2
#endif

// TI's flash API is under a licence that is not compatible with the GPL, so the
// settings go to the external flash chip.
#if !defined(CONFIG_IN_EXTERNAL_FLASH) && !defined(CONFIG_IN_SDCARD) && !defined(CONFIG_IN_RAM)
#define CONFIG_IN_EXTERNAL_FLASH
#endif
#ifndef EEPROM_SIZE
#define EEPROM_SIZE             8192
#endif

// Not implemented on this platform, see src/platform/F29/README.md
#undef USE_CAMERA_CONTROL
#undef USE_DMA_SPEC
#undef USE_DSHOT_BITBANG
#undef USE_DSHOT_DMAR
#undef USE_ESCSERIAL
#undef USE_ESCSERIAL_SIMONK
#undef USE_RANGEFINDER_HCSR04
#undef USE_RX_PPM
#undef USE_RX_PWM
#undef USE_RX_SPI
#undef USE_RX_CC2500
#undef USE_RX_EXPRESSLRS
#undef USE_RX_SX1280
#undef USE_RX_SX127X
#undef USE_SERIAL_4WAY_BLHELI_BOOTLOADER
#undef USE_SERIAL_4WAY_BLHELI_INTERFACE
#undef USE_SERIAL_4WAY_SK_BOOTLOADER
#undef USE_SERVOS
#undef USE_SOFTSERIAL1
#undef USE_SOFTSERIAL2
#undef USE_TIMER
#undef USE_TRANSPONDER
#undef USE_USB_MSC
#undef USE_VCP
#undef USE_VTX_RTC6705
#undef USE_VTX_RTC6705_SOFTSPI
