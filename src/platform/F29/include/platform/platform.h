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

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "inc/hw_memmap.h"

typedef enum { DISABLE = 0, ENABLE = !DISABLE } FunctionalState;
typedef int32_t IRQn_Type;

// Peripherals are plain base addresses in driverlib. These types only give the
// shared code distinct pointer types to hold those addresses.
typedef struct { volatile uint32_t reg; } GPIO_TypeDef;
typedef struct { volatile uint32_t reg; } TIM_TypeDef;
typedef struct { volatile uint32_t reg; } DMA_TypeDef;
typedef struct { volatile uint32_t reg; } ADC_TypeDef;
typedef struct { volatile uint32_t reg; } USART_TypeDef;
typedef struct { volatile uint32_t reg; } SPI_TypeDef;
typedef struct { volatile uint32_t reg; } I2C_TypeDef;
typedef struct { volatile uint32_t reg; } QUADSPI_TypeDef;
typedef struct { uint32_t reg; } DMA_InitTypeDef;
typedef struct { uint32_t reg; } TIM_OCInitTypeDef;
typedef struct { uint32_t reg; } TIM_ICInitTypeDef;

#define F29_BASE(instance)              ((uint32_t)(uintptr_t)(instance))

// SPI1 is SPIA, UART1 is UARTA, and so on. A board that must reach a peripheral
// through another peripheral frame sets SPIx_BASE or UARTx_BASE in config.mk.
#define SPI1                            ((SPI_TypeDef *)SPIA_BASE)
#define SPI2                            ((SPI_TypeDef *)SPIB_BASE)
#define SPI3                            ((SPI_TypeDef *)SPIC_BASE)
#define SPI4                            ((SPI_TypeDef *)SPID_BASE)
#define SPI5                            ((SPI_TypeDef *)SPIE_BASE)

#define UART1                           ((USART_TypeDef *)UARTA_BASE)
#define UART2                           ((USART_TypeDef *)UARTB_BASE)
#define UART3                           ((USART_TypeDef *)UARTC_BASE)
#define UART4                           ((USART_TypeDef *)UARTD_BASE)
#define UART5                           ((USART_TypeDef *)UARTE_BASE)
#define UART6                           ((USART_TypeDef *)UARTF_BASE)

#define I2C1                            ((I2C_TypeDef *)I2CA_BASE)
#define I2C2                            ((I2C_TypeDef *)I2CB_BASE)

// Each GPIO data register covers 32 pins (TRM SPRUJ79C, GPIO chapter), so
// PA0 is GPIO0, PB0 is GPIO32 and PG31 is GPIO223.
#define DEFIO_PORT_PINS                 32

// CPU1 owns the pin multiplexer and the pad settings. IOConfigGPIO() uses only the
// mode: 1 and 2 are outputs. The rest of these values only satisfies the shared code.
#define IO_CONFIG(mode, speed, pupd)    ((mode) | ((speed) << 2) | ((pupd) << 5))
#define IOCFG_OUT_PP                    IO_CONFIG(1, 0, 0)
#define IOCFG_OUT_OD                    IO_CONFIG(2, 0, 0)
#define IOCFG_AF_PP                     0
#define IOCFG_AF_PP_PD                  0
#define IOCFG_AF_PP_UP                  0
#define IOCFG_AF_OD                     0
#define IOCFG_IPD                       IO_CONFIG(0, 0, 2)
#define IOCFG_IPU                       IO_CONFIG(0, 0, 1)
#define IOCFG_IN_FLOATING               IO_CONFIG(0, 0, 0)
#define SPI_IO_AF_CFG                   0
#define SPI_IO_AF_SCK_CFG_HIGH          0
#define SPI_IO_AF_SCK_CFG_LOW           0
#define SPI_IO_AF_SDI_CFG               0
#define SPI_IO_CS_CFG                   IOCFG_OUT_PP
#define SPI_IO_CS_HIGH_CFG              IOCFG_IPU

#define SERIAL_TRAIT_PIN_CONFIG         1
#define SERIAL_UART_FIRST_INDEX         1
#define UART_TRAIT_AF_PORT              1
#define UART_TX_BUFFER_ATTRIBUTE
#define UART_RX_BUFFER_ATTRIBUTE

// Program-optimised RAM has no wait states for fetches (datasheet SPRSP93E,
// memory map). The start-up code copies this section from flash. There is room for the
// functions too that other platforms leave in flash. The linker script adds more of them.
#define FAST_CODE                       __attribute__((section(".TI.ramfunc")))
#define FAST_CODE_NOINLINE              FAST_CODE __attribute__((noinline))
#define FAST_IRQ_HANDLER                FAST_CODE

// All data is in data-optimised RAM, which the DMA controllers can reach.
#define DMA_DATA_ZERO_INIT              __attribute__((aligned(4)))
#define DMA_DATA                        __attribute__((aligned(4)))
#define STATIC_DMA_DATA_AUTO            static __attribute__((aligned(4)))

#define DEFAULT_CPU_OVERCLOCK           0
#define TASK_GYROPID_DESIRED_PERIOD     125  // 8 kHz
#define SCHEDULER_DELAY_LIMIT           10

extern uint32_t SystemCoreClock;

// Each CPU has its own clock gates, so only CPU3 can start the clock of a peripheral that
// belongs to CPU3. The parameter is a SysCtl_PeripheralPCLOCKCR.
void f29EnablePeripheralClock(uint32_t peripheral);

extern uint32_t systemUniqueId[3];
#define U_ID_0                          (systemUniqueId[0])
#define U_ID_1                          (systemUniqueId[1])
#define U_ID_2                          (systemUniqueId[2])

#define PLATFORM_SUPPORTS_SOFTWARE_BOOTLOADER 0

#define USE_RPM_FILTER
#define USE_DYN_IDLE
#define USE_DYN_NOTCH_FILTER
#define USE_LATE_TASK_STATISTICS

#include "platform/interrupt.h"
