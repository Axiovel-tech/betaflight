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

// The part of TI's spi.h that the LED strip driver uses. Only the names are the same.

#pragma once

#include <stdint.h>

typedef enum { SPI_PROT_POL0PHA1 = 1 } SPI_TransferProtocol;
typedef enum { SPI_MODE_CONTROLLER = 1 } SPI_Mode;
typedef enum { SPI_FIFO_TX0 = 0, SPI_FIFO_TX1 = 1 } SPI_TxFIFOLevel;
typedef enum { SPI_FIFO_RX16 = 16 } SPI_RxFIFOLevel;

#define SPI_O_TXBUF 0x10

void SPI_disableModule(uint32_t base);
void SPI_enableModule(uint32_t base);
void SPI_enableFIFO(uint32_t base);
void SPI_setConfig(uint32_t base, uint32_t clock, SPI_TransferProtocol protocol, SPI_Mode mode, uint32_t bitRate, uint16_t dataWidth);
void SPI_setFIFOInterruptLevel(uint32_t base, SPI_TxFIFOLevel txLevel, SPI_RxFIFOLevel rxLevel);
void SPI_writeDataNonBlocking(uint32_t base, uint16_t data);
