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

// The part of TI's rtdma.h that the LED strip driver uses. Only the names are the same.

#pragma once

#include <stdint.h>

typedef enum { DMA_TRIGGER_TEST = 7 } DMA_Trigger;
typedef enum { DMA_INT_AT_END = 1 } DMA_InterruptMode;

#define DMA_CFG_ONESHOT_DISABLE     0U
#define DMA_CFG_CONTINUOUS_DISABLE  0U
#define DMA_CFG_SIZE_16BIT          0U

void DMA_configMode(uint32_t base, DMA_Trigger trigger, uint32_t config);
void DMA_configBurst(uint32_t base, uint16_t size, int16_t srcStep, int16_t destStep);
void DMA_configAddresses(uint32_t base, const void *destAddr, const void *srcAddr);
void DMA_configTransfer(uint32_t base, uint32_t transferSize, int16_t srcStep, int16_t destStep);
void DMA_setInterruptMode(uint32_t base, DMA_InterruptMode mode);
void DMA_enableInterrupt(uint32_t base);
void DMA_enableTrigger(uint32_t base);
void DMA_clearTriggerFlag(uint32_t base);
void DMA_startChannel(uint32_t base);
