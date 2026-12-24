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

#include "drivers/bus_spi.h"
#include "drivers/dma.h"

#include "rtdma.h"

// Each of the two RTDMA controllers has 10 channels (TRM SPRUJ79C, RTDMA
// chapter). CPU1 assigns a controller to an owner; this port uses one of them.
#define F29_DMA_CHANNEL_COUNT           10
#define DMA_LAST_HANDLER                (DMA_FIRST_HANDLER + F29_DMA_CHANNEL_COUNT - 1)

#define DMA_DEVICE_NO(x)                (F29_DMA_CONTROLLER)
#define DMA_DEVICE_INDEX(x)             (x)
#define DMA_OUTPUT_INDEX                0
#define DMA_OUTPUT_STRING               "DMA%d Channel %d:"
#define DMA_INPUT_STRING                "DMA%d_CH%d"

dmaIdentifier_e dmaGetFreeIdentifier(void);
void f29DmaInit(void);
uint32_t f29DmaChannelBase(const dmaChannelDescriptor_t *descriptor);
DMA_Trigger f29SpiTxTrigger(spiDevice_e device);
void f29SpiStart(spiDevice_e device);
