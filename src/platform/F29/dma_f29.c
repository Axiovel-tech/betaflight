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

#include "platform.h"

#ifdef USE_DMA

#include "common/printf.h"
#include "common/utils.h"

#include "drivers/dma_impl.h"

#include "platform/dma.h"

#include "interrupt.h"
#include "rtdma.h"
#include "sysctl.h"

#if F29_DMA_CONTROLLER == 1
#define DMA_CONTROLLER_CLOCK    SYSCTL_PERIPH_CLK_RTDMA1
#define DMA_CHANNEL_BASE(n)     RTDMA1CH ## n ## _BASE
#define DMA_FIRST_INTERRUPT     INT_RTDMA1CH1
#elif F29_DMA_CONTROLLER == 2
#define DMA_CONTROLLER_CLOCK    SYSCTL_PERIPH_CLK_RTDMA2
#define DMA_CHANNEL_BASE(n)     RTDMA2CH ## n ## _BASE
#define DMA_FIRST_INTERRUPT     INT_RTDMA2CH1
#else
#error "F29_DMA_CONTROLLER must be 1 or 2"
#endif

dmaChannelDescriptor_t dmaDescriptors[F29_DMA_CHANNEL_COUNT];

static const uint32_t dmaChannelBase[F29_DMA_CHANNEL_COUNT] = {
    DMA_CHANNEL_BASE(1), DMA_CHANNEL_BASE(2), DMA_CHANNEL_BASE(3), DMA_CHANNEL_BASE(4), DMA_CHANNEL_BASE(5),
    DMA_CHANNEL_BASE(6), DMA_CHANNEL_BASE(7), DMA_CHANNEL_BASE(8), DMA_CHANNEL_BASE(9), DMA_CHANNEL_BASE(10),
};

#define DEFINE_DMA_IRQ(n)                                                   \
    F29_INTERRUPT static void dmaChannel ## n ## Irq(void)                  \
    {                                                                       \
        dmaDescriptors[n - 1].irqHandlerCallback(&dmaDescriptors[n - 1]);   \
    }                                                                       \
    struct dummy_s

DEFINE_DMA_IRQ(1);
DEFINE_DMA_IRQ(2);
DEFINE_DMA_IRQ(3);
DEFINE_DMA_IRQ(4);
DEFINE_DMA_IRQ(5);
DEFINE_DMA_IRQ(6);
DEFINE_DMA_IRQ(7);
DEFINE_DMA_IRQ(8);
DEFINE_DMA_IRQ(9);
DEFINE_DMA_IRQ(10);

static f29InterruptHandler_t *const dmaIrq[F29_DMA_CHANNEL_COUNT] = {
    dmaChannel1Irq, dmaChannel2Irq, dmaChannel3Irq, dmaChannel4Irq, dmaChannel5Irq,
    dmaChannel6Irq, dmaChannel7Irq, dmaChannel8Irq, dmaChannel9Irq, dmaChannel10Irq,
};

void f29DmaInit(void)
{
    static bool initialised = false;

    if (initialised) {
        return;
    }
    initialised = true;

    f29EnablePeripheralClock(DMA_CONTROLLER_CLOCK);
    // Not DMA_initController(): its hard reset would also clear the access rights that
    // CPU1 has set
    for (unsigned i = 0; i < F29_DMA_CHANNEL_COUNT; i++) {
        DMA_triggerSoftReset(dmaChannelBase[i]);
        dmaDescriptors[i].channel = i;
    }
}

FAST_CODE uint32_t f29DmaChannelBase(const dmaChannelDescriptor_t *descriptor)
{
    return dmaChannelBase[descriptor->channel];
}

dmaIdentifier_e dmaGetFreeIdentifier(void)
{
    for (dmaIdentifier_e id = DMA_FIRST_HANDLER; id <= DMA_LAST_HANDLER; id++) {
        if (dmaGetOwner(id)->owner == OWNER_FREE) {
            return id;
        }
    }
    return DMA_NONE;
}

void dmaSetHandler(dmaIdentifier_e identifier, dmaCallbackHandlerFuncPtr callback, uint32_t priority, uint32_t userParam)
{
    if (identifier < DMA_FIRST_HANDLER || identifier > DMA_LAST_HANDLER || !callback) {
        return;
    }

    const int index = DMA_IDENTIFIER_TO_INDEX(identifier);
    dmaDescriptors[index].irqHandlerCallback = callback;
    dmaDescriptors[index].userParam = userParam;
    f29InterruptAttach(DMA_FIRST_INTERRUPT + index, dmaIrq[index], priority);
}

int dmaGetHandlerCount(void)
{
    return F29_DMA_CHANNEL_COUNT;
}

void dmaGetDisplayName(dmaIdentifier_e identifier, char *name)
{
    tfp_sprintf(name, DMA_OUTPUT_STRING, DMA_DEVICE_NO(identifier), DMA_DEVICE_INDEX(identifier));
}

// Only UART DMA uses this, and this port does not have it
uint32_t dmaGetDataLength(dmaResource_t *ref)
{
    UNUSED(ref);
    return 0;
}

#endif // USE_DMA
