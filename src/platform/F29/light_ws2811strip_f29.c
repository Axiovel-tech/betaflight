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

/*
 * LED strip on the data output of an SPI port. The clock output is not used.
 *
 * One LED bit is four SPI bits of 330 ns: 1000 is a zero and 1100 is a one. This is
 * in the range of the WS2812B (T0H 250 to 550 ns, T1H 650 to 950 ns) and of the
 * WS2812C-2020 (T0H 220 to 380 ns, T1H 580 to 1000 ns). The low time of a one, 660 ns,
 * is 60 ns longer than the WS2812B data sheet allows; that part takes a longer low
 * time as long as it is much shorter than the reset time.
 *
 * Each SPI word starts high and ends low. A pause between two words, for example when
 * DMA is late, thus only makes a low time longer.
 */

#include "platform.h"

#ifdef USE_LED_STRIP

#include "build/atomic.h"

#include "common/color.h"
#include "common/maths.h"
#include "common/utils.h"

#include "drivers/bus_spi.h"
#include "drivers/bus_spi_impl.h"
#include "drivers/dma.h"
#include "drivers/dma_impl.h"
#include "drivers/io.h"
#include "drivers/light_ws2811strip.h"
#include "drivers/nvic.h"

#include "platform/dma.h"

#include "rtdma.h"
#include "spi.h"

// The board names the SPI port whose data output drives the strip
#ifndef F29_LED_STRIP_SPI_DEVICE
#define F29_LED_STRIP_SPI_DEVICE    SPIINVALID
#endif

#define LED_SPI_CLOCK_HZ            3000000     // the next possible clock above is 3.03 MHz
#define LED_WORDS_PER_BYTE          2
#define LED_MAX_BYTES               4           // GRBW

// As in bus_spi_f29.c: works with a level and with an edge as the DMA trigger. One word of
// 5.3 us is still in the FIFO when the trigger comes.
#define DMA_TX_LEVEL                SPI_FIFO_TX1
#define DMA_BURST_WORDS             8

// The WS2812C-2020 needs more than 280 us low as the end of a frame. At 3.03 MHz a word
// is 5.3 us, so 57 words are enough. Up to 7 of the 64 go to complete the last burst.
#define LED_RESET_WORDS             64

#define LED_BUFFER_WORDS            (WS2811_LED_STRIP_LENGTH * LED_MAX_BYTES * LED_WORDS_PER_BYTE + LED_RESET_WORDS)

static DMA_DATA_ZERO_INIT uint16_t ledBuffer[LED_BUFFER_WORDS];
static ioTag_t ledIoTag = IO_TAG_NONE;
static ledStripFormatRGB_e ledFormat = LED_GRB;
static uint32_t ledSpiBase;
static uint32_t ledDmaChannel;

static uint16_t encodeNibble(uint8_t nibble)
{
    uint16_t word = 0x8888;
    for (unsigned bit = 0; bit < 4; bit++) {
        if (nibble & (1 << bit)) {
            word |= 0x4 << (4 * bit);
        }
    }
    return word;
}

FAST_CODE static void ledDmaHandler(dmaChannelDescriptor_t *descriptor)
{
    UNUSED(descriptor);

    // The rest in the FIFO is a part of the reset time
    ws2811LedDataTransferInProgress = false;
}

void ws2811LedStripInit(ioTag_t ioTag, ledStripFormatRGB_e format)
{
    ledIoTag = ioTag;
    ledFormat = format;
}

bool ws2811LedStripHardwareInit(void)
{
    const spiDevice_e device = F29_LED_STRIP_SPI_DEVICE;
    const IO_t io = IOGetByTag(ledIoTag);

    // A port with a clock pin is a normal SPI bus
    if (device == SPIINVALID || spiDevice[device].dev || !io || !IOIsFreeOrPreinit(io)) {
        return false;
    }

    f29DmaInit();
    const dmaIdentifier_e dmaId = dmaGetFreeIdentifier();
    if (dmaId == DMA_NONE || !dmaAllocate(dmaId, OWNER_LED_STRIP, 0)) {
        return false;
    }
    ledDmaChannel = f29DmaChannelBase(dmaGetDescriptorByIdentifier(dmaId));
    ledSpiBase = F29_BASE(spiHardware[device].reg);

    const uint32_t divider = SystemCoreClock / LED_SPI_CLOCK_HZ;
    f29SpiStart(device);
    SPI_setConfig(ledSpiBase, SystemCoreClock, SPI_PROT_POL0PHA1, SPI_MODE_CONTROLLER, SystemCoreClock / divider, 16);
    SPI_enableModule(ledSpiBase);

    DMA_configMode(ledDmaChannel, f29SpiTxTrigger(device), DMA_CFG_ONESHOT_DISABLE | DMA_CFG_CONTINUOUS_DISABLE | DMA_CFG_SIZE_16BIT);
    DMA_configBurst(ledDmaChannel, DMA_BURST_WORDS * sizeof(uint16_t), sizeof(uint16_t), 0);
    DMA_setInterruptMode(ledDmaChannel, DMA_INT_AT_END);
    DMA_enableInterrupt(ledDmaChannel);
    DMA_enableTrigger(ledDmaChannel);
    dmaSetHandler(dmaId, ledDmaHandler, NVIC_PRIO_WS2811_DMA, 0);

    IOInit(io, OWNER_LED_STRIP, 0);

    return true;
}

void ws2811LedStripUpdateTransferBuffer(const rgbColor24bpp_t *color, unsigned ledIndex)
{
    if (ledIndex >= WS2811_LED_STRIP_LENGTH) {
        return;
    }

    const uint8_t red = color->rgb.r;
    const uint8_t green = color->rgb.g;
    const uint8_t blue = color->rgb.b;
    const uint8_t data[LED_MAX_BYTES] = {
        ledFormat == LED_RGB ? red : green,
        ledFormat == LED_RGB ? green : red,
        blue,
        MIN(MIN(red, green), blue),
    };
    const unsigned byteCount = ledFormat == LED_GRBW ? 4 : 3;

    uint16_t *word = &ledBuffer[ledIndex * byteCount * LED_WORDS_PER_BYTE];
    for (unsigned i = 0; i < byteCount; i++) {
        *word++ = encodeNibble(data[i] >> 4);
        *word++ = encodeNibble(data[i] & 0x0f);
    }
}

void ws2811LedStripStartTransfer(void)
{
    const unsigned byteCount = ledFormat == LED_GRBW ? 4 : 3;
    const unsigned ledWords = WS2811_LED_STRIP_LENGTH * byteCount * LED_WORDS_PER_BYTE;
    const unsigned burstCount = (ledWords + LED_RESET_WORDS) / DMA_BURST_WORDS;

    f29MemoryBarrierAt((const volatile uint32_t *)&ledBuffer[ledWords - 2]);

    // Nothing reads the receive FIFO, and its overflow has no effect. The first burst
    // comes from the CPU. No interrupt may come in between, for the same reasons as in
    // spiInternalStartDMA().
    ATOMIC_BLOCK(NVIC_PRIO_MAX) {
        SPI_setFIFOInterruptLevel(ledSpiBase, SPI_FIFO_TX0, SPI_FIFO_RX16);
        for (unsigned i = 0; i < DMA_BURST_WORDS; i++) {
            SPI_writeDataNonBlocking(ledSpiBase, ledBuffer[i]);
        }

        DMA_configAddresses(ledDmaChannel, (const void *)(uintptr_t)(ledSpiBase + SPI_O_TXBUF), &ledBuffer[DMA_BURST_WORDS]);
        DMA_configTransfer(ledDmaChannel, burstCount - 1, sizeof(uint16_t), 0);
        DMA_clearTriggerFlag(ledDmaChannel);
        DMA_startChannel(ledDmaChannel);
        SPI_setFIFOInterruptLevel(ledSpiBase, DMA_TX_LEVEL, SPI_FIFO_RX16);
    }
}

#endif // USE_LED_STRIP
