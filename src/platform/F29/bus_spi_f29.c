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

#include <string.h>

#include "platform.h"

#ifdef USE_SPI

#include "common/maths.h"
#include "common/utils.h"

#include "drivers/bus.h"
#include "drivers/bus_spi.h"
#include "drivers/bus_spi_impl.h"
#include "drivers/dma.h"
#include "drivers/dma_impl.h"
#include "drivers/io.h"
#include "drivers/io_impl.h"
#include "drivers/nvic.h"

#include "pg/bus_spi.h"

#include "platform/dma.h"

#include "rtdma.h"
#include "spi.h"
#include "sysctl.h"

// The clock is SYSCLK / divider with a divider of 4 to 128 (TRM SPRUJ79C
// 37.3.5). High-speed mode stays off, because only the pins of datasheet table
// 6-24 support it. The maximum of 25 MHz is an estimate for the normal mode, not a
// datasheet value; a board can set another one.
#define SPI_MIN_DIVIDER         4
#define SPI_MAX_DIVIDER         128
#ifndef F29_SPI_MAX_CLOCK_HZ
#define F29_SPI_MAX_CLOCK_HZ    25000000
#endif

#define SPI_FIFO_DEPTH          16
#define SPI_DMA_BURST_WORDS     8
#define SPI_DMA_MAX_LENGTH      512
#define SPI_DMA_THRESHOLD       8

// The FIFO takes 16-bit words. A byte to send is in the upper half, a received
// byte is in the lower half (TRM SPRUJ79C 37.3.4).
#define SPI_TX_WORD(byte)       ((uint16_t)((byte) << 8))
#define SPI_IDLE_WORD           SPI_TX_WORD(0xff)

extern busDevice_t spiBusDevice[SPIDEV_COUNT];

#define SPI_HARDWARE(n)                         \
    {                                           \
        .device = SPIDEV_ ## n,                 \
        .reg = (spiResource_t *)SPI ## n,       \
    }

// CPU1 connects the pins, so there is no pin table
const spiHardware_t spiHardware[SPIDEV_COUNT] = {
    SPI_HARDWARE(1),
    SPI_HARDWARE(2),
    SPI_HARDWARE(3),
    SPI_HARDWARE(4),
    SPI_HARDWARE(5),
};

#ifdef USE_DMA
typedef struct spiDmaBuffer_s {
    uint16_t tx[SPI_DMA_MAX_LENGTH];
    uint16_t rx[SPI_DMA_MAX_LENGTH];
} spiDmaBuffer_t;

static DMA_DATA_ZERO_INIT spiDmaBuffer_t spiDmaBuffer[SPIDEV_COUNT];
#endif

static inline uint32_t spiBase(const extDevice_t *dev)
{
    return F29_BASE(dev->bus->busType_u.spi.instance);
}

void spiPinConfigure(const struct spiPinConfig_s *pConfig)
{
    for (size_t i = 0; i < ARRAYLEN(spiHardware); i++) {
        const spiDevice_e device = spiHardware[i].device;
        spiDevice_t *pDev = &spiDevice[device];

        pDev->sck = pConfig[device].ioTagSck;
        pDev->miso = pConfig[device].ioTagMiso;
        pDev->mosi = pConfig[device].ioTagMosi;
        if (pDev->sck) {
            pDev->dev = spiHardware[i].reg;
            pDev->leadingEdge = false;
        }
    }
}

static FAST_CODE_NOINLINE void spiConfigure(uint32_t base, uint16_t divider, bool leadingEdge)
{
    // Betaflight devices sample on the rising edge. With the clock low when idle
    // that is TI's "rising edge with delay", with the clock high when idle it is
    // "falling edge without delay" (TRM SPRUJ79C table 37-3).
    const SPI_TransferProtocol protocol = leadingEdge ? SPI_PROT_POL0PHA1 : SPI_PROT_POL1PHA0;

    SPI_disableModule(base);
    SPI_setConfig(base, SystemCoreClock, protocol, SPI_MODE_CONTROLLER, spiCalculateClock(divider), 8);
    SPI_enableModule(base);
}

// After a reset of CPU3 alone the FIFOs can still hold words of the transfer before
void f29SpiStart(spiDevice_e device)
{
    static const uint16_t clock[SPIDEV_COUNT] = {
        SYSCTL_PERIPH_CLK_SPIA, SYSCTL_PERIPH_CLK_SPIB, SYSCTL_PERIPH_CLK_SPIC, SYSCTL_PERIPH_CLK_SPID, SYSCTL_PERIPH_CLK_SPIE,
    };
    const uint32_t base = F29_BASE(spiHardware[device].reg);

    f29EnablePeripheralClock(clock[device]);
    SPI_disableModule(base);
    SPI_enableFIFO(base);
    SPI_resetTxFIFO(base);
    SPI_resetRxFIFO(base);
}

void spiInitDevice(spiDevice_e device)
{
    const spiDevice_t *spi = &spiDevice[device];

    if (!spi->dev) {
        return;
    }

    IOInit(IOGetByTag(spi->sck), OWNER_SPI_SCK, RESOURCE_INDEX(device));
    IOInit(IOGetByTag(spi->miso), OWNER_SPI_SDI, RESOURCE_INDEX(device));
    IOInit(IOGetByTag(spi->mosi), OWNER_SPI_SDO, RESOURCE_INDEX(device));

    f29SpiStart(device);
    spiConfigure(F29_BASE(spi->dev), SPI_MAX_DIVIDER, spi->leadingEdge);
}

uint16_t spiCalculateDivider(uint32_t freq)
{
    const uint32_t limit = constrain(freq, 1, F29_SPI_MAX_CLOCK_HZ);
    const uint32_t divider = (SystemCoreClock + limit - 1) / limit;

    return constrain(divider, SPI_MIN_DIVIDER, SPI_MAX_DIVIDER);
}

uint32_t spiCalculateClock(uint16_t spiClkDivisor)
{
    return SystemCoreClock / constrain(spiClkDivisor, SPI_MIN_DIVIDER, SPI_MAX_DIVIDER);
}

FAST_CODE bool spiInternalReadWriteBufPolled(spiResource_t *instance, const uint8_t *txData, uint8_t *rxData, int len)
{
    const uint32_t base = F29_BASE(instance);
    int sent = 0;
    int received = 0;

    // Never have more words on the way than the receive FIFO can hold
    while (received < len) {
        while (sent < len && sent - received < SPI_FIFO_DEPTH) {
            SPI_writeDataNonBlocking(base, txData ? SPI_TX_WORD(txData[sent]) : SPI_IDLE_WORD);
            sent++;
        }
        while (received < sent && SPI_getRxFIFOStatus(base) != SPI_FIFO_RXEMPTY) {
            const uint16_t word = SPI_readDataNonBlocking(base);
            if (rxData) {
                rxData[received] = word;
            }
            received++;
        }
    }

    return true;
}

void spiInternalResetDescriptors(busDevice_t *bus)
{
    UNUSED(bus);
}

void spiInternalResetStream(dmaChannelDescriptor_t *descriptor)
{
    UNUSED(descriptor);
}

// spiInternalStartDMA() sets up the channels, because it must first fill the FIFO
FAST_CODE void spiInternalInitStream(const extDevice_t *dev, volatile busSegment_t *segment)
{
    UNUSED(dev);
    UNUSED(segment);
}

#ifdef USE_DMA

FAST_CODE void spiInternalStartDMA(const extDevice_t *dev)
{
    busDevice_t *bus = dev->bus;
    const uint32_t base = spiBase(dev);
    const uint32_t rxChannel = f29DmaChannelBase(bus->dmaRx);
    const uint32_t txChannel = f29DmaChannelBase(bus->dmaTx);
    spiDmaBuffer_t *buffer = &spiDmaBuffer[spiDeviceByInstance(bus->busType_u.spi.instance)];

    const volatile busSegment_t *segment = bus->curSegment;
    const uint8_t *txData = segment->u.buffers.txData;
    const int len = segment->len & BUS_SEGMENT_LEN_LENGTH_MASK;

    // A segment that fits into the FIFO is one receive burst, and the CPU writes
    // all of it. In a longer one DMA moves bursts of 8 words. The CPU then sends
    // enough words first to leave whole bursts, and spiRxIrqHandler() reads the
    // words after the last whole receive burst.
    const bool fits = len <= SPI_FIFO_DEPTH;
    const int rxBurst = fits ? len : SPI_DMA_BURST_WORDS;
    const int prefill = fits ? len : SPI_DMA_BURST_WORDS + len % SPI_DMA_BURST_WORDS;

    bus->dmaRx->userParam = (uint32_t)(uintptr_t)dev;

    // Bursts of 8 words need a transmit level of 8 (TRM SPRUJ79C 37.3.8.1). The TRM
    // does not say if the trigger is a level or an edge. So the level stays at 0
    // until the channel is ready, and the change to 8 gives the first trigger in
    // both cases.
    SPI_setFIFOInterruptLevel(base, SPI_FIFO_TX0, (SPI_RxFIFOLevel)rxBurst);

    DMA_configAddresses(rxChannel, buffer->rx, (const void *)(uintptr_t)(base + SPI_O_RXBUF));
    DMA_configBurst(rxChannel, rxBurst * sizeof(uint16_t), 0, sizeof(uint16_t));
    DMA_configTransfer(rxChannel, len / rxBurst, 0, sizeof(uint16_t));
    DMA_clearTriggerFlag(rxChannel);
    DMA_startChannel(rxChannel);

    for (int i = 0; i < prefill; i++) {
        SPI_writeDataNonBlocking(base, txData ? SPI_TX_WORD(txData[i]) : SPI_IDLE_WORD);
    }

    if (!fits) {
        for (int i = prefill; i < len; i++) {
            buffer->tx[i] = txData ? SPI_TX_WORD(txData[i]) : SPI_IDLE_WORD;
        }
        f29MemoryBarrierAt((const volatile uint32_t *)((uintptr_t)&buffer->tx[len - 1] & ~3U));

        DMA_configAddresses(txChannel, (const void *)(uintptr_t)(base + SPI_O_TXBUF), &buffer->tx[prefill]);
        DMA_configTransfer(txChannel, (len - prefill) / SPI_DMA_BURST_WORDS, sizeof(uint16_t), 0);
        DMA_clearTriggerFlag(txChannel);
        DMA_startChannel(txChannel);
        SPI_setFIFOInterruptLevel(base, SPI_FIFO_TX8, (SPI_RxFIFOLevel)rxBurst);
    }
}

FAST_CODE void spiInternalStopDMA(const extDevice_t *dev)
{
    busDevice_t *bus = dev->bus;

    if (bus->dmaRx && bus->dmaTx) {
        DMA_stopChannel(f29DmaChannelBase(bus->dmaRx));
        DMA_stopChannel(f29DmaChannelBase(bus->dmaTx));
    }
}

void spiInternalAbortDMA(const extDevice_t *dev)
{
    const uint32_t base = spiBase(dev);

    spiInternalStopDMA(dev);
    SPI_resetTxFIFO(base);
    SPI_resetRxFIFO(base);
}

FAST_CODE static void spiRxIrqHandler(dmaChannelDescriptor_t *descriptor)
{
    const extDevice_t *dev = (const extDevice_t *)(uintptr_t)descriptor->userParam;

    if (!dev) {
        return;
    }

    busDevice_t *bus = dev->bus;
    const spiDmaBuffer_t *buffer = &spiDmaBuffer[spiDeviceByInstance(bus->busType_u.spi.instance)];
    const volatile busSegment_t *segment = bus->curSegment;
    uint8_t *rxData = segment->u.buffers.rxData;
    const int len = segment->len & BUS_SEGMENT_LEN_LENGTH_MASK;
    const int dmaLen = len <= SPI_FIFO_DEPTH ? len : len - len % SPI_DMA_BURST_WORDS;

    // At most 7 words are left and the hardware already shifts them. The clock
    // comes from this device, so they always arrive.
    for (int i = dmaLen; i < len; i++) {
        const uint16_t word = SPI_readDataBlockingFIFO(spiBase(dev));
        if (rxData) {
            rxData[i] = word;
        }
    }

    if (segment->negateCS) {
        IOHi(dev->busType_u.spi.csnPin);
    }

    if (rxData) {
        for (int i = 0; i < dmaLen; i++) {
            rxData[i] = buffer->rx[i];
        }
    }

    spiIrqHandler(dev);
}

#else

void spiInternalStartDMA(const extDevice_t *dev)
{
    UNUSED(dev);
}

void spiInternalStopDMA(const extDevice_t *dev)
{
    UNUSED(dev);
}

void spiInternalAbortDMA(const extDevice_t *dev)
{
    UNUSED(dev);
}

#endif // USE_DMA

FAST_CODE void spiSequenceStart(const extDevice_t *dev)
{
    busDevice_t *bus = dev->bus;

    bus->initSegment = true;

    if (dev->busType_u.spi.speed != bus->busType_u.spi.speed || dev->busType_u.spi.leadingEdge != bus->busType_u.spi.leadingEdge) {
        spiConfigure(spiBase(dev), dev->busType_u.spi.speed, dev->busType_u.spi.leadingEdge);
        bus->busType_u.spi.speed = dev->busType_u.spi.speed;
        bus->busType_u.spi.leadingEdge = dev->busType_u.spi.leadingEdge;
    }

#ifdef USE_DMA
    bool dmaSafe = bus->useDMA && dev->useDMA;
    int length = 0;
    int segmentCount = 0;

    for (const volatile busSegment_t *segment = bus->curSegment; segment->len; segment++) {
        const int segmentLength = segment->len & BUS_SEGMENT_LEN_LENGTH_MASK;
        dmaSafe = dmaSafe && segmentLength <= SPI_DMA_MAX_LENGTH;
        length += segmentLength;
        segmentCount++;
    }

    // Use DMA if the CPU time that it saves is more than the time to set it up, or
    // if chip select stays active after the last segment
    if (dmaSafe && (segmentCount > 1 || length >= SPI_DMA_THRESHOLD || !bus->curSegment[segmentCount].negateCS)) {
        spiProcessSegmentsDMA(dev);
        return;
    }
#endif

    spiProcessSegmentsPolled(dev);
}

#ifdef USE_DMA
static const struct {
    DMA_Trigger tx;
    DMA_Trigger rx;
} triggers[SPIDEV_COUNT] = {
    { DMA_TRIGGER_SPIATX, DMA_TRIGGER_SPIARX },
    { DMA_TRIGGER_SPIBTX, DMA_TRIGGER_SPIBRX },
    { DMA_TRIGGER_SPICTX, DMA_TRIGGER_SPICRX },
    { DMA_TRIGGER_SPIDTX, DMA_TRIGGER_SPIDRX },
    { DMA_TRIGGER_SPIETX, DMA_TRIGGER_SPIERX },
};

DMA_Trigger f29SpiTxTrigger(spiDevice_e device)
{
    return triggers[device].tx;
}

void spiInitBusDMA(void)
{
    f29DmaInit();

    for (unsigned device = 0; device < SPIDEV_COUNT; device++) {
        busDevice_t *bus = &spiBusDevice[device];

        if (bus->busType != BUS_TYPE_SPI || bus->useDMA) {
            continue;
        }

        const dmaIdentifier_e txId = dmaGetFreeIdentifier();
        if (txId == DMA_NONE || !dmaAllocate(txId, OWNER_SPI_SDO, RESOURCE_INDEX(device))) {
            return;
        }
        const dmaIdentifier_e rxId = dmaGetFreeIdentifier();
        if (rxId == DMA_NONE || !dmaAllocate(rxId, OWNER_SPI_SDI, RESOURCE_INDEX(device))) {
            return;
        }

        bus->dmaTx = dmaGetDescriptorByIdentifier(txId);
        bus->dmaRx = dmaGetDescriptorByIdentifier(rxId);

        const uint32_t mode = DMA_CFG_ONESHOT_DISABLE | DMA_CFG_CONTINUOUS_DISABLE | DMA_CFG_SIZE_16BIT;
        const uint32_t txChannel = f29DmaChannelBase(bus->dmaTx);
        const uint32_t rxChannel = f29DmaChannelBase(bus->dmaRx);

        DMA_configMode(txChannel, triggers[device].tx, mode);
        DMA_configBurst(txChannel, SPI_DMA_BURST_WORDS * sizeof(uint16_t), sizeof(uint16_t), 0);
        DMA_enableTrigger(txChannel);

        DMA_configMode(rxChannel, triggers[device].rx, mode);
        DMA_setInterruptMode(rxChannel, DMA_INT_AT_END);
        DMA_enableInterrupt(rxChannel);
        DMA_enableTrigger(rxChannel);

        dmaSetHandler(rxId, spiRxIrqHandler, NVIC_PRIO_SPI_DMA, 0);

        bus->useDMA = true;
    }
}
#endif // USE_DMA

#endif // USE_SPI
