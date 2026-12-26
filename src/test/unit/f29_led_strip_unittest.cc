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

#include <cstring>
#include <vector>

extern "C" {
#include "f29/platform.h"

#include "common/color.h"
#include "drivers/bus.h"
#include "drivers/bus_spi.h"
#include "drivers/bus_spi_impl.h"
#include "drivers/dma.h"
#include "drivers/io.h"
#include "drivers/light_ws2811strip.h"
#include "../../platform/F29/include/platform/dma.h"

#include "f29/rtdma.h"
#include "f29/spi.h"

uint32_t SystemCoreClock = 200000000;
uint8_t atomic_BASEPRI;
volatile bool ws2811LedDataTransferInProgress;
spiDevice_t spiDevice[SPIDEV_COUNT];
}

const spiHardware_t spiHardware[SPIDEV_COUNT] = {};

#include "gtest/gtest.h"

namespace {

uint32_t bitRate;
unsigned dataWidth;
std::vector<uint16_t> sent;
const uint16_t *dmaSource;
unsigned dmaBursts;
unsigned dmaBurstWords;
bool dmaStarted;
dmaCallbackHandlerFuncPtr dmaCallback;
dmaChannelDescriptor_t descriptor;

struct Pulse {
    double highNs;
    double lowNs;
};

// What the LEDs see: the length of each high level and of the low level after it
std::vector<Pulse> getPulses()
{
    const double slotNs = 1e9 / bitRate;
    std::vector<Pulse> pulses;
    bool previous = false;
    for (const uint16_t word : sent) {
        for (int bit = 15; bit >= 0; bit--) {
            const bool level = word & (1 << bit);
            if (level && !previous) {
                pulses.push_back({0, 0});
            }
            if (!pulses.empty()) {
                (level ? pulses.back().highNs : pulses.back().lowNs) += slotNs;
            }
            previous = level;
        }
    }
    return pulses;
}

class F29LedStrip : public ::testing::TestWithParam<ledStripFormatRGB_e> {
protected:
    void SetUp() override
    {
        spiDevice[SPIDEV_4] = {};
        sent.clear();
        dmaStarted = false;
        ws2811LedStripInit(1, GetParam());
        ASSERT_TRUE(ws2811LedStripHardwareInit());
    }

    unsigned byteCount() const { return GetParam() == LED_GRBW ? 4 : 3; }
};

TEST_P(F29LedStrip, SignalHasTheColoursAndTheTimingOfTheDataSheets)
{
    for (unsigned led = 0; led < WS2811_LED_STRIP_LENGTH; led++) {
        rgbColor24bpp_t colour;
        colour.rgb.r = 3 * led + 0x81;
        colour.rgb.g = 5 * led + 0x12;
        colour.rgb.b = 7 * led + 0x40;
        ws2811LedStripUpdateTransferBuffer(&colour, led);
    }
    ws2811LedDataTransferInProgress = true;
    ws2811LedStripStartTransfer();
    ASSERT_TRUE(dmaStarted);
    ASSERT_EQ(8u, dmaBurstWords);
    sent.insert(sent.end(), dmaSource, dmaSource + dmaBursts * dmaBurstWords);
    dmaCallback(&descriptor);
    EXPECT_FALSE(ws2811LedDataTransferInProgress);

    EXPECT_EQ(16u, dataWidth);
    const std::vector<Pulse> pulses = getPulses();
    ASSERT_EQ(WS2811_LED_STRIP_LENGTH * byteCount() * 8, pulses.size());

    for (unsigned i = 0; i < pulses.size(); i++) {
        const unsigned led = i / (8 * byteCount());
        const uint8_t red = 3 * led + 0x81;
        const uint8_t green = 5 * led + 0x12;
        const uint8_t blue = 7 * led + 0x40;
        const uint8_t white = std::min(std::min(red, green), blue);
        const uint8_t grb[] = {green, red, blue, white};
        const uint8_t rgb[] = {red, green, blue};
        const uint8_t byte = (GetParam() == LED_RGB ? rgb : grb)[i / 8 % byteCount()];
        const bool one = byte & (0x80 >> (i % 8));

        // The common range of the WS2812B and the WS2812C-2020
        EXPECT_GE(pulses[i].highNs, one ? 650 : 250);
        EXPECT_LE(pulses[i].highNs, one ? 950 : 380);
        if (i + 1 < pulses.size()) {
            EXPECT_GE(pulses[i].lowNs, one ? 580 : 700);
            EXPECT_LE(pulses[i].lowNs, 1000);
        } else {
            EXPECT_GT(pulses[i].lowNs, 280000);
        }
    }
}

TEST_P(F29LedStrip, EachWordStartsHighAndEndsLow)
{
    const rgbColor24bpp_t white = {{255, 255, 255}};
    for (unsigned led = 0; led < WS2811_LED_STRIP_LENGTH; led++) {
        ws2811LedStripUpdateTransferBuffer(&white, led);
    }
    ws2811LedStripStartTransfer();
    sent.insert(sent.end(), dmaSource, dmaSource + dmaBursts * dmaBurstWords);
    for (const uint16_t word : sent) {
        EXPECT_TRUE(word == 0 || (word & 0x8001) == 0x8000);
    }
}

TEST_P(F29LedStrip, PortWithAClockPinIsNotUsed)
{
    spiDevice[SPIDEV_4].dev = reinterpret_cast<spiResource_t *>(1);
    EXPECT_FALSE(ws2811LedStripHardwareInit());
}

INSTANTIATE_TEST_SUITE_P(Formats, F29LedStrip, ::testing::Values(LED_GRB, LED_RGB, LED_GRBW));

} // namespace

extern "C" {

IO_t IOGetByTag(ioTag_t tag) { return reinterpret_cast<IO_t>(static_cast<uintptr_t>(tag)); }
bool IOIsFreeOrPreinit(IO_t) { return true; }
void IOInit(IO_t, resourceOwner_e, uint8_t) {}

void f29MemoryBarrierAt(const volatile uint32_t *) {}
void f29DmaInit(void) {}
uint32_t f29DmaChannelBase(const dmaChannelDescriptor_t *) { return 0; }
DMA_Trigger f29SpiTxTrigger(spiDevice_e) { return DMA_TRIGGER_TEST; }
void f29SpiStart(spiDevice_e) {}
dmaIdentifier_e dmaGetFreeIdentifier(void) { return 1; }
bool dmaAllocate(dmaIdentifier_e, resourceOwner_e, uint8_t) { return true; }
dmaChannelDescriptor_t *dmaGetDescriptorByIdentifier(const dmaIdentifier_e) { return &descriptor; }
void dmaSetHandler(dmaIdentifier_e, dmaCallbackHandlerFuncPtr callback, uint32_t, uint32_t) { dmaCallback = callback; }

void DMA_configMode(uint32_t, DMA_Trigger trigger, uint32_t) { EXPECT_EQ(DMA_TRIGGER_TEST, trigger); }
void DMA_configBurst(uint32_t, uint16_t size, int16_t, int16_t) { dmaBurstWords = size / sizeof(uint16_t); }
void DMA_configAddresses(uint32_t, const void *, const void *source) { dmaSource = static_cast<const uint16_t *>(source); }
void DMA_configTransfer(uint32_t, uint32_t transferSize, int16_t, int16_t) { dmaBursts = transferSize; }
void DMA_setInterruptMode(uint32_t, DMA_InterruptMode) {}
void DMA_enableInterrupt(uint32_t) {}
void DMA_enableTrigger(uint32_t) {}
void DMA_clearTriggerFlag(uint32_t) {}
void DMA_startChannel(uint32_t) { dmaStarted = true; }

void SPI_disableModule(uint32_t) {}
void SPI_enableModule(uint32_t) {}
void SPI_enableFIFO(uint32_t) {}
void SPI_setFIFOInterruptLevel(uint32_t, SPI_TxFIFOLevel, SPI_RxFIFOLevel) {}
void SPI_writeDataNonBlocking(uint32_t, uint16_t data) { sent.push_back(data); }

// The port divides its clock by a whole number
void SPI_setConfig(uint32_t, uint32_t clock, SPI_TransferProtocol, SPI_Mode, uint32_t rate, uint16_t width)
{
    bitRate = clock / (clock / rate);
    dataWidth = width;
}

} // extern "C"
