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

#include <algorithm>

#include "gtest/gtest.h"

#include "model.h"

extern "C" {
#include "platform.h"

#include "common/color.h"

#include "drivers/adc.h"
#include "drivers/dma.h"
#include "drivers/exti.h"
#include "drivers/io.h"
#include "drivers/light_ws2811strip.h"
#include "drivers/nvic.h"
#include "drivers/persistent.h"
#include "drivers/system.h"
#include "drivers/time.h"

#include "adc.h"
#include "interrupt.h"
#include "platform/interrupt.h"
#include "watchdog.h"
}

using namespace f29;

namespace {

constexpr uint32_t CYCLES_PER_US = 200;

unsigned edges;
extiCallbackRec_t exti;

void countEdge(extiCallbackRec_t *)
{
    edges++;
}

class SystemTest : public ::testing::Test {
protected:
    void SetUp() override { edges = 0; }

    void configurePin(ioTag_t pin, extiTrigger_t trigger, extiHandlerCallback *callback = countEdge)
    {
        EXTIHandlerInit(&exti, callback);
        EXTIConfig(IOGetByTag(pin), &exti, NVIC_PRIO_MPU_INT_EXTI, IOCFG_IN_FLOATING, trigger);
    }

    void pulse(unsigned line)
    {
        chip.externalInterruptPin(line, true);
        chip.idle(100);
        chip.externalInterruptPin(line, false);
        chip.idle(100);
    }

    Model chip;
    const IO_t pin1 = IOGetByTag(DEFIO_TAG(PA26));
    const IO_t pin2 = IOGetByTag(DEFIO_TAG(PA27));
};

} // namespace

TEST_F(SystemTest, ExternalInterrupts)
{
    systemInit();
    EXTIInit();

    const struct { extiTrigger_t trigger; unsigned edges; } triggers[] = {
        { BETAFLIGHT_EXTI_TRIGGER_RISING, 1 },
        { BETAFLIGHT_EXTI_TRIGGER_FALLING, 1 },
        { BETAFLIGHT_EXTI_TRIGGER_BOTH, 2 },
    };
    for (const auto &t : triggers) {
        edges = 0;
        configurePin(DEFIO_TAG(PA27), t.trigger);
        pulse(1);
        EXPECT_EQ(0U, edges);
        EXTIEnable(pin2);
        pulse(1);
        pulse(0);
        EXPECT_EQ(t.edges, edges);
        EXTIDisable(pin2);
        pulse(1);
        EXPECT_EQ(t.edges, edges);
    }

    // The direction of the edge
    edges = 0;
    configurePin(DEFIO_TAG(PA26), BETAFLIGHT_EXTI_TRIGGER_RISING);
    EXTIEnable(pin1);
    chip.externalInterruptPin(0, true);
    chip.idle(100);
    EXPECT_EQ(1U, edges);

    // No connection to an external interrupt
    configurePin(DEFIO_TAG(PA5), BETAFLIGHT_EXTI_TRIGGER_RISING);
    EXTIEnable(IOGetByTag(DEFIO_TAG(PA5)));
    EXTIRelease(IOGetByTag(DEFIO_TAG(PA5)));
}

// The gyro already runs during the setup of its interrupt, also after a reset of CPU3
TEST_F(SystemTest, EdgeAtAnyTimeOfTheSetup)
{
    for (int time = 0; time < 1500; time++) {
        SCOPED_TRACE(time);
        chip.resetCpu3();
        for (int i = 0; i < 2; i++) {
            chip.at(chip.now + time + 400 * i, [this] { chip.externalInterruptPin(0, true); });
            chip.at(chip.now + time + 400 * i + 100, [this] { chip.externalInterruptPin(0, false); });
        }
        systemInit();
        EXTIInit();
        configurePin(DEFIO_TAG(PA26), BETAFLIGHT_EXTI_TRIGGER_RISING);
        EXTIEnable(pin1);
        chip.idle(2500);

        edges = 0;
        pulse(0);
        ASSERT_EQ(1U, edges);
    }
}

TEST_F(SystemTest, UnexpectedInterruptResets)
{
    systemInit();
    Interrupt_enable(INT_XINT3);
    EXPECT_THROW({ chip.pipe.pulse(INT_XINT3); chip.idle(1000); }, CpuReset);
}

TEST_F(SystemTest, Reset)
{
    for (bool disabledWatchdogResets : { false, true }) {
        for (bool enabled : { false, true }) {
            for (int time = 0; time < 100; time++) {
                chip.unknowns.disabledWatchdogResets = disabledWatchdogResets;
                chip.resetCpu3();
                systemInit();
                chip.idle(100);
                modelWrite(WD_BASE + SYSCTL_O_WDCR, SYSCTL_WD_CHKBITS | (enabled ? 0 : SYSCTL_WDCR_WDDIS), 2);
                chip.idle(time);

                const uint64_t start = chip.now;
                chip.deadline = start + 100 * CYCLES_PER_US;
                ASSERT_THROW(systemReset(), CpuReset);
                ASSERT_LT(chip.now, start + 10 * CYCLES_PER_US);
            }
        }
    }
}

TEST_F(SystemTest, PersistentData)
{
    systemInit();
    persistentObjectWrite(PERSISTENT_OBJECT_MAGIC, 0x12345678);
    persistentObjectWrite(PERSISTENT_OBJECT_RESET_REASON, 0x55);

    // Random data in the RAM
    chip.powerOn();
    systemInit();
    EXPECT_FALSE(isMPUSoftReset());
    EXPECT_EQ(0U, persistentObjectRead(PERSISTENT_OBJECT_RESET_REASON));

    persistentObjectWrite(PERSISTENT_OBJECT_RESET_REASON, RESET_MSC_REQUEST);
    chip.resetCpu3();
    systemInit();
    EXPECT_TRUE(isMPUSoftReset());
    EXPECT_EQ((uint32_t)RESET_MSC_REQUEST, persistentObjectRead(PERSISTENT_OBJECT_RESET_REASON));
    EXPECT_EQ(0U, persistentObjectRead(PERSISTENT_OBJECT_COUNT));
}

// Also when the low or the high word of the counter wraps, and with an interrupt that
// reads the time too
TEST_F(SystemTest, Time)
{
    systemInit();
    EXPECT_EQ(200000000U, SystemCoreClock);
    EXTIInit();
    configurePin(DEFIO_TAG(PA26), BETAFLIGHT_EXTI_TRIGGER_RISING, [](extiCallbackRec_t *) { micros(); });
    EXTIEnable(pin1);

    for (uint64_t wrap : { 1ULL << 32, 3ULL << 32, 200ULL << 32, 1000ULL << 32 }) {
        for (int phase = 0; phase < 400; phase++) {
            chip.counterOffset = wrap - chip.now - phase;
            chip.at(chip.now + phase % 60, [this] { chip.externalInterruptPin(0, true); });
            chip.at(chip.now + phase % 60 + 1, [this] { chip.externalInterruptPin(0, false); });

            uint64_t before = chip.now + chip.counterOffset;
            const uint32_t us = micros();
            uint64_t after = chip.now + chip.counterOffset;
            ASSERT_LE(us - (uint32_t)(before / 200), (uint32_t)(after / 200) - (uint32_t)(before / 200)) << phase;

            before = after;
            const uint32_t ms = millis();
            after = chip.now + chip.counterOffset;
            ASSERT_LE(ms - (uint32_t)(before / 200000), (uint32_t)(after / 200000) - (uint32_t)(before / 200000)) << phase;
        }
    }

    const uint64_t start = chip.now;
    delayMicroseconds(50);
    EXPECT_NEAR(50.0, double(chip.now - start) / CYCLES_PER_US, 2);
}

TEST_F(SystemTest, Adc)
{
    systemInit();
    chip.constants[ADCCRESULT_BASE + ADC_O_RESULT1] = 2345;
    EXPECT_EQ(2345, adcGetValue(ADC_BATTERY));
    EXPECT_EQ(0, adcGetValue(ADC_CURRENT));
    EXPECT_EQ(0, adcGetValue(ADC_SOURCE_COUNT));
}

/* LED strip */

class LedStripTest : public SystemTest, public ::testing::WithParamInterface<int> {
protected:
    void SetUp() override
    {
        chip.unknowns.spiTrigger = (Unknowns::Trigger)(GetParam() / 2);
        chip.unknowns.spiTriggerAtLevel = GetParam() & 1;
        chip.spi[3].isLedStrip = true;
        systemInit();
        EXTIInit();
        configurePin(DEFIO_TAG(PA26), BETAFLIGHT_EXTI_TRIGGER_RISING, [](extiCallbackRec_t *) { model->cpu(holdCycles); });
        EXTIEnable(pin1);
        ws2811LedStripInit(DEFIO_TAG(PA10), LED_GRB);
        ASSERT_TRUE(ws2811LedStripHardwareInit());
    }

    void checkFrame(unsigned time, unsigned hold)
    {
        SCOPED_TRACE(testing::Message() << "interrupt of " << hold << " cycles after " << time);
        std::vector<uint16_t> expected;
        for (unsigned led = 0; led < WS2811_LED_STRIP_LENGTH; led++) {
            const uint8_t grb[3] = { (uint8_t)(led + time), (uint8_t)(3 * led), (uint8_t)~led };
            const rgbColor24bpp_t color = { { grb[1], grb[0], grb[2] } };
            ws2811LedStripUpdateTransferBuffer(&color, led);
            for (uint8_t byte : grb) {
                uint32_t bits = 0;
                for (int bit = 7; bit >= 0; bit--) {
                    bits = bits << 4 | ((byte >> bit) & 1 ? 0xc : 0x8);
                }
                expected.push_back(bits >> 16);
                expected.push_back(bits);
            }
        }

        holdCycles = hold;
        chip.spi[3].ledWords.clear();
        chip.spi[3].ledTimes.clear();
        chip.at(chip.now + time, [this] { chip.externalInterruptPin(0, true); });
        chip.at(chip.now + time + 1, [this] { chip.externalInterruptPin(0, false); });
        ws2811LedDataTransferInProgress = true;
        ws2811LedStripStartTransfer();
        ASSERT_TRUE(chip.idleUntil([] { return !ws2811LedDataTransferInProgress; }, 5000 * CYCLES_PER_US)) << "the strip stops for ever";
        chip.idle(100 * CYCLES_PER_US);

        const std::vector<uint16_t> &words = chip.spi[3].ledWords;
        ASSERT_LE(expected.size() + 57, words.size());
        for (size_t i = 0; i < words.size(); i++) {
            ASSERT_EQ(i < expected.size() ? expected[i] : 0, words[i]) << "word " << i;
        }
        // A longer pause than this could be the end of the frame for an LED
        for (size_t i = 1; i < expected.size(); i++) {
            ASSERT_GT(chip.spi[3].ledTimes[i - 1] + 11 * CYCLES_PER_US, chip.spi[3].ledTimes[i]) << "word " << i;
        }
    }

    static unsigned holdCycles;
};

unsigned LedStripTest::holdCycles;

INSTANTIATE_TEST_CASE_P(Unknowns, LedStripTest, ::testing::Range(0, 6));

// Another interrupt comes at any time of the start and holds the CPU
TEST_P(LedStripTest, InterruptAtAnyTime)
{
    for (int time = 0; time < 1500; time += 7) {
        for (unsigned hold : { 0, 2000, 10000 }) {
            ASSERT_NO_FATAL_FAILURE(checkFrame(time, hold));
        }
    }
    // The start of the DMA meets each phase of a word
    for (int time = 0; time < 400; time += 40) {
        for (unsigned hold = 0; hold < 1100; hold += 3) {
            ASSERT_NO_FATAL_FAILURE(checkFrame(time, hold));
        }
    }
}
