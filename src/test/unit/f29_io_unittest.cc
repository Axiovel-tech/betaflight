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

extern "C" {
#include "f29/platform.h"

#include "drivers/io.h"
#include "drivers/io_impl.h"
#include "gpio.h"

ioRec_t ioRecs[DEFIO_IO_USED_COUNT];
ioRec_t *IO_Rec(IO_t io) { return static_cast<ioRec_t *>(io); }
uint16_t IO_Pin(IO_t io) { return IO_Rec(io)->pin; }

uint32_t testGpioRegisters[DEFIO_PORT_USED_COUNT * GPIO_DATA_REGS_STEP];
}

#include "gtest/gtest.h"

namespace {

// IO_CONFIG(mode, speed, pull) of the platform
constexpr ioConfig_t config(unsigned mode, unsigned pull) { return mode | pull << 5; }
constexpr ioConfig_t PUSH_PULL = config(1, 0);
constexpr ioConfig_t OPEN_DRAIN = config(2, 0);
constexpr ioConfig_t INPUT_FLOATING = config(0, 0);
constexpr ioConfig_t INPUT_PULL_UP = config(0, 1);
constexpr ioConfig_t INPUT_PULL_DOWN = config(0, 2);

class F29Io : public ::testing::Test {
protected:
    void SetUp() override
    {
        memset(testGpioRegisters, 0, sizeof(testGpioRegisters));
        IOInitGlobal();
    }

    static IO_t pin(unsigned number) { return &ioRecs[number]; }
    static uint32_t &direction(unsigned port) { return testGpioRegisters[port * GPIO_DATA_REGS_STEP + GPIO_GPxDIR_INDEX]; }
};

TEST_F(F29Io, OutputSetsOnlyItsOwnDirectionBit)
{
    direction(1) = 0x80000001;
    IOConfigGPIO(pin(32 + 5), PUSH_PULL);
    EXPECT_EQ(0x80000021u, direction(1));
    IOConfigGPIO(pin(32 + 6), OPEN_DRAIN);
    EXPECT_EQ(0x80000061u, direction(1));

    // Nothing else changes, not even the level
    direction(1) = 0;
    for (const uint32_t value : testGpioRegisters) {
        EXPECT_EQ(0u, value);
    }
}

TEST_F(F29Io, LastPinOfTheLastPort)
{
    IOConfigGPIO(pin(DEFIO_IO_USED_COUNT - 1), PUSH_PULL);
    EXPECT_EQ(0x80000000u, direction(DEFIO_PORT_USED_COUNT - 1));
}

TEST_F(F29Io, InputKeepsTheDirectionOfCpu1)
{
    // Betaflight first makes each chip select pin an input with a pull-up. CPU1 already drives it high.
    direction(0) = 0xFFFFFFFF;
    for (const ioConfig_t input : { INPUT_FLOATING, INPUT_PULL_UP, INPUT_PULL_DOWN }) {
        IOConfigGPIO(pin(3), input);
        EXPECT_EQ(0xFFFFFFFFu, direction(0));
    }
}

TEST_F(F29Io, NoPin)
{
    IOConfigGPIO(IO_NONE, PUSH_PULL);
    for (const uint32_t value : testGpioRegisters) {
        EXPECT_EQ(0u, value);
    }
}

} // namespace
