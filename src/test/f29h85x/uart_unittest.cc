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
#include <numeric>

#include "gtest/gtest.h"

#include "model.h"

extern "C" {
#include "platform.h"

#include "drivers/io.h"
#include "drivers/serial.h"
#include "drivers/serial_uart.h"
#include "drivers/system.h"

#include "platform/interrupt.h"
}

using namespace f29;

namespace {

constexpr uint32_t BAUD = 2000000;
constexpr uint64_t BIT = 100;               // cycles
constexpr uint64_t CHARACTER = 10 * BIT;
constexpr uint64_t RECEIVE_TIMEOUT = 32 * BIT;

std::vector<uint8_t> fromCallback;

void receiveCallback(uint16_t data, void *)
{
    fromCallback.push_back(data);
}

std::vector<uint8_t> pattern(int length, uint8_t seed)
{
    std::vector<uint8_t> data(length);
    std::iota(data.begin(), data.end(), seed);
    return data;
}

class UartTest : public ::testing::TestWithParam<int> {
protected:
    void SetUp() override
    {
        chip.unknowns.uartFlagIsLevel = GetParam() & 1;
        chip.unknowns.resetKeepsPeripherals = GetParam() & 2;
        start();
        open(BAUD);
    }

    void start()
    {
        systemInit();
        serialPinConfig_t pins = {};
        pins.ioTagRx[0] = DEFIO_TAG(PA1);
        pins.ioTagTx[0] = DEFIO_TAG(PA0);
        uartPinConfigure(&pins);
    }

    void open(uint32_t baud, serialReceiveCallbackPtr callback = nullptr)
    {
        port = uartOpen(SERIAL_PORT_USART1, callback, nullptr, baud, MODE_RXTX, SERIAL_NOT_INVERTED);
        ASSERT_TRUE(port);
    }

    void line(const std::vector<uint8_t> &data, uint64_t start, uint64_t character = CHARACTER)
    {
        for (size_t i = 0; i < data.size(); i++) {
            const uint8_t byte = data[i];
            chip.at(start + i * character, [this, byte] { chip.uart[0].receive(byte); });
        }
    }

    std::vector<uint8_t> readAll()
    {
        std::vector<uint8_t> data;
        while (serialRxBytesWaiting(port)) {
            data.push_back(serialRead(port));
        }
        return data;
    }

    // Both directions work now
    void expectWorking(uint64_t character = CHARACTER)
    {
        chip.idle(10 * character);
        readAll();
        chip.uart[0].sent.clear();
        const std::vector<uint8_t> in = pattern(5, 0x31);
        const std::vector<uint8_t> out = pattern(40, 0x92);
        line(in, chip.now + character, character);
        serialWriteBuf(port, out.data(), out.size());
        chip.idle(45 * character);
        ASSERT_EQ(in, readAll());
        ASSERT_EQ(out, chip.uart[0].sent);
    }

    Model chip;
    serialPort_t *port = nullptr;
};

} // namespace

INSTANTIATE_TEST_CASE_P(Unknowns, UartTest, ::testing::Range(0, 4));

// Two events come at almost the same time, so that the second one meets each step of the
// handler for the first one
TEST_P(UartTest, TransmitAndReceiveEventAtAnyTime)
{
    const std::vector<uint8_t> out = pattern(24, 0x40);
    const std::vector<uint8_t> in = pattern(3, 0x11);

    // The first byte gives a receive timeout, the two others reach the receive level
    for (uint64_t receiveEvent : { RECEIVE_TIMEOUT, RECEIVE_TIMEOUT + 6 * CHARACTER }) {
        for (int phase = -1000; phase < 1000; phase++) {
            SCOPED_TRACE(testing::Message() << "receive event " << receiveEvent << ", phase " << phase);
            chip.uart[0].sent.clear();
            chip.deadline = chip.now + 200 * CHARACTER;

            const uint64_t start = chip.now + 20 * CHARACTER;
            line({ in[0] }, start);
            line({ in[1], in[2] }, start + RECEIVE_TIMEOUT + 5 * CHARACTER);
            // The FIFO is full after 1 + 16 characters. 14 characters later it is at its level.
            chip.idle(start + receiveEvent + phase - 14 * CHARACTER - chip.now);
            serialWriteBuf(port, out.data(), out.size());
            chip.idle(40 * CHARACTER);

            ASSERT_EQ(in, readAll());
            ASSERT_EQ(out, chip.uart[0].sent);
        }
    }
}

TEST_P(UartTest, ByteAtAnyTimeOfTheHandler)
{
    for (int count = 1; count < 4; count++) {
        for (int phase = -100; phase < 1000; phase++) {
            SCOPED_TRACE(testing::Message() << count << " bytes " << phase << " cycles after the timeout");
            const std::vector<uint8_t> in = pattern(1 + count, 0x11);
            const uint64_t start = chip.now + 100;
            line({ in[0] }, start);
            line({ in.begin() + 1, in.end() }, start + RECEIVE_TIMEOUT + phase);
            chip.idle(12 * CHARACTER);
            ASSERT_EQ(in, readAll());
        }
    }
}

// A continuous stream in both directions, while other interrupts hold the CPU for as long
// as the FIFO allows
TEST_P(UartTest, StreamWithLateHandler)
{
    fromCallback.clear();
    open(BAUD, receiveCallback);
    const std::vector<uint8_t> in = pattern(3000, 1);
    const std::vector<uint8_t> out = pattern(3000, 2);
    chip.uart[0].sent.clear();
    chip.deadline = chip.now + 5000 * CHARACTER;
    line(in, chip.now + 100);

    size_t written = 0;
    for (unsigned hold = 0; written < out.size() || !isSerialTransmitBufferEmpty(port); hold = (hold + 37) % (13 * CHARACTER)) {
        const size_t count = std::min<size_t>(serialTxBytesFree(port), out.size() - written);
        serialWriteBuf(port, out.data() + written, count);
        written += count;
        __disable_irq();
        chip.idle(hold);
        __enable_irq();
        chip.idle(500);
    }
    chip.idle(100 * CHARACTER);

    EXPECT_EQ(0U, chip.uart[0].lost);
    EXPECT_EQ(in, fromCallback);
    EXPECT_EQ(out, chip.uart[0].sent);
}

TEST_P(UartTest, WorksAfterOverrun)
{
    for (int count = 14; count < 40; count++) {
        SCOPED_TRACE(count);
        chip.uart[0].lost = 0;
        const std::vector<uint8_t> in = pattern(count, 7);
        line(in, chip.now + 100);
        __disable_irq();
        chip.idle(count * CHARACTER);
        __enable_irq();
        chip.idle(10 * CHARACTER);

        // The FIFO keeps the oldest bytes
        ASSERT_EQ(std::max(0, count - 16), (int)chip.uart[0].lost);
        ASSERT_EQ(pattern(std::min(count, 16), 7), readAll());
        ASSERT_NO_FATAL_FAILURE(expectWorking());
    }
}

TEST_P(UartTest, WorksAfterFullBuffers)
{
    // Betaflight drops the whole buffer if nobody reads it in time
    line(pattern(port->rxBufferSize + 10, 0), chip.now + 100);
    chip.idle((port->rxBufferSize + 20) * CHARACTER);
    EXPECT_EQ(10U, serialRxBytesWaiting(port));
    ASSERT_NO_FATAL_FAILURE(expectWorking());

    const std::vector<uint8_t> out = pattern(port->txBufferSize - 1, 3);
    chip.uart[0].sent.clear();
    __disable_irq();
    serialWriteBuf(port, out.data(), out.size());
    // The FIFO and the shift register already have 17 of them
    EXPECT_EQ(17U, serialTxBytesFree(port));
    __enable_irq();
    chip.idle((out.size() + 2) * CHARACTER);
    EXPECT_EQ(out, chip.uart[0].sent);
    ASSERT_NO_FATAL_FAILURE(expectWorking());
}

// For example the search for the baud rate of a receiver
TEST_P(UartTest, NewBaudRateAtAnyTime)
{
    static const uint32_t bauds[] = { 9600, 115200, 420000, 1870000, 5250000 };
    unsigned index = 0;

    for (uint64_t time = 0; time < 6 * CHARACTER; time += 23) {
        for (bool reopen : { false, true }) {
            const uint32_t baud = bauds[index++ % 5];
            SCOPED_TRACE(testing::Message() << baud << " baud after " << time << " cycles, reopen " << reopen);
            open(BAUD);
            chip.deadline = chip.now + 20000000;

            line(pattern(12, 0), chip.now);
            const std::vector<uint8_t> out = pattern(4, 0);
            serialWriteBuf(port, out.data(), out.size());
            chip.idle(time);
            if (reopen) {
                open(baud);
            } else {
                serialSetBaudRate(port, baud);
            }
            chip.idle(12 * CHARACTER);

            const uint64_t character = 10ULL * SystemCoreClock / baud;
            ASSERT_NEAR(character, chip.uart[0].characterCycles(), character / 100.0 + 1);
            ASSERT_NO_FATAL_FAILURE(expectWorking(character));
        }
    }
}

TEST_P(UartTest, ResetOfCpu3InTransfer)
{
    for (uint64_t time = 0; time < 25 * CHARACTER; time += 111) {
        SCOPED_TRACE(testing::Message() << "reset after " << time << " cycles");
        const std::vector<uint8_t> out = pattern(40, 0);
        line(pattern(40, 0), chip.now);
        serialWriteBuf(port, out.data(), out.size());
        chip.idle(time);
        chip.resetCpu3();
        chip.idle(500);
        start();
        open(BAUD);
        chip.idle(45 * CHARACTER);
        ASSERT_NO_FATAL_FAILURE(expectWorking());
    }
}
