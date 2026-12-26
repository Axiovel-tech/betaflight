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
#include <memory>
#include <numeric>

#include "gtest/gtest.h"

#include "model.h"

extern "C" {
#include "platform.h"

#include "drivers/bus_spi.h"
#include "drivers/bus_spi_impl.h"
#include "drivers/dma.h"
#include "drivers/exti.h"
#include "drivers/io.h"
#include "drivers/nvic.h"
#include "drivers/system.h"

#include "pg/bus_spi.h"
}

#include "firmware.h"

using namespace f29;

namespace {

const ioTag_t GYRO_CS = DEFIO_TAG(PC8);
const ioTag_t FLASH_CS = DEFIO_TAG(PC20);
const ioTag_t GYRO_INT = DEFIO_TAG(PA26);

constexpr int GYRO_LENGTH = 15;             // a register number, gyro and accelerometer
constexpr uint32_t CYCLES_PER_US = 200;

// Answers with a pattern that depends on the position, and keeps what it gets
class TestSlave : public SpiSlave {
public:
    explicit TestSlave(uint8_t seed) : seed(seed) {}
    void select(bool active) override
    {
        if (active) {
            selectTimes.push_back(model->now);
            received.emplace_back();
        }
    }
    uint8_t transfer(uint8_t mosi) override
    {
        received.back().push_back(mosi);
        return answer(received.back().size() - 1);
    }
    uint8_t answer(size_t position) const { return seed + 7 * position + (position >> 8); }

    std::vector<std::vector<uint8_t>> received;
    std::vector<uint64_t> selectTimes;

private:
    uint8_t seed;
};

// These objects stand for static variables of the firmware
extDevice_t gyroDevice;
extDevice_t flashDevice;
busSegment_t gyroSegments[2];
uint8_t gyroTx[GYRO_LENGTH];
uint8_t gyroRx[GYRO_LENGTH];
unsigned gyroReads;
extiCallbackRec_t gyroExti;
unsigned longInterruptCycles;
bool abortInInterrupt;

busStatus_e gyroReadDone(uintptr_t)
{
    gyroReads++;
    return BUS_READY;
}

// Like mpuGyroStartDmaRead()
void abortGyroRead(void)
{
    if (gyroDevice.bus->curSegment == gyroSegments) {
        spiAbortTransfer(&gyroDevice);
    }
}

void gyroInterrupt(extiCallbackRec_t *)
{
    model->cpu(longInterruptCycles);
    if (abortInInterrupt) {
        abortGyroRead();
        // The rest of the handler
        model->cpu(longInterruptCycles);
        return;
    }
    if (gyroDevice.bus->curSegment != gyroSegments) {
        spiSequence(&gyroDevice, gyroSegments);
    }
}

std::vector<uint8_t> pattern(int length, uint8_t seed)
{
    std::vector<uint8_t> data(length);
    std::iota(data.begin(), data.end(), seed);
    return data;
}

class SpiTest : public ::testing::TestWithParam<int> {
protected:
    void SetUp() override
    {
        chip.unknowns.spiTrigger = (Unknowns::Trigger)(GetParam() / 4);
        chip.unknowns.spiTriggerAtLevel = GetParam() & 1;
        chip.unknowns.resetKeepsPeripherals = GetParam() & 2;
        connectSlave(0, GYRO_CS, &gyro);
        connectSlave(0, FLASH_CS, &flash);
        start();
        startDma();
    }

    void start()
    {
        systemInit();

        static spiPinConfig_t pins[SPIDEV_COUNT];
        pins[SPIDEV_1] = { DEFIO_TAG(PB28), DEFIO_TAG(PB27), DEFIO_TAG(PB26) };
        spiPinConfigure(pins);
        spiInit(SPIDEV_1);

        startDevice(&gyroDevice, GYRO_CS, 10000000, gyro);
        startDevice(&flashDevice, FLASH_CS, 104000000, flash);

        gyroReads = 0;
        longInterruptCycles = 0;
        abortInInterrupt = false;
        gyroTx[0] = 0x80 | 0x22;
        gyroSegments[0] = { { { gyroTx, gyroRx } }, GYRO_LENGTH, true, gyroReadDone };
        gyroSegments[1] = { { { nullptr, nullptr } }, 0, true, nullptr };
    }

    void startDma()
    {
        spiInitBusDMA();
        ASSERT_TRUE(gyroDevice.bus->useDMA);

        EXTIInit();
        EXTIHandlerInit(&gyroExti, gyroInterrupt);
        EXTIConfig(IOGetByTag(GYRO_INT), &gyroExti, NVIC_PRIO_MPU_INT_EXTI, IOCFG_IN_FLOATING, BETAFLIGHT_EXTI_TRIGGER_RISING);
        EXTIEnable(IOGetByTag(GYRO_INT));
    }

    void startDevice(extDevice_t *device, ioTag_t pin, uint32_t clock, TestSlave &slave)
    {
        memset(device, 0, sizeof(*device));
        ASSERT_TRUE(spiSetBusInstance(device, SPI_DEV_TO_CFG(SPIDEV_1)));
        device->busType_u.spi.csnPin = IOGetByTag(pin);
        spiSetClkDivisor(device, spiCalculateDivider(clock));
        slave.divider = device->busType_u.spi.speed;
    }

    void gyroEdgeAt(uint64_t time)
    {
        chip.at(time, [this] { chip.externalInterruptPin(0, true); });
        chip.at(time + 100, [this] { chip.externalInterruptPin(0, false); });
    }

    void limitTime(uint64_t us) { chip.deadline = chip.now + us * CYCLES_PER_US; }

    void expectBusIdle()
    {
        EXPECT_FALSE(spiIsBusy(&flashDevice));
        EXPECT_TRUE(chip.spi[0].isIdle());
        EXPECT_TRUE(chip.spi[0].rx.empty());
        EXPECT_EQ(0U, chip.spi[0].overflows);
        EXPECT_EQ(0U, chip.dma.lostTriggers);
    }

    void expectGyroRead(size_t index = 0)
    {
        std::vector<uint8_t> expected(gyroTx, gyroTx + GYRO_LENGTH);
        ASSERT_LT(index, gyro.received.size());
        EXPECT_EQ(expected, gyro.received[index]);
        for (int i = 0; i < GYRO_LENGTH; i++) {
            ASSERT_EQ(gyro.answer(i), gyroRx[i]) << "gyro byte " << i;
        }
    }

    Model chip;
    TestSlave gyro{ 0x31 };
    TestSlave flash{ 0xc2 };
};

} // namespace

INSTANTIATE_TEST_CASE_P(Unknowns, SpiTest, ::testing::Range(0, 12));

TEST_P(SpiTest, EachLength)
{
    EXPECT_EQ(200000000U, SystemCoreClock);

    for (int length = 1; length <= 512; length++) {
        for (int buffers = 0; buffers < 4; buffers++) {
            SCOPED_TRACE(testing::Message() << length << " bytes, buffers " << buffers);
            std::vector<uint8_t> tx = pattern(length, length);
            std::vector<uint8_t> rx(length + 1, 0xee);
            flash.received.clear();
            limitTime(1000);

            spiReadWriteBuf(&flashDevice, (buffers & 1) ? tx.data() : nullptr, (buffers & 2) ? rx.data() : nullptr, length);

            expectBusIdle();
            ASSERT_EQ(1U, flash.received.size());
            ASSERT_EQ((buffers & 1) ? tx : std::vector<uint8_t>(length, 0xff), flash.received[0]);
            for (int i = 0; (buffers & 2) && i < length; i++) {
                ASSERT_EQ(flash.answer(i), rx[i]) << "byte " << i;
            }
            ASSERT_EQ(0xee, rx[length]);
        }
    }
    EXPECT_GE(16U, chip.spi[0].maxRxLevel);
}

// Also before the start of DMA, and with lengths that DMA does not take
TEST_P(SpiTest, PolledTransfers)
{
    spiDmaEnable(&flashDevice, false);
    for (int length : { 1, 2, 15, 16, 17, 33, 512, 2100 }) {
        SCOPED_TRACE(length);
        std::vector<uint8_t> tx = pattern(length, length);
        std::vector<uint8_t> rx(length);
        flash.received.clear();
        limitTime(5000);

        spiReadWriteBuf(&flashDevice, tx.data(), rx.data(), length);

        expectBusIdle();
        ASSERT_EQ(tx, flash.received.at(0));
        for (int i = 0; i < length; i++) {
            ASSERT_EQ(flash.answer(i), rx[i]) << "byte " << i;
        }
    }
}

TEST_P(SpiTest, SegmentsAndChipSelect)
{
    const int lengths[] = { 1, 4, 8, 16, 17, 23, 24, 100, 256 };

    for (int first : lengths) {
        for (int second : lengths) {
            for (int release = 0; release < 2; release++) {
                SCOPED_TRACE(testing::Message() << first << " and " << second << " bytes, release " << release);
                std::vector<uint8_t> tx1 = pattern(first, 1);
                std::vector<uint8_t> tx2 = pattern(second, 50);
                std::vector<uint8_t> rx2(second);
                busSegment_t segments[] = {
                    { { { tx1.data(), nullptr } }, first, (bool)release, nullptr },
                    { { { tx2.data(), rx2.data() } }, second, true, nullptr },
                    { { { nullptr, nullptr } }, 0, true, nullptr },
                };
                flash.received.clear();
                limitTime(1000);

                spiSequence(&flashDevice, segments);
                spiWait(&flashDevice);

                expectBusIdle();
                if (release) {
                    ASSERT_EQ(2U, flash.received.size());
                    EXPECT_EQ(tx1, flash.received[0]);
                    EXPECT_EQ(tx2, flash.received[1]);
                } else {
                    tx1.insert(tx1.end(), tx2.begin(), tx2.end());
                    ASSERT_EQ(1U, flash.received.size());
                    EXPECT_EQ(tx1, flash.received[0]);
                }
                for (int i = 0; i < second; i++) {
                    ASSERT_EQ(flash.answer(release ? i : first + i), rx2[i]) << "byte " << i;
                }
            }
        }
    }
}

// The gyro interrupt comes at each possible time of a transfer of another device
TEST_P(SpiTest, GyroInterruptAtAnyTime)
{
    for (int length : { 1, 7, 8, 16, 17, 31, 256 }) {
        for (bool dma : { false, true }) {
            const int duration = 2000 + length * 8 * flash.divider * 5 / 4;
            const int step = length > 100 ? 29 : 5;
            spiDmaEnable(&flashDevice, dma);

            for (int time = 0; time < duration; time += step) {
                SCOPED_TRACE(testing::Message() << length << " bytes, DMA " << dma << ", interrupt after " << time << " cycles");
                std::vector<uint8_t> tx = pattern(length, 3);
                std::vector<uint8_t> rx(length);
                flash.received.clear();
                gyro.received.clear();
                gyroReads = 0;
                limitTime(1000);

                gyroEdgeAt(chip.now + time);
                spiReadWriteBuf(&flashDevice, tx.data(), rx.data(), length);
                ASSERT_TRUE(chip.idleUntil([] { return gyroReads == 1; }, 300 * CYCLES_PER_US)) << "the gyro read is lost";
                chip.idle(200);

                expectBusIdle();
                expectGyroRead();
                ASSERT_EQ(1U, flash.received.size());
                ASSERT_EQ(tx, flash.received[0]);
                for (int i = 0; i < length; i++) {
                    ASSERT_EQ(flash.answer(i), rx[i]) << "byte " << i;
                }
            }
        }
    }
}

// Other interrupts can hold the CPU for longer than the FIFO lasts
TEST_P(SpiTest, LongInterruptAtAnyTime)
{
    longInterruptCycles = 40 * CYCLES_PER_US;

    for (int length : { 8, 17, 31, 64, 256 }) {
        for (int time = 0; time < 1500 + 8 * length; time += 3) {
            SCOPED_TRACE(testing::Message() << length << " bytes, interrupt after " << time << " cycles");
            std::vector<uint8_t> tx = pattern(length, 3);
            std::vector<uint8_t> rx(length);
            flash.received.clear();
            gyro.received.clear();
            gyroReads = 0;
            limitTime(1000);

            gyroEdgeAt(chip.now + time);
            spiReadWriteBuf(&flashDevice, tx.data(), rx.data(), length);
            ASSERT_TRUE(chip.idleUntil([] { return gyroReads == 1; }, 300 * CYCLES_PER_US)) << "the gyro read is lost";
            chip.idle(200);

            expectBusIdle();
            expectGyroRead();
            ASSERT_EQ(tx, flash.received.at(0));
            for (int i = 0; i < length; i++) {
                ASSERT_EQ(flash.answer(i), rx[i]) << "byte " << i;
            }
        }
    }
}

// Other channels can keep the DMA controller busy. The delay comes before each burst, so a
// receive burst waits for up to two of them.
TEST_P(SpiTest, LateDma)
{
    for (unsigned latency = 0; latency <= 120; latency++) {
        chip.dma.latency = latency;
        for (int length : { 16, 17, 40, 63, 256 }) {
            SCOPED_TRACE(testing::Message() << length << " bytes, DMA " << latency << " cycles late");
            std::vector<uint8_t> tx = pattern(length, 3);
            std::vector<uint8_t> rx(length);
            flash.received.clear();
            limitTime(1000);

            spiReadWriteBuf(&flashDevice, tx.data(), rx.data(), length);
            chip.idle(200);

            expectBusIdle();
            ASSERT_EQ(tx, flash.received.at(0));
            for (int i = 0; i < length; i++) {
                ASSERT_EQ(flash.answer(i), rx[i]) << "byte " << i;
            }
        }
    }
}

// The log is written on the bus of the gyro, one page after the other, while the gyro
// samples at 8 kHz. A page keeps the bus until its end.
TEST_P(SpiTest, GyroDelayWhileLogIsWritten)
{
    constexpr unsigned PERIOD = 125 * CYCLES_PER_US;
    constexpr unsigned SAMPLES = 1000;

    static uint8_t enable[1] = { 0x06 };
    static uint8_t program[4] = { 0x02 };
    static uint8_t page[256];
    std::iota(page, page + sizeof(page), 0);
    static busSegment_t segments[4];

    // The phase of the interrupt moves slowly over the page
    const uint64_t start = chip.now + 1000;
    for (unsigned i = 0; i < SAMPLES; i++) {
        gyroEdgeAt(start + i * (PERIOD + 7));
    }
    limitTime(200000);

    unsigned pages = 0;
    while (chip.now < start + SAMPLES * uint64_t(PERIOD + 7)) {
        segments[0] = { { { enable, nullptr } }, sizeof(enable), true, nullptr };
        segments[1] = { { { program, nullptr } }, sizeof(program), false, nullptr };
        segments[2] = { { { page, nullptr } }, sizeof(page), true, nullptr };
        segments[3] = { { { nullptr, nullptr } }, 0, true, nullptr };
        spiSequence(&flashDevice, segments);
        spiWait(&flashDevice);
        pages++;
    }

    ASSERT_EQ(SAMPLES, gyroReads);
    ASSERT_EQ(SAMPLES, gyro.received.size());
    uint64_t worst = 0;
    for (unsigned i = 0; i < SAMPLES; i++) {
        ASSERT_NO_FATAL_FAILURE(expectGyroRead(i));
        worst = std::max(worst, gyro.selectTimes[i] - (start + i * (PERIOD + 7)));
    }
    ASSERT_EQ(2 * pages, flash.received.size());
    for (unsigned i = 0; i < pages; i++) {
        ASSERT_EQ(sizeof(program) + sizeof(page), flash.received[2 * i + 1].size());
        ASSERT_TRUE(std::equal(page, page + sizeof(page), flash.received[2 * i + 1].begin() + sizeof(program)));
    }
    printf("gyro read at most %.1f us late, %u pages in %u samples\n", (double)worst / CYCLES_PER_US, pages, SAMPLES);
    EXPECT_LT(worst, 95 * CYCLES_PER_US);
}

// mpuGyroStartDmaRead() gives up a gyro read that takes too long
TEST_P(SpiTest, AbortAtAnyTime)
{
    for (int length : { 15, 100 }) {
        for (int time = 0; time < 200 + 8 * length * gyro.divider; time += 7) {
            SCOPED_TRACE(testing::Message() << length << " bytes, abort after " << time << " cycles");
            limitTime(1000);

            static uint8_t rx[100];
            static busSegment_t segments[2];
            segments[0] = { { { nullptr, rx } }, length, true, nullptr };
            segments[1] = { { { nullptr, nullptr } }, 0, true, nullptr };
            spiSequence(&gyroDevice, segments);
            chip.idle(time);
            spiAbortTransfer(&gyroDevice);
            ASSERT_FALSE(spiIsBusy(&gyroDevice));

            gyro.received.clear();
            gyroReads = 0;
            spiSequence(&gyroDevice, gyroSegments);
            ASSERT_TRUE(chip.idleUntil([] { return gyroReads == 1; }, 100 * CYCLES_PER_US));
            chip.idle(200);

            expectBusIdle();
            expectGyroRead();
        }
    }
}

// The abort then starts the transfer that waits. The interrupt of the aborted transfer can
// come before the DMA of the next one starts, or in the middle of it.
TEST_P(SpiTest, AbortWithNextTransferAtAnyTime)
{
    static unsigned flashDone;

    for (bool interrupt : { false, true }) {
        for (int length : { 15, 40 }) {
            // Each cycle around the end of the gyro read
            const int end = GYRO_LENGTH * 8 * gyro.divider;
            for (int time = 0; time < end + 300; time += time < end - 300 ? 11 : 1) {
                SCOPED_TRACE(testing::Message() << "interrupt " << interrupt << ", next " << length << " bytes, abort after " << time << " cycles");
                std::vector<uint8_t> tx = pattern(length, 5);
                std::vector<uint8_t> rx(length);
                busSegment_t segments[] = {
                    { { { tx.data(), rx.data() } }, length, true, [](uintptr_t) { flashDone++; return BUS_READY; } },
                    { { { nullptr, nullptr } }, 0, true, nullptr },
                };
                flash.received.clear();
                flashDone = 0;
                gyroReads = 0;
                abortInInterrupt = interrupt;
                longInterruptCycles = time % 200;
                limitTime(1000);

                spiSequence(&gyroDevice, gyroSegments);
                spiSequence(&flashDevice, segments);
                if (interrupt) {
                    gyroEdgeAt(chip.now + time);
                    chip.idle(time + 300);
                } else {
                    chip.idle(time);
                    abortGyroRead();
                }
                ASSERT_TRUE(chip.idleUntil([] { return !spiIsBusy(&flashDevice); }, 200 * CYCLES_PER_US)) << "the bus hangs";
                chip.idle(500);

                ASSERT_NO_FATAL_FAILURE(expectBusIdle());
                ASSERT_EQ(1U, flash.received.size());
                if (!interrupt && gyroReads && !flashDone) {
                    // The gyro read ended between the check and the abort, so the abort
                    // stopped the next transfer
                    IOHi(flashDevice.busType_u.spi.csnPin);
                    continue;
                }
                ASSERT_EQ(1U, flashDone);
                ASSERT_EQ(tx, flash.received[0]);
                for (int i = 0; i < length; i++) {
                    ASSERT_EQ(flash.answer(i), rx[i]) << "byte " << i;
                }
            }
        }
    }
}

// After a reset of CPU3 alone, the SPI and the DMA can still work on the old transfer
TEST_P(SpiTest, ResetOfCpu3InTransfer)
{
    for (int time = 0; time < 18000; time += 97) {
        SCOPED_TRACE(testing::Message() << "reset after " << time << " cycles");
        limitTime(10000);

        static uint8_t tx[256];
        static busSegment_t segments[2];
        segments[0] = { { { tx, nullptr } }, sizeof(tx), true, nullptr };
        segments[1] = { { { nullptr, nullptr } }, 0, true, nullptr };
        spiSequence(&flashDevice, segments);
        chip.idle(time);

        chip.resetCpu3();
        chip.idle(100);
        // spiPreInit() releases all chip selects first
        chip.spi[0].releaseSelect();
        start();

        // The gyro driver looks for its chip before DMA is on
        const uint8_t id = spiReadRegMsk(&gyroDevice, 0x0f);
        ASSERT_EQ(gyro.answer(1), id);
        startDma();
        gyro.received.clear();
        spiSequence(&gyroDevice, gyroSegments);
        ASSERT_TRUE(chip.idleUntil([] { return gyroReads == 1; }, 100 * CYCLES_PER_US));
        expectBusIdle();
        expectGyroRead();
    }
}
