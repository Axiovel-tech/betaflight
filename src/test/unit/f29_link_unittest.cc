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

#include <atomic>
#include <csignal>
#include <sys/mman.h>
#include <thread>
#include <unistd.h>

#include "f29_status_writer.h"

extern "C" {
#include "f29/platform.h"
#include "build/version.h"
#include "av32_link.h"

static char testRevision[] = "0a2b3c4d5";
const char * const shortGitRevision = testRevision;
void f29MemoryBarrierAt(const volatile uint32_t *) { StatusWriter::barrier(); }
}

#include "gtest/gtest.h"

namespace {

constexpr uint32_t MAX_AGE = 1000;

av32_if_cmd_box_t commandBox;
av32_if_status_box_t statusBox;

// Reads a command in the way that the other CPU does it
bool readCommand(av32_if_cmd_t *command)
{
    for (int attempt = 0; attempt < 2; attempt++) {
        const volatile uint32_t *current = &commandBox.current;
        StatusWriter::copyWords(command, &commandBox.slot[*current & 1], sizeof(*command));
        if (command->crc == referenceCrc(command, offsetof(av32_if_cmd_t, crc))) {
            return true;
        }
    }
    return false;
}

// The writer can overtake a slow reader. The reader then gets a message just before the
// index points to it, and gets the message before it at the next read. So one step back
// is normal in this protocol, and more is not.
bool isBackwards(uint32_t epoch, uint32_t sequence, uint32_t lastEpoch, uint32_t lastSequence)
{
    return epoch < lastEpoch || (epoch == lastEpoch && sequence + 1 < lastSequence);
}

class F29Link : public ::testing::Test {
protected:
    StatusWriter writer{&statusBox};
    av32_if_status_t status;

    void SetUp() override
    {
        memset(&commandBox, 0xa5, sizeof(commandBox));
        memset(&statusBox, 0, sizeof(statusBox));
        memset(&status, 0, sizeof(status));
        av32LinkInit(&commandBox, &statusBox, 0);
        writer.start(7);
    }
};

TEST_F(F29Link, CommandsUseTheSlotsInTurn)
{
    av32_if_cmd_t command = {};
    uint32_t slot = commandBox.current;
    for (unsigned i = 1; i <= 10; i++) {
        const av32_if_cmd_t previous = commandBox.slot[slot];
        command.value[2] = i;
        av32LinkSend(&command, 100 * i);

        // The message before stays complete, because a reader can still copy it
        EXPECT_EQ(0, memcmp(&previous, &commandBox.slot[slot], sizeof(previous)));
        EXPECT_EQ(slot ^ 1, commandBox.current);
        slot = commandBox.current;

        av32_if_cmd_t read;
        ASSERT_TRUE(readCommand(&read));
        EXPECT_EQ(i, read.value[2]);
        EXPECT_EQ(100 * i, read.time);
        EXPECT_EQ(previous.seq + 1, read.seq);
    }
}

TEST_F(F29Link, StatusComesFromTheCurrentSlot)
{
    for (unsigned i = 1; i <= 10; i++) {
        writer.send(writer.make(i));
        ASSERT_TRUE(av32LinkReceive(&status, i, MAX_AGE));
        EXPECT_EQ(i, status.seq);
        EXPECT_TRUE(StatusWriter::isConsistent(status));
    }
}

TEST_F(F29Link, EachDamagedBitIsFoundAndChangesNothing)
{
    writer.send(writer.make(0));
    ASSERT_TRUE(av32LinkReceive(&status, 0, MAX_AGE));
    const av32_if_status_t good = status;

    uint8_t *slot = reinterpret_cast<uint8_t *>(&statusBox.slot[statusBox.current]);
    for (unsigned bit = 0; bit < 8 * sizeof(av32_if_status_t); bit++) {
        slot[bit / 8] ^= 1 << (bit % 8);
        EXPECT_FALSE(av32LinkReceive(&status, 0, MAX_AGE)) << "bit " << bit;
        slot[bit / 8] ^= 1 << (bit % 8);
    }
    EXPECT_EQ(0, memcmp(&good, &status, sizeof(good)));
    EXPECT_TRUE(av32LinkReceive(&status, 0, MAX_AGE));
}

// The retry: a memory page boundary is in the middle of the current slot. The first
// access to the second page stops the reader in the middle of its copy. The signal
// handler then writes two new messages, so the copy is half old and half new.
struct {
    StatusWriter *writer;
    void *page;
    size_t pageSize;
    volatile sig_atomic_t faults;
} trap;

void onFault(int)
{
    if (trap.faults++ || mprotect(trap.page, trap.pageSize, PROT_READ | PROT_WRITE)) {
        _exit(1);
    }
    trap.writer->send(trap.writer->make(50));
    trap.writer->send(trap.writer->make(60));
}

TEST_F(F29Link, MessageThatChangesDuringTheCopyIsReadAgain)
{
    const size_t pageSize = sysconf(_SC_PAGESIZE);
    uint8_t *pages = static_cast<uint8_t *>(mmap(nullptr, 2 * pageSize, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0));
    ASSERT_NE(MAP_FAILED, static_cast<void *>(pages));
    const size_t offset = offsetof(av32_if_status_box_t, slot) + sizeof(av32_if_status_t) + 64;
    av32_if_status_box_t *box = reinterpret_cast<av32_if_status_box_t *>(pages + pageSize - offset);

    StatusWriter pagedWriter(box);
    av32LinkInit(&commandBox, box, 0);
    pagedWriter.start(7);
    pagedWriter.send(pagedWriter.make(40));
    ASSERT_EQ(1u, box->current);

    trap = { &pagedWriter, pages + pageSize, pageSize, 0 };
    struct sigaction action = {};
    struct sigaction previousSegv;
    struct sigaction previousBus;
    action.sa_handler = onFault;
    ASSERT_EQ(0, sigaction(SIGSEGV, &action, &previousSegv));
    ASSERT_EQ(0, sigaction(SIGBUS, &action, &previousBus));
    ASSERT_EQ(0, mprotect(trap.page, pageSize, PROT_NONE));

    const bool received = av32LinkReceive(&status, 60, MAX_AGE);

    sigaction(SIGSEGV, &previousSegv, nullptr);
    sigaction(SIGBUS, &previousBus, nullptr);
    EXPECT_EQ(1, trap.faults);
    EXPECT_TRUE(received);
    EXPECT_EQ(3u, status.seq);
    EXPECT_TRUE(StatusWriter::isConsistent(status));
    munmap(pages, 2 * pageSize);
}

TEST_F(F29Link, OldMessageStaysOldAfterTheTimeWraps)
{
    writer.send(writer.make(5000));
    EXPECT_TRUE(av32LinkReceive(&status, 5000 + MAX_AGE, MAX_AGE));
    EXPECT_TRUE(av32LinkReceive(&status, 5000 - 10, MAX_AGE)); // written after the reader took the time
    EXPECT_FALSE(av32LinkReceive(&status, 5000 + MAX_AGE + 1, MAX_AGE));
    EXPECT_FALSE(av32LinkReceive(&status, 5000, MAX_AGE)); // 2^32 ticks later

    writer.send(writer.make(5000));
    EXPECT_TRUE(av32LinkReceive(&status, 5000, MAX_AGE));

    writer.send(writer.make(UINT32_MAX - 5));
    EXPECT_TRUE(av32LinkReceive(&status, 10, MAX_AGE));
}

TEST_F(F29Link, OtherVersionOrNoIdentityGivesNoStatus)
{
    writer.start(7, AV32_IF_VERSION + 1);
    writer.send(writer.make(0));
    EXPECT_FALSE(av32LinkReceive(&status, 0, MAX_AGE));

    writer.start(7);
    writer.send(writer.make(0));
    EXPECT_TRUE(av32LinkReceive(&status, 0, MAX_AGE));

    statusBox.ident.magic = 0;
    EXPECT_FALSE(av32LinkReceive(&status, 0, MAX_AGE));
}

TEST_F(F29Link, RestartOfTheOtherSideRejectsItsOldMessages)
{
    writer.send(writer.make(0));
    ASSERT_TRUE(av32LinkReceive(&status, 0, MAX_AGE));

    writer.start(8);
    EXPECT_FALSE(av32LinkReceive(&status, 0, MAX_AGE));

    writer.send(writer.make(0));
    EXPECT_TRUE(av32LinkReceive(&status, 0, MAX_AGE));
    EXPECT_EQ(8u, status.epoch);
}

TEST_F(F29Link, RestartOfThisSideGivesANewEpochAndAStopCommand)
{
    av32_if_cmd_t command = {};
    command.flags = AV32_IF_OUTPUT | AV32_IF_ARMED;
    command.value[0] = 20000;
    av32LinkSend(&command, 0);
    const uint32_t epoch = commandBox.ident.epoch;

    av32LinkInit(&commandBox, &statusBox, 0);

    EXPECT_EQ(AV32_IF_MAGIC, commandBox.ident.magic);
    EXPECT_EQ(AV32_IF_VERSION, commandBox.ident.version);
    EXPECT_NE(epoch, commandBox.ident.epoch);
    ASSERT_TRUE(readCommand(&command));
    EXPECT_EQ(commandBox.ident.epoch, command.epoch);
    EXPECT_EQ(0, command.flags);
    EXPECT_EQ(0, command.value[0]);
    EXPECT_EQ(AV32_IF_NO_TEMP, command.imu_temp_0c1);
}

TEST_F(F29Link, ReaderNeverGetsAMixedStatusFromASecondThread)
{
    std::atomic<bool> stop{false};
    std::thread other([&] {
        uint32_t epoch = 7;
        for (unsigned i = 1; !stop; i++) {
            writer.send(writer.make(0));
            if (i % 1000 == 0) {
                writer.start(++epoch);
            }
            // Pauses of different length, so the writer meets each part of the copy
            for (volatile unsigned pause = i % 200; pause; pause = pause - 1) {
            }
        }
    });

    unsigned received = 0;
    unsigned mixed = 0;
    unsigned backwards = 0;
    uint32_t lastEpoch = 0;
    uint32_t lastSequence = 0;
    for (unsigned i = 0; i < 300000 || received < 1000; i++) {
        if (!av32LinkReceive(&status, 0, MAX_AGE)) {
            continue;
        }
        received++;
        mixed += !StatusWriter::isConsistent(status);
        backwards += isBackwards(status.epoch, status.seq, lastEpoch, lastSequence);
        lastEpoch = status.epoch;
        lastSequence = status.seq;
    }
    stop = true;
    other.join();

    EXPECT_EQ(0u, mixed);
    EXPECT_EQ(0u, backwards);
    EXPECT_GT(lastEpoch, 7u);
    RecordProperty("received", received);
}

TEST_F(F29Link, IdentityHasTheBuild)
{
    av32LinkInit(&commandBox, &statusBox, 0);
    EXPECT_EQ(0x0a2b3c4du, commandBox.ident.build);

    // A build outside of git
    strcpy(testRevision, "norevis");
    av32LinkInit(&commandBox, &statusBox, 0);
    EXPECT_EQ(0u, commandBox.ident.build);
    strcpy(testRevision, "0a2b3c4d5");
}

TEST_F(F29Link, IdentityOfTheOtherSide)
{
    av32LinkInit(&commandBox, &statusBox, 0);
    memset(&statusBox, 0, sizeof(statusBox));
    av32_if_ident_t ident;
    EXPECT_FALSE(av32LinkGetIdent(&ident));

    // It is also there for another version, whose messages cannot be read
    writer.start(9, AV32_IF_VERSION + 1);
    ASSERT_TRUE(av32LinkGetIdent(&ident));
    EXPECT_EQ(AV32_IF_VERSION + 1, ident.version);
    EXPECT_EQ(9u, ident.epoch);
}

TEST_F(F29Link, SecondThreadNeverGetsAMixedCommand)
{
    std::atomic<bool> stop{false};
    std::atomic<unsigned> received{0};
    unsigned mixed = 0;
    unsigned backwards = 0;
    std::thread other([&] {
        uint32_t lastSequence = 0;
        uint32_t lastEpoch = 0;
        while (!stop) {
            av32_if_cmd_t command;
            if (!readCommand(&command)) {
                continue;
            }
            for (unsigned i = 0; i < AV32_IF_MOTORS; i++) {
                mixed += command.value[i] != static_cast<uint16_t>(command.time + i) && command.value[i] != 0;
            }
            backwards += isBackwards(command.epoch, command.seq, lastEpoch, lastSequence);
            lastEpoch = command.epoch;
            lastSequence = command.seq;
            received++;
        }
    });

    av32_if_cmd_t command = {};
    for (unsigned i = 0; i < 300000 || received < 1000; i++) {
        for (unsigned motor = 0; motor < AV32_IF_MOTORS; motor++) {
            command.value[motor] = i + motor;
        }
        av32LinkSend(&command, i);
        if (i % 1000 == 999) {
            av32LinkInit(&commandBox, &statusBox, i);
        }
        for (volatile unsigned pause = i % 200; pause; pause = pause - 1) {
        }
    }
    stop = true;
    other.join();

    EXPECT_EQ(0u, mixed);
    EXPECT_EQ(0u, backwards);
}

} // namespace
