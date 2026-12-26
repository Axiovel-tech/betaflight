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
 * A model of the peripherals of the F29H85x that src/platform/F29 uses. It follows TI's
 * manual SPRUJ79C and not the drivers; the section is next to each rule. It stops the test
 * at an unknown address and at a step that the manual does not allow.
 *
 * Time only passes with the accesses of the firmware to registers and memory, and an
 * interrupt can come between any two of them. The cycles are rough numbers. The
 * peripherals keep exact time, so the model shows the order of events but not the load
 * of the CPU.
 */

#pragma once

#include <deque>
#include <functional>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include <stdint.h>

#include "drivers/io_types.h"

namespace f29 {

constexpr uint64_t NEVER = UINT64_MAX;

// The firmware did a thing that the manual does not allow, or it hangs
struct ModelError : std::runtime_error {
    using std::runtime_error::runtime_error;
};

// The CPU was reset
struct CpuReset {};

// The manual is silent or does not agree with itself about these points. A driver must
// work with each combination.
struct Unknowns {
    // SPI to RTDMA: 37.2.4 only says that the trigger is generated "when TXFFST is less
    // than TXFFIL". 12.5 knows both edge and level triggers. It does not say if a level
    // also sets PERINTFLG. If it does, the flag is set again as soon as the start of a
    // burst has cleared it.
    enum Trigger { EDGE, LEVEL, LATCHED_LEVEL } spiTrigger = EDGE;
    // 37.2.4 says "less than", the SPIFFTX register and 37.3.8.1 say "less or equal"
    bool spiTriggerAtLevel = true;
    // UART_GLB_INT_FLG (35.5.2.15): is it set again at once if an event is still active
    // after the clear, or only when the next event comes?
    bool uartFlagIsLevel = false;
    // Table 2-1: a reset of CPU3 also resets "the peripherals", but it does not say if
    // that includes those which any CPU can use
    bool resetKeepsPeripherals = true;
    // WDCR (2.15.10.5): do wrong check bits also reset while the watchdog is disabled?
    bool disabledWatchdogResets = false;
};

class SpiSlave {
public:
    virtual ~SpiSlave() {}
    virtual void select(bool active) = 0;
    virtual uint8_t transfer(uint8_t mosi) = 0;

    unsigned divider = 0;       // expected clock setting, 0 is any
    bool idleClockHigh = true;
};

class Spi {
public:
    void reset(void);
    uint32_t read(uint32_t offset);
    void write(uint32_t offset, uint32_t value);
    uint64_t nextEvent(void) const { return shifting ? wordEnd : NEVER; }
    void event(void);
    void setSelect(ioTag_t pin, bool active);
    // The pins after a reset. The SPI can go on without a device until it is switched off.
    void releaseSelect(void) { selected = 0; abandoned = true; }
    void updateTriggers(void);
    bool isIdle(void) const { return !shifting && tx.empty(); }

    int index = 0;
    std::map<ioTag_t, SpiSlave *> slaves;
    bool isLedStrip = false;                // no chip select, and nobody reads the FIFO
    std::vector<uint16_t> ledWords;
    std::vector<uint64_t> ledTimes;

    std::deque<uint16_t> tx;
    std::deque<uint16_t> rx;
    unsigned overflows = 0;
    unsigned maxRxLevel = 0;

private:
    void startWord(void);
    unsigned bits(void) const;
    unsigned divider(void) const;

    uint16_t ccr = 0;
    uint16_t ctl = 0;
    uint16_t brr = 0;
    uint16_t fftx = 0;                      // without status bits
    uint16_t ffrx = 0;
    uint16_t leftover = 0;
    uint16_t shiftWord = 0;
    bool shifting = false;
    uint64_t wordEnd = 0;
    ioTag_t selected = 0;
    bool abandoned = false;
};

class Dma {
public:
    void reset(void);
    uint32_t read(uint32_t offset, unsigned size);
    void write(uint32_t offset, uint32_t value, unsigned size);
    uint64_t nextEvent(void) const { return active >= 0 ? wordTime : NEVER; }
    void event(void);
    void trigger(unsigned source, bool active);
    void arbitrate(void);

    unsigned latency = 0;                   // extra cycles before each burst
    unsigned lostTriggers = 0;

private:
    struct Channel {
        uint32_t reg[0x60 / 4];
        bool run, burst, transfer, flag, overflow;
        uint64_t runEnd;                    // RUNSTS can still be 1 until then
        unsigned burstLeft, transferLeft;
        uint32_t source, destination;
    };
    bool isLevelActive(const Channel &channel) const;
    void latchLevel(Channel &channel);
    void startBurst(Channel &channel);

    Channel channels[10];
    std::map<unsigned, bool> levels;
    int active = -1;
    int last = -1;
    uint64_t wordTime = 0;
};

class Uart {
public:
    void reset(void);
    uint32_t read(uint32_t offset);
    void write(uint32_t offset, uint32_t value);
    uint64_t nextEvent(void) const;
    void event(void);
    void receive(uint8_t byte);             // a character is complete at the pin now
    uint64_t characterCycles(void) const;

    int index = 0;
    std::vector<uint8_t> sent;
    std::vector<uint64_t> sentCharacterCycles;
    unsigned lost = 0;                      // received while the FIFO was full
    unsigned ignored = 0;                   // received while the receiver was off
    unsigned interrupts = 0;

private:
    unsigned depth(void) const;
    static unsigned level(unsigned select);
    void startCharacter(void);
    void updateInterrupt(void);

    std::deque<uint8_t> tx;
    std::deque<uint8_t> rx;
    uint32_t ctl = 0, lcrh = 0, ibrd = 0, fbrd = 0, ifls = 0, im = 0, ris = 0;
    bool globalFlag = false;
    bool wasActive = false;
    bool shifting = false;
    uint8_t shiftByte = 0;
    uint64_t shiftEnd = 0;
    uint64_t timeout = NEVER;
};

class Pipe {
public:
    void reset(void);
    uint32_t read(uint32_t offset);
    void write(uint32_t offset, uint32_t value, unsigned size);
    void pulse(unsigned channel);
    int pending(void);                      // -1 if there is none
    void (*take(int channel))(void);

    unsigned overflows = 0;

private:
    struct Channel {
        bool enabled, flag, overflow;
        uint8_t priority;
        uint32_t vector;
    };
    Channel channels[256];
    bool changed = true;                    // since pending() found nothing
    bool globalEnable = false;
    bool memoryReady = false;
    uint64_t memoryReadyTime = NEVER;
};

class Model {
public:
    Model();

    // The start-up code of CPU3: initialised data and cleared data. A reset of CPU3 alone
    // leaves the rest of the RAM, and maybe the peripherals, as they are.
    void powerOn(void);
    void resetCpu3(void);

    // Lets time pass while the CPU waits, with interrupts
    void idle(uint64_t cycles);
    bool idleUntil(std::function<bool(void)> condition, uint64_t timeoutCycles);
    void at(uint64_t time, std::function<void(void)> action);

    void externalInterruptPin(unsigned line, bool high);

    uint32_t read(uint32_t address, unsigned size);
    void write(uint32_t address, uint32_t value, unsigned size);
    void cpu(unsigned cycles);

    __attribute__((noreturn)) void fail(const std::string &message) const;

    Unknowns unknowns;
    Spi spi[5];
    Dma dma;
    Uart uart[6];
    Pipe pipe;

    uint64_t now = 0;
    uint64_t counterOffset = 0;             // of the free-running counter
    uint64_t deadline = NEVER;              // a firmware that still waits then hangs
    bool interruptsEnabled = false;         // DSTS.INTE
    bool inInterrupt = false;
    std::map<uint32_t, uint32_t> constants; // registers that CPU3 only reads

private:
    uint32_t readRegister(uint32_t address, unsigned size);
    void writeRegister(uint32_t address, uint32_t value, unsigned size);
    void clearCpu3(void);
    void resetPeripherals(void);
    void advance(uint64_t end);
    uint64_t nextEvent(void) const;
    void updateNextEvent(void) { next = nextEvent(); }
    void takeInterrupts(void);
    void checkClock(uint32_t address, unsigned reg, unsigned bit) const;

    std::multimap<uint64_t, std::function<void(void)>> actions;
    std::map<uint32_t, std::pair<uint32_t, uint64_t>> clockGates;
    uint64_t next = NEVER;                  // nextEvent(), kept for speed
    uint16_t xintControl[5] = {};
    bool xintPin[5] = {};
    uint32_t counterHigh = 0;
    bool watchdogEnabled = false;
    uint64_t watchdogWrite = 0;
};

extern Model *model;

} // namespace f29
