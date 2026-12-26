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
#include <cstdio>
#include <cstring>

#include "gtest/gtest.h"

#include "model.h"

#include "inc/hw_adc.h"
#include "inc/hw_ints.h"
#include "inc/hw_ipc.h"
#include "inc/hw_memmap.h"
#include "inc/hw_pipe.h"
#include "inc/hw_rtdma.h"
#include "inc/hw_spi.h"
#include "inc/hw_sysctl.h"
#include "inc/hw_uart.h"
#include "inc/hw_xint.h"

// The Makefile moves the variables of the firmware to these sections
extern "C" {
extern uint8_t __start_f29_data[], __stop_f29_data[];
extern uint8_t __start_f29_bss[], __stop_f29_bss[];
}

namespace f29 {

Model *model;

namespace {

// Estimates. A peripheral is behind a bridge, so it is slower than memory.
constexpr unsigned CYCLES_PER_REGISTER_ACCESS = 4;
constexpr unsigned CYCLES_PER_INTERRUPT = 30;
constexpr unsigned CYCLES_UNTIL_RUNSTS = 10;

constexpr uint32_t SPI_SPACING = SPIB_BASE - SPIA_BASE;
constexpr uint32_t UART_SPACING = UARTB_BASE - UARTA_BASE;
constexpr uint32_t DMA_SPACING = RTDMA2CH2_BASE - RTDMA2CH1_BASE;

// Table 12-1
constexpr unsigned TRIGGER_SPIA_TX = 125;
constexpr unsigned TRIGGER_SPIA_RX = 126;

constexpr unsigned FIFO_DEPTH = 16;

template <typename T> bool inside(uint32_t address, T start, T end)
{
    return address >= (uintptr_t)start && address < (uintptr_t)end;
}

} // namespace

/* SPI, chapter 37 */

void Spi::reset(void)
{
    ccr = ctl = brr = 0;
    fftx = SPI_FFTX_SPIRST | SPI_FFTX_TXFIFO;       // reset value A000h
    ffrx = SPI_FFRX_RXFIFORESET | SPI_FFRX_RXFFIL_M; // reset value 201Fh
    tx.clear();
    rx.clear();
    shifting = false;
    leftover = 0;
}

unsigned Spi::bits(void) const
{
    return (ccr & SPI_CCR_SPICHAR_M) + 1;
}

// 37.3.5: 3 to 127 is a divider of 4 to 128, and 0 to 2 are a divider of 4
unsigned Spi::divider(void) const
{
    return std::max(brr & SPI_BRR_SPI_BIT_RATE_M, 3U) + 1;
}

// 37.2.4: the events exist only with the FIFO on, and they do not need the interrupt enable
void Spi::updateTriggers(void)
{
    const bool fifo = fftx & SPI_FFTX_SPIFFENA;
    const unsigned txLevel = fftx & SPI_FFTX_TXFFIL_M;
    const unsigned rxLevel = ffrx & SPI_FFRX_RXFFIL_M;
    const bool txActive = model->unknowns.spiTriggerAtLevel ? tx.size() <= txLevel : tx.size() < txLevel;

    model->dma.trigger(TRIGGER_SPIA_TX + 2 * index, fifo && txActive);
    model->dma.trigger(TRIGGER_SPIA_RX + 2 * index, fifo && rx.size() >= rxLevel);
}

void Spi::startWord(void)
{
    // 37.3.7: the transmit buffer takes the next word when the last bit is out
    const uint16_t needed = SPI_CTL_TALK | SPI_CTL_CONTROLLER_PERIPHERAL;
    if (shifting || tx.empty() || !(ccr & SPI_CCR_SPISWRESET) || !(fftx & SPI_FFTX_SPIRST)
        || (ctl & needed) != needed) {
        return;
    }

    if (!isLedStrip && !abandoned) {
        if (!selected) {
            model->fail("SPI sends a word while no chip select is active");
        }
        const SpiSlave *slave = slaves[selected];
        if (slave->divider && slave->divider != divider()) {
            model->fail("SPI clock divider is " + std::to_string(divider()) + ", not that of the device");
        }
        // Table 37-3. The devices sample on the rising edge.
        const bool polarity = ccr & SPI_CCR_CLKPOLARITY;
        const bool phase = ctl & SPI_CTL_CLK_PHASE;
        if (polarity != slave->idleClockHigh || phase == polarity) {
            model->fail("wrong SPI clock scheme for the device");
        }
    }

    shiftWord = tx.front();
    tx.pop_front();
    shifting = true;
    wordEnd = model->now + bits() * divider();
}

void Spi::event(void)
{
    shifting = false;

    uint16_t received = 0;
    if (isLedStrip) {
        ledWords.push_back(shiftWord);
        ledTimes.push_back(model->now);
    } else {
        // 37.3.4: data to send is left-justified. Received data is right-justified, and
        // the bits of the transmission before are above it.
        received = selected ? slaves[selected]->transfer(shiftWord >> 8) : 0xff;
    }
    leftover = (leftover << bits()) | received;

    if (ffrx & SPI_FFRX_RXFIFORESET) {
        if (rx.size() == FIFO_DEPTH) {
            // SPIFFRX: the first received word is lost
            overflows++;
            rx.pop_front();
        }
        rx.push_back(leftover);
        maxRxLevel = std::max<unsigned>(maxRxLevel, rx.size());
    }

    startWord();
    updateTriggers();
}

void Spi::setSelect(ioTag_t pin, bool active)
{
    if ((selected == pin) == active) {
        return;
    }
    if (shifting || !tx.empty()) {
        model->fail("chip select changes while the SPI still sends");
    }
    if (active && selected) {
        model->fail("two chip selects are active on one SPI bus");
    }
    selected = active ? pin : 0;
    slaves[pin]->select(active);
}

uint32_t Spi::read(uint32_t offset)
{
    switch (offset) {
    case SPI_O_CCR:
        return ccr;
    case SPI_O_CTL:
        return ctl;
    case SPI_O_BRR:
        return brr;
    case SPI_O_FFTX:
        return fftx | (tx.size() << SPI_FFTX_TXFFST_S);
    case SPI_O_FFRX:
        return ffrx | (rx.size() << SPI_FFRX_RXFFST_S);
    case SPI_O_RXBUF: {
        if (rx.empty()) {
            model->fail("read of an empty SPI receive FIFO");
        }
        const uint16_t word = rx.front();
        rx.pop_front();
        updateTriggers();
        return word;
    }
    default:
        model->fail("read of an unknown SPI register");
    }
}

void Spi::write(uint32_t offset, uint32_t value)
{
    const bool enabled = ccr & SPI_CCR_SPISWRESET;

    switch (offset) {
    case SPI_O_CCR:
        // 37.4.2: no change of the configuration while SPISWRESET is 1
        if (enabled && ((ccr ^ value) & ~SPI_CCR_SPISWRESET)) {
            model->fail("SPICCR changes while the SPI is on");
        }
        ccr = value;
        if (!(ccr & SPI_CCR_SPISWRESET)) {
            shifting = abandoned = false;
        }
        startWord();
        break;
    case SPI_O_CTL:
        if (enabled && ctl != value) {
            model->fail("SPICTL changes while the SPI is on");
        }
        ctl = value;
        break;
    case SPI_O_BRR:
        if (enabled && brr != value) {
            model->fail("SPIBRR changes while the SPI is on");
        }
        brr = value;
        break;
    case SPI_O_FFTX:
        fftx = value & (SPI_FFTX_SPIRST | SPI_FFTX_SPIFFENA | SPI_FFTX_TXFIFO | SPI_FFTX_TXFFIENA | SPI_FFTX_TXFFIL_M);
        // SPIFFTX: 0 resets the FIFO pointer and holds the FIFO in reset
        if (!(fftx & SPI_FFTX_TXFIFO)) {
            tx.clear();
        }
        break;
    case SPI_O_FFRX:
        ffrx = value & (SPI_FFRX_RXFIFORESET | SPI_FFRX_RXFFIENA | SPI_FFRX_RXFFIL_M);
        if (!(ffrx & SPI_FFRX_RXFIFORESET)) {
            rx.clear();
        }
        break;
    case SPI_O_TXBUF:
        // SPICCR: a character that is written while SPISWRESET is 0 is not sent
        if (!enabled) {
            model->fail("write to the SPI transmit FIFO while the SPI is off");
        }
        if ((fftx & (SPI_FFTX_SPIFFENA | SPI_FFTX_TXFIFO)) != (SPI_FFTX_SPIFFENA | SPI_FFTX_TXFIFO)) {
            model->fail("write to the SPI transmit FIFO while the FIFO is off");
        }
        if (tx.size() == FIFO_DEPTH) {
            model->fail("write to a full SPI transmit FIFO");
        }
        tx.push_back(value);
        startWord();
        break;
    default:
        model->fail("write to an unknown SPI register");
    }

    updateTriggers();
}

/* RTDMA, chapter 12 */

void Dma::reset(void)
{
    memset(channels, 0, sizeof(channels));
    for (Channel &channel : channels) {
        channel.reg[RTDMA_O_SRC_WRAP_SIZE / 4] = 0xffff;
        channel.reg[RTDMA_O_DST_WRAP_SIZE / 4] = 0xffff;
    }
    active = -1;
    last = -1;
}

bool Dma::isLevelActive(const Channel &channel) const
{
    const uint32_t mode = channel.reg[RTDMA_O_MODE / 4];
    const auto level = levels.find(mode & RTDMA_MODE_PERINTSEL_M);
    return model->unknowns.spiTrigger != Unknowns::EDGE && (mode & RTDMA_MODE_PERINTE) && level != levels.end() && level->second;
}

void Dma::latchLevel(Channel &channel)
{
    if (model->unknowns.spiTrigger == Unknowns::LATCHED_LEVEL && isLevelActive(channel)) {
        channel.flag = true;
    }
}

void Dma::trigger(unsigned source, bool level)
{
    const bool rising = level && !levels[source];
    levels[source] = level;

    // 12.5, note: a level trigger only counts after the last write of the burst before
    if (rising && model->unknowns.spiTrigger == Unknowns::EDGE) {
        for (Channel &channel : channels) {
            const uint32_t mode = channel.reg[RTDMA_O_MODE / 4];
            if ((mode & RTDMA_MODE_PERINTE) && (mode & RTDMA_MODE_PERINTSEL_M) == source) {
                // 12.7: a trigger that comes while the flag is still set is lost
                if (channel.flag) {
                    channel.overflow = true;
                    lostTriggers += channel.run;
                }
                channel.flag = true;
            }
        }
    }
    for (Channel &channel : channels) {
        latchLevel(channel);
    }
    arbitrate();
}

// 12.6.1: round robin after each burst
void Dma::arbitrate(void)
{
    for (int i = 1; active < 0 && i <= 10; i++) {
        const int candidate = (last + i) % 10;
        Channel &channel = channels[candidate];
        if (channel.run && (channel.burst || channel.flag || isLevelActive(channel))) {
            active = last = candidate;
            // 12.5: 3 to 4 cycles for the first word, one more between channels
            wordTime = model->now + model->dma.latency + 5;
            if (!channel.burst) {
                startBurst(channel);
            }
        }
    }
}

void Dma::startBurst(Channel &channel)
{
    const uint32_t mode = channel.reg[RTDMA_O_MODE / 4];
    const unsigned width = 1U << ((mode & RTDMA_MODE_DATASIZE_M) >> RTDMA_MODE_DATASIZE_S);
    const unsigned burstBytes = channel.reg[RTDMA_O_BURST_SIZE / 4] + 1;

    if (width != 2 || (mode & (RTDMA_MODE_ONESHOT | RTDMA_MODE_CONTINUOUS))) {
        model->fail("the model has only DMA of 16-bit words with one burst for each trigger");
    }
    if (burstBytes % width) {
        model->fail("the DMA burst is not a multiple of the word size");
    }

    channel.flag = false;
    latchLevel(channel);
    if (!channel.transfer) {
        // The state diagram, figure 12-2: the shadow addresses are copied here
        channel.transfer = true;
        channel.transferLeft = channel.reg[RTDMA_O_TRANSFER_SIZE / 4] + 1;
        channel.source = channel.reg[RTDMA_O_SRC_ADDR_SHADOW / 4];
        channel.destination = channel.reg[RTDMA_O_DST_ADDR_SHADOW / 4];
        if (channel.reg[RTDMA_O_SRC_WRAP_SIZE / 4] < channel.reg[RTDMA_O_TRANSFER_SIZE / 4]
            || channel.reg[RTDMA_O_DST_WRAP_SIZE / 4] < channel.reg[RTDMA_O_TRANSFER_SIZE / 4]) {
            model->fail("the model has no DMA address wrap");
        }
    }
    channel.burst = true;
    channel.burstLeft = burstBytes / width;
}

void Dma::event(void)
{
    Channel &channel = channels[active];
    const int index = active;
    const auto step = [&](unsigned offset) { return (int16_t)channel.reg[offset / 4]; };
    const auto isRam = [](uint32_t address) {
        return inside(address, __start_f29_bss, __stop_f29_bss) || inside(address, __start_f29_data, __stop_f29_data);
    };
    const auto spiAt = [](uint32_t address, uint32_t offset) -> Spi * {
        const uint32_t n = (address - SPIA_BASE) / SPI_SPACING;
        return address >= SPIA_BASE && n < 5 && address == SPIA_BASE + n * SPI_SPACING + offset ? &model->spi[n] : nullptr;
    };

    if (!channel.run) {
        // Halted in a burst: it goes on after the next RUN
        active = -1;
        arbitrate();
        return;
    }

    uint16_t word;
    if (Spi *source = spiAt(channel.source, SPI_O_RXBUF)) {
        word = source->read(SPI_O_RXBUF);
    } else if (isRam(channel.source)) {
        word = *(const uint16_t *)(uintptr_t)channel.source;
    } else {
        model->fail("DMA reads from an address that is not memory or a receive buffer");
    }
    if (Spi *destination = spiAt(channel.destination, SPI_O_TXBUF)) {
        destination->write(SPI_O_TXBUF, word);
    } else if (isRam(channel.destination)) {
        *(uint16_t *)(uintptr_t)channel.destination = word;
    } else {
        model->fail("DMA writes to an address that is not memory or a transmit buffer");
    }
    wordTime = model->now + 1;

    if (--channel.burstLeft) {
        channel.source += step(RTDMA_O_SRC_BURST_STEP);
        channel.destination += step(RTDMA_O_DST_BURST_STEP);
        return;
    }

    channel.burst = false;
    channel.source += step(RTDMA_O_SRC_TRANSFER_STEP);
    channel.destination += step(RTDMA_O_DST_TRANSFER_STEP);
    if (--channel.transferLeft == 0) {
        // Figure 12-2: the interrupt comes before RUNSTS = 0. It does not say how long before.
        channel.transfer = false;
        channel.run = false;
        channel.runEnd = model->now + CYCLES_UNTIL_RUNSTS;
        const uint32_t mode = channel.reg[RTDMA_O_MODE / 4];
        if (mode & RTDMA_MODE_CHINTE) {
            if (!(mode & RTDMA_MODE_CHINTMODE)) {
                model->fail("the model has only DMA interrupts at the end of a transfer");
            }
            model->pipe.pulse(INT_RTDMA2CH1 + index);
        }
    }
    active = -1;
    arbitrate();
}

uint32_t Dma::read(uint32_t offset, unsigned size)
{
    const Channel &channel = channels[offset / DMA_SPACING];
    const uint32_t reg = offset % DMA_SPACING;

    if (reg == RTDMA_O_CONTROL) {
        return (channel.run || model->now < channel.runEnd ? RTDMA_CONTROL_RUNSTS : 0) | (channel.burst ? RTDMA_CONTROL_BURSTSTS : 0)
            | (channel.transfer ? RTDMA_CONTROL_TRANSFERSTS : 0) | (channel.flag ? RTDMA_CONTROL_PERINTFLG : 0)
            | (channel.overflow ? RTDMA_CONTROL_OVRFLG : 0);
    }
    if (reg >= sizeof(channel.reg) || reg % size) {
        model->fail("read of an unknown DMA register");
    }
    return channel.reg[reg / 4] >> (8 * (reg % 4));
}

void Dma::write(uint32_t offset, uint32_t value, unsigned size)
{
    Channel &channel = channels[offset / DMA_SPACING];
    const uint32_t reg = offset % DMA_SPACING;

    switch (reg) {
    case RTDMA_O_CONTROL:
        // Table 12-45
        if (value & RTDMA_CONTROL_SOFTRESET) {
            channel.run = channel.burst = channel.transfer = false;
            channel.runEnd = 0;
            if (active == (int)(offset / DMA_SPACING)) {
                active = -1;
            }
        }
        if (value & RTDMA_CONTROL_HALT) {
            channel.run = false;
        }
        if (value & RTDMA_CONTROL_PERINTCLR) {
            channel.flag = false;
        }
        if (value & RTDMA_CONTROL_ERRCLR) {
            channel.overflow = false;
        }
        if ((value & RTDMA_CONTROL_PERINTFRC) && (channel.reg[RTDMA_O_MODE / 4] & RTDMA_MODE_PERINTE)) {
            channel.flag = true;
        }
        if (value & RTDMA_CONTROL_RUN) {
            channel.run = true;
        }
        break;
    case RTDMA_O_MODE:
    case RTDMA_O_BURST_SIZE:
    case RTDMA_O_SRC_BURST_STEP:
    case RTDMA_O_DST_BURST_STEP:
    case RTDMA_O_TRANSFER_SIZE:
    case RTDMA_O_SRC_TRANSFER_STEP:
    case RTDMA_O_DST_TRANSFER_STEP:
    case RTDMA_O_SRC_BEG_ADDR_SHADOW:
    case RTDMA_O_SRC_ADDR_SHADOW:
    case RTDMA_O_DST_BEG_ADDR_SHADOW:
    case RTDMA_O_DST_ADDR_SHADOW: {
        const uint32_t mask = size == 4 ? UINT32_MAX : (1U << (8 * size)) - 1;
        if (channel.run && channel.transfer) {
            model->fail("the setup of a DMA channel changes during its transfer");
        }
        channel.reg[reg / 4] = (channel.reg[reg / 4] & ~mask) | (value & mask);
        break;
    }
    default:
        model->fail("write to an unknown DMA register");
    }
    latchLevel(channel);
    arbitrate();
}

/* UART, chapter 35 */

void Uart::reset(void)
{
    ctl = UART_CTL_TXE | UART_CTL_RXE;
    lcrh = ibrd = fbrd = im = ris = 0;
    ifls = 0x12;
    globalFlag = wasActive = shifting = false;
    timeout = NEVER;
    tx.clear();
    rx.clear();
}

unsigned Uart::depth(void) const
{
    return (lcrh & UART_LCRH_FEN) ? FIFO_DEPTH : 1;
}

// UARTIFLS: 1/8, 1/4, 1/2, 3/4 and 7/8 of the FIFO
unsigned Uart::level(unsigned select)
{
    static const unsigned levels[] = { 2, 4, 8, 12, 14 };
    if (select >= 5) {
        model->fail("reserved UART FIFO level");
    }
    return levels[select];
}

// 35.2.2: the divisor has 6 fractional bits, and a bit is 16 or 8 of these clocks
uint64_t Uart::characterCycles(void) const
{
    const unsigned bits = 1 + 5 + ((lcrh & UART_LCRH_WLEN_M) >> UART_LCRH_WLEN_S) + !!(lcrh & UART_LCRH_PEN)
        + ((lcrh & UART_LCRH_STP2) ? 2 : 1);
    return (uint64_t)bits * ((ctl & UART_CTL_HSE) ? 8 : 16) * (ibrd * 64 + fbrd) / 64;
}

uint64_t Uart::nextEvent(void) const
{
    return std::min(shifting ? shiftEnd : NEVER, timeout);
}

void Uart::startCharacter(void)
{
    if (shifting || tx.empty() || !(ctl & UART_CTL_UARTEN) || !(ctl & UART_CTL_TXE)) {
        return;
    }
    // 35.2.7: the interrupt comes from the transition through the level
    const unsigned trigger = depth() == 1 ? 0 : level(ifls & UART_IFLS_TXIFLSEL_M);
    const bool above = tx.size() > trigger;
    shiftByte = tx.front();
    tx.pop_front();
    shifting = true;
    shiftEnd = model->now + characterCycles();
    if (above && tx.size() <= trigger) {
        ris |= UART_RIS_TXRIS;
    }
}

void Uart::event(void)
{
    if (shifting && shiftEnd <= model->now) {
        shifting = false;
        sent.push_back(shiftByte);
        sentCharacterCycles.push_back(characterCycles());
        startCharacter();
    }
    if (timeout <= model->now) {
        timeout = NEVER;
        // 35.2.7, note: the status needs the RTIM bit
        if (!rx.empty() && (im & UART_IM_RTIM)) {
            ris |= UART_RIS_RTRIS;
        }
    }
    updateInterrupt();
}

void Uart::receive(uint8_t byte)
{
    if (!(ctl & UART_CTL_UARTEN) || !(ctl & UART_CTL_RXE)) {
        ignored++;
        return;
    }
    if (rx.size() == depth()) {
        lost++;
        ris |= UART_RIS_OERIS;
    } else {
        rx.push_back(byte);
        if (rx.size() == (depth() == 1 ? 1 : level((ifls & UART_IFLS_RXIFLSEL_M) >> UART_IFLS_RXIFLSEL_S))) {
            ris |= UART_RIS_RXRIS;
        }
    }
    // 35.2.7: no further data over 32 bit periods
    const unsigned clocksPerBit = (ctl & UART_CTL_HSE) ? 2 * 8 : 16;
    timeout = model->now + 32ULL * clocksPerBit * (ibrd * 64 + fbrd) / 64;
    updateInterrupt();
}

// All events are ORed before the interrupt controller (35.2.7)
void Uart::updateInterrupt(void)
{
    const bool isActive = ris & im;
    if (isActive && (!wasActive || model->unknowns.uartFlagIsLevel) && !globalFlag) {
        globalFlag = true;
        interrupts++;
        model->pipe.pulse(INT_UARTA + index);
    }
    wasActive = isActive;
}

uint32_t Uart::read(uint32_t offset)
{
    switch (offset) {
    case UART_O_DR: {
        if (rx.empty()) {
            model->fail("read of an empty UART receive FIFO");
        }
        const uint8_t byte = rx.front();
        rx.pop_front();
        if (rx.empty()) {
            timeout = NEVER;
            ris &= ~UART_RIS_RTRIS;
        }
        if (rx.size() < (depth() == 1 ? 1 : level((ifls & UART_IFLS_RXIFLSEL_M) >> UART_IFLS_RXIFLSEL_S))) {
            ris &= ~UART_RIS_RXRIS;
        }
        updateInterrupt();
        return byte;
    }
    case UART_O_FR:
        return (shifting || !tx.empty() ? UART_FR_BUSY : 0) | (rx.empty() ? UART_FR_RXFE : 0)
            | (tx.size() == depth() ? UART_FR_TXFF : 0) | (rx.size() == depth() ? UART_FR_RXFF : 0)
            | (tx.empty() ? UART_FR_TXFE : 0);
    case UART_O_LCRH:
        return lcrh;
    case UART_O_CTL:
        return ctl;
    case UART_O_IM:
        return im;
    case UART_O_MIS:
        return ris & im;
    default:
        model->fail("read of an unknown UART register");
    }
}

void Uart::write(uint32_t offset, uint32_t value)
{
    switch (offset) {
    case UART_O_DR:
        if (tx.size() == depth()) {
            model->fail("write to a full UART transmit FIFO");
        }
        tx.push_back(value);
        // 35.2.7: cleared when the FIFO is above the level again
        if (tx.size() > (depth() == 1 ? 0 : level(ifls & UART_IFLS_TXIFLSEL_M))) {
            ris &= ~UART_RIS_TXRIS;
        }
        startCharacter();
        break;
    case UART_O_IBRD:
    case UART_O_FBRD:
        // 35.2: the UART must be off before its setup changes
        if (ctl & UART_CTL_UARTEN) {
            model->fail("the UART baud rate changes while the UART is on");
        }
        (offset == UART_O_IBRD ? ibrd : fbrd) = value;
        break;
    case UART_O_LCRH:
        if ((lcrh & UART_LCRH_FEN) && !(value & UART_LCRH_FEN)) {
            tx.clear();
            rx.clear();
        }
        lcrh = value;
        break;
    case UART_O_CTL:
        ctl = value;
        startCharacter();
        break;
    case UART_O_IFLS:
        ifls = value;
        break;
    case UART_O_IM:
        im = value;
        break;
    case UART_O_ICR:
        ris &= ~value;
        break;
    case UART_O_GLB_INT_CLR:
        if (value & UART_GLB_INT_CLR_INT_FLG_CLR) {
            globalFlag = false;
        }
        break;
    default:
        model->fail("write to an unknown UART register");
    }
    updateInterrupt();
}

/* Interrupt controller PIPE, chapter 5 */

void Pipe::reset(void)
{
    memset(channels, 0, sizeof(channels));
    globalEnable = memoryReady = false;
    memoryReadyTime = NEVER;
}

// Table 5-3, note: the interrupts of UART, RTDMA and XINT are pulses
void Pipe::pulse(unsigned index)
{
    Channel &channel = channels[index];
    if (channel.flag) {
        channel.overflow = true;
        overflows++;
    }
    channel.flag = true;
    changed = true;
}

// 5.5.2: the lowest priority value first, then the lowest number
int Pipe::pending(void)
{
    if (!changed) {
        return -1;
    }
    int best = -1;
    for (int i = 0; globalEnable && i < 256; i++) {
        if (channels[i].enabled && channels[i].flag && (best < 0 || channels[i].priority < channels[best].priority)) {
            best = i;
        }
    }
    changed = best >= 0;
    return best;
}

void (*Pipe::take(int index))(void)
{
    channels[index].flag = false;
    channels[index].overflow = false;
    if (!channels[index].vector) {
        model->fail("interrupt without a vector");
    }
    return (void (*)(void))(uintptr_t)channels[index].vector;
}

uint32_t Pipe::read(uint32_t offset)
{
    if (offset == PIPE_O_MEM_INIT_STS) {
        memoryReady = memoryReady || model->now >= memoryReadyTime;
        return memoryReady ? 2 : memoryReadyTime != NEVER;
    }
    if (inside(offset, PIPE_O_INT_LINK_OWNER(0), PIPE_O_INT_LINK_OWNER(256))) {
        return 0;
    }
    if (inside(offset, PIPE_O_INT_CTL_L(0), PIPE_O_INT_CTL_L(256))) {
        const Channel &channel = channels[(offset - PIPE_O_INT_CTL_L(0)) / 4];
        return (channel.enabled ? PIPE_INT_CTL_L_EN : 0) | (channel.flag ? PIPE_INT_CTL_L_FLAG : 0);
    }
    model->fail("read of an unknown PIPE register");
}

void Pipe::write(uint32_t offset, uint32_t value, unsigned size)
{
    changed = true;
    switch (offset) {
    case PIPE_O_MMR_CLR:
    case PIPE_O_INTSP:
        return;
    case PIPE_O_GLOBAL_EN:
        if (size == 4 && (value & PIPE_GLOBAL_EN_KEY_M) == PIPE_GLOBAL_EN_KEY) {
            globalEnable = (value & PIPE_GLOBAL_EN_ENABLE_M) == 3;
        }
        return;
    case PIPE_O_MEM_INIT:
        if (size == 4 && (value & PIPE_MEM_INIT_KEY_M) == PIPE_MEM_INIT_KEY) {
            memset(channels, 0, sizeof(channels));
            memoryReady = false;
            memoryReadyTime = model->now + 300;
        }
        return;
    }

    if (!memoryReady) {
        model->fail("the interrupt setup changes before its memory is initialised");
    }
    if (inside(offset, PIPE_O_INT_LINK_OWNER(0), PIPE_O_INT_LINK_OWNER(256)) || offset == PIPE_O_NMI_LINK_OWNER) {
        return;
    }

    const uint32_t group = offset & ~0xfffU;
    if (group < PIPE_O_INT_CTL_L(0) || group > PIPE_O_INT_VECT_ADDR(0) || (offset & 0xfff) >= 0x400 || offset % 4) {
        model->fail("write to an unknown PIPE register");
    }
    Channel &channel = channels[(offset & 0xfff) / 4];
    if (group == PIPE_O_INT_CTL_L(0)) {
        // 5.5.1: forwarding is off while an interrupt is disabled
        if (channel.enabled && !(value & PIPE_INT_CTL_L_EN) && globalEnable) {
            model->fail("an interrupt is disabled while PIPE is on");
        }
        channel.enabled = value & PIPE_INT_CTL_L_EN;
    } else if (group == PIPE_O_INT_CTL_H(0)) {
        channel.flag = (channel.flag || (value & PIPE_INT_CTL_H_FLAG_FRC)) && !(value & PIPE_INT_CTL_H_FLAG_CLR);
        channel.overflow = channel.overflow && !(value & PIPE_INT_CTL_H_OVERFLOW_FLAG_CLR);
    } else {
        if (channel.enabled && globalEnable) {
            model->fail("the setup of an interrupt changes while it is enabled");
        }
        if (group == PIPE_O_INT_CONFIG(0)) {
            channel.priority = value;
        } else {
            channel.vector = value;
        }
    }
}

/* System */

static std::vector<uint8_t> initialData;

Model::Model()
{
    model = this;
    if (initialData.empty()) {
        initialData.assign(__start_f29_data, __stop_f29_data);
    }
    for (int i = 0; i < 5; i++) {
        spi[i].index = i;
    }
    for (int i = 0; i < 6; i++) {
        uart[i].index = i;
    }
    // A PLL with 200 MHz from a crystal of 25 MHz
    constants[DEVCFG_BASE + SYSCTL_O_MCDCR] = 0;
    constants[DEVCFG_BASE + SYSCTL_O_CLKSRCCTL1] = 1;
    constants[DEVCFG_BASE + SYSCTL_O_SYSPLLCTL1] = 3;
    constants[DEVCFG_BASE + SYSCTL_O_SYSPLLMULT] = 32 | (3 << SYSCTL_SYSPLLMULT_ODIV_S);
    constants[DEVCFG_BASE + SYSCTL_O_SYSCLKDIVSEL] = 0;
    constants[DEVCFG_BASE + SYSCTL_O_SYNCBUSY] = 0;
    powerOn();
}

void Model::clearCpu3(void)
{
    std::copy(initialData.begin(), initialData.end(), __start_f29_data);
    memset(__start_f29_bss, 0, __stop_f29_bss - __start_f29_bss);
    pipe.reset();
    interruptsEnabled = inInterrupt = false;
    clockGates.clear();         // 2.3.5: SYSRS also resets the clock gating
    memset(xintControl, 0, sizeof(xintControl));
    watchdogEnabled = false;    // the boot code of CPU1 can leave it disabled
}

void Model::resetPeripherals(void)
{
    next = NEVER;
    dma.reset();
    for (Spi &s : spi) {
        s.reset();
    }
    for (Uart &u : uart) {
        u.reset();
    }
}

void Model::powerOn(void)
{
    resetPeripherals();
    clearCpu3();
}

void Model::resetCpu3(void)
{
    if (!unknowns.resetKeepsPeripherals) {
        resetPeripherals();
    }
    clearCpu3();
}

void Model::fail(const std::string &message) const
{
    ADD_FAILURE() << "model of the chip: " << message << " (cycle " << now << ")";
    throw ModelError(message);
}

uint64_t Model::nextEvent(void) const
{
    uint64_t next = std::min(dma.nextEvent(), actions.empty() ? NEVER : actions.begin()->first);
    for (const Spi &s : spi) {
        next = std::min(next, s.nextEvent());
    }
    for (const Uart &u : uart) {
        next = std::min(next, u.nextEvent());
    }
    return next;
}

void Model::at(uint64_t time, std::function<void(void)> action)
{
    actions.emplace(time, action);
    updateNextEvent();
}

void Model::advance(uint64_t end)
{
    for (; next <= end; updateNextEvent()) {
        now = std::max(now, next);
        if (dma.nextEvent() <= now) {
            dma.event();
        }
        for (Spi &s : spi) {
            if (s.nextEvent() <= now) {
                s.event();
            }
        }
        for (Uart &u : uart) {
            if (u.nextEvent() <= now) {
                u.event();
            }
        }
        if (!actions.empty() && actions.begin()->first <= now) {
            const auto action = actions.begin()->second;
            actions.erase(actions.begin());
            action();
        }
    }
    now = std::max(now, end);
    if (now > deadline) {
        const_cast<Model *>(this)->deadline = NEVER;
        fail("the firmware hangs");
    }
}

// INTs do not nest (5.5.3): the CPU clears INTE at the entry
void Model::takeInterrupts(void)
{
    for (int channel; interruptsEnabled && (channel = pipe.pending()) >= 0; ) {
        void (*const handler)(void) = pipe.take(channel);
        interruptsEnabled = false;
        inInterrupt = true;
        advance(now + CYCLES_PER_INTERRUPT);
        handler();
        inInterrupt = false;
        interruptsEnabled = true;
    }
}

void Model::cpu(unsigned cycles)
{
    if (cycles) {
        advance(now + cycles);
        takeInterrupts();
    }
}

void Model::idle(uint64_t cycles)
{
    const uint64_t end = now + cycles;
    takeInterrupts();
    while (now < end) {
        advance(std::min(std::max(next, now + 1), end));
        takeInterrupts();
    }
}

bool Model::idleUntil(std::function<bool(void)> condition, uint64_t timeoutCycles)
{
    const uint64_t end = now + timeoutCycles;
    while (!condition()) {
        if (now >= end) {
            return false;
        }
        idle(std::min(next, end) > now ? std::min(next, end) - now : 1);
    }
    return true;
}

// XINT1CR to XINT5CR, 2.15.12: 0 and 2 falling, 1 rising, 3 both edges
void Model::externalInterruptPin(unsigned line, bool high)
{
    if (xintPin[line] == high) {
        return;
    }
    xintPin[line] = high;
    const unsigned polarity = (xintControl[line] & XINT_1CR_POLARITY_M) >> XINT_1CR_POLARITY_S;
    if ((xintControl[line] & XINT_1CR_ENABLE) && (polarity == 3 || (polarity == 1) == high)) {
        pipe.pulse(INT_XINT1 + line);
    }
}

// 2.6.3.3: a peripheral without a clock does not work, and it needs 10 cycles after the
// clock is on
void Model::checkClock(uint32_t address, unsigned reg, unsigned bit) const
{
    const auto gate = clockGates.find(CPUPERCFG_BASE + SYSCTL_O_PCLKCR0 + 4 * reg);
    if (gate == clockGates.end() || !(gate->second.first & (1U << bit))) {
        fail("access to a peripheral without a clock at " + std::to_string(address));
    }
    if (now < gate->second.second + 10) {
        fail("access to a peripheral less than 10 cycles after its clock is on");
    }
}

uint32_t Model::read(uint32_t address, unsigned size)
{
    cpu(CYCLES_PER_REGISTER_ACCESS);
    const uint32_t value = readRegister(address, size);
    updateNextEvent();
    return value;
}

void Model::write(uint32_t address, uint32_t value, unsigned size)
{
    cpu(CYCLES_PER_REGISTER_ACCESS);
    writeRegister(address, value, size);
    updateNextEvent();
}

uint32_t Model::readRegister(uint32_t address, unsigned size)
{
    if (inside(address, SPIA_BASE, SPIA_BASE + 5 * SPI_SPACING)) {
        const uint32_t offset = address - SPIA_BASE;
        checkClock(address, 8, offset / SPI_SPACING);
        return spi[offset / SPI_SPACING].read(offset % SPI_SPACING);
    }
    if (inside(address, RTDMA2CH1_BASE, RTDMA2CH1_BASE + 10 * DMA_SPACING)) {
        checkClock(address, 0, 3);
        return dma.read(address - RTDMA2CH1_BASE, size);
    }
    if (inside(address, UARTA_BASE, UARTA_BASE + 6 * UART_SPACING)) {
        const uint32_t offset = address - UARTA_BASE;
        checkClock(address, 7, 16 + offset / UART_SPACING);
        return uart[offset / UART_SPACING].read(offset % UART_SPACING);
    }
    if (inside(address, PIPE_BASE, PIPE_BASE + 0x9000)) {
        return pipe.read(address - PIPE_BASE);
    }
    if (inside(address, XINT_BASE, XINT_BASE + 10)) {
        return xintControl[(address - XINT_BASE) / 2];
    }
    if (inside(address, CPUPERCFG_BASE + SYSCTL_O_PCLKCR0, CPUPERCFG_BASE + SYSCTL_O_PCLKCR32 + 4)) {
        return clockGates[address].first;
    }
    if (address == IPCCOUNTER_BASE + IPC_O_COUNTERL) {
        // 15.4: this read stores the upper half
        counterHigh = (now + counterOffset) >> 32;
        return now + counterOffset;
    }
    if (address == IPCCOUNTER_BASE + IPC_O_COUNTERH) {
        return counterHigh;
    }
    const auto constant = constants.find(address);
    if (constant != constants.end()) {
        return constant->second;
    }

    char text[80];
    snprintf(text, sizeof(text), "read of the unknown address 0x%08x", address);
    fail(text);
}

void Model::writeRegister(uint32_t address, uint32_t value, unsigned size)
{
    if (inside(address, SPIA_BASE, SPIA_BASE + 5 * SPI_SPACING)) {
        const uint32_t offset = address - SPIA_BASE;
        checkClock(address, 8, offset / SPI_SPACING);
        spi[offset / SPI_SPACING].write(offset % SPI_SPACING, value);
    } else if (inside(address, RTDMA2CH1_BASE, RTDMA2CH1_BASE + 10 * DMA_SPACING)) {
        checkClock(address, 0, 3);
        dma.write(address - RTDMA2CH1_BASE, value, size);
    } else if (inside(address, UARTA_BASE, UARTA_BASE + 6 * UART_SPACING)) {
        const uint32_t offset = address - UARTA_BASE;
        checkClock(address, 7, 16 + offset / UART_SPACING);
        uart[offset / UART_SPACING].write(offset % UART_SPACING, value);
    } else if (inside(address, PIPE_BASE, PIPE_BASE + 0x9000)) {
        pipe.write(address - PIPE_BASE, value, size);
    } else if (inside(address, XINT_BASE, XINT_BASE + 10)) {
        xintControl[(address - XINT_BASE) / 2] = value;
    } else if (inside(address, CPUPERCFG_BASE + SYSCTL_O_PCLKCR0, CPUPERCFG_BASE + SYSCTL_O_PCLKCR32 + 4)) {
        clockGates[address] = { value, now };
    } else if (address == WD_BASE + SYSCTL_O_WDCR) {
        // 2.15.10.5: a write less than 69 cycles after another one can be lost
        if (watchdogWrite && now < watchdogWrite + 69) {
            return;
        }
        watchdogWrite = now;
        const bool wrongCheck = (value & SYSCTL_WDCR_WDCHK_M) != (5U << SYSCTL_WDCR_WDCHK_S);
        if (wrongCheck && (watchdogEnabled || unknowns.disabledWatchdogResets)) {
            throw CpuReset();
        }
        watchdogEnabled = !(value & SYSCTL_WDCR_WDDIS);
    } else {
        char text[80];
        snprintf(text, sizeof(text), "write to the unknown address 0x%08x", address);
        fail(text);
    }
}

} // namespace f29

uint32_t modelRead(uint32_t address, unsigned size)
{
    return f29::model->read(address, size);
}

void modelWrite(uint32_t address, uint32_t value, unsigned size)
{
    f29::model->write(address, value, size);
}

void modelCycles(unsigned cycles)
{
    f29::model->cpu(cycles);
}

extern "C" {

uint32_t __get_BASEPRI(void)
{
    return !f29::model->interruptsEnabled;
}

void __disable_irq(void)
{
    f29::model->interruptsEnabled = false;
}

void __enable_irq(void)
{
    f29::model->interruptsEnabled = true;
    f29::model->cpu(1);
}

void __set_BASEPRI(uint32_t basePri)
{
    if (basePri) {
        __disable_irq();
    } else {
        __enable_irq();
    }
}

void __set_BASEPRI_MAX(uint32_t basePri)
{
    if (basePri) {
        __disable_irq();
    }
}

void f29MemoryBarrierAt(const volatile uint32_t *lastWritten)
{
    (void)lastWritten;
    f29::model->cpu(4);
}

// The compiler option -fsanitize=thread puts a call of these functions before each access
// to memory that is not a local variable. The library that belongs to the option is not
// linked: here the calls let the time pass, so that an interrupt can come at that point.
#define MEMORY_ACCESS(name)                             \
    void __tsan_ ## name(void *address);                \
    void __tsan_ ## name(void *address)                 \
    {                                                   \
        (void)address;                                  \
        f29::model->cpu(1);                             \
    }                                                   \
    struct dummy_s

MEMORY_ACCESS(read1);
MEMORY_ACCESS(read2);
MEMORY_ACCESS(read4);
MEMORY_ACCESS(read8);
MEMORY_ACCESS(read16);
MEMORY_ACCESS(write1);
MEMORY_ACCESS(write2);
MEMORY_ACCESS(write4);
MEMORY_ACCESS(write8);
MEMORY_ACCESS(write16);

void __tsan_init(void);
void __tsan_init(void) {}
void __tsan_func_entry(void *caller);
void __tsan_func_entry(void *) {}
void __tsan_func_exit(void);
void __tsan_func_exit(void) {}
void __tsan_read_range(void *address, unsigned long size);
void __tsan_read_range(void *, unsigned long size) { f29::model->cpu(1 + size / 4); }
void __tsan_write_range(void *address, unsigned long size);
void __tsan_write_range(void *, unsigned long size) { f29::model->cpu(1 + size / 4); }

}
