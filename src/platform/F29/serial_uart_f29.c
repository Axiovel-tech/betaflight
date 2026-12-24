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

#include "platform.h"

#ifdef USE_UART

#include "build/atomic.h"

#include "common/utils.h"

#include "drivers/io.h"
#include "drivers/nvic.h"
#include "drivers/serial.h"
#include "drivers/serial_impl.h"
#include "drivers/serial_uart.h"
#include "drivers/serial_uart_impl.h"

#include "interrupt.h"
#include "sysctl.h"
#include "uart.h"

#define UART_RX_INTERRUPTS  (UART_INT_RX | UART_INT_RT)

#define UART_HARDWARE(n, letter)                    \
    {                                               \
        .identifier = SERIAL_PORT_UART ## n,       \
        .reg = (usartResource_t *)UART ## n,        \
        .irqn = INT_UART ## letter,                 \
        .rxPriority = NVIC_PRIO_SERIALUART ## n,    \
        .txBuffer = uart ## n ## TxBuffer,          \
        .rxBuffer = uart ## n ## RxBuffer,          \
        .txBufferSize = sizeof(uart ## n ## TxBuffer), \
        .rxBufferSize = sizeof(uart ## n ## RxBuffer), \
    }

// CPU1 connects the pins, so there is no pin table
const uartHardware_t uartHardware[UARTDEV_COUNT] = {
    UART_HARDWARE(1, A),
    UART_HARDWARE(2, B),
    UART_HARDWARE(3, C),
    UART_HARDWARE(4, D),
    UART_HARDWARE(5, E),
    UART_HARDWARE(6, F),
};

#define DEFINE_UART_IRQ(n)                              \
    F29_INTERRUPT static void uart ## n ## Irq(void)    \
    {                                                   \
        uartIrqHandler(&uartDevice[UARTDEV_ ## n].port); \
    }                                                   \
    struct dummy_s

DEFINE_UART_IRQ(1);
DEFINE_UART_IRQ(2);
DEFINE_UART_IRQ(3);
DEFINE_UART_IRQ(4);
DEFINE_UART_IRQ(5);
DEFINE_UART_IRQ(6);

static f29InterruptHandler_t *const uartIrq[UARTDEV_COUNT] = {
    uart1Irq, uart2Irq, uart3Irq, uart4Irq, uart5Irq, uart6Irq,
};

void uartPinConfigure(const serialPinConfig_t *pSerialPinConfig)
{
    for (const uartHardware_t *hardware = uartHardware; hardware < ARRAYEND(uartHardware); hardware++) {
        uartDevice_t *uartdev = uartDeviceFromIdentifier(hardware->identifier);
        const int resourceIndex = serialResourceIndex(hardware->identifier);
        if (!uartdev || resourceIndex < 0) {
            continue;
        }

        uartdev->rx.pin = pSerialPinConfig->ioTagRx[resourceIndex];
        uartdev->tx.pin = pSerialPinConfig->ioTagTx[resourceIndex];
        if (uartdev->rx.pin || uartdev->tx.pin) {
            uartdev->hardware = hardware;
        }
    }
}

// The UART cannot invert its signals. The pin can, but CPU1 owns that setting, so
// a port with an inverted protocol needs the setting in the CPU1 program.
void uartConfigureExternalPinInversion(uartPort_t *uartPort)
{
    UNUSED(uartPort);
}

void uartConfigureDma(uartDevice_t *uartdev)
{
    UNUSED(uartdev);
}

void uartTryStartTxDMA(uartPort_t *s)
{
    UNUSED(s);
}

// Fill the FIFO. If data is left, the FIFO is full, so its level must fall
// through the interrupt level later.
FAST_CODE static void uartFillTxFifo(uartPort_t *s)
{
    const uint32_t base = F29_BASE(s->USARTx);

    while (s->port.txBufferTail != s->port.txBufferHead && UART_isSpaceAvailable(base)) {
        UART_writeCharNonBlocking(base, s->port.txBuffer[s->port.txBufferTail]);
        s->port.txBufferTail = (s->port.txBufferTail + 1) % s->port.txBufferSize;
    }

    if (s->port.txBufferTail == s->port.txBufferHead) {
        UART_disableInterrupt(base, UART_INT_TX);
    } else {
        UART_enableInterrupt(base, UART_INT_TX);
    }
}

FAST_CODE void uartEnableTxInterrupt(uartPort_t *uartPort)
{
    ATOMIC_BLOCK(NVIC_PRIO_SERIALUART1) {
        uartFillTxFifo(uartPort);
    }
}

FAST_CODE void uartIrqHandler(uartPort_t *s)
{
    const uint32_t base = F29_BASE(s->USARTx);
    uint32_t status = UART_getInterruptStatus(base, UART_MASKED_INT);

    do {
        UART_clearInterruptStatus(base, status);

        if (status & UART_RX_INTERRUPTS) {
            while (UART_isDataAvailable(base)) {
                const uint8_t ch = UART_readCharNonBlocking(base);
                if (s->port.rxCallback) {
                    s->port.rxCallback(ch, s->port.rxCallbackData);
                } else {
                    s->port.rxBuffer[s->port.rxBufferHead] = ch;
                    s->port.rxBufferHead = (s->port.rxBufferHead + 1) % s->port.rxBufferSize;
                }
            }
        }

        if (status & UART_INT_TX) {
            uartFillTxFifo(s);
        }

        // PIPE only sees the next interrupt after this (TRM SPRUJ79C, UART chapter). The
        // TRM does not say if an event from before the clear still gives an interrupt, so
        // look again.
        UART_clearGlobalInterruptFlag(base);
        status = UART_getInterruptStatus(base, UART_MASKED_INT);
    } while (status);
}

void uartReconfigure(uartPort_t *uartPort)
{
    const uint32_t base = F29_BASE(uartPort->USARTx);
    const portOptions_e options = uartPort->port.options;

    UART_disableInterrupt(base, UART_RX_INTERRUPTS | UART_INT_TX);
    UART_setConfig(base, SystemCoreClock, uartPort->port.baudRate,
        UART_CONFIG_WLEN_8
        | ((options & SERIAL_STOPBITS_2) ? UART_CONFIG_STOP_TWO : UART_CONFIG_STOP_ONE)
        | ((options & SERIAL_PARITY_EVEN) ? UART_CONFIG_PAR_EVEN : UART_CONFIG_PAR_NONE));
    UART_setFIFOLevel(base, UART_FIFO_TX1_8, UART_FIFO_RX1_8);
    UART_clearInterruptStatus(base, UART_RX_INTERRUPTS | UART_INT_TX);
    UART_clearGlobalInterruptFlag(base);

    if (uartPort->port.mode & MODE_RX) {
        UART_enableInterrupt(base, UART_RX_INTERRUPTS);
    }
    uartEnableTxInterrupt(uartPort);
}

uartPort_t *serialUART(uartDevice_t *uartdev, uint32_t baudRate, portMode_e mode, portOptions_e options)
{
    UNUSED(baudRate);

    const uartHardware_t *hardware = uartdev->hardware;

    // There is no single-wire mode, so do not drive a line that others drive too
    if (!hardware || (options & SERIAL_BIDIR)) {
        return NULL;
    }

    uartPort_t *s = &uartdev->port;
    s->port.vTable = uartVTable;
    s->port.rxBuffer = hardware->rxBuffer;
    s->port.txBuffer = hardware->txBuffer;
    s->port.rxBufferSize = hardware->rxBufferSize;
    s->port.txBufferSize = hardware->txBufferSize;
    s->USARTx = hardware->reg;

    const int ownerIndex = serialOwnerIndex(hardware->identifier);
    const resourceOwner_e ownerTxRx = serialOwnerTxRx(hardware->identifier);
    if (mode & MODE_TX) {
        IOInit(IOGetByTag(uartdev->tx.pin), ownerTxRx, ownerIndex);
    }
    if (mode & MODE_RX) {
        IOInit(IOGetByTag(uartdev->rx.pin), ownerTxRx + 1, ownerIndex);
    }

    static const uint16_t clock[UARTDEV_COUNT] = {
        SYSCTL_PERIPH_CLK_UARTA, SYSCTL_PERIPH_CLK_UARTB, SYSCTL_PERIPH_CLK_UARTC,
        SYSCTL_PERIPH_CLK_UARTD, SYSCTL_PERIPH_CLK_UARTE, SYSCTL_PERIPH_CLK_UARTF,
    };
    f29EnablePeripheralClock(clock[uartDeviceIdxFromIdentifier(hardware->identifier)]);
    UART_disableInterrupt(F29_BASE(hardware->reg), UART_RX_INTERRUPTS | UART_INT_TX);
    f29InterruptAttach(hardware->irqn, uartIrq[uartDeviceIdxFromIdentifier(hardware->identifier)], hardware->rxPriority);

    // uartOpen() calls uartReconfigure() next
    return s;
}

#endif // USE_UART
