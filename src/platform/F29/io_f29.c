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

#include "common/utils.h"

#include "drivers/io.h"
#include "drivers/io_impl.h"

#include "gpio.h"

// Each port of 32 pins has a block of data registers (TRM SPRUJ79C, GPIO chapter)
static inline volatile uint32_t *portRegisters(const ioRec_t *rec)
{
    return (volatile uint32_t *)rec->gpio;
}

void IOInitGlobal(void)
{
    for (unsigned i = 0; i < DEFIO_IO_USED_COUNT; i++) {
        ioRecs[i].gpio = (gpioResource_t *)((uint32_t *)GPIODATA_BASE + i / DEFIO_PORT_PINS * GPIO_DATA_REGS_STEP);
        ioRecs[i].pin = i % DEFIO_PORT_PINS;
    }
}

// The bank mask of the shared STM32 driver has no meaning here
uint32_t IO_EXTI_Line(IO_t io)
{
    UNUSED(io);
    return 0;
}

int IO_GPIOPortIdx(IO_t io)
{
    if (!io) {
        return -1;
    }
    return (IO_Rec(io) - ioRecs) / DEFIO_PORT_PINS;
}

int IO_GPIO_PortSource(IO_t io)
{
    return IO_GPIOPortIdx(io);
}

int IO_GPIOPinIdx(IO_t io)
{
    if (!io) {
        return -1;
    }
    return IO_Pin(io);
}

int IO_GPIO_PinSource(IO_t io)
{
    return IO_GPIOPinIdx(io);
}

FAST_CODE bool IORead(IO_t io)
{
    const ioRec_t *rec = io;
    return rec && (portRegisters(rec)[GPIO_GPxDAT_INDEX] & (1U << rec->pin));
}

FAST_CODE void IOHi(IO_t io)
{
    const ioRec_t *rec = io;
    if (rec) {
        portRegisters(rec)[GPIO_GPxSET_INDEX] = 1U << rec->pin;
    }
}

FAST_CODE void IOLo(IO_t io)
{
    const ioRec_t *rec = io;
    if (rec) {
        portRegisters(rec)[GPIO_GPxCLEAR_INDEX] = 1U << rec->pin;
    }
}

void IOWrite(IO_t io, bool hi)
{
    if (hi) {
        IOHi(io);
    } else {
        IOLo(io);
    }
}

void IOToggle(IO_t io)
{
    const ioRec_t *rec = io;
    if (rec) {
        portRegisters(rec)[GPIO_GPxTOGGLE_INDEX] = 1U << rec->pin;
    }
}

// CPU1 owns the multiplexer and the pad settings of each pin, and decides which pins
// CPU3 can write. It also sets the direction. The manual does not agree with itself if
// the direction then belongs to the CPU that writes the pin (TRM SPRUJ79C 14.12.2.11,
// summary and field table). So write it for outputs here too, which is right in both
// cases. Inputs keep the direction that CPU1 gave them.
void IOConfigGPIO(IO_t io, ioConfig_t cfg)
{
    const ioRec_t *rec = io;
    const unsigned mode = cfg & 3;      // see IO_CONFIG()
    if (rec && (mode == 1 || mode == 2)) {
        portRegisters(rec)[GPIO_GPxDIR_INDEX] |= 1U << rec->pin;
    }
}

IO_t IOGetByTag(ioTag_t tag)
{
    const int port = DEFIO_TAG_GPIOID(tag);
    if (port < 0 || port >= DEFIO_PORT_USED_COUNT) {
        return NULL;
    }
    return &ioRecs[port * DEFIO_PORT_PINS + DEFIO_TAG_PIN(tag)];
}
