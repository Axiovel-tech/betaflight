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

// The parts of the firmware that the drivers need and that do not use registers

#include <map>

#include "model.h"

extern "C" {
#include "platform.h"

#include "common/color.h"

#include "drivers/io.h"
#include "drivers/light_led.h"
#include "drivers/light_ws2811strip.h"
#include "drivers/sound_beeper.h"
#include "drivers/system.h"

#include "av32_link.h"
}

#include "firmware.h"

static std::map<ioTag_t, unsigned> chipSelects;

void connectSlave(unsigned bus, ioTag_t pin, f29::SpiSlave *slave)
{
    f29::model->spi[bus].slaves[pin] = slave;
    chipSelects[pin] = bus;
}

extern "C" {

// An IO_t is the tag of the pin here
IO_t IOGetByTag(ioTag_t tag)
{
    return (IO_t)(uintptr_t)tag;
}

void IOLo(IO_t io)
{
    modelCycles(2);
    const ioTag_t pin = (uintptr_t)io;
    f29::model->spi[chipSelects.at(pin)].setSelect(pin, true);
}

void IOHi(IO_t io)
{
    modelCycles(2);
    const ioTag_t pin = (uintptr_t)io;
    f29::model->spi[chipSelects.at(pin)].setSelect(pin, false);
}

void IOInit(IO_t, resourceOwner_e, uint8_t) {}
bool IOIsFreeOrPreinit(IO_t) { return true; }
void ledSet(int, bool) {}
void ledToggle(int) {}
void systemBeep(bool) {}
void systemBeepToggle(void) {}

bool av32LinkIsInitialised(void) { return false; }
uint16_t av32LinkRequest(uint16_t) { return 0; }
void av32LinkSend(av32_if_cmd_t *, uint32_t) {}

void schedulerIgnoreTaskExecTime(void) {}

volatile bool ws2811LedDataTransferInProgress;

}
