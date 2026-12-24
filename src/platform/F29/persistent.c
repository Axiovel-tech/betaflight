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
 * Data that a reset of CPU3 keeps. It is in RAM that the start-up code does not
 * clear, so it is lost when the power goes off.
 */

#include <string.h>

#include "platform.h"

#include "drivers/persistent.h"
#include "drivers/system.h"

#define PERSISTENT_OBJECT_MAGIC_VALUE (('B' << 24) | ('e' << 16) | ('f' << 8) | ('1' << 0))

static __attribute__((section(".noinit"))) uint32_t persistentObjects[PERSISTENT_OBJECT_COUNT];
static bool survivedReset;

void persistentObjectInit(void)
{
    survivedReset = persistentObjects[PERSISTENT_OBJECT_MAGIC] == PERSISTENT_OBJECT_MAGIC_VALUE;
    if (!survivedReset) {
        memset(persistentObjects, 0, sizeof(persistentObjects));
        persistentObjects[PERSISTENT_OBJECT_MAGIC] = PERSISTENT_OBJECT_MAGIC_VALUE;
    }
}

uint32_t persistentObjectRead(persistentObjectId_e id)
{
    return id < PERSISTENT_OBJECT_COUNT ? persistentObjects[id] : 0;
}

void persistentObjectWrite(persistentObjectId_e id, uint32_t value)
{
    if (id < PERSISTENT_OBJECT_COUNT) {
        persistentObjects[id] = value;
    }
}

// A reset that CPU1 orders leaves no mark in the reset cause register, but the
// RAM keeps its content.
bool isMPUSoftReset(void)
{
    return survivedReset;
}
