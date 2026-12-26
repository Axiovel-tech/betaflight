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
 * Included before each source file that runs against the model of the F29H85x. It turns
 * the register macros of driverlib into calls of the model. The files must be compiled
 * as C++ for that.
 */

#pragma once

#include <ctype.h>
#include <errno.h>
#include <float.h>
#include <limits.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <type_traits>

#include "inc/hw_types.h"

uint32_t modelRead(uint32_t address, unsigned size);
void modelWrite(uint32_t address, uint32_t value, unsigned size);
void modelCycles(unsigned cycles);

template <typename T> class ModelRegister {
public:
    explicit ModelRegister(uintptr_t address) : address(address) {}

    operator T() const { return modelRead(address, sizeof(T)); }
    template <typename E, typename = typename std::enable_if<std::is_enum<E>::value>::type>
    explicit operator E() const { return static_cast<E>(T(*this)); }

    T operator=(T value) const { modelWrite(address, value, sizeof(T)); return value; }
    T operator=(const ModelRegister &other) const { return *this = T(other); }
    T operator|=(T value) const { return *this = T(T(*this) | value); }
    T operator&=(T value) const { return *this = T(T(*this) & value); }

private:
    uint32_t address;
};

#undef HWREG
#undef HWREGH
#undef HWREGB
#define HWREG(x)    (ModelRegister<uint32_t>((uintptr_t)(x)))
#define HWREGH(x)   (ModelRegister<uint16_t>((uintptr_t)(x)))
#define HWREGB(x)   (ModelRegister<uint8_t>((uintptr_t)(x)))

#define NOP         modelCycles(1)
#define ESTOP0      abort()

// Attributes and keywords that the compiler of the PC does not have
#define interrupt(x)            unused
#define c29_protected_call      unused
#define _Static_assert          static_assert
