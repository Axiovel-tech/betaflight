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

// The C29x has no fence instruction. The CPU issues its accesses in program
// order, but its writes pass one level of buffering before the RAM (TRM SPRUJ79C
// 2.11.4). Inside an ATOMIC.MEM section the arbiter of the RAM is locked to this
// CPU, and reads go to the memory and not to the buffer (2.11.4.5). Reading back
// the last written word in such a section therefore waits until the write is done.
//
// Limit: this holds for the RAM block that contains `lastWritten`.
FAST_CODE void f29MemoryBarrierAt(const volatile uint32_t *lastWritten)
{
    __asm__ volatile ("" ::: "memory");
    __builtin_c29_atomic_mem_enter();
    (void)*lastWritten;
    __builtin_c29_atomic_leave();
    __asm__ volatile ("" ::: "memory");
}

FAST_CODE void f29MemoryBarrier(void)
{
    static volatile uint32_t barrierWord;
    barrierWord = 0;
    f29MemoryBarrierAt(&barrierWord);
}

// c29clang turns the __atomic built-ins into calls to these functions, but its
// library does not have them. Aligned loads and stores of up to 32 bits are single
// accesses. All Betaflight code runs on one CPU, so a read-modify-write only has
// to keep interrupts out.
#define ATOMIC_LOAD_STORE(size, type)                                                       \
    FAST_CODE type __atomic_load_ ## size(const volatile void *ptr, int order)              \
    {                                                                                       \
        (void)order;                                                                        \
        const type value = *(const volatile type *)ptr;                                     \
        __asm__ volatile ("" ::: "memory");                                                 \
        return value;                                                                       \
    }                                                                                       \
    FAST_CODE void __atomic_store_ ## size(volatile void *ptr, type value, int order)       \
    {                                                                                       \
        (void)order;                                                                        \
        __asm__ volatile ("" ::: "memory");                                                 \
        *(volatile type *)ptr = value;                                                      \
        __asm__ volatile ("" ::: "memory");                                                 \
    }                                                                                       \
    struct dummy_s

#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wbuiltin-requires-header"
#pragma clang diagnostic ignored "-Wincompatible-library-redeclaration"
ATOMIC_LOAD_STORE(1, uint8_t);
ATOMIC_LOAD_STORE(2, uint16_t);
ATOMIC_LOAD_STORE(4, uint32_t);

FAST_CODE uint32_t __atomic_fetch_add_4(volatile void *ptr, uint32_t value, int order)
{
    (void)order;
    const uint32_t basePri = __get_BASEPRI();
    __disable_irq();
    const uint32_t previous = *(volatile uint32_t *)ptr;
    *(volatile uint32_t *)ptr = previous + value;
    __set_BASEPRI(basePri);
    return previous;
}
#pragma clang diagnostic pop
