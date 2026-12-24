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

#pragma once

// The make file adds this header to every source file. It holds what the TI C29
// compiler and its C library lack.

#ifndef __ASSEMBLER__

#include <stddef.h>
#include <string.h>
#include <strings.h>

#undef strnlen
size_t strnlen(const char *s, size_t max);
char *strtok_r(char *s, const char *delim, char **save);
char *strsep(char **s, const char *delim);
char *strcasestr(const char *haystack, const char *needle);

// c29clang 2.2.2.LTS stops with "Cannot select: AtomicFence" on each fence
// built-in. The signal fence only has to order the compiler. The thread fence
// also has to order the CPU, see f29MemoryBarrier().
void f29MemoryBarrier(void);


#define __atomic_signal_fence(order)    __asm__ volatile ("" ::: "memory")
#define __atomic_thread_fence(order)    f29MemoryBarrier()
#define __sync_synchronize()            f29MemoryBarrier()

#endif // !__ASSEMBLER__
