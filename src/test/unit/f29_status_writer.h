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

// A model of the other CPU: it writes status messages in the way that av32_if.h needs

#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>

// The shared header is C
#define _Static_assert static_assert
#include "av32_if.h"
#undef _Static_assert

// CRC-32 (IEEE 802.3), bit by bit, to be independent of the table in the port
inline uint32_t referenceCrc(const void *data, size_t size)
{
    const uint8_t *bytes = static_cast<const uint8_t *>(data);
    uint32_t crc = 0xFFFFFFFF;
    for (size_t i = 0; i < size; i++) {
        crc ^= bytes[i];
        for (int bit = 0; bit < 8; bit++) {
            crc = (crc >> 1) ^ ((crc & 1) ? 0xEDB88320 : 0);
        }
    }
    return ~crc;
}

class StatusWriter {
public:
    explicit StatusWriter(av32_if_status_box_t *statusBox) : box(statusBox) {}

    void start(uint32_t newEpoch, uint32_t version = AV32_IF_VERSION)
    {
        volatile av32_if_ident_t *ident = &box->ident;
        ident->magic = 0;
        barrier();
        epoch = newEpoch;
        sequence = 0;
        ident->version = version;
        ident->epoch = newEpoch;
        ident->state = AV32_IF_RUNNING;
        barrier();
        ident->magic = AV32_IF_MAGIC;
        barrier();
    }

    av32_if_status_t make(uint32_t time)
    {
        av32_if_status_t status;
        memset(&status, 0, sizeof(status));
        status.epoch = epoch;
        status.seq = ++sequence;
        status.time = time;
        status.state = AV32_IF_ST_READY;
        // Values that follow from the sequence number show a mixture of two messages
        status.arm_challenge = sequence * 0x9E3779B9u;
        for (unsigned i = 0; i < AV32_IF_MOTORS; i++) {
            status.motor[i].step_ticks = sequence + i;
        }
        return status;
    }

    void send(av32_if_status_t status)
    {
        status.crc = referenceCrc(&status, offsetof(av32_if_status_t, crc));
        const uint32_t next = (box->current & 1) ^ 1;
        copyWords(&box->slot[next], &status, sizeof(status));
        barrier();
        box->current = next;
        barrier();
    }

    static bool isConsistent(const av32_if_status_t& status)
    {
        bool good = status.arm_challenge == status.seq * 0x9E3779B9u;
        for (unsigned i = 0; i < AV32_IF_MOTORS; i++) {
            good = good && status.motor[i].step_ticks == status.seq + i;
        }
        return good;
    }

    static void barrier() { std::atomic_thread_fence(std::memory_order_seq_cst); }

    static void copyWords(volatile void *to, const volatile void *from, size_t size)
    {
        for (size_t i = 0; i < size / sizeof(uint32_t); i++) {
            static_cast<volatile Word *>(to)[i] = static_cast<const volatile Word *>(from)[i];
        }
    }

private:
    // The messages have 16-bit fields, so a copy of words needs a type that may alias them
    typedef uint32_t __attribute__((may_alias)) Word;

    av32_if_status_box_t *box;
    uint32_t epoch = 0;
    uint32_t sequence = 0;
};
