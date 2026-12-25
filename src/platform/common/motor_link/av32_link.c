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
 * Exchange of messages with a motor control program, see av32_if.h.
 */

#include <stddef.h>

#include "platform.h"

#include "build/version.h"

#include "av32_link.h"

#include "platform/motor_link.h"

// Number of the pair of programs that were tested together. 0 is a development build. The
// motor side does not arm if it has a release number and this one is different.
#ifndef MOTOR_LINK_RELEASE
#define MOTOR_LINK_RELEASE 0
#endif

// The messages have 16-bit fields but are copied as words. Without this attribute the
// compiler may move a field access across the copy.
typedef uint32_t __attribute__((may_alias)) messageWord_t;

static av32_if_cmd_box_t *commandBox;
static const av32_if_status_box_t *statusBox;
static uint32_t epoch;
static uint32_t sequence;
static uint16_t pendingRequest;
static uint16_t requestId;
static bool statusExpired;
static uint32_t expiredSequence;
static uint32_t crcTable[256];

static void crcInit(void)
{
    for (uint32_t i = 0; i < 256; i++) {
        uint32_t crc = i;
        for (int bit = 0; bit < 8; bit++) {
            crc = (crc >> 1) ^ ((crc & 1) ? 0xEDB88320 : 0);
        }
        crcTable[i] = crc;
    }
}

FAST_CODE static uint32_t crcUpdate(uint32_t crc, uint32_t word)
{
    for (int byte = 0; byte < 4; byte++) {
        crc = (crc >> 8) ^ crcTable[(crc ^ word) & 0xff];
        word >>= 8;
    }
    return crc;
}

// Both message types are whole numbers of 32-bit words and end with the checksum.
// Copy and checksum are one loop, so the checksum covers exactly what was copied.
FAST_CODE static uint32_t copyWithCrc(volatile messageWord_t *to, const volatile messageWord_t *from, size_t size)
{
    uint32_t crc = 0xFFFFFFFF;
    for (size_t i = 0; i < size / sizeof(uint32_t); i++) {
        const uint32_t word = from[i];
        to[i] = word;
        crc = crcUpdate(crc, word);
    }
    return ~crc;
}

// The first 8 hexadecimal digits of the commit. 0 if the revision is not known.
static uint32_t getBuild(void)
{
    uint32_t build = 0;
    for (unsigned i = 0; i < 8; i++) {
        const char c = shortGitRevision[i];
        if (c >= '0' && c <= '9') {
            build = build << 4 | (c - '0');
        } else if (c >= 'a' && c <= 'f') {
            build = build << 4 | (c - 'a' + 10);
        } else {
            return 0;
        }
    }
    return build;
}

void av32LinkInit(av32_if_cmd_box_t *command, const av32_if_status_box_t *status, uint32_t now)
{
    crcInit();

    volatile av32_if_ident_t *ident = &command->ident;
    const uint32_t previousEpoch = ident->magic == AV32_IF_MAGIC ? ident->epoch : now;

    // No reader may trust the box while it changes
    ident->magic = 0;
    motorLinkBarrierAt(&ident->magic);

    epoch = previousEpoch + 1;
    sequence = 0;
    requestId = 0;
    pendingRequest = AV32_IF_REQ_NONE;
    statusExpired = false;
    commandBox = command;
    statusBox = status;

    av32_if_cmd_t stop = { .imu_temp_0c1 = AV32_IF_NO_TEMP };
    av32LinkSend(&stop, now);

    ident->version = AV32_IF_VERSION;
    ident->release = MOTOR_LINK_RELEASE;
    ident->build = getBuild();
    ident->epoch = epoch;
    ident->state = AV32_IF_RUNNING;
    ident->reserved[0] = 0;
    ident->reserved[1] = 0;
    motorLinkBarrierAt(&ident->reserved[1]);
    ident->magic = AV32_IF_MAGIC;
    motorLinkBarrierAt(&ident->magic);
}

bool av32LinkIsInitialised(void)
{
    return commandBox != NULL;
}

FAST_CODE void av32LinkSend(av32_if_cmd_t *command, uint32_t now)
{
    command->epoch = epoch;
    command->seq = ++sequence;
    command->time = now;
    command->request = pendingRequest;
    command->request_id = requestId;

    const uint32_t next = (commandBox->current & 1) ^ 1;
    volatile av32_if_cmd_t *slot = &commandBox->slot[next];
    slot->crc = copyWithCrc((volatile messageWord_t *)slot, (const messageWord_t *)command, offsetof(av32_if_cmd_t, crc));

    // The message must be in memory before the index points to it
    motorLinkBarrierAt(&slot->crc);
    commandBox->current = next;
    motorLinkBarrierAt(&commandBox->current);
}

// The time wraps after 21 s at 200 MHz, so an old message would look new again. A
// message that was too old once therefore stays too old. A status that is a little
// newer than `now` is normal, because the caller reads the time first.
FAST_CODE static bool isFresh(const av32_if_status_t *status, uint32_t now, uint32_t maxAge)
{
    if (statusExpired && status->seq == expiredSequence) {
        return false;
    }
    statusExpired = now - status->time + maxAge > 2 * maxAge;
    expiredSequence = status->seq;

    return !statusExpired;
}

FAST_CODE bool av32LinkReceive(av32_if_status_t *status, uint32_t now, uint32_t maxAge)
{
    const volatile av32_if_ident_t *ident = &statusBox->ident;

    if (ident->magic != AV32_IF_MAGIC || ident->version != AV32_IF_VERSION) {
        return false;
    }

    // The writer can change the slot during the copy, so try once more
    for (int attempt = 0; attempt < 2; attempt++) {
        const volatile av32_if_status_t *slot = &statusBox->slot[statusBox->current & 1];
        av32_if_status_t copy;
        copy.crc = copyWithCrc((messageWord_t *)&copy, (const volatile messageWord_t *)slot, offsetof(av32_if_status_t, crc));
        if (copy.crc == slot->crc) {
            if (copy.epoch != ident->epoch || !isFresh(&copy, now, maxAge)) {
                return false;
            }
            *status = copy;
            return true;
        }
    }

    return false;
}

uint16_t av32LinkRequest(uint16_t request)
{
    pendingRequest = request;
    return ++requestId;
}

bool av32LinkGetIdent(av32_if_ident_t *ident)
{
    if (!statusBox || statusBox->ident.magic != AV32_IF_MAGIC) {
        return false;
    }
    *ident = statusBox->ident;
    return true;
}
