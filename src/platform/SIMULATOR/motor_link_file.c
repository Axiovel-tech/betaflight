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
 * The message boxes of the motor link in a file, so that SITL runs the motor driver of
 * the real hardware against a motor control program in another process.
 */

#include <errno.h>
#include <fcntl.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include "platform.h"

#include "platform/motor_link.h"

#define FILE_SIZE       4096
#define COMMAND_OFFSET  0
#define STATUS_OFFSET   1024

STATIC_ASSERT(COMMAND_OFFSET + sizeof(av32_if_cmd_box_t) <= STATUS_OFFSET, command_box_overlaps_status_box);
STATIC_ASSERT(STATUS_OFFSET + sizeof(av32_if_status_box_t) <= FILE_SIZE, status_box_does_not_fit);

static av32_if_cmd_box_t *commandBox;
static const av32_if_status_box_t *statusBox;

bool motorLinkMapFile(const char *fileName)
{
    const int fd = open(fileName, O_RDWR);
    if (fd < 0) {
        fprintf(stderr, "[SITL] Motor link file %s: %s\n", fileName, strerror(errno));
        return false;
    }

    // An access after the end of the file would stop the process
    struct stat info;
    if (fstat(fd, &info) != 0 || info.st_size < FILE_SIZE) {
        fprintf(stderr, "[SITL] Motor link file %s has less than %d bytes\n", fileName, FILE_SIZE);
        close(fd);
        return false;
    }

    uint8_t *memory = mmap(NULL, FILE_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (memory == MAP_FAILED) {
        fprintf(stderr, "[SITL] Motor link file %s: %s\n", fileName, strerror(errno));
        return false;
    }

    commandBox = (av32_if_cmd_box_t *)(memory + COMMAND_OFFSET);
    statusBox = (const av32_if_status_box_t *)(memory + STATUS_OFFSET);
    return true;
}

av32_if_cmd_box_t *motorLinkCommandBox(void)
{
    return commandBox;
}

const av32_if_status_box_t *motorLinkStatusBox(void)
{
    return statusBox;
}
