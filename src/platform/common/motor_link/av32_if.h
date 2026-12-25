/*
 * MIT License
 *
 * Copyright (c) 2026 Axiovel
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */
/* av32_if.h : shared memory layout between AV32 and a flight controller.
 * Plain data only. Little-endian, no implicit padding.
 * SPDX-License-Identifier: MIT
 *
 * Writer: fill the slot that is not `current`, memory barrier, set `current`.
 * Reader: copy slot[current & 1], check crc, retry once on failure.
 * crc: CRC-32, reflected polynomial 0xEDB88320, start and final XOR
 *      0xFFFFFFFF, over every byte of the message before `crc`.
 * Identity: written before the first message. Its layout never changes.
 *      If `version` differs from your own, read nothing else.
 */
#ifndef AV32_IF_H
#define AV32_IF_H
#include <stddef.h>
#include <stdint.h>

#define AV32_IF_MAGIC   0x32335641u  /* "AV32" in memory */
#define AV32_IF_VERSION 2u
#define AV32_IF_MOTORS  4u

/* av32_if_ident_t.state */
#define AV32_IF_STARTING 1u
#define AV32_IF_RUNNING  2u
#define AV32_IF_UPDATING 3u

/* av32_if_cmd_t.flags */
#define AV32_IF_OUTPUT   0x0001u
#define AV32_IF_ARMED    0x0002u
#define AV32_IF_TEST     0x0004u
#define AV32_IF_3D       0x0008u
#define AV32_IF_STAND    0x0010u  /* test stand; read only when arming */
#define AV32_IF_REVERSE  0x0100u  /* motor 0 turns backwards, motor m: << m.
                                   * Taken over for each motor while its value is 0. */

#define AV32_IF_NO_TEMP  (-32768) /* imu_temp_0c1: no reading */

/* av32_if_cmd_t.request: done once for each new request_id */
#define AV32_IF_REQ_NONE       0u
#define AV32_IF_REQ_RESTART_FC 1u
#define AV32_IF_REQ_SAVE       2u
#define AV32_IF_REQ_UPDATE     3u

/* av32_if_status_t.state */
#define AV32_IF_ST_WAITING    0u  /* no valid identity from the other side */
#define AV32_IF_ST_VERSION    1u  /* versions differ, motors stay off */
#define AV32_IF_ST_NO_APP     2u  /* boot stage only, no motor firmware */
#define AV32_IF_ST_DISARMED   3u
#define AV32_IF_ST_READY      4u  /* handshake done, armed flag will work */
#define AV32_IF_ST_ARMED      5u
#define AV32_IF_ST_TEST       6u
#define AV32_IF_ST_FAILSAFE   7u
#define AV32_IF_ST_RESTARTING 8u
#define AV32_IF_ST_UPDATING   9u
#define AV32_IF_ST_FAULT      10u /* the bits in `faults` say why. Without a bit: AV32 hung,
                                   * switch the power off and on */

/* av32_if_status_t.faults */
#define AV32_IF_FAULT_LINK     0x0001u /* no good command for 2 ms or more */
#define AV32_IF_FAULT_BAD_CMD  0x0002u /* refused a damaged command since the start */
#define AV32_IF_FAULT_RELEASE  0x0004u /* same version, other release */
#define AV32_IF_FAULT_SELFTEST 0x0008u /* start-up test failed: no arming */
#define AV32_IF_FAULT_DRIVERS  0x0010u /* driver fault input outside every band */
#define AV32_IF_FAULT_OVERRUN  0x0020u /* a prepared step was late */
#define AV32_IF_FAULT_MOTOR    0x0040u /* at least one motor is off until the next arming */

/* av32_if_status_t.warnings */
#define AV32_IF_WARN_GYRO_HOT  0x0001u /* above 85 degC; power is not reduced */
#define AV32_IF_WARN_GYRO_LOST 0x0002u /* no new gyro temperature for 1 s */
#define AV32_IF_WARN_SENSOR    0x0004u /* a board temperature sensor failed */
#define AV32_IF_WARN_HEAT      0x0008u /* the ceiling will fall soon */
#define AV32_IF_WARN_LAND      0x0010u /* last resort active */

/* av32_if_motor_t.state */
#define AV32_IF_MOTOR_OFF   0u
#define AV32_IF_MOTOR_WAIT  1u  /* after a trip or a driver fault, before the next try */
#define AV32_IF_MOTOR_LOOK  2u  /* bridge off: does the rotor turn? */
#define AV32_IF_MOTOR_START 3u
#define AV32_IF_MOTOR_RUN   4u

/* av32_if_motor_t.faults */
#define AV32_IF_MOTOR_TRIP   0x0001u /* overcurrent trip */
#define AV32_IF_MOTOR_DRIVER 0x0002u /* gate driver fault */
#define AV32_IF_MOTOR_SHORT  0x0004u /* off: a short */
#define AV32_IF_MOTOR_STUCK  0x0008u /* off: does not start */

typedef struct {
    uint32_t magic;
    uint32_t version;      /* AV32_IF_VERSION */
    uint32_t release;      /* tested pair; 0 = development build */
    uint32_t build;        /* first 32 bits of the commit id */
    uint32_t epoch;        /* new value at every start */
    uint32_t state;
    uint32_t failed_start; /* motor side: start step that failed x 100 + row; 0: none */
    uint32_t reserved;
} av32_if_ident_t;

typedef struct {
    uint32_t epoch;
    uint32_t seq;
    uint32_t time;         /* 200 MHz ticks */
    uint16_t flags;        /* AV32_IF_OUTPUT ... AV32_IF_REVERSE */
    uint16_t test_count;   /* changes on every motor-test refresh */
    uint16_t request;
    uint16_t request_id;
    uint32_t argument;
    uint32_t arm_token;    /* echo of arm_challenge */
    uint16_t value[AV32_IF_MOTORS];  /* DShot value x 16; below 48 x 16: off */
    int16_t  imu_temp_0c1; /* gyro, 0.1 degC, or AV32_IF_NO_TEMP */
    uint16_t imu_count;    /* changes with every new gyro reading */
    uint32_t crc;
} av32_if_cmd_t;

typedef struct {
    uint32_t step_ticks;   /* one 60 degree step; 0 = not turning */
    uint16_t erpm_100;
    int16_t  current_10ma;
    int16_t  temp_0c1;
    uint16_t duty;
    uint16_t state;        /* AV32_IF_MOTOR_ */
    uint16_t faults;       /* AV32_IF_MOTOR_ bits */
    uint16_t desyncs;
    uint16_t trips;
} av32_if_motor_t;

typedef struct {
    uint32_t epoch;
    uint32_t seq;
    uint32_t time;
    uint16_t state;           /* AV32_IF_ST_ */
    uint16_t faults;          /* AV32_IF_FAULT_ bits */
    uint32_t arm_challenge;
    uint32_t cmd_seq_seen;
    uint16_t bus_10mv;
    int16_t  bus_100ma;
    uint16_t throttle_limit;  /* collective ceiling, same scale as value */
    uint16_t limit_cause;     /* 0 none, 1 I2t, 2 board, 3 battery, 4 gyro */
    uint16_t request_done;    /* last request_id finished */
    uint16_t restarts;
    uint16_t heat_used;       /* 0..1000; the ceiling falls at 1000 */
    uint16_t warnings;        /* AV32_IF_WARN_ bits, for the pilot */
    av32_if_motor_t motor[AV32_IF_MOTORS];
    uint32_t crc;
} av32_if_status_t;

typedef struct {
    av32_if_ident_t ident;
    volatile uint32_t current;
    uint32_t reserved;
    av32_if_cmd_t slot[2];
} av32_if_cmd_box_t;

typedef struct {
    av32_if_ident_t ident;
    volatile uint32_t current;
    uint32_t reserved;
    av32_if_status_t slot[2];
} av32_if_status_box_t;

_Static_assert(sizeof(av32_if_ident_t) == 32, "identity layout");
_Static_assert(offsetof(av32_if_ident_t, failed_start) == 24, "identity step");
_Static_assert(sizeof(av32_if_cmd_t) == 44, "command layout");
_Static_assert(sizeof(av32_if_status_t) == 124, "status layout");
_Static_assert(sizeof(av32_if_cmd_box_t) == 128, "command box");
_Static_assert(sizeof(av32_if_status_box_t) == 288, "status box");
_Static_assert(offsetof(av32_if_cmd_t, crc) == 40, "command crc");
_Static_assert(offsetof(av32_if_status_t, crc) == 120, "status crc");

#endif
