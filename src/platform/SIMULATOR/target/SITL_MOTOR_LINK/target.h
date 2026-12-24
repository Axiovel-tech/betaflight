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

// SITL whose motor driver is the one of the real hardware with a separate motor control
// program. The message boxes are in a file, see platform/common/motor_link.

#pragma once

#define ENABLE_SITL_MOTOR_LINK      1
#define ENABLE_MOTOR_POWER_STATUS   1
#define USE_MOTOR_LINK

#include "../SITL/target.h"

// common_pre.h leaves these out of SITL
#define USE_DSHOT
#define USE_DSHOT_TELEMETRY
#define USE_DSHOT_TELEMETRY_STATS
#define USE_RPM_FILTER
#define USE_RPM_LIMIT
#define USE_DYN_IDLE
#define DEFAULT_DSHOT_TELEMETRY     DSHOT_TELEMETRY_ON

// The pilot sees the warnings of the motor control program in the OSD
#define USE_OSD
#define USE_OSD_HD
#define USE_CMS
#define USE_MSP_DISPLAYPORT
#define USE_OSD_OVER_MSP_DISPLAYPORT
#define USE_CANVAS

// drivers/dshot.c has a critical section against an interrupt. SITL has no interrupts,
// and in lockstep all the work is on one thread.
#define PLATFORM_CUSTOM_BASEPRI_NB
static inline uint32_t __get_BASEPRI(void) { return 0; }
static inline void __set_BASEPRI(uint32_t basePri) { UNUSED(basePri); }
static inline void __set_BASEPRI_MAX(uint32_t basePri) { UNUSED(basePri); }
static inline void __set_BASEPRI_nb(uint32_t basePri) { UNUSED(basePri); }
static inline void __set_BASEPRI_MAX_nb(uint32_t basePri) { UNUSED(basePri); }
