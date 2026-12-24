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

#include "f29_status_writer.h"

extern "C" {
#include "f29/platform.h"

#include "build/debug.h"
#include "config/feature.h"
#include "drivers/accgyro/accgyro.h"
#include "drivers/dshot.h"
#include "drivers/dshot_command.h"
#include "drivers/motor.h"
#include "drivers/motor_impl.h"
#include "drivers/system.h"
#include "drivers/time.h"
#include "fc/runtime_config.h"
#include "pg/motor.h"
#include "sensors/gyro.h"

uint32_t testCommandBox[sizeof(av32_if_cmd_box_t) / sizeof(uint32_t)];
uint32_t testStatusBox[sizeof(av32_if_status_box_t) / sizeof(uint32_t)];
uint32_t SystemCoreClock = 200000000;

motorConfig_t motorConfig_System;
uint8_t armingFlags;
int16_t debug[DEBUG16_VALUE_COUNT];
uint8_t debugMode;
uint8_t dshotMotorCount;
dshotTelemetryState_t dshotTelemetryState;

static gyroDev_t gyroDev;
static uint32_t nowUs;
static int16_t gyroCelsius;
static bool telemetryCleaned;

void f29MemoryBarrierAt(const volatile uint32_t *) { StatusWriter::barrier(); }
uint32_t getCycleCounter(void) { return nowUs * 200; }
uint32_t clockMicrosToCycles(uint32_t micros) { return micros * 200; }
int32_t clockCyclesToMicros(int32_t cycles) { return cycles / 200; }
timeUs_t micros(void) { return nowUs; }
bool featureIsEnabled(const uint32_t) { return false; }
gyroDev_t *gyroActiveDev(void) { return &gyroDev; }
void gyroReadTemperature(void) {}
int16_t gyroGetTemperature(void) { return gyroCelsius; }
bool dshotCommandIsProcessing(void) { return false; }
bool dshotCommandQueueEmpty(void) { return true; }
bool dshotCommandOutputIsEnabled(unsigned) { return true; }
uint8_t dshotCommandGetCurrent(unsigned) { return 0; }
void dshotCleanTelemetryData(void) { telemetryCleaned = true; }
float dshotConvertFromExternal(uint16_t value) { return value; }
uint16_t dshotConvertToExternal(float value) { return value; }
void motorPostInitNull(void) {}
}

#include "gtest/gtest.h"

namespace {

av32_if_cmd_box_t *const commandBox = reinterpret_cast<av32_if_cmd_box_t *>(testCommandBox);
av32_if_status_box_t *const statusBox = reinterpret_cast<av32_if_status_box_t *>(testStatusBox);

class F29Motor : public ::testing::Test {
protected:
    StatusWriter writer{statusBox};
    motorDevice_t device = {};
    motorDevConfig_t config = {};

    void SetUp() override
    {
        memset(testCommandBox, 0, sizeof(testCommandBox));
        memset(testStatusBox, 0, sizeof(testStatusBox));
        armingFlags = 0;
        debugMode = DEBUG_NONE;
        gyroDev = {};
        gyroCelsius = 0;
        nowUs += 10000000;
        device.count = 4;
        motorConfig_System.dev.useDshotTelemetry = false;
        ASSERT_TRUE(dshotPwmDevInit(&device, &config));
        device.vTable->enable();
        writer.start(3);
    }

    av32_if_status_t makeStatus() { return writer.make(getCycleCounter()); }

    // One pass of motorWriteAll()
    av32_if_cmd_t runLoop(float value)
    {
        telemetryCleaned = false;
        device.vTable->decodeTelemetry();
        for (unsigned i = 0; i < 4; i++) {
            device.vTable->write(i, value);
        }
        device.vTable->updateComplete();
        nowUs += 125;

        av32_if_cmd_t command;
        StatusWriter::copyWords(&command, &commandBox->slot[commandBox->current & 1], sizeof(command));
        EXPECT_EQ(referenceCrc(&command, offsetof(av32_if_cmd_t, crc)), command.crc);
        return command;
    }

    void expectMotorsOff()
    {
        const av32_if_cmd_t command = runLoop(1000);
        for (unsigned i = 0; i < 4; i++) {
            EXPECT_EQ(0, command.value[i]);
        }
        EXPECT_FALSE(command.flags & AV32_IF_TEST);
        // Without telemetry Betaflight does not arm
        EXPECT_TRUE(telemetryCleaned);
        motorPowerStatus_t power;
        EXPECT_FALSE(device.vTable->getPowerStatus(&power));
    }
};

TEST_F(F29Motor, MatchingSideThatIsReadyGetsTheValues)
{
    writer.send(makeStatus());
    const av32_if_cmd_t command = runLoop(1000);
    EXPECT_EQ(16000, command.value[3]);
    EXPECT_TRUE(command.flags & AV32_IF_TEST);
    EXPECT_FALSE(telemetryCleaned);
}

TEST_F(F29Motor, TelemetryIsOnWhateverTheSettingSays)
{
    // initDshotTelemetry() reads the setting: without it the rpm stays 0
    EXPECT_TRUE(useDshotTelemetry);
    EXPECT_TRUE(motorConfig_System.dev.useDshotTelemetry);
}

TEST_F(F29Motor, AbsentSideKeepsTheMotorsOff)
{
    memset(testStatusBox, 0, sizeof(testStatusBox));
    expectMotorsOff();
}

TEST_F(F29Motor, OtherVersionKeepsTheMotorsOff)
{
    writer.start(3, AV32_IF_VERSION + 1);
    writer.send(makeStatus());
    expectMotorsOff();
}

TEST_F(F29Motor, OldStatusKeepsTheMotorsOff)
{
    writer.send(makeStatus());
    runLoop(0);
    nowUs += 2100;
    expectMotorsOff();
}

TEST_F(F29Motor, SideThatIsNotReadyKeepsTheMotorsOff)
{
    av32_if_status_t status = makeStatus();
    status.state = AV32_IF_ST_FAULT;
    writer.send(status);
    const av32_if_cmd_t command = runLoop(1000);
    EXPECT_EQ(0, command.value[0]);
    EXPECT_TRUE(telemetryCleaned);
}

TEST_F(F29Motor, RestartOfTheOtherSideInFlightKeepsTheCommands)
{
    writer.send(makeStatus());
    runLoop(0);
    armingFlags = ARMED;

    // The other side stops its motors itself. After its restart it needs the present
    // commands to catch the turning motors.
    writer.start(4);
    EXPECT_EQ(16000, runLoop(1000).value[0]);

    const av32_if_status_t status = makeStatus();
    writer.send(status);
    const av32_if_cmd_t command = runLoop(1000);
    EXPECT_EQ(16000, command.value[0]);
    EXPECT_EQ(status.arm_challenge, command.arm_token);
}

TEST_F(F29Motor, PowerStatusFollowsTheOtherSide)
{
    motorPowerStatus_t power;
    av32_if_status_t status = makeStatus();
    status.throttle_limit = 0; // has no meaning without a cause
    status.heat_used = 850;
    status.warnings = AV32_IF_WARN_HEAT | AV32_IF_WARN_SENSOR;
    writer.send(status);
    runLoop(0);
    ASSERT_TRUE(device.vTable->getPowerStatus(&power));
    EXPECT_EQ(100, power.limitPercent);
    EXPECT_EQ(85, power.heatPercent);
    EXPECT_EQ(MOTOR_POWER_WARNING_HEAT | MOTOR_POWER_WARNING_SENSOR, power.warnings);

    status = makeStatus();
    status.limit_cause = 2;
    status.throttle_limit = (48 + 1200) * 16;
    status.heat_used = 1000;
    status.warnings = AV32_IF_WARN_LAND | AV32_IF_WARN_GYRO_HOT | AV32_IF_WARN_GYRO_LOST;
    writer.send(status);
    debugMode = DEBUG_MOTOR_POWER;
    runLoop(0);
    ASSERT_TRUE(device.vTable->getPowerStatus(&power));
    EXPECT_EQ(60, power.limitPercent);
    EXPECT_EQ(100, power.heatPercent);
    EXPECT_EQ(MOTOR_POWER_WARNING_LAND | MOTOR_POWER_WARNING_GYRO_HOT | MOTOR_POWER_WARNING_GYRO_LOST, power.warnings);

    EXPECT_EQ(60, debug[0]);
    EXPECT_EQ(1000, debug[1]);
    EXPECT_EQ(status.warnings, debug[2]);
    EXPECT_EQ(2, debug[3]);
}

TEST_F(F29Motor, GyroTemperatureCountStopsWithTheGyro)
{
    writer.send(makeStatus());
    gyroCelsius = 41;
    gyroDev.detectedEXTI = 5;
    nowUs += 100000;
    const av32_if_cmd_t first = runLoop(0);
    EXPECT_EQ(410, first.imu_temp_0c1);

    nowUs += 100000;
    EXPECT_EQ(first.imu_count, runLoop(0).imu_count);

    gyroDev.detectedEXTI++;
    nowUs += 100000;
    EXPECT_EQ(first.imu_count + 1, runLoop(0).imu_count);
}

} // namespace
