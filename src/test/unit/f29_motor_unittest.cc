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

#include <string>

#include "f29_status_writer.h"

extern "C" {
#include "f29/platform.h"

#include "build/debug.h"
#include "build/version.h"
#include "config/feature.h"
#include "drivers/accgyro/accgyro.h"
#include "drivers/dshot.h"
#include "drivers/dshot_command.h"
#include "drivers/motor.h"
#include "drivers/motor_impl.h"
#include "drivers/motor_link.h"
#include "drivers/system.h"
#include "drivers/time.h"
#include "fc/core.h"
#include "fc/dispatch.h"
#include "fc/runtime_config.h"
#include "pg/motor.h"
#include "pg/motor_link.h"
#include "sensors/gyro.h"

uint32_t testCommandBox[sizeof(av32_if_cmd_box_t) / sizeof(uint32_t)];
uint32_t testStatusBox[sizeof(av32_if_status_box_t) / sizeof(uint32_t)];
uint32_t SystemCoreClock = 200000000;
const char * const shortGitRevision = "1a2b3c4d5";

motorConfig_t motorConfig_System;
motorLinkConfig_t motorLinkConfig_System;
uint8_t armingFlags;
int16_t debug[DEBUG16_VALUE_COUNT];
uint8_t debugMode;
uint8_t dshotMotorCount;
dshotTelemetryState_t dshotTelemetryState;

static gyroDev_t gyroDev;
static uint32_t nowUs;
static int16_t gyroCelsius;
static bool telemetryCleaned;
static bool crashFlip;
static bool is3dMode;
static uint8_t dshotCommand[4];     // in the queue, 0 is none
static dispatchEntry_t *dispatched;
static int savedCount;

void f29MemoryBarrierAt(const volatile uint32_t *) { StatusWriter::barrier(); }
uint32_t getCycleCounter(void) { return nowUs * 200; }
uint32_t clockMicrosToCycles(uint32_t micros) { return micros * 200; }
int32_t clockCyclesToMicros(int32_t cycles) { return cycles / 200; }
timeUs_t micros(void) { return nowUs; }
bool featureIsEnabled(const uint32_t mask) { return is3dMode && mask == FEATURE_3D; }
gyroDev_t *gyroActiveDev(void) { return &gyroDev; }
void gyroReadTemperature(void) {}
int16_t gyroGetTemperature(void) { return gyroCelsius; }
static bool isDshotCommandQueued(void) { return dshotCommand[0] || dshotCommand[1] || dshotCommand[2] || dshotCommand[3]; }
bool dshotCommandIsProcessing(void) { return isDshotCommandQueued(); }
bool dshotCommandQueueEmpty(void) { return !isDshotCommandQueued(); }
bool dshotCommandOutputIsEnabled(unsigned) { return true; }
uint8_t dshotCommandGetCurrent(unsigned index) { return dshotCommand[index]; }
bool isCrashFlipModeActive(void) { return crashFlip; }
void dispatchEnable(void) {}
void dispatchAdd(dispatchEntry_t *entry, int) { dispatched = entry; }
void writeEEPROM(void) { savedCount++; }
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
        crashFlip = false;
        is3dMode = false;
        memset(dshotCommand, 0, sizeof(dshotCommand));
        dispatched = nullptr;
        savedCount = 0;
        motorLinkConfig_System.reversedMotors = 0;
        nowUs += 10000000;
        device.count = 4;
        motorConfig_System.dev.useDshotTelemetry = false;
        ASSERT_TRUE(dshotPwmDevInit(&device, &config));
        device.vTable->enable();
        writer.start(3);
        for (int i = 0; i < 100; i++) {
            runLoop(0);     // the pause after a change of direction by the test before
        }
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

    // One line of the CLI command, or nothing after the last line
    static std::string text(unsigned line)
    {
        char buffer[MOTOR_LINK_TEXT_LENGTH];
        const bool isLine = motorLinkGetText(line, buffer);
        return isLine ? buffer : "";
    }

    // Whatever Betaflight asks for: no telemetry, a reason, and only zeros in the messages
    void expectNoArming()
    {
        for (const bool is3d : { true, false }) {
            is3dMode = is3d;
            const av32_if_cmd_t command = runLoop(0);
            EXPECT_TRUE(telemetryCleaned);
            EXPECT_NE(nullptr, motorLinkGetNotReadyReason());
            EXPECT_FALSE(command.flags & (AV32_IF_ARMED | AV32_IF_TEST));
        }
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

TEST_F(F29Motor, SaveRequestStaysUntilTheAnswer)
{
    writer.send(makeStatus());
    EXPECT_EQ(AV32_IF_REQ_NONE, runLoop(0).request);

    ASSERT_TRUE(motorLinkRequest(MOTOR_LINK_SAVE));
    const av32_if_cmd_t command = runLoop(0);
    EXPECT_EQ(AV32_IF_REQ_SAVE, command.request);
    EXPECT_NE(0, command.request_id);
    EXPECT_EQ(command.request_id, runLoop(0).request_id);
    EXPECT_EQ("Last request: save, waiting", text(5));

    av32_if_status_t status = makeStatus();
    status.request_done = command.request_id;
    writer.send(status);
    runLoop(0);
    EXPECT_EQ(AV32_IF_REQ_NONE, runLoop(0).request);
    EXPECT_EQ("Last request: save, done", text(5));

    // The next request has a new number
    ASSERT_TRUE(motorLinkRequest(MOTOR_LINK_RESTART_FC));
    const av32_if_cmd_t next = runLoop(0);
    EXPECT_EQ(AV32_IF_REQ_RESTART_FC, next.request);
    EXPECT_NE(command.request_id, next.request_id);
}

// The motor side forgets what it has done when it restarts. An old restart request in the
// messages would then stop Betaflight in flight.
TEST_F(F29Motor, RequestWithoutAnswerDoesNotStay)
{
    writer.send(makeStatus());
    ASSERT_TRUE(motorLinkRequest(MOTOR_LINK_RESTART_FC));
    EXPECT_EQ(AV32_IF_REQ_RESTART_FC, runLoop(0).request);
    nowUs += 1100000;
    runLoop(0);
    EXPECT_EQ(AV32_IF_REQ_NONE, runLoop(0).request);
    EXPECT_EQ("Last request: restart, no answer", text(5));
}

TEST_F(F29Motor, NoRequestWhileArmed)
{
    writer.send(makeStatus());
    ASSERT_TRUE(motorLinkRequest(MOTOR_LINK_RESTART_FC));
    armingFlags = ARMED;
    EXPECT_EQ(AV32_IF_REQ_NONE, runLoop(1000).request);     // the first message that says "armed" has none
    EXPECT_FALSE(motorLinkRequest(MOTOR_LINK_SAVE));
    EXPECT_EQ(AV32_IF_REQ_NONE, runLoop(1000).request);
}

TEST_F(F29Motor, SaveOfTheConfiguratorAlsoAsksTheMotorSide)
{
    writer.send(makeStatus());
    memset(dshotCommand, DSHOT_CMD_SAVE_SETTINGS, sizeof(dshotCommand));
    runLoop(0);
    memset(dshotCommand, 0, sizeof(dshotCommand));
    ASSERT_NE(nullptr, dispatched);
    dispatched->dispatch(dispatched);
    EXPECT_EQ(1, savedCount);
    EXPECT_EQ(AV32_IF_REQ_SAVE, runLoop(0).request);
}

TEST_F(F29Motor, TestStandIsOffUntilTheUserSetsIt)
{
    writer.send(makeStatus());
    EXPECT_FALSE(motorLinkIsTestStand());
    EXPECT_FALSE(runLoop(0).flags & AV32_IF_STAND);

    ASSERT_TRUE(motorLinkSetTestStand(true));
    EXPECT_TRUE(runLoop(0).flags & AV32_IF_STAND);
    EXPECT_EQ("Test stand: ON", text(4));

    // It does not change in flight
    armingFlags = ARMED;
    EXPECT_FALSE(motorLinkSetTestStand(false));
    EXPECT_TRUE(runLoop(1000).flags & AV32_IF_STAND);
    armingFlags = 0;

    // A restart ends it
    ASSERT_TRUE(dshotPwmDevInit(&device, &config));
    EXPECT_FALSE(motorLinkIsTestStand());
    EXPECT_FALSE(runLoop(0).flags & AV32_IF_STAND);
    EXPECT_EQ("Test stand: OFF", text(4));
}

TEST_F(F29Motor, ReasonWhyItDoesNotArm)
{
    const auto reason = [this](uint16_t state, uint16_t faults = 0) {
        av32_if_status_t status = makeStatus();
        status.state = state;
        status.faults = faults;
        writer.send(status);
        runLoop(0);
        const char *result = motorLinkGetNotReadyReason();
        EXPECT_TRUE(!result || strlen(result) <= 18) << result;     // from the default position to the edge of a 30-column OSD
        EXPECT_EQ(result != nullptr, telemetryCleaned);             // Betaflight does not arm without telemetry
        return std::string(result ? result : "");
    };

    for (const uint16_t state : { AV32_IF_ST_READY, AV32_IF_ST_ARMED, AV32_IF_ST_TEST }) {
        EXPECT_EQ("", reason(state, AV32_IF_FAULT_DRIVERS | AV32_IF_FAULT_RELEASE));
    }
    EXPECT_EQ("ESC WAITING", reason(AV32_IF_ST_DISARMED));
    EXPECT_EQ("NO ESC FIRMWARE", reason(AV32_IF_ST_NO_APP));
    EXPECT_EQ("ESC UPDATE", reason(AV32_IF_ST_UPDATING));
    EXPECT_EQ("ESC RESTART", reason(AV32_IF_ST_RESTARTING));
    EXPECT_EQ("ESC SELF TEST", reason(AV32_IF_ST_FAULT, AV32_IF_FAULT_SELFTEST));
    EXPECT_EQ("ESC HUNG: REPOWER", reason(AV32_IF_ST_FAULT));
    EXPECT_EQ("ESC DRIVER", reason(AV32_IF_ST_FAULT, AV32_IF_FAULT_DRIVERS));
    EXPECT_EQ("ESC DRIVER", reason(AV32_IF_ST_DISARMED, AV32_IF_FAULT_DRIVERS));

    // A development build has release 0 and does not refuse
    EXPECT_EQ("ESC WAITING", reason(AV32_IF_ST_DISARMED, AV32_IF_FAULT_RELEASE));
    statusBox->ident.release = 7;
    EXPECT_EQ("ESC RELEASE", reason(AV32_IF_ST_DISARMED, AV32_IF_FAULT_RELEASE));
    statusBox->ident.release = 0;

    is3dMode = true;
    EXPECT_EQ("ESC NO 3D", reason(AV32_IF_ST_DISARMED));
    is3dMode = false;

    nowUs += 10000;
    runLoop(0);
    EXPECT_STREQ("NO ESC LINK", motorLinkGetNotReadyReason());

    writer.start(5, AV32_IF_VERSION - 1);
    runLoop(0);
    EXPECT_STREQ("ESC FW OLD", motorLinkGetNotReadyReason());
    writer.start(5, AV32_IF_VERSION + 1);
    runLoop(0);
    EXPECT_STREQ("FC FW OLD", motorLinkGetNotReadyReason());

    memset(testStatusBox, 0, sizeof(testStatusBox));
    runLoop(0);
    EXPECT_STREQ("NO ESC FIRMWARE", motorLinkGetNotReadyReason());
}

TEST_F(F29Motor, TextForTheUser)
{
    statusBox->ident.release = 7;
    statusBox->ident.build = 0x00c0ffee;
    av32_if_status_t status = makeStatus();
    status.faults = AV32_IF_FAULT_MOTOR;
    status.warnings = AV32_IF_WARN_HEAT;
    status.restarts = 65535;
    writer.send(status);
    runLoop(0);

    char version[MOTOR_LINK_TEXT_LENGTH];
    motorLinkGetVersion(version);
    EXPECT_STREQ("2.7 00c0ffee", version);
    EXPECT_EQ("FC: interface 2, release 0, build 1a2b3c4d", text(0));
    EXPECT_EQ("ESC: interface 2, release 7, build 00c0ffee", text(1));
    EXPECT_EQ("State: READY", text(2));
    EXPECT_EQ("Faults: 0x0040, warnings: 0x0008, ESC restarts: 65535", text(3));
    EXPECT_EQ("Last request: none", text(5));
    EXPECT_EQ("", text(6));

    memset(testStatusBox, 0, sizeof(testStatusBox));
    runLoop(0);
    EXPECT_EQ("ESC: no program", text(1));
    EXPECT_EQ("State: NO ESC FIRMWARE", text(2));
    EXPECT_EQ("Faults: unknown", text(3));
    motorLinkGetVersion(version);
    EXPECT_STREQ("NONE", version);
}

TEST_F(F29Motor, FailedStartForTheUser)
{
    const auto state = [this](uint16_t value, uint16_t faults, uint32_t step) {
        statusBox->ident.failed_start = step;
        av32_if_status_t status = makeStatus();
        status.state = value;
        status.faults = faults;
        writer.send(status);
        expectNoArming();
        return text(2);
    };

    EXPECT_EQ("State: ESC SELF TEST, step 12, row 3", state(AV32_IF_ST_FAULT, AV32_IF_FAULT_SELFTEST, 1203));
    EXPECT_EQ("State: ESC SELF TEST, step 14, row 0", state(AV32_IF_ST_FAULT, AV32_IF_FAULT_SELFTEST | AV32_IF_FAULT_DRIVERS, 1400));
    EXPECT_EQ("State: ESC SELF TEST", state(AV32_IF_ST_FAULT, AV32_IF_FAULT_SELFTEST, 0));
    // The step has no meaning in the other states
    EXPECT_EQ("State: ESC HUNG: REPOWER", state(AV32_IF_ST_FAULT, 0, 1203));
    EXPECT_EQ("State: NO ESC FIRMWARE", state(AV32_IF_ST_NO_APP, 0, 1203));
    EXPECT_EQ("State: READY", (writer.send(makeStatus()), runLoop(0), text(2)));
}

// The motor side, reduced to the rules for a disarmed craft: "ready" after 100 ms of good frames with all values zero and the right
// token; a test needs the test flag and a changing test_count; after a stop or a restart
// all four values must be zero before a new test is accepted.
class ModelMotorSide {
public:
    bool ready = false;
    bool testRunning = false;

    void restart() { ready = false; testRunning = false; zeroFrames = 0; zerosSeenSinceStop = false; }

    void poll(const av32_if_cmd_t& command, uint32_t challenge)
    {
        bool allZero = true;
        for (unsigned i = 0; i < AV32_IF_MOTORS; i++) {
            allZero = allZero && command.value[i] == 0;
        }
        if (allZero) {
            zerosSeenSinceStop = true;
            testRunning = false;
        }
        zeroFrames = (allZero && command.arm_token == challenge) ? zeroFrames + 1 : 0;
        if (zeroFrames >= 800) { // 100 ms at 8 kHz
            ready = true;
        }
        const bool countChanged = command.test_count != lastTestCount;
        lastTestCount = command.test_count;
        if (ready && !allZero && (command.flags & AV32_IF_TEST) && zerosSeenSinceStop && countChanged) {
            testRunning = true;
            zerosSeenSinceStop = false;
        }
    }

    uint16_t state() const { return testRunning ? AV32_IF_ST_TEST : ready ? AV32_IF_ST_READY : AV32_IF_ST_DISARMED; }

private:
    unsigned zeroFrames = 0;
    bool zerosSeenSinceStop = false;
    uint16_t lastTestCount = 0;
};

// MSP_SET_MOTOR leaves a value in motor_disarmed[] that Betaflight sends in every loop.
// The motor side restarts while that value is set. Nobody touched the configurator, so the motors must stay off.
TEST_F(F29Motor, StuckTestValueDoesNotStartATestAfterTheOtherSideRestarts)
{
    ModelMotorSide motorSide;
    const float stuckValue = 1000; // what mixer.c passes while disarmed: motor_disarmed[i]

    // Normal start: zeros until the motor side is ready
    av32_if_status_t status = makeStatus();
    status.state = AV32_IF_ST_DISARMED;
    writer.send(status);
    for (int i = 0; i < 1000 && !motorSide.ready; i++) {
        const av32_if_cmd_t command = runLoop(0);
        motorSide.poll(command, status.arm_challenge);
        status = makeStatus();
        status.state = motorSide.state();
        writer.send(status);
    }
    ASSERT_TRUE(motorSide.ready);

    // The user starts a motor test
    for (int i = 0; i < 10; i++) {
        const av32_if_cmd_t command = runLoop(stuckValue);
        motorSide.poll(command, status.arm_challenge);
        status = makeStatus();
        status.state = motorSide.state();
        writer.send(status);
    }
    ASSERT_TRUE(motorSide.testRunning);

    // The motor side restarts: new epoch, no status for 20 ms, then "disarmed"
    motorSide.restart();
    writer.start(4);
    for (int i = 0; i < 160; i++) {
        runLoop(stuckValue);
    }

    // Two seconds later the value is still set and nobody asked for a new test
    for (int i = 0; i < 16000; i++) {
        status = makeStatus();
        status.state = motorSide.state();
        writer.send(status);
        const av32_if_cmd_t command = runLoop(stuckValue);
        motorSide.poll(command, status.arm_challenge);
        ASSERT_FALSE(motorSide.testRunning) << "the motors run again " << (i * 125 / 1000) << " ms after the restart";
    }
}

// A single status that is too old (CPU1 busy for 2 ms) makes the driver send one frame of
// zeros. The driver then counts its own zero and the return of the value as two test
// refreshes, so test_count keeps changing although the user did nothing.
TEST_F(F29Motor, TestCountOnlyChangesWhenTheRequestChanges)
{
    writer.send(makeStatus());
    const uint16_t before = runLoop(1000).test_count;
    EXPECT_EQ(before, runLoop(1000).test_count);

    nowUs += 2100;                      // the status is too old for one loop
    runLoop(1000);
    writer.send(makeStatus());
    EXPECT_EQ(before, runLoop(1000).test_count);
}

// step_ticks * 6 does not fit into 32 bits above 3.58 s per step. A motor that is nearly
// stopped then reads as a very fast one.
TEST_F(F29Motor, VerySlowMotorDoesNotReadAsFast)
{
    av32_if_status_t status = makeStatus();
    for (unsigned i = 0; i < 4; i++) {
        status.motor[i].step_ticks = 715827883; // * 6 = 2^32 + 2
    }
    writer.send(status);
    runLoop(0);
    EXPECT_EQ(0x0fff, dshotTelemetryState.motorState[0].rawValue);
}

// After a failsafe the motor side has a new challenge. An armed craft can send zeros
// (MOTOR_STOP at low throttle, or crash flip with centred sticks). With the right answer the
// motor side would then arm again without the pilot.
TEST_F(F29Motor, ArmedCraftDoesNotAnswerANewChallenge)
{
    av32_if_status_t status = makeStatus();
    status.state = AV32_IF_ST_READY;
    status.arm_challenge = 0x11111111;
    writer.send(status);
    runLoop(0);

    armingFlags = ARMED;
    status = makeStatus();
    status.state = AV32_IF_ST_ARMED;
    status.arm_challenge = 0x11111111;
    writer.send(status);
    EXPECT_EQ(0x11111111u, runLoop(0).arm_token);

    // The motor side completed a failsafe: disarmed, new challenge
    status = makeStatus();
    status.state = AV32_IF_ST_DISARMED;
    status.arm_challenge = 0x22222222;
    writer.send(status);
    const av32_if_cmd_t command = runLoop(0);
    EXPECT_TRUE(command.flags & AV32_IF_ARMED);
    EXPECT_NE(0x22222222u, command.arm_token) << "an armed Betaflight answered the new challenge";

    // The pilot disarms: now the answer may change
    armingFlags = 0;
    EXPECT_EQ(0x22222222u, runLoop(0).arm_token);
}

TEST_F(F29Motor, TestValueFromBeforeTheFlightDoesNotStartTheMotorsAfterIt)
{
    writer.send(makeStatus());
    EXPECT_EQ(16000, runLoop(1000).value[0]);
    armingFlags = ARMED;
    writer.send(makeStatus());
    runLoop(500);

    armingFlags = 0;
    for (int i = 0; i < 5; i++) {
        writer.send(makeStatus());
        const av32_if_cmd_t command = runLoop(1000);
        EXPECT_EQ(0, command.value[0]);
        EXPECT_FALSE(command.flags & AV32_IF_TEST);
    }

    // The user sets zero and then a new value
    writer.send(makeStatus());
    runLoop(0);
    writer.send(makeStatus());
    EXPECT_EQ(16000, runLoop(1000).value[0]);
}

TEST_F(F29Motor, ZeroDegreesIsATemperatureIfTheGyroCanReadIt)
{
    gyroDev.detectedEXTI = 1;
    EXPECT_EQ(AV32_IF_NO_TEMP, runLoop(0).imu_temp_0c1);

    gyroDev.temperatureFn = [](gyroDev_t *, int16_t *) { return true; };
    gyroDev.detectedEXTI = 2;
    nowUs += 100000;
    EXPECT_EQ(0, runLoop(0).imu_temp_0c1);
}

// Crash flip turns all motors against their normal direction. The other side changes the
// direction only while the value is 0.
TEST_F(F29Motor, CrashFlipReversesAllMotorsAfterAPause)
{
    motorLinkConfig_System.reversedMotors = 0b0101;
    armingFlags = ARMED;
    for (int i = 0; i < 100; i++) {
        writer.send(makeStatus());
        runLoop(1000);
    }
    av32_if_cmd_t command = runLoop(1000);
    EXPECT_EQ(0b0101 * AV32_IF_REVERSE, command.flags & 15 * AV32_IF_REVERSE);
    EXPECT_EQ(16000, command.value[0]);

    crashFlip = true;
    int pausedLoops = 0;
    do {
        writer.send(makeStatus());
        command = runLoop(1000);
        EXPECT_EQ(0b1010 * AV32_IF_REVERSE, command.flags & 15 * AV32_IF_REVERSE);
        pausedLoops++;
    } while (command.value[0] == 0 && pausedLoops < 1000);
    EXPECT_GE(pausedLoops, 80);
    EXPECT_LE(pausedLoops, 82);
}

TEST_F(F29Motor, DisabledMotorsKeepTheirDirection)
{
    motorLinkConfig_System.reversedMotors = 0b0011;
    runLoop(0);
    device.vTable->disable();
    av32_if_cmd_t command;
    StatusWriter::copyWords(&command, &commandBox->slot[commandBox->current & 1], sizeof(command));
    EXPECT_EQ(0b0011 * AV32_IF_REVERSE, command.flags);
}

// The Configurator sets the direction of a motor with DShot commands
TEST_F(F29Motor, DshotCommandsSetAndSaveTheDirection)
{
    writer.send(makeStatus());
    dshotCommand[2] = DSHOT_CMD_SPIN_DIRECTION_2;
    av32_if_cmd_t command = runLoop(0);
    EXPECT_EQ(0b0100, motorLinkConfig()->reversedMotors);
    EXPECT_EQ(0, command.value[2]) << "a DShot command is not a throttle";
    EXPECT_EQ(4 * AV32_IF_REVERSE, command.flags & 15 * AV32_IF_REVERSE);
    EXPECT_EQ(nullptr, dispatched);

    dshotCommand[2] = DSHOT_CMD_SAVE_SETTINGS;
    runLoop(0);
    ASSERT_NE(nullptr, dispatched);
    EXPECT_EQ(0, savedCount) << "written in the motor loop";
    dispatched->dispatch(dispatched);
    EXPECT_EQ(1, savedCount);

    // The CLI sends commands as values, without the queue
    dshotCommand[2] = 0;
    device.vTable->writeInt(2, DSHOT_CMD_SPIN_DIRECTION_1);
    device.vTable->updateComplete();
    EXPECT_EQ(0, motorLinkConfig()->reversedMotors);
}

TEST_F(F29Motor, ArmedCraftIgnoresDirectionCommands)
{
    armingFlags = ARMED;
    writer.send(makeStatus());
    dshotCommand[1] = DSHOT_CMD_SPIN_DIRECTION_2;
    runLoop(0);
    dshotCommand[1] = DSHOT_CMD_SAVE_SETTINGS;
    runLoop(0);
    EXPECT_EQ(0, motorLinkConfig()->reversedMotors);
    EXPECT_EQ(nullptr, dispatched);
}

} // namespace
