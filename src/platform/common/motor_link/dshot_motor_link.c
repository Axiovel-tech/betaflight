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
 * Motor driver. Another program controls the motors, so there is no DShot signal:
 * the values that a DShot frame would carry go to that program through shared memory.
 * The telemetry comes back in the same way and is put into the form that
 * drivers/dshot.c expects.
 *
 * The platform gives the addresses of the message boxes, the memory barrier and the
 * clock in platform/motor_link.h. All the rest is the same on each platform.
 */

#include <math.h>
#include <string.h>

#include "platform.h"

#ifdef USE_DSHOT

#include "build/debug.h"

#include "common/maths.h"
#include "common/printf.h"
#include "common/utils.h"

#include "config/feature.h"

#include "drivers/dshot.h"
#include "drivers/dshot_command.h"
#include "drivers/motor.h"
#include "drivers/motor_impl.h"
#include "drivers/motor_link.h"
#include "drivers/system.h"
#include "drivers/time.h"

#include "config/config.h"

#include "fc/core.h"
#include "fc/dispatch.h"
#include "fc/runtime_config.h"

#include "pg/motor.h"
#include "pg/motor_link.h"

#include "sensors/gyro.h"
#include "sensors/gyro_init.h"

#include "av32_link.h"

#include "platform/motor_link.h"

#define TICKS_PER_US                200         // interface unit of time
#define VALUE_SCALE                 16          // interface unit: 1/16 DShot step
#define STATUS_MAX_AGE_US           2000
#define TEMPERATURE_INTERVAL_US     100000
#define REQUEST_TIMEOUT_US          1000000
#define DIRECTION_CHANGE_US         10000       // motors off, so that the other side takes over the new direction

// Largest rotation period of the telemetry format: 9 bits shifted by 7
#define TELEMETRY_NO_ROTATION       0x0fff
#define TELEMETRY_PERIOD_BITS       9
#define TELEMETRY_MAX_EXPONENT      7

bool useDshotTelemetry = false;

// The CLI shows these times. No signal changes direction here, so they stay 0.
FAST_DATA_ZERO_INIT dshotTelemetryCycleCounters_t dshotDMAHandlerCycleCounters;

static av32_if_cmd_t command;
static av32_if_status_t status;
static uint16_t requested[AV32_IF_MOTORS];
static uint16_t testValue[AV32_IF_MOTORS];
static bool testBlocked;
static uint16_t directionFlags;
static uint32_t directionChangedAtUs;
static bool directionChanging;
static uint32_t temperatureUpdatedAtUs;
static uint32_t temperatureSampleCount;
static bool outputEnabled;
static bool statusValid;
static bool isTestStand;        // only here, so a restart ends it

static enum { REQUEST_NONE, REQUEST_WAITING, REQUEST_DONE, REQUEST_NO_ANSWER } requestState;
static motorLinkRequest_e requestKind;
static uint16_t requestNumber;
static uint32_t requestedAtUs;

static void saveSettings(dispatchEntry_t *self)
{
    UNUSED(self);

    if (!ARMING_FLAG(ARMED)) {
        writeEEPROM();
        motorLinkRequest(MOTOR_LINK_SAVE);
    }
}

static dispatchEntry_t saveSettingsEntry = { saveSettings, 0, NULL, false };

static bool dshotEnable(void)
{
    outputEnabled = true;
    return true;
}

static void dshotDisable(void)
{
    outputEnabled = false;
    memset(command.value, 0, sizeof(command.value));
    command.flags = directionFlags;
    av32LinkSend(&command, motorLinkTicks());
}

static bool dshotIsMotorEnabled(unsigned index)
{
    return outputEnabled && index < dshotMotorCount;
}

FAST_CODE static uint16_t scaleValue(float value)
{
    return lrintf(constrainf(value, 0, DSHOT_MAX_THROTTLE) * VALUE_SCALE);
}

FAST_CODE static void dshotWrite(uint8_t index, float value)
{
    if (index >= dshotMotorCount) {
        return;
    }
    requested[index] = scaleValue(value);
    command.value[index] = dshotCommandIsProcessing() ? scaleValue(dshotCommandGetCurrent(index)) : requested[index];
}

// An ESC keeps the direction of its motor and changes it with DShot commands. Here the
// direction is a setting of Betaflight. Crash flip is not a command: see updateDirection().
static void handleDshotCommand(unsigned index, unsigned dshotCommand)
{
    if (ARMING_FLAG(ARMED)) {
        return;
    }

    switch (dshotCommand) {
    case DSHOT_CMD_SPIN_DIRECTION_1:
        motorLinkConfigMutable()->reversedMotors &= ~(1 << index);
        break;
    case DSHOT_CMD_SPIN_DIRECTION_2:
        motorLinkConfigMutable()->reversedMotors |= 1 << index;
        break;
    case DSHOT_CMD_SAVE_SETTINGS:
        // Not here in the motor loop: writing takes long
        dispatchAdd(&saveSettingsEntry, 0);
        break;
    default:
        break;
    }
}

// Values below DSHOT_MIN_THROTTLE are commands to an ESC. The other side gets "off".
FAST_CODE static void takeDshotCommands(void)
{
    for (unsigned i = 0; i < dshotMotorCount; i++) {
        if (command.value[i] && command.value[i] < DSHOT_MIN_THROTTLE * VALUE_SCALE) {
            handleDshotCommand(i, command.value[i] / VALUE_SCALE);
            command.value[i] = 0;
        }
    }
}

// The other side changes the direction of a motor only while its value is 0. Crash flip
// can end in the air with the throttle up, so a change always makes a short pause.
FAST_CODE static void updateDirection(void)
{
    const unsigned allMotors = (1 << AV32_IF_MOTORS) - 1;
    const unsigned reversed = (motorLinkConfig()->reversedMotors ^ (isCrashFlipModeActive() ? allMotors : 0)) & allMotors;
    const uint16_t flags = reversed * AV32_IF_REVERSE;

    if (flags != directionFlags) {
        directionFlags = flags;
        directionChangedAtUs = micros();
        directionChanging = true;
    }
    if (directionChanging) {
        directionChanging = cmpTimeUs(micros(), directionChangedAtUs) < DIRECTION_CHANGE_US;
        memset(command.value, 0, sizeof(command.value));
    }
    command.flags |= flags;
}

static void dshotWriteInt(uint8_t index, uint16_t value)
{
    dshotWrite(index, value);
}

bool motorLinkRequest(motorLinkRequest_e request)
{
    if (!av32LinkIsInitialised() || ARMING_FLAG(ARMED)) {
        return false;
    }
    requestKind = request;
    requestNumber = av32LinkRequest(request == MOTOR_LINK_SAVE ? AV32_IF_REQ_SAVE : AV32_IF_REQ_RESTART_FC);
    requestedAtUs = micros();
    requestState = REQUEST_WAITING;
    return true;
}

// A request stays in the messages only until there is an answer. The other side could
// restart later, even in flight, and must not find an old "restart" then.
FAST_CODE static void updateRequest(void)
{
    if (requestState != REQUEST_WAITING) {
        return;
    }
    const bool isDone = statusValid && status.request_done == requestNumber;
    if (isDone || ARMING_FLAG(ARMED) || cmpTimeUs(micros(), requestedAtUs) > REQUEST_TIMEOUT_US) {
        requestState = isDone ? REQUEST_DONE : REQUEST_NO_ANSWER;
        av32LinkRequest(AV32_IF_REQ_NONE);
    }
}

bool motorLinkSetTestStand(bool enable)
{
    if (ARMING_FLAG(ARMED)) {
        return false;
    }
    isTestStand = enable;
    return true;
}

bool motorLinkIsTestStand(void)
{
    return isTestStand;
}

static bool isMotorControlReady(void)
{
    return statusValid
        && (status.state == AV32_IF_ST_READY || status.state == AV32_IF_ST_ARMED || status.state == AV32_IF_ST_TEST);
}

// The other side runs the motors of a disarmed craft only as a test, and only while the
// test counter changes. Betaflight repeats a test value until somebody changes it. So
// after a flight, and each time the other side was not ready, the user must first set
// all values to zero. The counter must show only changes by the user, not our own zeros.
FAST_CODE static void updateTestState(void)
{
    if (ARMING_FLAG(ARMED)) {
        testBlocked = true;
        return;
    }

    bool isRequested = false;
    for (unsigned i = 0; i < dshotMotorCount; i++) {
        const uint16_t value = requested[i] >= DSHOT_MIN_THROTTLE * VALUE_SCALE ? requested[i] : 0;
        isRequested = isRequested || value;
        if (value != testValue[i]) {
            testValue[i] = value;
            command.test_count++;
        }
    }

    const bool isReady = isMotorControlReady();
    testBlocked = isRequested && (testBlocked || !isReady);
    if (testBlocked || !isReady) {
        memset(command.value, 0, sizeof(command.value));
    } else if (isRequested) {
        command.flags |= AV32_IF_TEST;
    }
}

FAST_CODE_NOINLINE static void updateTemperature(void)
{
    const timeUs_t now = micros();
    if (cmpTimeUs(now, temperatureUpdatedAtUs) < TEMPERATURE_INTERVAL_US) {
        return;
    }
    temperatureUpdatedAtUs = now;

    // The gyro driver keeps the last value. Only a data-ready interrupt since the last
    // time shows that the value is new.
    const uint32_t gyroSampleCount = gyroActiveDev()->detectedEXTI;
    if (gyroSampleCount == temperatureSampleCount) {
        return;
    }
    temperatureSampleCount = gyroSampleCount;

    // A gyro driver that cannot read the temperature gives 0. That must be "unknown" and
    // not 0 degrees.
    gyroReadTemperature();
    const int16_t celsius = gyroGetTemperature();
    const bool isKnown = celsius || gyroActiveDev()->temperatureFn;
    command.imu_temp_0c1 = isKnown ? celsius * 10 : AV32_IF_NO_TEMP;
    command.imu_count++;
}

FAST_CODE static void dshotUpdateComplete(void)
{
    // Between two repeats of a DShot command a real ESC gets no frame. The other
    // side needs a new message in each loop, so send "stop".
    if (!dshotCommandQueueEmpty() && !dshotCommandOutputIsEnabled(dshotMotorCount)) {
        memset(command.value, 0, sizeof(command.value));
    }
    takeDshotCommands();

    command.flags = (outputEnabled ? AV32_IF_OUTPUT : 0)
        | (ARMING_FLAG(ARMED) ? AV32_IF_ARMED : 0)
        | (featureIsEnabled(FEATURE_3D) ? AV32_IF_3D : 0)
        | (isTestStand ? AV32_IF_STAND : 0);
    updateTestState();
    updateDirection();
    updateTemperature();
    updateRequest();

    // An armed craft keeps the old answer. After a failsafe or a restart the other side
    // has a new challenge, and only a new arming by the pilot may start the motors.
    if (!ARMING_FLAG(ARMED)) {
        command.arm_token = status.arm_challenge;
    }

    av32LinkSend(&command, motorLinkTicks());
}

// Betaflight's decoder wants the period of one electrical rotation in microseconds
// as eeem mmmm mmmm
FAST_CODE static uint16_t encodePeriod(uint32_t stepTicks)
{
    if (!stepTicks || stepTicks > UINT32_MAX / 6) {
        return TELEMETRY_NO_ROTATION;
    }
    uint32_t period = stepTicks * 6 / TICKS_PER_US;
    unsigned exponent = 0;
    while (period >= (1U << TELEMETRY_PERIOD_BITS)) {
        period >>= 1;
        exponent++;
    }
    if (exponent > TELEMETRY_MAX_EXPONENT) {
        return TELEMETRY_NO_ROTATION;
    }
    return (exponent << TELEMETRY_PERIOD_BITS) | MAX(period, 1U);
}

static uint8_t getPowerLimitPercent(void)
{
    if (status.limit_cause == 0) {
        return 100;
    }
    return constrain((status.throttle_limit / VALUE_SCALE - DSHOT_MIN_THROTTLE) * 100 / DSHOT_RANGE, 0, 100);
}

static bool dshotGetPowerStatus(motorPowerStatus_t *powerStatus)
{
    static const struct {
        uint16_t bit;
        motorPowerWarnings_e warning;
    } map[] = {
        { AV32_IF_WARN_HEAT,      MOTOR_POWER_WARNING_HEAT },
        { AV32_IF_WARN_LAND,      MOTOR_POWER_WARNING_LAND },
        { AV32_IF_WARN_SENSOR,    MOTOR_POWER_WARNING_SENSOR },
        { AV32_IF_WARN_GYRO_HOT,  MOTOR_POWER_WARNING_GYRO_HOT },
        { AV32_IF_WARN_GYRO_LOST, MOTOR_POWER_WARNING_GYRO_LOST },
    };

    if (!statusValid) {
        return false;
    }

    powerStatus->limitPercent = getPowerLimitPercent();
    powerStatus->heatPercent = MIN(status.heat_used / 10, 100);
    powerStatus->warnings = 0;
    for (unsigned i = 0; i < ARRAYLEN(map); i++) {
        if (status.warnings & map[i].bit) {
            powerStatus->warnings |= map[i].warning;
        }
    }

    return true;
}

FAST_CODE static void logPowerStatus(void)
{
    if (!statusValid || debugMode != DEBUG_MOTOR_POWER) {
        return;
    }
    DEBUG_SET(DEBUG_MOTOR_POWER, 0, getPowerLimitPercent());    //!< Power Limit [unit:%]
    DEBUG_SET(DEBUG_MOTOR_POWER, 1, status.heat_used);          //!< Heat Used [unit:0.1%]
    DEBUG_SET(DEBUG_MOTOR_POWER, 2, status.warnings);           //!< Warnings [flags:Gyro Hot|Gyro Reading Lost|Sensor Failed|Heat|Land Now]
    DEBUG_SET(DEBUG_MOTOR_POWER, 3, status.limit_cause);        //!< Limit Cause
    DEBUG_SET(DEBUG_MOTOR_POWER, 4, command.imu_temp_0c1);      //!< Gyro Temperature [unit:0.1degC]
}

FAST_CODE static bool dshotDecodeTelemetry(void)
{
    statusValid = av32LinkReceive(&status, motorLinkTicks(), STATUS_MAX_AGE_US * TICKS_PER_US);
    logPowerStatus();

    // Betaflight does not arm while a motor has no telemetry. So a motor control
    // program that is absent, does not match or is not ready prevents arming.
    if (!ARMING_FLAG(ARMED) && !isMotorControlReady()) {
        dshotCleanTelemetryData();
        return true;
    }

    for (unsigned i = 0; i < dshotMotorCount; i++) {
        dshotTelemetryMotorState_t *motorState = &dshotTelemetryState.motorState[i];

        if (!statusValid) {
            motorState->rawValue = DSHOT_TELEMETRY_INVALID;
            dshotTelemetryState.invalidPacketCount++;
            continue;
        }

        const av32_if_motor_t *motor = &status.motor[i];
        const uint16_t celsius = constrain(motor->temp_0c1 / 10, 0, 255);

        motorState->rawValue = encodePeriod(motor->step_ticks);
        motorState->telemetryData[DSHOT_TELEMETRY_TYPE_TEMPERATURE] = celsius;
        motorState->telemetryData[DSHOT_TELEMETRY_TYPE_VOLTAGE] = MIN(status.bus_10mv / 25, 255);      // 0.25 V
        motorState->telemetryData[DSHOT_TELEMETRY_TYPE_CURRENT] = constrain(motor->current_10ma / 100, 0, 255); // 1 A
        motorState->telemetryTypes |= (1 << DSHOT_TELEMETRY_TYPE_TEMPERATURE)
            | (1 << DSHOT_TELEMETRY_TYPE_VOLTAGE)
            | (1 << DSHOT_TELEMETRY_TYPE_CURRENT);
        motorState->maxTemp = MAX(motorState->maxTemp, celsius);
        dshotTelemetryState.readCount++;
    }
    dshotTelemetryState.rawValueState = DSHOT_RAW_VALUE_STATE_NOT_PROCESSED;

    return true;
}

const char *motorLinkGetNotReadyReason(void)
{
    av32_if_ident_t ident;

    // Without a DShot protocol, or with too many motors, this driver does not run
    if (!av32LinkIsInitialised()) {
        return "NO ESC LINK";
    }
    if (isMotorControlReady()) {
        return NULL;
    }
    if (!av32LinkGetIdent(&ident)) {
        return "NO ESC FIRMWARE";
    }
    if (ident.version != AV32_IF_VERSION) {
        return ident.version < AV32_IF_VERSION ? "ESC FW OLD" : "FC FW OLD";
    }
    if (!statusValid) {
        return "NO ESC LINK";
    }
    switch (status.state) {
    case AV32_IF_ST_NO_APP:
        return "NO ESC FIRMWARE";
    case AV32_IF_ST_UPDATING:
        return "ESC UPDATE";
    case AV32_IF_ST_RESTARTING:
        return "ESC RESTART";
    case AV32_IF_ST_FAULT:
        // It stopped responding, and only a power cycle starts it again
        if (!status.faults) {
            return "ESC HUNG: REPOWER";
        }
        break;
    }
    if (status.faults & AV32_IF_FAULT_SELFTEST) {
        return "ESC SELF TEST";
    }
    if (status.faults & AV32_IF_FAULT_DRIVERS) {
        return "ESC DRIVER";
    }
    // A development build on the other side works with each release
    if (ident.release && (status.faults & AV32_IF_FAULT_RELEASE)) {
        return "ESC RELEASE";
    }
    if (featureIsEnabled(FEATURE_3D)) {
        return "ESC NO 3D";
    }
    return "ESC WAITING";
}

static const char *getStateText(void)
{
    const char *reason = motorLinkGetNotReadyReason();
    if (reason) {
        return reason;
    }
    return status.state == AV32_IF_ST_ARMED ? "ARMED" : status.state == AV32_IF_ST_TEST ? "MOTOR TEST" : "READY";
}

// The step of the start that failed, as step * 100 + row. 0 if there is none.
static unsigned getFailedStep(void)
{
    av32_if_ident_t ident;
    const bool isFailed = statusValid && status.state == AV32_IF_ST_FAULT && (status.faults & AV32_IF_FAULT_SELFTEST);
    return isFailed && av32LinkGetIdent(&ident) ? ident.failed_start : 0;
}

static void printIdent(char *text, const char *name, const volatile av32_if_ident_t *ident)
{
    tfp_sprintf(text, "%s: interface %d, release %d, build %08x", name, (int)ident->version, (int)ident->release, (unsigned)ident->build);
}

bool motorLinkGetText(unsigned line, char text[MOTOR_LINK_TEXT_LENGTH])
{
    static const char * const requestNames[] = { "save", "restart" };
    static const char * const answers[] = { "none", "waiting", "done", "no answer" };

    if (!av32LinkIsInitialised()) {
        tfp_sprintf(text, "Not in use: needs a DSHOT protocol and at most %d motors", AV32_IF_MOTORS);
        return line == 0;
    }

    av32_if_ident_t ident;
    const unsigned failedStep = getFailedStep();
    switch (line) {
    case 0:
        printIdent(text, "FC", &motorLinkCommandBox()->ident);
        return true;
    case 1:
        if (av32LinkGetIdent(&ident)) {
            printIdent(text, "ESC", &ident);
        } else {
            tfp_sprintf(text, "ESC: no program");
        }
        return true;
    case 2:
        if (failedStep) {
            tfp_sprintf(text, "State: %s, step %d, row %d", getStateText(), failedStep / 100, failedStep % 100);
        } else {
            tfp_sprintf(text, "State: %s", getStateText());
        }
        return true;
    case 3:
        if (statusValid) {
            tfp_sprintf(text, "Faults: 0x%04x, warnings: 0x%04x, ESC restarts: %d", status.faults, status.warnings, status.restarts);
        } else {
            tfp_sprintf(text, "Faults: unknown");
        }
        return true;
    case 4:
        tfp_sprintf(text, "Test stand: %s", isTestStand ? "ON" : "OFF");
        return true;
    case 5:
        tfp_sprintf(text, "Last request: %s%s%s", requestState ? requestNames[requestKind] : "", requestState ? ", " : "", answers[requestState]);
        return true;
    default:
        return false;
    }
}

void motorLinkGetVersion(char text[MOTOR_LINK_TEXT_LENGTH])
{
    av32_if_ident_t ident;
    if (av32LinkGetIdent(&ident)) {
        tfp_sprintf(text, "%d.%d %08x", (int)ident.version, (int)ident.release, (unsigned)ident.build);
    } else {
        tfp_sprintf(text, "NONE");
    }
}

static bool dshotIsMotorIdle(unsigned index)
{
    return index >= dshotMotorCount || command.value[index] == 0;
}

static IO_t dshotGetMotorIO(unsigned index)
{
    UNUSED(index);
    return IO_NONE;
}

static void dshotRequestTelemetry(unsigned index)
{
    UNUSED(index);
}

static const motorVTable_t dshotVTable = {
    .postInit = motorPostInitNull,
    .convertExternalToMotor = dshotConvertFromExternal,
    .convertMotorToExternal = dshotConvertToExternal,
    .enable = dshotEnable,
    .disable = dshotDisable,
    .isMotorEnabled = dshotIsMotorEnabled,
    .decodeTelemetry = dshotDecodeTelemetry,
    .write = dshotWrite,
    .writeInt = dshotWriteInt,
    .updateComplete = dshotUpdateComplete,
    .shutdown = dshotDisable,
    .isMotorIdle = dshotIsMotorIdle,
    .getMotorIO = dshotGetMotorIO,
    .requestTelemetry = dshotRequestTelemetry,
    .getPowerStatus = dshotGetPowerStatus,
};

// Without the addresses of both message boxes Betaflight uses its null motor device
bool dshotPwmDevInit(motorDevice_t *device, const motorDevConfig_t *motorConfig)
{
    UNUSED(motorConfig);

    av32_if_cmd_box_t *commandBox = motorLinkCommandBox();
    const av32_if_status_box_t *statusBox = motorLinkStatusBox();
    if (!commandBox || !statusBox || device->count > AV32_IF_MOTORS) {
        return false;
    }

    av32LinkInit(commandBox, statusBox, motorLinkTicks());
    command.imu_temp_0c1 = AV32_IF_NO_TEMP;
    requestState = REQUEST_NONE;
    isTestStand = false;

    // The telemetry is always there, and arming depends on it. The setting must agree:
    // initDshotTelemetry() reads it, and without it the rpm stays 0.
    useDshotTelemetry = true;
    motorConfigMutable()->dev.useDshotTelemetry = true;
    dshotMotorCount = device->count;
    dispatchEnable();
    device->vTable = &dshotVTable;

    return true;
}

#endif // USE_DSHOT
