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

// WASM: simulated DShot ESCs.
//
// Stands where a board's DShot driver (dshot_dpwm.c, dshot_pico.c) would:
// Betaflight writes DShot values and commands, the page reads them as motor
// commands 0..1 (bf_motor_buffer). With bidirectional DShot on (dshot_bidir),
// each ESC answers every frame with its motor's electrical RPM, encoded
// exactly as on the wire after GCR decoding: a 12-bit period word, eee mmmm
// mmmm, period = m << e microseconds per electrical revolution. The page
// supplies the eRPM from its motor model (bf_esc_erpm_buffer). Betaflight's
// own dshot.c decodes it and feeds the RPM filter, dynamic idle and the
// Configurator's motor tab, as on a real quad.

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include <emscripten.h>

#include "platform.h"

#ifdef USE_DSHOT

#include "common/maths.h"
#include "common/utils.h"

#include "config/feature.h"

#include "drivers/dshot.h"
#include "drivers/dshot_command.h"
#include "drivers/motor_impl.h"
#include "drivers/time.h"

// Motor commands for the page: 0..1 (wasm_platform.c)
extern float wasmMotorOut[MAX_SUPPORTED_MOTORS];
// Sounds for the page (wasm_platform.c)
void wasmSoundEvent(uint32_t hz, uint32_t source);

bool useDshotTelemetry = false;

#ifdef USE_DSHOT_TELEMETRY
uint32_t readDoneCount;
FAST_DATA_ZERO_INIT uint32_t inputStampUs;
FAST_DATA_ZERO_INIT dshotTelemetryCycleCounters_t dshotDMAHandlerCycleCounters;
#endif

static uint16_t dshotValue[MAX_SUPPORTED_MOTORS];
static bool dshotConfigured[MAX_SUPPORTED_MOTORS];

// Electrical RPM of each motor, from the page
static float escErpm[MAX_SUPPORTED_MOTORS];

EMSCRIPTEN_KEEPALIVE float *bf_esc_erpm_buffer(void)
{
    return escErpm;
}

bool isDshotBitbangActive(const motorDevConfig_t *motorDevConfig)
{
    UNUSED(motorDevConfig);
    return false;
}

static void dshotWriteInt(uint8_t index, uint16_t value)
{
    if (index >= dshotMotorCount) {
        return;
    }
    // A queued DShot command (beacon, direction, telemetry settings) replaces
    // the throttle value while it is being sent
    if (dshotCommandIsProcessing()) {
        value = dshotCommandGetCurrent(index);
    }
    dshotValue[index] = value;
}

static void dshotWrite(uint8_t index, float value)
{
    dshotWriteInt(index, lrintf(value));
}

// The ESCs' beacon. Betaflight only sends a DShot command (BEACON1..5); the
// ESC firmware picks the tone and how long it lasts, and plays it by driving
// the motors. These simulated ESCs answer like BLHeli_32's: a tone a little
// higher for each beacon number, held for 250 ms. That is the ESC's part
// only: when and how often to beacon is Betaflight's (io/beeper.c).
#define ESC_SOUND 1
static const uint16_t escBeaconHz[5] = { 1300, 1500, 1700, 1900, 2100 };
#define ESC_BEACON_US 250000
static void escBeacon(void)
{
    static uint16_t lastCommand;
    static bool sounding;
    static timeUs_t endUs;
    const timeUs_t now = micros();
    const uint16_t command = dshotMotorCount > 0 && dshotValue[0] < DSHOT_MIN_THROTTLE ? dshotValue[0] : 0;
    if (command != lastCommand && command >= DSHOT_CMD_BEACON1 && command <= DSHOT_CMD_BEACON5) {
        wasmSoundEvent(escBeaconHz[command - DSHOT_CMD_BEACON1], ESC_SOUND);
        sounding = true;
        endUs = now + ESC_BEACON_US;
    } else if (sounding && cmpTimeUs(now, endUs) >= 0) {
        wasmSoundEvent(0, ESC_SOUND);
        sounding = false;
    }
    lastCommand = command;
}

static void dshotUpdateComplete(void)
{
    if (!dshotCommandQueueEmpty()) {
        if (!dshotCommandOutputIsEnabled(dshotMotorCount)) {
            return;
        }
    }
    // ESC: values below 48 are stop and commands; 48..2047 is zero to full
    // throttle (3D mode is not simulated)
    escBeacon();
    for (int i = 0; i < dshotMotorCount; i++) {
        const uint16_t v = dshotValue[i];
        wasmMotorOut[i] = v < DSHOT_MIN_THROTTLE ? 0.0f : (v - DSHOT_MIN_THROTTLE) / (float)DSHOT_RANGE;
    }
}

#ifdef USE_DSHOT_TELEMETRY
// eRPM -> the 12-bit telemetry word (eee mmmm mmmm). A stopped motor sends
// 0x0fff, like an ESC that sees no commutation.
static uint16_t erpmToTelemetry(float erpm)
{
    if (!(erpm > 0.0f)) {
        return 0x0fff;
    }
    // period of one electrical revolution, us
    uint32_t period = lrintf(60e6f / erpm);
    if (period > 0xff80u) {
        return 0x0fff; // slower than the format can carry: reads as stopped
    }
    unsigned e = 0;
    while (period > 0x1ff) {
        period >>= 1;
        e++;
    }
    if (period == 0) {
        period = 1;
    }
    return (uint16_t)((e << 9) | period);
}
#endif

static bool dshotDecodeTelemetry(void)
{
#ifdef USE_DSHOT_TELEMETRY
    if (!useDshotTelemetry) {
        return true;
    }
    for (int i = 0; i < dshotMotorCount; i++) {
        dshotTelemetryState.motorState[i].rawValue = erpmToTelemetry(escErpm[i]);
#ifdef USE_DSHOT_TELEMETRY_STATS
        updateDshotTelemetryQuality(&dshotTelemetryQuality[i], true, millis());
#endif
    }
    dshotTelemetryState.readCount++;
    dshotTelemetryState.rawValueState = DSHOT_RAW_VALUE_STATE_NOT_PROCESSED;
#endif
    return true;
}

static bool dshotEnableMotors(void)
{
    return true;
}

static void dshotDisableMotors(void)
{
}

static void dshotShutdown(void)
{
}

static bool dshotIsMotorEnabled(unsigned index)
{
    return index < MAX_SUPPORTED_MOTORS && dshotConfigured[index];
}

static bool dshotIsMotorIdle(unsigned index)
{
    return index < MAX_SUPPORTED_MOTORS && dshotValue[index] == 0;
}

static void dshotRequestTelemetry(unsigned index)
{
    UNUSED(index); // bidirectional DShot answers every frame
}

static const motorVTable_t dshotVTable = {
    .postInit = NULL,
    .enable = dshotEnableMotors,
    .disable = dshotDisableMotors,
    .isMotorEnabled = dshotIsMotorEnabled,
    .telemetryWait = NULL,
    .decodeTelemetry = dshotDecodeTelemetry,
    .updateInit = NULL,
    .write = dshotWrite,
    .writeInt = dshotWriteInt,
    .updateComplete = dshotUpdateComplete,
    .convertExternalToMotor = dshotConvertFromExternal,
    .convertMotorToExternal = dshotConvertToExternal,
    .shutdown = dshotShutdown,
    .isMotorIdle = dshotIsMotorIdle,
    .getMotorIO = NULL,
    .releaseMotorIO = NULL,
    .reinstateMotorIO = NULL,
    .requestTelemetry = dshotRequestTelemetry,
};

bool dshotPwmDevInit(motorDevice_t *device, const motorDevConfig_t *motorConfig)
{
    if (!device) {
        return false;
    }
#ifdef USE_DSHOT_TELEMETRY
    useDshotTelemetry = motorConfig->useDshotTelemetry;
    dshotTelemetryState.useDshotTelemetry = useDshotTelemetry;
#else
    UNUSED(motorConfig);
#endif
    dshotMotorCount = MIN(device->count, MAX_SUPPORTED_MOTORS);
    for (int i = 0; i < dshotMotorCount; i++) {
        dshotConfigured[i] = true;
        dshotValue[i] = 0;
    }
    device->vTable = &dshotVTable;
    printf("[WASM] %d DShot ESCs%s\n", dshotMotorCount, useDshotTelemetry ? ", bidirectional" : "");
    return true;
}

#endif // USE_DSHOT
