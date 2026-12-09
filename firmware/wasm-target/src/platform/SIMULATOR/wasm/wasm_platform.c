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

// WASM platform: the simulator platform for web browsers.
//
// This is SITL (sitl.c) without host threads, sockets or files. The page that
// loads the firmware drives it through the bf_* functions below:
//
//  - Time is virtual. It moves only when the firmware runs: each read of the
//    cycle counter is one poll of a fast MCU, and delays add their duration.
//    bf_run_until_us() runs the scheduler until the clock reaches the target,
//    so the firmware and the page's physics stay in lockstep at any speed.
//  - The page sets the IMU sample (bf_set_imu) and RC channels (bf_rc_*), and
//    reads the motor outputs (bf_motor_buffer).
//  - The EEPROM is eepromData in memory. The page fills it before bf_init()
//    stores it when the firmware has changed it (CONFIG_IN_RAM).
//  - A reset or failure throws a JavaScript exception that the page catches.
//    The page then starts a new instance with the saved EEPROM.

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <math.h>

#include <emscripten.h>

#include "platform.h"

#include "common/maths.h"
#include "common/printf_serial.h"
#include "common/utils.h"

#include "build/debug.h"

#include "drivers/accgyro/accgyro.h"
#include "drivers/adc.h"
#include "drivers/accgyro/accgyro_virtual.h"
#include "drivers/barometer/barometer_virtual.h"
#include "drivers/compass/compass_virtual.h"
#include "drivers/io.h"
#include "drivers/io_impl.h"
#include "drivers/light_led.h"
#include "drivers/motor.h"
#include "drivers/motor_impl.h"
#include "drivers/pwm_output.h"
#include "drivers/pwm_output_impl.h"
#include "drivers/serial.h"
#include "drivers/sound_beeper.h"
#include "drivers/servo_impl.h"
#include "drivers/system.h"
#include "drivers/time.h"
#include "drivers/usb_io.h"

#include "config/config.h"
#include "config/config_eeprom_impl.h"
#include "config/config_streamer.h"
#include "config/config_streamer_impl.h"
#include "config/feature.h"

#include "pg/beeper_dev.h"

#include "fc/init.h"
#include "fc/runtime_config.h"

#include "rx/rx.h"
#include "rx/spektrum.h"

#include "scheduler/scheduler.h"

#include "sitl_gyro.h"

uint32_t SystemCoreClock;

// ---------------------------------------------------------------------------
// Virtual time
// ---------------------------------------------------------------------------

// Simulated time since boot, in nanoseconds
static uint64_t simTimeNs = 0;

// Time that one read of the cycle counter takes. The scheduler polls the
// counter while it waits for the next gyro sample, so this is the resolution
// of that wait.
#define CYCLE_POLL_NS 250

uint64_t nanos64_real(void)
{
    return simTimeNs;
}

uint64_t micros64_real(void)
{
    return simTimeNs / 1000;
}

uint64_t millis64_real(void)
{
    return simTimeNs / 1000000;
}

uint64_t micros64(void)
{
    return simTimeNs / 1000;
}

uint64_t millis64(void)
{
    return simTimeNs / 1000000;
}

uint32_t micros(void)
{
    return (uint32_t)(micros64() & 0xFFFFFFFF);
}

uint32_t millis(void)
{
    return (uint32_t)(millis64() & 0xFFFFFFFF);
}

// One cycle is one microsecond, as in SITL
int32_t clockCyclesToMicros(int32_t clockCycles)
{
    return clockCycles;
}

int32_t clockCyclesTo10thMicros(int32_t clockCycles)
{
    return clockCycles;
}

int32_t clockCyclesTo100thMicros(int32_t clockCycles)
{
    return clockCycles;
}

uint32_t clockMicrosToCycles(uint32_t micros)
{
    return micros;
}

uint32_t getCycleCounter(void)
{
    simTimeNs += CYCLE_POLL_NS;
    return (uint32_t)(micros64() & 0xFFFFFFFF);
}

void delayMicroseconds(uint32_t us)
{
    simTimeNs += (uint64_t)us * 1000;
}

void delayMicroseconds_real(uint32_t us)
{
    simTimeNs += (uint64_t)us * 1000;
}

void delay(uint32_t ms)
{
    simTimeNs += (uint64_t)ms * 1000000;
}

// ---------------------------------------------------------------------------
// System
// ---------------------------------------------------------------------------

void systemInit(void)
{
    printf("[WASM] init\n");
    SystemCoreClock = 500 * 1000000; // virtual 500 MHz
}

void systemReset(void)
{
    printf("[WASM] reset\n");
    EM_ASM({ throw new Error("BF_RESET"); });
    __builtin_unreachable();
}

void systemResetToBootloader(bootloaderRequestType_e requestType)
{
    UNUSED(requestType);
    printf("[WASM] reset to bootloader\n");
    EM_ASM({ throw new Error("BF_RESET"); });
    __builtin_unreachable();
}

void timerInit(void)
{
}

void failureMode(failureMode_e mode)
{
    printf("[WASM] failure mode %d\n", mode);
    EM_ASM({ throw new Error("BF_FAILURE " + $0); }, mode);
    __builtin_unreachable();
}

void indicateFailure(failureMode_e mode, int repeatCount)
{
    UNUSED(repeatCount);
    printf("[WASM] failure indication %d\n", mode);
}

int lockMainPID(void)
{
    return 0;
}

// ---------------------------------------------------------------------------
// Motors and servos (same scaling as SITL's Gazebo output: 0..1, 3D -1..1)
// ---------------------------------------------------------------------------

static int16_t motorsPwm[MAX_SUPPORTED_MOTORS];
static int16_t servosPwm[MAX_SUPPORTED_SERVOS];
static int16_t idlePulse;
float wasmMotorOut[MAX_SUPPORTED_MOTORS]; // also written by dshot_wasm.c

void servoDevInit(const servoDevConfig_t *servoConfig)
{
    UNUSED(servoConfig);
}

pwmOutputPort_t *pwmGetMotors(void)
{
    return pwmMotors;
}

static float pwmConvertFromExternal(uint16_t externalValue)
{
    return (float)externalValue;
}

static uint16_t pwmConvertToExternal(float motorValue)
{
    return (uint16_t)motorValue;
}

static void pwmDisableMotors(void)
{
}

static void pwmWriteMotor(uint8_t index, float value)
{
    if (index < MAX_SUPPORTED_MOTORS) {
        motorsPwm[index] = (int16_t)(value - idlePulse);
    }
}

static void pwmWriteMotorInt(uint8_t index, uint16_t value)
{
    pwmWriteMotor(index, (float)value);
}

static void pwmShutdownPulsesForAllMotors(void)
{
}

static void pwmCompleteMotorUpdate(void)
{
    const float outScale = featureIsEnabled(FEATURE_3D) ? 500.0f : 1000.0f;
    for (int i = 0; i < MAX_SUPPORTED_MOTORS; i++) {
        wasmMotorOut[i] = motorsPwm[i] / outScale;
    }
}

void servoWrite(uint8_t index, float value)
{
    if (index < MAX_SUPPORTED_SERVOS) {
        servosPwm[index] = (int16_t)value;
    }
}

static const motorVTable_t vTable = {
    .postInit = motorPostInitNull,
    .convertExternalToMotor = pwmConvertFromExternal,
    .convertMotorToExternal = pwmConvertToExternal,
    .enable = pwmEnableMotors,
    .disable = pwmDisableMotors,
    .isMotorEnabled = pwmIsMotorEnabled,
    .decodeTelemetry = motorDecodeTelemetryNull,
    .write = pwmWriteMotor,
    .writeInt = pwmWriteMotorInt,
    .updateComplete = pwmCompleteMotorUpdate,
    .shutdown = pwmShutdownPulsesForAllMotors,
    .requestTelemetry = NULL,
    .isMotorIdle = NULL,
    .getMotorIO = NULL,
};

bool motorPwmDevInit(motorDevice_t *device, const motorDevConfig_t *motorConfig, uint16_t _idlePulse)
{
    UNUSED(motorConfig);

    if (!device) {
        return false;
    }

    pwmMotorCount = device->count;
    device->vTable = &vTable;
    idlePulse = _idlePulse;

    for (int motorIndex = 0; motorIndex < MAX_SUPPORTED_MOTORS && motorIndex < pwmMotorCount; motorIndex++) {
        pwmMotors[motorIndex].enabled = true;
    }

    printf("[WASM] %d motors\n", pwmMotorCount);
    return true;
}

// ---------------------------------------------------------------------------
// EEPROM: eepromData stays in memory; the page loads and saves it
// ---------------------------------------------------------------------------

// main() is not used (the page calls bf_init and bf_run_until_us)
int targetParseArgs(int argc, char * argv[])
{
    UNUSED(argc);
    UNUSED(argv);
    return 0;
}

// CONFIG_IN_RAM: config_streamer.c writes eepromData directly; the page
// notices a changed EEPROM after bf_run_until_us() and stores it.

// ---------------------------------------------------------------------------
// Hardware that the simulator does not have
// ---------------------------------------------------------------------------

char _estack;
char _Min_Stack_Size;

void IOConfigGPIO(IO_t io, ioConfig_t cfg)
{
    UNUSED(io);
    UNUSED(cfg);
}

void spektrumBind(rxConfig_t *rxConfig)
{
    UNUSED(rxConfig);
}

void debugInit(void)
{
}

void unusedPinsInit(void)
{
}

void IOHi(IO_t io)
{
    UNUSED(io);
}

void IOLo(IO_t io)
{
    UNUSED(io);
}

void IOInitGlobal(void)
{
}

// The only pin the simulator has: the buzzer's (target.h)
static ioRec_t beeperPin;
static bool pinHigh;
static void wasmBuzzerPin(void);

void IOWrite(IO_t io, bool hi)
{
    if (io == &beeperPin) {
        pinHigh = hi;
        wasmBuzzerPin();
    }
}

void IOToggle(IO_t io)
{
    if (io == &beeperPin) {
        pinHigh = !pinHigh;
        wasmBuzzerPin();
    }
}

IO_t IOGetByTag(ioTag_t tag)
{
    return tag && tag == IO_TAG(BEEPER_PIN) ? &beeperPin : NULL;
}

bool usbCableIsInserted(void)
{
    return false;
}

bool usbCableIsActive(void)
{
    return false;
}

void EXTIInit(void)
{
}

void uartPinConfigure(const serialPinConfig_t *pSerialPinConfig)
{
    UNUSED(pSerialPinConfig);
}

// ---------------------------------------------------------------------------
// Page interface
// ---------------------------------------------------------------------------

#define RAD2DEG (180.0 / M_PI)
#define ACC_SCALE (256 / 9.80665)
#define GYRO_SCALE (16.4)

// The latest IMU sample, in sensor units. A real gyro produces a new sample
// at its own rate whatever the physics does, so the sample is held and given
// to the driver again each time the gyro task has read it.
static int16_t heldGyro[3];
static int16_t heldAcc[3];
static bool haveImu = false;

static int16_t toSensor(double value)
{
    return (int16_t)constrain(lrint(value), -32767, 32767);
}

// Gyro: rad/s, accelerometer: m/s^2 specific force, both in the FRD sensor
// frame (X forward, Y right, Z down) like the Gazebo bridge. The attitude
// quaternion (w, x, y, z) is body to world in NWU and feeds the virtual mag.
EMSCRIPTEN_KEEPALIVE void bf_set_imu(double gx, double gy, double gz,
                                     double ax, double ay, double az,
                                     double qw, double qx, double qy, double qz)
{
    const double rpy[3] = { gx, gy, gz };
    double roll, pitch, yaw;
    sitlGyroBodyFromSim(rpy, &roll, &pitch, &yaw);
    heldGyro[0] = toSensor(roll * GYRO_SCALE * RAD2DEG);
    heldGyro[1] = toSensor(pitch * GYRO_SCALE * RAD2DEG);
    heldGyro[2] = toSensor(yaw * GYRO_SCALE * RAD2DEG);

    // FRD -> NWU: keep X, negate Y and Z (see sitlAccBodyFromSim, Gazebo case)
    heldAcc[0] = toSensor(ax * ACC_SCALE);
    heldAcc[1] = toSensor(-ay * ACC_SCALE);
    heldAcc[2] = toSensor(-az * ACC_SCALE);
    haveImu = true;

#if defined(USE_VIRTUAL_MAG)
    {
        // Synthetic earth field in NWU, as in sitl.c
        const double fieldN = 2046.8;
        const double fieldW = -71.5;
        const double fieldU = -3547.2;
        const double r00 = 1.0 - 2.0 * (qy * qy + qz * qz);
        const double r01 = 2.0 * (qx * qy - qw * qz);
        const double r02 = 2.0 * (qx * qz + qw * qy);
        const double r10 = 2.0 * (qx * qy + qw * qz);
        const double r11 = 1.0 - 2.0 * (qx * qx + qz * qz);
        const double r12 = 2.0 * (qy * qz - qw * qx);
        const double r20 = 2.0 * (qx * qz - qw * qy);
        const double r21 = 2.0 * (qy * qz + qw * qx);
        const double r22 = 1.0 - 2.0 * (qx * qx + qy * qy);
        virtualMagSet(toSensor(r00 * fieldN + r10 * fieldW + r20 * fieldU),
                      toSensor(r01 * fieldN + r11 * fieldW + r21 * fieldU),
                      toSensor(r02 * fieldN + r12 * fieldW + r22 * fieldU));
    }
#else
    UNUSED(qw);
    UNUSED(qx);
    UNUSED(qy);
    UNUSED(qz);
#endif
}

// Barometer: altitude in metres above the take-off point
EMSCRIPTEN_KEEPALIVE void bf_set_baro(double altitudeM)
{
    const double pressure = 101325.0 * pow(1.0 - 2.25577e-5 * altitudeM, 5.25588);
    virtualBaroSet((int32_t)pressure, 2500);
}

static void feedImu(void)
{
    if (!haveImu) {
        return;
    }
    if (virtualGyroDev && !virtualGyroDev->dataReady) {
        virtualGyroSet(virtualGyroDev, heldGyro[0], heldGyro[1], heldGyro[2]);
    }
    if (virtualAccDev && !virtualAccDev->dataReady) {
        virtualAccSet(virtualAccDev, heldAcc[0], heldAcc[1], heldAcc[2]);
    }
}

// Battery: what the FC's ADC pins read. VBAT is the battery voltage behind a
// 10k:1k divider, the current sensor gives 10 mV per amp (target.h); the ADC
// is 12 bits over 3.3 V. Betaflight's battery monitor does the rest (scales,
// filters, cell count, warnings, mAh drawn).
#define ADC_FULL_SCALE      4095.0
#define ADC_VREF_V          3.3
#define VBAT_DIVIDER        11.0
#define CURRENT_V_PER_A     0.010
static uint16_t adcRaw[ADC_SOURCE_COUNT];

static uint16_t adcFromPinVolts(double volts)
{
    return (uint16_t)constrain(lrint(volts / ADC_VREF_V * ADC_FULL_SCALE), 0, (long)ADC_FULL_SCALE);
}

EMSCRIPTEN_KEEPALIVE void bf_set_battery(double volts, double amps)
{
    adcRaw[ADC_BATTERY] = adcFromPinVolts(volts / VBAT_DIVIDER);
    adcRaw[ADC_CURRENT] = adcFromPinVolts(amps * CURRENT_V_PER_A);
}

void adcInit(const struct adcConfig_s *config)
{
    UNUSED(config);
}

uint16_t adcGetValue(adcSource_e source)
{
    return (source >= 0 && source < ADC_SOURCE_COUNT) ? adcRaw[source] : 0;
}

// RC: the page writes up to SIMULATOR_MAX_RC_CHANNELS values (1000-2000 us,
// AETR1234 order by default) into this buffer, then commits them
static uint16_t rcBuffer[SIMULATOR_MAX_RC_CHANNELS];

EMSCRIPTEN_KEEPALIVE uint16_t *bf_rc_buffer(void)
{
    return rcBuffer;
}

EMSCRIPTEN_KEEPALIVE void bf_rc_commit(int channelCount)
{
    rxUpdateUdpChannels(rcBuffer, (uint8_t)constrain(channelCount, 0, SIMULATOR_MAX_RC_CHANNELS));
}

EMSCRIPTEN_KEEPALIVE float *bf_motor_buffer(void)
{
    return wasmMotorOut;
}

// Motors on the motor device, whatever the protocol (PWM here, DShot in dshot_wasm.c)
EMSCRIPTEN_KEEPALIVE int bf_motor_count(void)
{
    return motorDeviceCount();
}

// ---------------------------------------------------------------------------
// Sounds: the beeper and the ESCs' DShot beacons, as timed events the page
// plays through the quad's sound (a frame of the page can hold many beeps).
// Each event: firmware time (us), tone (Hz, 0 = off), source (0: the beeper,
// as Betaflight drives it; 1: the ESCs' own beacon tone, dshot_wasm.c). The
// page just plays tones: what a beep means and how it's timed is all here.
// ---------------------------------------------------------------------------
#define SOUND_EVENTS 64
static uint32_t soundEvents[SOUND_EVENTS * 3];
static uint32_t soundEventCount; // ever written; the page keeps its own read count

void wasmSoundEvent(uint32_t hz, uint32_t source)
{
    uint32_t *e = &soundEvents[(soundEventCount % SOUND_EVENTS) * 3];
    e[0] = micros();
    e[1] = hz;
    e[2] = source;
    soundEventCount++;
}

EMSCRIPTEN_KEEPALIVE uint32_t *bf_sound_events(void)
{
    return soundEvents;
}

EMSCRIPTEN_KEEPALIVE uint32_t bf_sound_event_count(void)
{
    return soundEventCount;
}

static uint16_t beeperHz;
static bool beeperOn;

// The buzzer on the beeper pin: an active buzzer, which sounds its own tone
// whenever it's powered. Which pin level powers it is the board's wiring
// (beeper_inversion). Betaflight decides when; the buzzer only has a pitch.
#define BUZZER_HZ 2700
static bool buzzerOn;
static void wasmBuzzerPin(void)
{
    const bool on = beeperDevConfig()->isInverted ? pinHigh : !pinHigh;
    if (on != buzzerOn) {
        buzzerOn = on;
        wasmSoundEvent(on ? BUZZER_HZ : 0, 0);
    }
}

// A PWM buzzer instead (beeper_frequency, on boards with a timer on the pin):
// Betaflight sets the tone itself

void beeperPwmInit(const ioTag_t tag, uint16_t frequency)
{
    UNUSED(tag);
    // a new tone while sounding (a tune) takes effect at once, as on a timer's PWM
    if (beeperOn && frequency != beeperHz) {
        wasmSoundEvent(frequency, 0);
    }
    beeperHz = frequency;
}

void pwmWriteBeeper(bool on)
{
    if (on != beeperOn) {
        beeperOn = on;
        wasmSoundEvent(on ? beeperHz : 0, 0);
    }
}

void pwmToggleBeeper(void)
{
    pwmWriteBeeper(!beeperOn);
}

EMSCRIPTEN_KEEPALIVE int bf_is_armed(void)
{
    return ARMING_FLAG(ARMED) ? 1 : 0;
}

EMSCRIPTEN_KEEPALIVE uint32_t bf_arming_disable_flags(void)
{
    return (uint32_t)getArmingDisableFlags();
}

EMSCRIPTEN_KEEPALIVE const char *bf_arming_disable_flag_name(int bit)
{
    if (bit < 0 || bit >= ARMING_DISABLE_FLAGS_COUNT) {
        return "";
    }
    return getArmingDisableFlagName((armingDisableFlags_e)(1u << bit));
}

EMSCRIPTEN_KEEPALIVE uint8_t *bf_eeprom_ptr(void)
{
    return eepromData;
}

EMSCRIPTEN_KEEPALIVE int bf_eeprom_size(void)
{
    return (int)sizeof(eepromData);
}

EMSCRIPTEN_KEEPALIVE double bf_time_us(void)
{
    return (double)simTimeNs / 1000.0;
}

// Boot the firmware: the same sequence as main(), without the endless loop
EMSCRIPTEN_KEEPALIVE void bf_init(void)
{
#if SERIAL_PORT_COUNT > 0
    printfSerialInit();
#endif
    systemInit();
    initPhase1();
    initPhase2();
    initPhase3();
    printf("[WASM] ready\n");
}

// Run the firmware until its clock reaches targetUs. Returns the clock.
EMSCRIPTEN_KEEPALIVE double bf_run_until_us(double targetUs)
{
    const uint64_t targetNs = (uint64_t)(targetUs * 1000.0);
    while (simTimeNs < targetNs) {
        feedImu();
        const uint64_t before = simTimeNs;
        scheduler();
        if (simTimeNs == before) {
            simTimeNs += CYCLE_POLL_NS;
        }
    }
    return bf_time_us();
}
