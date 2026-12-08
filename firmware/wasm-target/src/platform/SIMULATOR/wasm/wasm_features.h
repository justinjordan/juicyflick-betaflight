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

// Included before every source file of the WASM build (-include, see WASM.mk).
//
// Simulator builds leave out the filters a real flight controller uses
// against motor noise, because SITL has no motor noise and no ESCs:
//  - common_post.h turns the dynamic notch off for every simulator (its note
//    about arm_math is out of date: the notch now runs on Betaflight's own
//    SDFT, plain C);
//  - the RPM filter, dynamic idle and bidirectional DShot need DShot, which
//    common_pre.h only enables for hardware.
// The WASM sim does have motor noise (the page simulates gyro vibration) and
// simulates the ESCs (wasm/dshot_wasm.c: DShot in, eRPM telemetry out), so it
// turns them back on here. Defined after platform.h has run, so the defaults
// in common_pre.h / common_post.h stay as they are for every other target.

#pragma once

#include "platform.h"

#define USE_DSHOT
#define USE_DSHOT_TELEMETRY
#define USE_DSHOT_TELEMETRY_STATS
#define USE_RPM_FILTER
#define USE_DYN_IDLE
#define USE_DYN_NOTCH_FILTER

// DShot code uses ATOMIC_BLOCK (build/atomic.h), which needs the MCU's
// interrupt priority mask. WebAssembly here is one thread with no interrupts,
// so a critical section has nothing to hold off: no-ops, as on the ESP32
// bring-up targets.
#define PLATFORM_CUSTOM_BASEPRI_NB
__attribute__((always_inline)) static inline void __set_BASEPRI(uint32_t basePri) { (void)basePri; }
__attribute__((always_inline)) static inline uint32_t __get_BASEPRI(void) { return 0; }
__attribute__((always_inline)) static inline void __set_BASEPRI_MAX(uint32_t basePri) { (void)basePri; }
__attribute__((always_inline)) static inline void __set_BASEPRI_nb(uint32_t basePri) { (void)basePri; }
__attribute__((always_inline)) static inline void __set_BASEPRI_MAX_nb(uint32_t basePri) { (void)basePri; }
