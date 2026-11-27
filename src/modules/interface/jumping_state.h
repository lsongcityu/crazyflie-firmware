/**
 *    ||          ____  _ __
 * +------+      / __ )(_) /_______________ _____  ___
 * | 0xBC |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * +------+    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *  ||  ||    /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * Crazyflie Firmware
 *
 * Copyright (C) 2011-2022 Bitcraze AB
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, in version 3.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see <http://www.gnu.org/licenses/>.
 *
 *
 */
/* Jumping State Tracker Onboard (JSTO): onboard transition detection for the hopper.
 *
 * jumping_state is 1 in stance phase and 0 in the air.
 * Added: a debounce. The raw state of each sample (acc.z above
 * the threshold or not) must last `debounce` samples in a row before jumping_state
 * follows it, and the landing/takeoff then gets the time and attitude of the first
 * of these samples.
 *
 * jumpingStateInit() and jumpingStateUpdate() use no FreeRTOS or driver calls (the
 * caller passes the time), so they also build on a PC, e.g. for the simulation.
 */
#ifndef JUMPING_STATE_H
#define JUMPING_STATE_H

#include <stdint.h>
#include "stabilizer_types.h"

#define JUMPING_STATE_DEFAULT_ACC_Z     2.0f  // g
#define JUMPING_STATE_DEFAULT_DEBOUNCE  5     // samples, 5 ms at 1 kHz

typedef struct {
  // settings
  float accZThreshold;      // g, in stance phase while acc.z is above it
  uint16_t debounce;        // samples in a row past the threshold to accept a change (0 or 1: no debounce)

  // jumping state (after the debounce): 0 air, 1 stance phase
  uint8_t jumpingState;
  uint8_t jumpingStateOld;  // of the previous sample
  uint16_t hops;            // landings

  // raw state of each sample (acc.z above the threshold or not), before the debounce
  uint8_t rawState;
  uint32_t rawCount;        // samples in a row with this raw state
  uint32_t rawFirstTick;    // time of the first of them
  quaternion_t rawFirstQ;   // attitude at the first of them
  Axis3f rawGyroSum;        // deg/s, gyro summed over them

  // stance
  Axis3f stanceGyroSum;     // deg/s, gyro summed over the stance
  uint32_t stanceCount;     // samples of the stance

  // last landing or takeoff
  uint32_t edgeTick;        // ms
  uint32_t edgeQ;           // attitude, compressed (quatcompress.h)

  // last hop
  uint32_t landQ;           // attitude at the landing, compressed
  uint32_t takeoffQ;        // attitude at the takeoff, compressed
  Axis3f gyroMean;          // deg/s, mean gyro of the stance (set at the takeoff)
  uint16_t stanceSamples;   // samples of the stance (set at the takeoff)
} jumpingState_t;

void jumpingStateInit(jumpingState_t *js);

// One sample: acc (g) and gyro (deg/s) in the body frame, the attitude estimate and the time (ms).
void jumpingStateUpdate(jumpingState_t *js, const Axis3f *acc, const Axis3f *gyro,
                        const quaternion_t *q, uint32_t tick);

// Firmware: updates the module's instance (param and log group "jsto"); call once per stabilizer loop.
void jumpingStateStep(const sensorData_t *sensors, const state_t *state, uint32_t tick);

#endif // JUMPING_STATE_H
