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
/* Jumping State Tracker Onboard (JSTO), see jumping_state.h. */
#include <string.h>
#include "jumping_state.h"
#include "quatcompress.h"
#include "log.h"
#include "param.h"

static uint32_t compressQuaternion(const quaternion_t *q)
{
  const float v[4] = {q->x, q->y, q->z, q->w};
  return quatcompress(v);
}

void jumpingStateInit(jumpingState_t *js)
{
  memset(js, 0, sizeof(*js));
  js->accZThreshold = JUMPING_STATE_DEFAULT_ACC_Z;
  js->debounce = JUMPING_STATE_DEFAULT_DEBOUNCE;
}

void jumpingStateUpdate(jumpingState_t *js, const Axis3f *acc, const Axis3f *gyro,
                        const quaternion_t *q, uint32_t tick)
{
  // 1. raw state of this sample: 1 if acc.z is above the threshold (stance), else 0 (air)
  uint8_t rawState = 0;
  if (acc->z > js->accZThreshold) {
    rawState = 1;
  }

  // count how many samples in a row have this raw state, and remember the first of them
  if (rawState != js->rawState) {
    js->rawState = rawState;
    js->rawCount = 0;
    js->rawFirstTick = tick;
    js->rawFirstQ = *q;
    js->rawGyroSum.x = 0.0f;
    js->rawGyroSum.y = 0.0f;
    js->rawGyroSum.z = 0.0f;
  }
  js->rawCount++;
  js->rawGyroSum.x += gyro->x;
  js->rawGyroSum.y += gyro->y;
  js->rawGyroSum.z += gyro->z;

  // 2. debounce: the jumping state follows the raw state once it has lasted `debounce` samples
  js->jumpingStateOld = js->jumpingState;
  if (js->rawCount >= js->debounce) {
    js->jumpingState = js->rawState;
  }

  // 3. step: landing, takeoff or stance
  if (js->jumpingState && !js->jumpingStateOld) {
    // landing, at the first sample above the threshold
    js->hops++;
    js->edgeTick = js->rawFirstTick;
    js->edgeQ = compressQuaternion(&js->rawFirstQ);
    js->landQ = js->edgeQ;

    // the stance starts at that sample
    js->stanceGyroSum = js->rawGyroSum;
    js->stanceCount = js->rawCount;
  }
  else if (!js->jumpingState && js->jumpingStateOld) {
    // takeoff, at the first sample below the threshold
    js->edgeTick = js->rawFirstTick;
    js->edgeQ = compressQuaternion(&js->rawFirstQ);
    js->takeoffQ = js->edgeQ;

    // the stance ended before that sample: add this sample, remove the debounce samples
    js->stanceGyroSum.x += gyro->x - js->rawGyroSum.x;
    js->stanceGyroSum.y += gyro->y - js->rawGyroSum.y;
    js->stanceGyroSum.z += gyro->z - js->rawGyroSum.z;
    js->stanceCount += 1 - js->rawCount;

    // mean gyro and length of the stance
    if (js->stanceCount > 0) {
      js->gyroMean.x = js->stanceGyroSum.x / js->stanceCount;
      js->gyroMean.y = js->stanceGyroSum.y / js->stanceCount;
      js->gyroMean.z = js->stanceGyroSum.z / js->stanceCount;
    }
    js->stanceSamples = js->stanceCount < UINT16_MAX ? (uint16_t)js->stanceCount : UINT16_MAX;
  }
  else if (js->jumpingState) {
    // stance: add up the gyro (short dips below the threshold are still stance)
    js->stanceGyroSum.x += gyro->x;
    js->stanceGyroSum.y += gyro->y;
    js->stanceGyroSum.z += gyro->z;
    js->stanceCount++;
  }
}

// Firmware instance, updated by stabilizer.c
static jumpingState_t jsto = {
  .accZThreshold = JUMPING_STATE_DEFAULT_ACC_Z,
  .debounce = JUMPING_STATE_DEFAULT_DEBOUNCE,
};

void jumpingStateStep(const sensorData_t *sensors, const state_t *state, uint32_t tick)
{
  jumpingStateUpdate(&jsto, &sensors->acc, &sensors->gyro, &state->attitudeQuaternion, tick);
}

/**
 * Jumping state tracker onboard, see jumping_state.h
 */
LOG_GROUP_START(jsto)
/**
 * @brief 0 air, 1 stance
 */
LOG_ADD(LOG_UINT8, state, &jsto.jumpingState)
/**
 * @brief Landings
 */
LOG_ADD(LOG_UINT16, hops, &jsto.hops)
/**
 * @brief Time (ms, clock of the log timestamps) of the last landing or takeoff
 */
LOG_ADD(LOG_UINT32, tEdge, &jsto.edgeTick)
/**
 * @brief Attitude at the last landing or takeoff, compressed (quatcompress.h)
 */
LOG_ADD(LOG_UINT32, qEdge, &jsto.edgeQ)
/**
 * @brief Attitude at the last landing, compressed
 */
LOG_ADD(LOG_UINT32, qLand, &jsto.landQ)
/**
 * @brief Attitude at the last takeoff, compressed
 */
LOG_ADD(LOG_UINT32, qTake, &jsto.takeoffQ)
/**
 * @brief Mean gyro x (deg/s) of the last stance
 */
LOG_ADD(LOG_FLOAT, Ox, &jsto.gyroMean.x)
/**
 * @brief Mean gyro y (deg/s) of the last stance
 */
LOG_ADD(LOG_FLOAT, Oy, &jsto.gyroMean.y)
/**
 * @brief Mean gyro z (deg/s) of the last stance
 */
LOG_ADD(LOG_FLOAT, Oz, &jsto.gyroMean.z)
/**
 * @brief Samples (1 kHz) of the last stance
 */
LOG_ADD(LOG_UINT16, nStance, &jsto.stanceSamples)
LOG_GROUP_STOP(jsto)

/**
 * Jumping state tracker onboard, see jumping_state.h
 */
PARAM_GROUP_START(jsto)
/**
 * @brief Stance while acc.z (g) is above this (default 2.0)
 */
PARAM_ADD(PARAM_FLOAT, accZ, &jsto.accZThreshold)
/**
 * @brief Debounce: samples (1 kHz) in a row to accept a landing or takeoff; 0 or 1: none (default 5)
 */
PARAM_ADD(PARAM_UINT16, nDeb, &jsto.debounce)
PARAM_GROUP_STOP(jsto)
