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
/* Shared Hopcopter control path extracted from stabilizer.c (c0791643).
 * No estimator, RTOS, hardware I/O or wall clock. Call once per 1 ms.
 */
#ifndef HOPCOPTER_CONTROLLER_H
#define HOPCOPTER_CONTROLLER_H
#include "stabilizer_types.h"
typedef struct {
  float idle_thrust;
  float attitude_control_limit;
  float kp_xy;
  float kp_xy_temp;
  float kp_z;
  float kp_z_temp;
  float norm_tau_omega_limit;
  float kd_xy;
  float kd_z;
  float tau_x_offset;
  float tau_y_offset;
  float tau_z_offset;
  float tau_x;
  float tau_y;
  float tau_z;
  float omega_x;
  float omega_y;
  float omega_z;
  float qw_desired;
  float qx_desired;
  float qy_desired;
  float qz_desired;
  float qw_desired_delay;
  float qx_desired_delay;
  float qy_desired_delay;
  float qz_desired_delay;
  uint32_t timestamp_setpoint;
  float external_loop_freq;
  int16_t flip_roll;
  float flip_thrust;
  float switch_angle;     // deg, latest roll angle where the brake starts
  uint8_t flip_state;     // 0: accelerate, 1: brake, 2: finished, the attitude controller is used
  float flip_end_rate;    // deg/s, the brake ends when the roll rate is below this value
  uint64_t flip_start_time; // us
  // [hopping] Yaw turn, for identifying the yaw inertia: started by the thrust setpoint yaw_turn_thrust,
  // yaw command yaw_turn for yaw_turn_time, then -yaw_turn for the same time. Uses flip_state and
  // flip_start_time like the flip.
  int16_t yaw_turn;       // mixer counts
  float yaw_turn_thrust;
  float yaw_turn_time;    // s, time of the acceleration, and of the brake after it
  // [hopping] Body-rate controller, used instead of the attitude controller when rate_control != 0.
  // Gains act on deg/s and give mixer counts, like kd_xy and kd_z.
  uint8_t rate_control;
  float rate_kp_xy;       // counts per deg/s of rate error
  float rate_kp_z;
  float rate_ki_xy;       // counts per deg of integrated rate error
  float rate_ki_z;
  float rate_kd_xy;       // counts per deg/s^2 of filtered gyro change
  float rate_kd_z;
  float rate_i_limit;     // counts, largest size of each integral term
  float rate_d_cutoff;    // Hz, low-pass of the gyro change used by the D terms
  float rate_max;         // deg/s, largest commanded rate
  float rate_desired[3];  // deg/s, commanded body rate x, y, z after the limit (for logging)
  float rate_integral[3]; // counts
  float rate_gyro_change[3]; // deg/s^2, filtered
  float rate_gyro_last[3];   // deg/s
} hopcopterController_t;
#define HOPCOPTER_CONTROLLER_INITIALIZER { \
  .idle_thrust = 1500.0f, \
  .attitude_control_limit = 1300.0f, \
  .kp_xy = 6000, \
  .kp_xy_temp = 6000, \
  .kp_z = 6000, \
  .kp_z_temp = 6000, \
  .norm_tau_omega_limit = 100.0f, \
  .kd_xy = 10, \
  .kd_z = 10, \
  .tau_x_offset = 0.0f, \
  .tau_y_offset = 0.0f, \
  .tau_z_offset = 0.0f, \
  .tau_x = 0.0f, \
  .tau_y = 0.0f, \
  .tau_z = 0.0f, \
  .omega_x = 0.0f, \
  .omega_y = 0.0f, \
  .omega_z = 0.0f, \
  .qw_desired = 1.0f, \
  .qx_desired = 0.0f, \
  .qy_desired = 0.0f, \
  .qz_desired = 0.0f, \
  .qw_desired_delay = 1.0f, \
  .qx_desired_delay = 0.0f, \
  .qy_desired_delay = 0.0f, \
  .qz_desired_delay = 0.0f, \
  .timestamp_setpoint = 0, \
  .external_loop_freq = 100.0f, \
  .flip_roll = 10000, \
  .flip_thrust = 1380, \
  .switch_angle = 270, \
  .flip_state = 0, \
  .flip_end_rate = 0.0f, \
  .flip_start_time = 0, \
  .yaw_turn = 5000, \
  .yaw_turn_thrust = 1390, \
  .yaw_turn_time = 0.15f, \
  .rate_control = 0, \
  .rate_kp_xy = 80.0f, \
  .rate_kp_z = 60.0f, \
  .rate_ki_xy = 0.0f, \
  .rate_ki_z = 0.0f, \
  .rate_kd_xy = 0.0f, \
  .rate_kd_z = 0.0f, \
  .rate_i_limit = 5000.0f, \
  .rate_d_cutoff = 40.0f, \
  .rate_max = 1800.0f, \
}
void hopcopterControllerInit(hopcopterController_t *context);
void hopcopterControllerStep(hopcopterController_t *context, control_t *control,
  const setpoint_t *setpoint, const sensorData_t *sensorData, const state_t *state);
#endif
