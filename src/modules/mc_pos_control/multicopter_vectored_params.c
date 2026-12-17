/****************************************************************************
 *
 *   Copyright (c) 2026 DroneSim / PX4 Contributors. All rights reserved.
 *
 ****************************************************************************/

/**
 * Enable vectored quadrotor independent force/attitude control
 *
 * When enabled, position control projects 3D world force directly to body FRD
 * thrust_body[3] using measured attitude and commands an independent body roll/pitch
 * attitude setpoint instead of tilting the airframe for horizontal translation.
 *
 * @boolean
 * @group Multicopter Position Control
 */
PARAM_DEFINE_INT32(MC_VEC_EN, 0);

/**
 * RC AUX channel for in-flight Conventional / Vectored emergency mode switch
 *
 * Assign a 2-pos or 3-pos switch (e.g. HotRC CH9 via RC_MAP_AUX2=9):
 * - Low (<= 0.25), unmapped (NaN), or RC lost: Safe Conventional Quadrotor mode
 *   (tilt-to-translate position control + servos locked to 0 deg + stock sequential desaturation)
 * - High (> 0.25) in Position/Offboard mode: Vectored 6-DOF control active
 * - Set to 0 to always engage vectored mode in Position/Offboard when MC_VEC_EN=1
 *
 * @value 0 Always vectored (no switch)
 * @value 1 AUX1
 * @value 2 AUX2
 * @value 3 AUX3
 * @value 4 AUX4
 * @value 5 AUX5
 * @value 6 AUX6
 * @group Multicopter Position Control
 */
PARAM_DEFINE_INT32(MC_VEC_MODE_SW, 2);

/**
 * RC AUX channel for right-stick translation/attitude mode switch
 *
 * Assign a 3-position switch (e.g. HotRC CH5 via RC_MAP_AUX1=5):
 * - Low  (< -0.5): Translation mode (right stick moves XY, body holds current roll/pitch)
 * - Mid  ([-0.5, 0.5]): Attitude adjust mode (XY holds position, right stick rate-integrates roll/pitch)
 * - High (>  0.5): One-key level reset (roll/pitch ramps back to 0) + translation mode
 *
 * @value 0 Disabled
 * @value 1 AUX1
 * @value 2 AUX2
 * @value 3 AUX3
 * @value 4 AUX4
 * @value 5 AUX5
 * @value 6 AUX6
 * @group Multicopter Position Control
 */
PARAM_DEFINE_INT32(MC_VEC_ATT_SW, 1);

/**
 * Vectored mode single-axis body roll/pitch limit
 *
 * @unit deg
 * @min 0.0
 * @max 30.0
 * @decimal 1
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(MC_VEC_ATT_MAX, 15.0f);

/**
 * Vectored mode combined |roll| + |pitch| limit
 *
 * @unit deg
 * @min 0.0
 * @max 45.0
 * @decimal 1
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(MC_VEC_ATT_SUM, 20.0f);

/**
 * Right-stick rate-integration speed for body roll/pitch adjustment
 *
 * @unit deg/s
 * @min 1.0
 * @max 45.0
 * @decimal 1
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(MC_VEC_ATT_RATE, 10.0f);

/**
 * Commanded body roll/pitch slew rate limit
 *
 * @unit deg/s
 * @min 1.0
 * @max 60.0
 * @decimal 1
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(MC_VEC_ATT_SLEW, 10.0f);

/**
 * Takeoff altitude above ground origin before enabling non-zero body tilt
 *
 * @unit m
 * @min 0.0
 * @max 2.0
 * @decimal 2
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(MC_VEC_TKO_HGT, 0.3f);

/**
 * Vectored mode maximum horizontal acceleration
 *
 * @unit m/s^2
 * @min 0.2
 * @max 6.0
 * @decimal 2
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(MC_VEC_ACC_XY, 1.0f);

/**
 * Vectored mode maximum vertical acceleration
 *
 * @unit m/s^2
 * @min 0.5
 * @max 8.0
 * @decimal 2
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(MC_VEC_ACC_Z, 3.0f);
