/****************************************************************************
 *
 *   Copyright (c) 2026 DroneSim / PX4 Contributors. All rights reserved.
 *
 ****************************************************************************/

/**
 * Vectored quadrotor nominal vehicle mass
 *
 * Used to compute the vertical force protection tolerance (2% of m*g).
 *
 * @unit kg
 * @min 0.2
 * @max 20.0
 * @decimal 3
 * @increment 0.05
 * @group Control Allocation
 */
PARAM_DEFINE_FLOAT(CA_VEC_MASS, 1.5f);

/**
 * Per-motor maximum thrust
 *
 * Physical maximum thrust [N] of each motor at 100% throttle.
 * Total force normalization scale is 4 * CA_VEC_T_MAX.
 *
 * @unit N
 * @min 1.0
 * @max 100.0
 * @decimal 2
 * @increment 0.5
 * @group Control Allocation
 */
PARAM_DEFINE_FLOAT(CA_VEC_T_MAX, 6.5f);

/**
 * Motor thrust-to-throttle curve exponent
 *
 * Maps normalized throttle u in [0, 1] to thrust via T = T_max * u^p,
 * inverted as u = (T / T_max)^(1 / p). Use 1.0 for linear, ~1.5-2.0 for typical EDF/prop.
 *
 * @min 0.5
 * @max 3.0
 * @decimal 2
 * @increment 0.05
 * @group Control Allocation
 */
PARAM_DEFINE_FLOAT(CA_VEC_THR_POW, 1.0f);

/**
 * Maximum tilt servo deflection angle
 *
 * Symmetric mechanical hinge limit [deg] for all four tilt servos.
 *
 * @unit deg
 * @min 5.0
 * @max 60.0
 * @decimal 1
 * @increment 1.0
 * @group Control Allocation
 */
PARAM_DEFINE_FLOAT(CA_VEC_TILT_MAX, 45.0f);

/**
 * Tilt servo direction inversion bitmask
 *
 * Bit 0..3 inverts servo 1..4 sign relative to positive right-hand rotation about each radial arm axis.
 *
 * @min 0
 * @max 15
 * @bit 0 Invert Servo 1
 * @bit 1 Invert Servo 2
 * @bit 2 Invert Servo 3
 * @bit 3 Invert Servo 4
 * @group Control Allocation
 */
PARAM_DEFINE_INT32(CA_VEC_SRV_REV, 0);

/**
 * Tilt servo 1 mechanical neutral trim
 *
 * @unit deg
 * @min -15.0
 * @max 15.0
 * @decimal 1
 * @group Control Allocation
 */
PARAM_DEFINE_FLOAT(CA_VEC_SRV_TR0, 0.0f);

/**
 * Tilt servo 2 mechanical neutral trim
 *
 * @unit deg
 * @min -15.0
 * @max 15.0
 * @decimal 1
 * @group Control Allocation
 */
PARAM_DEFINE_FLOAT(CA_VEC_SRV_TR1, 0.0f);

/**
 * Tilt servo 3 mechanical neutral trim
 *
 * @unit deg
 * @min -15.0
 * @max 15.0
 * @decimal 1
 * @group Control Allocation
 */
PARAM_DEFINE_FLOAT(CA_VEC_SRV_TR2, 0.0f);

/**
 * Tilt servo 4 mechanical neutral trim
 *
 * @unit deg
 * @min -15.0
 * @max 15.0
 * @decimal 1
 * @group Control Allocation
 */
PARAM_DEFINE_FLOAT(CA_VEC_SRV_TR3, 0.0f);

/**
 * Vehicle center of mass X offset in body FRD frame
 *
 * @unit m
 * @min -0.2
 * @max 0.2
 * @decimal 3
 * @group Control Allocation
 */
PARAM_DEFINE_FLOAT(CA_VEC_COM_X, 0.0f);

/**
 * Vehicle center of mass Y offset in body FRD frame
 *
 * @unit m
 * @min -0.2
 * @max 0.2
 * @decimal 3
 * @group Control Allocation
 */
PARAM_DEFINE_FLOAT(CA_VEC_COM_Y, 0.0f);

/**
 * Vehicle center of mass Z offset in body FRD frame
 *
 * @unit m
 * @min -0.2
 * @max 0.2
 * @decimal 3
 * @group Control Allocation
 */
PARAM_DEFINE_FLOAT(CA_VEC_COM_Z, 0.0f);

/**
 * Roll torque scale (normalized to N*m)
 *
 * Converts normalized vehicle_torque_setpoint.xyz[0] to physical roll torque [N*m].
 *
 * @unit Nm
 * @min 0.1
 * @max 20.0
 * @decimal 2
 * @group Control Allocation
 */
PARAM_DEFINE_FLOAT(CA_VEC_TQ_R, 2.0f);

/**
 * Pitch torque scale (normalized to N*m)
 *
 * Converts normalized vehicle_torque_setpoint.xyz[1] to physical pitch torque [N*m].
 *
 * @unit Nm
 * @min 0.1
 * @max 20.0
 * @decimal 2
 * @group Control Allocation
 */
PARAM_DEFINE_FLOAT(CA_VEC_TQ_P, 2.0f);

/**
 * Yaw torque scale (normalized to N*m)
 *
 * Converts normalized vehicle_torque_setpoint.xyz[2] to physical yaw torque [N*m].
 *
 * @unit Nm
 * @min 0.05
 * @max 10.0
 * @decimal 2
 * @group Control Allocation
 */
PARAM_DEFINE_FLOAT(CA_VEC_TQ_Y, 0.5f);

/**
 * Vertical force allocation weight
 *
 * @min 1.0
 * @max 200.0
 * @decimal 1
 * @group Control Allocation
 */
PARAM_DEFINE_FLOAT(CA_VEC_W_Z, 30.0f);

/**
 * Roll/pitch torque allocation weight
 *
 * @min 1.0
 * @max 500.0
 * @decimal 1
 * @group Control Allocation
 */
PARAM_DEFINE_FLOAT(CA_VEC_W_RP, 100.0f);

/**
 * Yaw torque allocation weight
 *
 * @min 1.0
 * @max 500.0
 * @decimal 1
 * @group Control Allocation
 */
PARAM_DEFINE_FLOAT(CA_VEC_W_YAW, 60.0f);

/**
 * Lateral force soft-weight threshold
 *
 * @unit N
 * @min 1.0
 * @max 100.0
 * @decimal 1
 * @group Control Allocation
 */
PARAM_DEFINE_FLOAT(CA_VEC_LAT_LIM, 20.0f);

/**
 * Motor thrust command slew rate limit
 *
 * @min 20.0
 * @max 2000.0
 * @decimal 1
 * @group Control Allocation
 */
PARAM_DEFINE_FLOAT(CA_VEC_T_RATE, 500.0f);

/**
 * Tilt angle command slew rate limit
 *
 * @unit deg/s
 * @min 30.0
 * @max 720.0
 * @decimal 1
 * @group Control Allocation
 */
PARAM_DEFINE_FLOAT(CA_VEC_A_RATE, 180.0f);

/**
 * Estimated physical servo maximum slew rate (used when no encoder feedback)
 *
 * @unit deg/s
 * @min 30.0
 * @max 1000.0
 * @decimal 1
 * @group Control Allocation
 */
PARAM_DEFINE_FLOAT(CA_VEC_SRV_RATE, 240.0f);

/**
 * Estimated physical servo 1st-order time constant
 *
 * @unit s
 * @min 0.0
 * @max 0.2
 * @decimal 3
 * @group Control Allocation
 */
PARAM_DEFINE_FLOAT(CA_VEC_SRV_TAU, 0.02f);

/**
 * Estimated physical servo pure transport delay
 *
 * @unit s
 * @min 0.0
 * @max 0.1
 * @decimal 3
 * @group Control Allocation
 */
PARAM_DEFINE_FLOAT(CA_VEC_SRV_DLY, 0.01f);

/**
 * Nominal motor thrust rise time constant
 *
 * @unit s
 * @min 0.0
 * @max 0.2
 * @decimal 3
 * @group Control Allocation
 */
PARAM_DEFINE_FLOAT(CA_VEC_MOT_RISE, 0.02f);

/**
 * Nominal motor thrust fall time constant
 *
 * @unit s
 * @min 0.0
 * @max 0.2
 * @decimal 3
 * @group Control Allocation
 */
PARAM_DEFINE_FLOAT(CA_VEC_MOT_FALL, 0.03f);

/**
 * Tilt angle feedback source mode
 *
 * 0: Built-in servo dynamics estimator (for standard PWM servos without angle feedback)
 * 1: Reserved for external tilt angle sensor / smart servo feedback
 *
 * @value 0 Servo dynamics estimator
 * @value 1 External feedback (reserved)
 * @group Control Allocation
 */
PARAM_DEFINE_INT32(CA_VEC_FB_MODE, 0);
