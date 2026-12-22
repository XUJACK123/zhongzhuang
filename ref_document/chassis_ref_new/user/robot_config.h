#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H
#include "algorithm/model/model.h"

/* Legacy raw exports do not carry a profile header. */
#ifndef RL_PROFILE_MODEL_VERSION
#define RL_PROFILE_MODEL_VERSION 100U
#define RL_PROFILE_HAS_GETUP 0
#define RL_PROFILE_ALLOW_REVERSE 0
#define RL_PROFILE_WHEEL_RADIUS_M 0.055f
#define RL_PROFILE_HEIGHT_COMMAND_M 0.10f
#define RL_PROFILE_FORWARD_CAP_M_S 0.15f
#define RL_PROFILE_YAW_CAP_RAD_S 0.30f
#define RL_PROFILE_GETUP_TIMEOUT_MS 5000U
#define RL_PROFILE_HANDOFF_REANCHOR 0
#define RL_PROFILE_ENTRY_SPEED_M_S 0.08f
#define RL_PROFILE_BLEND_SPEED_M_S 0.08f
#endif

/* Physical wiring confirmed 2026-11-13. Policy order is RIGHT first.
 * ID2/ID3 may coexist: DM feedback 0x30x, DJI feedback 0x20x.
 * ROBOT_ENABLE_OUTPUT is the single output master switch; the flags below it
 * record what has actually been verified and no longer gate the motors. */
/* User-authorized supported startup trial. */
#define ROBOT_ENABLE_OUTPUT 1
#if defined(ROBOT_HISTORY_GETUP)
#undef ROBOT_ENABLE_OUTPUT
#if ROBOT_HISTORY_GETUP_OUTPUT == 1
#define ROBOT_ENABLE_OUTPUT 1
#elif ROBOT_HISTORY_GETUP_OUTPUT == 0
#define ROBOT_ENABLE_OUTPUT 0
#else
#error "Set ROBOT_HISTORY_GETUP_OUTPUT to 0 or 1"
#endif
#define ROBOT_STAND_ENTRY_ONLY 0
#undef RL_PROFILE_GETUP_TIMEOUT_MS
#define RL_PROFILE_GETUP_TIMEOUT_MS 12000U
#undef RL_PROFILE_WHEEL_RADIUS_M
#define RL_PROFILE_WHEEL_RADIUS_M 0.05570423008216337f
#define ROBOT_SEATED_ENTRY_Q {0x1.9a939d17af13dp+1f, -0x1.4dd98146ea3cdp+1f, -0x1.ef5fe00000000p-7f, -0x1.9c9342ba75978p+1f, 0x1.4a79ca5d1a20fp+1f, 0x1.80fbc80000000p-5f}
#elif defined(ROBOT_SEATED_SUPPORTED)
#define ROBOT_STAND_ENTRY_ONLY 0
#elif defined(RL_PROFILE_SEATED_SHADOW)
#undef ROBOT_ENABLE_OUTPUT
#define ROBOT_ENABLE_OUTPUT 0
#define ROBOT_STAND_ENTRY_ONLY 0
#else
#define ROBOT_STAND_ENTRY_ONLY 1 /* operator places and supports the robot for entry */
#endif
#define ROBOT_STAND_ENTRY_JOINT_TOL_RAD 0.7853981634f /* 45 deg, supported entry trial */
#define ROBOT_STAND_ENTRY_TILT_RAD 0.2617993878f /* 15 deg, supported entry trial */
#define ROBOT_STAND_ENTRY_DWELL_MS 500U
#ifdef ROBOT_SEATED_SUPPORTED
#define ROBOT_SUPPORTED_TRIAL_MS 0U
#define ROBOT_SUPPORTED_SOFTWARE_TRIGGER 0
#ifdef ROBOT_BOARD_FIELD_SEATED
#define ROBOT_SEATED_TOTAL_MS 1200U
#elif defined(ROBOT_BOARD_FIELD_STAND)
#define ROBOT_SEATED_TOTAL_MS 1800U
#else
#define ROBOT_SEATED_TOTAL_MS 25000U
#endif
#else
#define ROBOT_SUPPORTED_TRIAL_MS 400U /* bounded supported diagnostic run; 0 disables extra guard */
#define ROBOT_SUPPORTED_SOFTWARE_TRIGGER 1 /* real S1 middle arms; one fresh software token starts one trial */
#endif
#define ROBOT_MOTOR_CALIBRATED 1
#define ROBOT_IMU_FRAME_VERIFIED 1
#define ROBOT_POLICY_CONTRACT_VERIFIED 0
#define ROBOT_ODOMETRY_VERIFIED 0

#define ROBOT_CONTROL_MS 2U
#define ROBOT_POLICY_MS 10U /* actor 10ms, estimator 5ms, external PD 2ms */
#ifdef ROBOT_HISTORY_GETUP
#define ROBOT_CONTROL_VERSION 0x20261122U
#ifdef ROBOT_CONTINUOUS_STANDING
#undef ROBOT_CONTROL_VERSION
#define ROBOT_CONTROL_VERSION 0x20261127U
#endif
#ifdef ROBOT_BOARD_FIELD_STAND
#undef ROBOT_CONTROL_VERSION
#define ROBOT_CONTROL_VERSION 0xB2611129U
#endif
#ifdef ROBOT_BOARD_FIELD_SEATED
#undef ROBOT_CONTROL_VERSION
#define ROBOT_CONTROL_VERSION 0xB2621129U
#endif
#ifdef ROBOT_HERO_CLOSED_LOOP
#undef ROBOT_CONTROL_VERSION
#ifdef ROBOT_HERO_GAIN1
#if ROBOT_ENABLE_OUTPUT || ROBOT_HISTORY_GETUP_OUTPUT || ROBOT_POLICY_MS != 10U || ROBOT_CONTROL_MS != 2U
#error "Gain1 requires 10 ms policy, 2 ms control and shadow only"
#endif
#define ROBOT_CONTROL_VERSION 0xB1212008U
#else
#define ROBOT_CONTROL_VERSION 0xB3084002U
#endif
#endif
#else
#define ROBOT_CONTROL_VERSION 0x20261120U /* refresh clock after IRQ snapshots; not a date */
#endif
#define ROBOT_MODEL_VERSION RL_PROFILE_MODEL_VERSION
#define ROBOT_FEEDBACK_TIMEOUT_MS 30U
#define ROBOT_REMOTE_TIMEOUT_MS 100U
#define ROBOT_IMU_TIMEOUT_MS 5U
#define ROBOT_ARM_HOLD_MS 300U
#define ROBOT_ENABLE_TIMEOUT_MS 500U
#define ROBOT_MAX_TILT_RAD 0.70f
#define ROBOT_MAX_TEMPERATURE_C 75U
#ifdef ROBOT_HERO_CLOSED_LOOP
/* Hero front/back motor-shaft cap from the measured controller. */
#define ROBOT_LEG_TORQUE_CAP_NM 44.0f
#else
#define ROBOT_LEG_TORQUE_CAP_NM 20.0f
#endif
/* HERO 2026-11-26 recorded deep flexion, rechecked from both raw SWD views.
 * Field-travel candidate, not an independently measured mechanical stop. */
#define ROBOT_LEFT_KNEE_UPPER_RAD 3.770f
#define ROBOT_WHEEL_TORQUE_CAP_NM 2.0f
#define ROBOT_DM_KT_NM_A 1.261575f /* DM8009J_test actual group-mode conversion */
#define ROBOT_DM_CURRENT_FULL_SCALE_A 41.044776f
#define ROBOT_WHEEL_GEAR_RATIO 15.88f /* actual gearbox confirmed 2026-11-13 */
#define ROBOT_WHEEL_KT_NM_A (0.3f * ROBOT_WHEEL_GEAR_RATIO / (3591.0f / 187.0f))
#define ROBOT_REMOTE_MAX_FORWARD RL_PROFILE_FORWARD_CAP_M_S
#define ROBOT_REMOTE_MAX_YAW RL_PROFILE_YAW_CAP_RAD_S
#define ROBOT_WHEEL_RADIUS_M RL_PROFILE_WHEEL_RADIUS_M
#define ROBOT_REFERENCE_MAX_ERROR_M 0.40f
#define ROBOT_ODOMETRY_RESIDUAL_M_S 0.30f
#define ROBOT_WHEEL_PREDICTION_ACCEL_RAD_S2 100.0f /* wheel-axis uncertainty bound, pending measurement */
#define ROBOT_IMU_ADAPTIVE 1
#define ROBOT_HEIGHT_COMMAND_M RL_PROFILE_HEIGHT_COMMAND_M /* bottom clearance */

/* Raw encoder -> canonical output arm at a surveyed reference pose.
 * canonical = arm_at_reference + sign * unwrap(raw - encoder_at_reference).
 * Surveyed with external support on 2026-11-13; repeatability remains to measure.
 * Stored reference selects initial alpha branch in (-2pi,0).
 * Wheels are rotor encoder angles / 15.88, no DM gearbox division. */
#ifdef ROBOT_FIELD_WHEEL_FORWARD_1128
/* Marked hand-turn and forward wheel roll observed on 2026-11-28. */
#define ROBOT_RIGHT_WHEEL_ENCODER_SIGN 1
#define ROBOT_LEFT_WHEEL_ENCODER_SIGN -1
#else
#define ROBOT_RIGHT_WHEEL_ENCODER_SIGN -1
#define ROBOT_LEFT_WHEEL_ENCODER_SIGN 1
#endif
#ifdef ROBOT_HISTORY_GETUP
#define ROBOT_ENCODER_SIGNS {-1, -1, ROBOT_RIGHT_WHEEL_ENCODER_SIGN, 1, 1, ROBOT_LEFT_WHEEL_ENCODER_SIGN}
#define ROBOT_ENCODER_REFERENCE_RAD {0x1.032e6fd4ff110p-1f, 0x1.c13f6c8242a61p-3f, 0.1742633086f, 0x1.a13e2674f3d4ap+1f, 0x1.4622f7637cb13p+2f, 0.1278478320f}
#define ROBOT_ARM_REFERENCE_RAD {0x1.99fcd133b57acp+1f, 0x1.08e5465580df4p+1f, 0.0000000000f, 0x1.9c47dcc878cb0p+1f, 0x1.0ec05ff44bdb8p+1f, 0.0000000000f}
#else
#define ROBOT_ENCODER_SIGNS {-1, 1, ROBOT_RIGHT_WHEEL_ENCODER_SIGN, 1, 1, ROBOT_LEFT_WHEEL_ENCODER_SIGN}
#define ROBOT_ENCODER_REFERENCE_RAD {2.7511945431f, 2.4643401357f, 0.1742633086f, 1.0385049934f, 2.8731460157f, 0.1278478320f}
#define ROBOT_ARM_REFERENCE_RAD {3.1500981078f, 1.5822922061f, 0.0000000000f, 3.1500981078f, 1.5822922061f, 0.0000000000f}
#endif

/* Chip -> policy body, x forward, y left, z up. Direction checked with
 * level/nose-up/left-roll and one full left turn; dynamic drift pending. */
#define ROBOT_IMU_ROTATION {{-1,0,0}, {0,-1,0}, {0,0,1}}
#endif
