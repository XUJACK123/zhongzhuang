#ifndef HISTORY_GETUP_H
#define HISTORY_GETUP_H

#include "rl.h"
#include "../startup_control.h"

#ifdef ROBOT_HERO_GAIN1
#include "gain1.h"
#endif

typedef struct {
#ifdef ROBOT_HERO_GAIN1
    Gain1 gain1;
#endif
    float rise_history[160], balance_history[155];
    float hidden[256], scratch[128];
    float anchor_xy[2], anchor_yaw, motion_origin[2];
    float previous_effort[6], target_q[6], target_qd[6], feedforward[6];
#ifdef ROBOT_HERO_CLOSED_LOOP
    float wheel_origin[2];
#endif
    float residual[6], policy_output[6], blend, parked_at;
    unsigned park_steps;
    bool observed, parked;
#ifdef ROBOT_CONTINUOUS_STANDING
    float cs_rise[6],cs_prefix[6],cs_hard[6],cs_standing[6];
    float cs_home[2],cs_knee_amplitude,cs_speed;
    float cs_entry_q[6],cs_entry_drive[6],cs_entry_xy[2],cs_entry_pitch;
    unsigned cs_count,cs_entry_tick;
    bool cs_started,cs_knee_decided,cs_supported;
#endif
} HistoryGetup;

typedef struct {
    float roll, pitch, yaw;
    float clearance, wheel_spread, lead, com_height;
} HistoryPose;

void history_getup_reset(HistoryGetup *s, const RlMeasurement *m);
void history_getup_anchor(HistoryGetup *s, const RlMeasurement *m);
bool history_getup_selftest(HistoryGetup *s);
bool history_getup_pose(const RlMeasurement *m, const float quat[4], HistoryPose *pose);
bool history_getup_ready(const RlMeasurement *m, const HistoryPose *pose, float confidence);
void history_getup_observe(HistoryGetup *s, const RlMeasurement *m, const HistoryPose *pose,
                           float confidence, bool realign, float elapsed);
bool history_getup_policy(HistoryGetup *s, const RlMeasurement *m, const HistoryPose *pose,
                          float confidence, float forward_world, bool realign,
                          float elapsed, StartupPhase phase);
bool history_getup_motor(HistoryGetup *s, const RlMeasurement *m, float ramp, float motor[6]);
#ifdef ROBOT_BOARD_FIELD_STAND
extern const uint32_t g_board_field_checkpoint_update;
bool history_getup_supported_pose(const RlMeasurement *m, const HistoryPose *pose);
uint32_t history_getup_hip_guard(const RlMeasurement *m);
#endif

#endif
