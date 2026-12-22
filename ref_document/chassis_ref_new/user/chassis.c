#include "chassis.h"
#include "board.h"
#include "fdcan.h"
#include "imu.h"
#include "imu_filter.h"
#include "telemetry.h"
#include "trial_trace.h"
#include "supported_trial.h"
#include "state_estimator.h"
#include "algorithm/model/model.h"
#include "robot_config.h"
#include "joint_guard.h"
volatile JointGuardDiagnostic g_joint_guard;
#ifdef ROBOT_HISTORY_GETUP
#include "algorithm/history_getup.h"
static HistoryGetup history_getup;
volatile uint32_t g_history_network_pair_us;
#ifdef ROBOT_BOARD_FIELD_STAND
volatile uint32_t g_board_field_pose_ready;
volatile float g_board_field_clearance_m;
#endif
#endif
#ifdef ROBOT_SEATED_SUPPORTED
#include "episode_trace.h"
#endif
#include <math.h>
#include <string.h>
ChassisDebug g_chassis;
RlController g_rl;
RlMeasurement g_measurement;
MotorBank g_motor_snapshot;
StartupControl g_startup;
EstimatorQuality g_estimator_quality;
StandEntry g_stand_entry;
uint32_t g_snapshot_clock_races;
static RlController getup_controller;
static RlActorFn getup_actor;
static uint32_t getup_model_version;
static MotorBank received;
static StateEstimator estimator;
static ControlState control;
static uint32_t last_loop,last_sample,last_policy,last_special,last_estimator;
static bool have_measurement,shadow_started;
static uint32_t entry_reason;
#ifdef ROBOT_SEATED_SUPPORTED
#if (!defined(ROBOT_HISTORY_GETUP) && (!ROBOT_ENABLE_OUTPUT || !defined(RL_PROFILE_SEATED_RESIDUAL))) || \
    ROBOT_SUPPORTED_SOFTWARE_TRIGGER
#error "Supported seated trial requires its output-enabled calibrated profile"
#endif
SeatedTrial g_seated_trial;
#if !defined(ROBOT_BOARD_FIELD_STAND) || defined(ROBOT_BOARD_FIELD_SEATED)
static const float seated_entry_q[6]=ROBOT_SEATED_ENTRY_Q;
#endif
#endif
#ifdef ROBOT_SEATED_SWITCH_CAPTURE
#if ROBOT_ENABLE_OUTPUT || !defined(RL_PROFILE_SEATED_RESIDUAL)
#error "Switch capture requires the output-disabled seated recorder"
#endif
/* The recorder freezes one episode per boot. A new middle edge cannot overwrite it. */
static bool capture_down_seen, capture_used;
#endif
extern volatile uint32_t g_boot_reset_flags;
void chassis_receive(uint16_t id, const uint8_t d[8], uint32_t now) {
    (void)motor_receive(&received,id,d,8,now);
}
void chassis_init(void) {
    memset(&g_chassis,0,sizeof(g_chassis)); memset(&g_rl,0,sizeof(g_rl));
    memset(&g_measurement,0,sizeof(g_measurement)); memset(&received,0,sizeof(received));
    memset(&g_motor_snapshot,0,sizeof(g_motor_snapshot)); memset(&control,0,sizeof(control));
    memset(&g_startup,0,sizeof(g_startup)); memset(&g_estimator_quality,0,sizeof(g_estimator_quality));
    memset(&g_stand_entry,0,sizeof(g_stand_entry));
    memset(&g_motor_diagnostics,0,sizeof(g_motor_diagnostics));
    memset(&g_supported_trial,0,sizeof(g_supported_trial));
    memset((void *)&g_supported_session,0,sizeof(g_supported_session));
    g_snapshot_clock_races=0;
    g_supported_session.requested_wheel_cap=g_supported_session.applied_wheel_cap=ROBOT_WHEEL_TORQUE_CAP_NM;
    trial_trace_boot(g_boot_reset_flags); entry_reason=0;
    getup_actor=0; getup_model_version=0; telemetry_reset();
#ifdef ROBOT_SEATED_SUPPORTED
    memset(&g_seated_trial,0,sizeof(g_seated_trial));
    memset((void *)&g_episode_trace,0,sizeof(g_episode_trace));
#endif
#ifdef ROBOT_SEATED_SWITCH_CAPTURE
    capture_down_seen=false;
    capture_used=false;
#endif
    have_measurement=false; shadow_started=false;
    float output[6];
#ifdef RL_PROFILE_SEATED_RESIDUAL
    rl_seated_reset();
#endif
    bool ok=rl_actor(&g_rl.network,rl_selftest_obs,output);
    for (unsigned i=0;i<6;++i) if (fabsf(output[i]-rl_selftest_output[i])>0.001f) ok=false;
    if (rl_getup_model_available() && !rl_getup_selftest(&g_rl.network)) ok=false;
#ifdef RL_PROFILE_SEATED_SHADOW
    getup_actor=rl_getup_actor;
    getup_model_version=ROBOT_MODEL_VERSION;
#endif
#ifdef ROBOT_HISTORY_GETUP
    history_getup_reset(&history_getup,&g_measurement);
    uint32_t history_start=board_cycles();
    ok=ok && history_getup_selftest(&history_getup);
    g_history_network_pair_us=(board_cycles()-history_start)/(SystemCoreClock/1000000U);
    getup_model_version=2026112201U;
#ifdef ROBOT_CONTINUOUS_STANDING
    getup_model_version=2026112721U;
#endif
#ifdef ROBOT_BOARD_FIELD_STAND
    getup_model_version=g_board_field_checkpoint_update;
#endif
#endif
    g_chassis.actor_selftest=ok;
    last_loop=last_sample=last_policy=last_special=last_estimator=HAL_GetTick();
    estimator_reset(&estimator);
}
bool chassis_register_getup_actor(RlActorFn actor, uint32_t model_version) {
    if (ROBOT_STAND_ENTRY_ONLY || control.mode!=CONTROL_STOP || !actor || !model_version) return false;
    getup_actor=actor; getup_model_version=model_version; return true;
}
#ifndef ROBOT_HISTORY_GETUP
static bool startup_ready(void) {
    float joint_tolerance=ROBOT_STAND_ENTRY_ONLY ? ROBOT_STAND_ENTRY_JOINT_TOL_RAD : 0.15f;
    float tilt_limit=ROBOT_STAND_ENTRY_ONLY ? ROBOT_STAND_ENTRY_TILT_RAD : 8*RL_PI/180;
    float speed_limit=g_startup.phase==STARTUP_GETUP ? RL_PROFILE_ENTRY_SPEED_M_S : 0.08f;
    if (g_startup.phase==STARTUP_HANDOFF) speed_limit=RL_PROFILE_BLEND_SPEED_M_S;
    entry_reason=0;
    if (!isfinite(g_estimator_quality.confidence) || g_estimator_quality.confidence<0.5f) entry_reason|=1;
    if (!isfinite(g_measurement.gravity[2]) || g_measurement.gravity[2]>-cosf(tilt_limit)) entry_reason|=2;
    if (!isfinite(g_measurement.velocity[0]) || fabsf(g_measurement.velocity[0])>speed_limit) entry_reason|=4;
    for (unsigned i=0;i<3;++i)
        if (!isfinite(g_measurement.omega[i]) || fabsf(g_measurement.omega[i])>0.5f) entry_reason|=8;
    for (unsigned i=0;i<6;++i) {
        if (i==2 || i==5) continue;
        float error=g_measurement.q[i]-rl_default_q[i];
        if (i==0 || i==3) error=rl_wrap(error);
        if (!isfinite(error) || fabsf(error)>joint_tolerance) entry_reason|=16;
    }
    /* Contact/clearance proxy from joint geometry and mutually consistent wheel
     * odometry. This proxy still needs physical contact validation. */
    return entry_reason==0;
}
#endif
static bool special(uint8_t tail) {
    uint8_t d[8]; memset(d,0xff,8); d[7]=tail;
    bool ok=true;
    for (unsigned id=1;id<=4;++id) if (!can2_send((uint16_t)id,d)) ok=false;
    return ok;
}
static bool zero_output(void) {
    const uint8_t zero[8]={0};
    bool dm=can2_send(0x3fe,zero), dji=can2_send(0x200,zero); return dm && dji;
}
static void fault(uint32_t why) {
    g_chassis.fault=why; control.mode=CONTROL_FAULT; control.down_seen=false;
    memset(&g_stand_entry,0,sizeof(g_stand_entry));
    can2_cancel_pending(); (void)zero_output(); (void)special(0xfd);
}
void chassis_service(uint32_t now) {
    if (now==last_sample) return;
    last_sample=now;
    uint32_t start=board_cycles(),elapsed=now-last_loop;
    RemoteControl rc; board_remote_snapshot(&rc);
    uint32_t mask=__get_PRIMASK(); __disable_irq(); g_motor_snapshot=received; __set_PRIMASK(mask);
    /* IRQ snapshots can be newer than the caller's millisecond tick. Refresh
     * the comparison clock AFTER copying them, not by relaxing freshness. */
    bool future_tick=(int32_t)(rc.tick-now)>0;
    for (unsigned i=0;i<6;++i) future_tick|=(int32_t)(g_motor_snapshot.motor[i].tick-now)>0;
    if (future_tick) ++g_snapshot_clock_races;
    now=HAL_GetTick(); last_sample=now; elapsed=now-last_loop;
    uint32_t inhibit=0;
    bool configured=ROBOT_ENABLE_OUTPUT;
    if (!configured) inhibit|=1;
    bool remote_ok=remote_fresh(&rc,now);
    if (!remote_ok) inhibit|=2;
    if (!motor_feedback_healthy(&g_motor_snapshot,now)) inhibit|=4;
    if (!g_imu.initialized || !g_imu.calibrated || !g_imu.samples || now-g_imu.tick>ROBOT_IMU_TIMEOUT_MS) inhibit|=8;
    if (!can2_healthy()) inhibit|=16;
    if (!g_chassis.actor_selftest) inhibit|=128;
    memcpy(g_measurement.omega,g_imu.omega,sizeof(g_measurement.omega));
    memcpy(g_measurement.gravity,g_imu.gravity,sizeof(g_measurement.gravity)); g_measurement.yaw=g_imu.yaw;
    float arm[6],speed[6]; uint32_t feedback_tick[6];
    g_imu_fusion.stationary_allowed=remote_ok && rc.s1==2;
    for (unsigned i=0;i<6;++i) {
        arm[i]=g_motor_snapshot.motor[i].arm; speed[i]=g_motor_snapshot.motor[i].velocity;
        feedback_tick[i]=g_motor_snapshot.motor[i].tick;
        if (fabsf(speed[i])>0.02f) g_imu_fusion.stationary_allowed=false;
    }
    bool geometry=false;
    if (!(inhibit&(4|8)) && ROBOT_MOTOR_CALIBRATED) {
        if (now-last_estimator>=5) {
            geometry=estimator_update_qualified(&estimator,&g_estimator_quality,&g_measurement,
                g_imu.quaternion,arm,speed,g_imu.omega,g_imu.accel,feedback_tick,now,(float)(now-last_estimator)*0.001f);
            last_estimator=now; have_measurement=geometry;
        } else {
            float unused[6];
            geometry=have_measurement && rl_motor_to_joint(arm,speed,g_measurement.q,unused);
        }
    } else {
        have_measurement=false; estimator.velocity_valid=false; last_estimator=now;
        g_estimator_quality.confidence=0; g_estimator_quality.initialized=false;
        g_estimator_quality.degraded_ms=1;
    }
    float guard_limits[4];
    uint32_t guard_reason=joint_guard_evaluate(&g_measurement,geometry,guard_limits);
#ifdef ROBOT_BOARD_FIELD_STAND
    if (geometry) guard_reason|=history_getup_hip_guard(&g_measurement);
#endif
    if(guard_reason) {
        inhibit|=32;
        if(!g_joint_guard.reasons && (control.mode==CONTROL_ACTIVE || control.mode==CONTROL_ENABLING)) {
            JointGuardDiagnostic diag={.tick=now,.reasons=guard_reason};
            memcpy(diag.q,g_measurement.q,sizeof(diag.q));
            memcpy(diag.qd,g_measurement.qd,sizeof(diag.qd));
            memcpy(diag.limits,guard_limits,sizeof(diag.limits));
            g_joint_guard=diag;
        }
    }
    if (!isfinite(g_imu.gravity[2]) || g_imu.gravity[2]>-cosf(ROBOT_MAX_TILT_RAD)) inhibit|=64;
    bool measurable=(inhibit&(4|8|16|32|64|128))==0;
    entry_reason=0;
#ifdef ROBOT_HISTORY_GETUP
    HistoryPose pose;
    if (measurable && !history_getup_pose(&g_measurement,g_imu.quaternion,&pose)) {
        inhibit|=32;
        measurable=false;
    }
    bool ready=measurable && history_getup_ready(&g_measurement,&pose,g_estimator_quality.confidence);
    if (!ready) entry_reason|=16;
#else
    bool ready=measurable && startup_ready();
#endif
    bool stationary=true;
    for (unsigned i=0;i<6;++i) {
        float limit=(i==2 || i==5) ? 0.5f : 0.2f;
        if (!isfinite(g_measurement.qd[i]) || fabsf(g_measurement.qd[i])>limit) stationary=false;
    }
#ifdef ROBOT_BOARD_FIELD_STAND
    g_board_field_pose_ready=measurable && stationary && history_getup_supported_pose(&g_measurement,&pose);
    g_board_field_clearance_m=measurable ? pose.clearance : 0.f;
#endif
    bool entry_ok=ready && stationary && remote_ok && remote_sticks_centered(&rc);
    if (!stationary) entry_reason|=32;
    if (!remote_ok) entry_reason|=64;
    if (!remote_sticks_centered(&rc)) entry_reason|=128;
    if (!measurable) entry_reason|=256;
    if (control.mode!=CONTROL_ACTIVE && g_stand_entry.tracking && now-g_stand_entry.last_tick>ROBOT_CONTROL_MS+1U) entry_reason|=512;
    trial_trace_entry(entry_reason);
    if (ROBOT_STAND_ENTRY_ONLY) {
        stand_entry_step(&g_stand_entry,now,control.mode==CONTROL_ACTIVE,entry_ok);
        if (control.mode!=CONTROL_ACTIVE && !g_stand_entry.ready) inhibit|=256;
    }
    g_chassis.inhibit=inhibit;
    if (elapsed<ROBOT_CONTROL_MS) return;
    last_loop=now; g_chassis.tick=now; ++g_chassis.cycles;
    ControlMode previous=control.mode;
#ifdef ROBOT_SEATED_SUPPORTED
    bool middle=remote_ok && rc.s1==3 && remote_sticks_centered(&rc);
    bool running=control.mode==CONTROL_ENABLING || control.mode==CONTROL_ACTIVE;
    uint32_t seated_inhibit=inhibit;
#if defined(ROBOT_HISTORY_GETUP) && !ROBOT_ENABLE_OUTPUT
    /* Shadow runs the same state machine. The transport independently forbids output. */
    seated_inhibit &= ~1U;
#endif
    if (remote_ok && rc.s1==2) {
#ifdef ROBOT_CONTINUOUS_STANDING
        if (g_seated_trial.used) {
            can2_cancel_pending();
            history_getup_reset(&history_getup,&g_measurement);
            memset(&g_startup,0,sizeof(g_startup));
            memset(&g_seated_trial,0,sizeof(g_seated_trial));
            control.mode=CONTROL_STOP;
            control.down_seen=false;
        }
#endif
        g_seated_trial.down_seen=1;
        control_state_step(&control,now,remote_ok,rc.s1,rc.s2,true,
                           seated_inhibit==0,motor_all_enabled(&g_motor_snapshot));
    } else if (!middle) {
        if (running) g_seated_trial.stop_reason=remote_ok ? 1U : 2U;
        control.mode=CONTROL_STOP; control.down_seen=false;
        g_seated_trial.down_seen=0;
    } else if (running) {
        if (seated_inhibit) g_seated_trial.stop_reason=0x10000U|seated_inhibit;
        control_state_step(&control,now,true,rc.s1,rc.s2,true,
                           seated_inhibit==0,motor_all_enabled(&g_motor_snapshot));
    } else if (!g_seated_trial.used && g_seated_trial.down_seen) {
        g_seated_trial.down_seen=0;
#if defined(ROBOT_BOARD_FIELD_STAND) && !defined(ROBOT_BOARD_FIELD_SEATED)
        bool entry_pose=g_board_field_pose_ready != 0;
#else
        bool entry_pose=!ready;
        for (unsigned i=0;i<6;++i) {
            if (i==2 || i==5) continue;
            float delta=g_measurement.q[i]-seated_entry_q[i];
            if (i==0 || i==3) delta=rl_wrap(delta);
            if (!isfinite(delta) || fabsf(delta)>0.2617993878f) entry_pose=false;
        }
#endif
        bool can_start=seated_inhibit==0 && stationary && entry_pose &&
#ifdef ROBOT_CONTINUOUS_STANDING
                       !g_chassis.fault;
#else
                       !g_chassis.fault && !g_episode_trace.count;
#endif
        if (can_start) {
            memset((void *)&g_joint_guard,0,sizeof(g_joint_guard));
#ifdef ROBOT_CONTINUOUS_STANDING
            memset((void *)&g_episode_trace,0,sizeof(g_episode_trace));
#endif
            trial_trace_reset();
            control.down_seen=true;
            control_state_step(&control,now,true,rc.s1,rc.s2,true,true,
                               motor_all_enabled(&g_motor_snapshot));
            g_seated_trial.used=1; g_seated_trial.started=now;
        } else ++g_seated_trial.entry_rejected;
    }
    if (g_seated_trial.used && running &&
        (now-g_seated_trial.started>=ROBOT_SEATED_TOTAL_MS || g_startup.completed)) {
        g_seated_trial.stop_reason=g_startup.completed ? 4U : 3U; fault(6);
    }
#elif ROBOT_SUPPORTED_SOFTWARE_TRIGGER
    uint32_t accepted=g_supported_session.accepted;
    bool permit=supported_session_step(now,remote_ok,rc.s1,remote_sticks_centered(&rc),inhibit==0,
        control.mode==CONTROL_STOP,control.mode==CONTROL_FAULT && g_chassis.fault==6,
        control.mode==CONTROL_FAULT && g_chassis.fault!=6,!g_trial_trace.frozen);
    if (g_supported_session.accepted!=accepted) {
        control.mode=CONTROL_STOP; control.down_seen=true; g_chassis.fault=0;
    }
    if (permit || (remote_ok && rc.s1==2) || !remote_ok)
        control_state_step(&control,now,remote_ok,rc.s1,rc.s2,remote_sticks_centered(&rc),
                           inhibit==0,motor_all_enabled(&g_motor_snapshot));
    else if (control.mode!=CONTROL_FAULT) control.mode=CONTROL_STOP;
#else
    control_state_step(&control,now,remote_ok,rc.s1,rc.s2,remote_sticks_centered(&rc),
                       inhibit==0,motor_all_enabled(&g_motor_snapshot));
#endif
    if (supported_trial_stop(now,control.mode==CONTROL_ACTIVE,g_measurement.q,speed)) fault(6);
    if (previous!=CONTROL_ACTIVE && control.mode==CONTROL_ACTIVE) telemetry_reset();
    /* Send one enable frame on entry so group-mode motors see it immediately. */
    if (previous!=CONTROL_ENABLING && control.mode==CONTROL_ENABLING) last_special=now-20;
    if (remote_ok && rc.s1==2) g_chassis.fault=0;
    if (elapsed>ROBOT_CONTROL_MS+1 && (previous==CONTROL_ACTIVE || previous==CONTROL_ENABLING)) {
        ++g_chassis.overruns; fault(2);
    }
    if ((previous==CONTROL_ACTIVE || previous==CONTROL_ENABLING) &&
        control.mode!=CONTROL_ACTIVE && control.mode!=CONTROL_ENABLING) can2_cancel_pending();
    if (previous==CONTROL_ACTIVE && control.mode!=CONTROL_ACTIVE)
        memset(&g_stand_entry,0,sizeof(g_stand_entry));
    /* Shadow mode executes the real pipeline only with calibrated, fresh measurements.
     * Config flags still prevent enabling motors. No fabricated IMU/joint data. */
    StartupPhase previous_startup=g_startup.phase;
    bool balance_safe=measurable && (!RL_PROFILE_HAS_GETUP || ready);
    bool sequence_active=control.mode==CONTROL_ACTIVE;
#if defined(RL_PROFILE_SEATED_SHADOW) && !defined(ROBOT_SEATED_SUPPORTED)
    /* Run the sequence against live observations with the hardware disarmed. */
#ifdef ROBOT_SEATED_SWITCH_CAPTURE
    bool middle=remote_ok && rc.s1==3 && remote_sticks_centered(&rc);
    bool start_capture=middle && measurable && stationary && !ready && !g_chassis.fault &&
                       capture_down_seen && !capture_used;
    sequence_active=middle && measurable && !g_chassis.fault &&
                    (start_capture || (capture_used && g_startup.phase!=STARTUP_STOP));
    if (start_capture) capture_used=true;
    capture_down_seen=remote_ok && rc.s1==2 && remote_sticks_centered(&rc);
#else
    sequence_active=measurable && remote_ok && rc.s1==2;
#endif
#endif
#ifdef ROBOT_HISTORY_GETUP
    balance_safe=measurable && ready;
    bool actor_available=g_chassis.actor_selftest;
    if (sequence_active && previous!=CONTROL_ACTIVE) {
#ifdef ROBOT_BOARD_FIELD_STAND
        history_getup_reset(&history_getup,&g_measurement);
#else
        history_getup_anchor(&history_getup,&g_measurement);
#endif
        memcpy(history_getup.motion_origin,g_measurement.xy,sizeof(history_getup.motion_origin));
        last_policy=now-ROBOT_POLICY_MS;
    }
#else
    bool actor_available=!ROBOT_STAND_ENTRY_ONLY && getup_actor!=0;
#endif
    startup_step(&g_startup,now,sequence_active,ready,balance_safe,actor_available);
#if defined(ROBOT_HISTORY_GETUP) && !defined(ROBOT_CONTINUOUS_STANDING)
    /* The board has odometry, so this is an estimated displacement bound. */
    if (sequence_active) {
        float dx=g_measurement.xy[0]-history_getup.motion_origin[0];
        float dy=g_measurement.xy[1]-history_getup.motion_origin[1];
        float limit=previous_startup==STARTUP_GETUP || previous_startup==STARTUP_STOP ? .60f : .30f;
        if (!isfinite(dx) || !isfinite(dy) || dx*dx+dy*dy>limit*limit) fault(5);
        if (previous_startup==STARTUP_GETUP && g_startup.phase==STARTUP_HANDOFF)
            memcpy(history_getup.motion_origin,g_measurement.xy,sizeof(history_getup.motion_origin));
    }
#endif
    if (RL_PROFILE_HANDOFF_REANCHOR && previous_startup==STARTUP_GETUP && g_startup.phase==STARTUP_HANDOFF) {
        g_rl.reference_xy[0]=getup_controller.reference_xy[0]=g_measurement.xy[0];
        g_rl.reference_xy[1]=getup_controller.reference_xy[1]=g_measurement.xy[1];
        g_rl.reference_yaw=getup_controller.reference_yaw=g_measurement.yaw;
    }
    if (g_startup.phase==STARTUP_FAILED && previous_startup!=STARTUP_FAILED) fault(5);
    bool run_policy=measurable && (control.mode==CONTROL_ACTIVE || !ROBOT_ENABLE_OUTPUT);
#if defined(RL_PROFILE_SEATED_SHADOW) && !defined(ROBOT_SEATED_SUPPORTED)
    run_policy=sequence_active && g_startup.phase!=STARTUP_FAILED;
#endif
#ifdef ROBOT_HISTORY_GETUP
    if (run_policy && control.mode==CONTROL_ACTIVE) {
        if (now-last_policy>=ROBOT_POLICY_MS) {
            uint32_t inference_start=board_cycles();
            if (now-last_policy>ROBOT_POLICY_MS+1) { ++g_chassis.overruns; fault(2); }
            else {
                float time=(float)(now-g_startup.since)*.001f;
                bool ok=history_getup_policy(&history_getup,&g_measurement,&pose,
                    g_estimator_quality.confidence,g_estimator_quality.predicted_world[0],
                    g_estimator_quality.reference_realign,time,g_startup.phase);
                if (!ok) fault(3);
                memcpy(g_rl.obs,history_getup.balance_history+124,sizeof(g_rl.obs));
                memcpy(g_rl.action,g_startup.phase==STARTUP_GETUP ? history_getup.residual :
                       history_getup.policy_output,sizeof(g_rl.action));
                memcpy(g_rl.target_q,history_getup.target_q,sizeof(g_rl.target_q));
                memcpy(g_rl.target_qd,history_getup.target_qd,sizeof(g_rl.target_qd));
                g_estimator_quality.reference_realign=false;
                ++g_chassis.policy_runs;
            }
            last_policy=now;
            g_chassis.inference_us=(board_cycles()-inference_start)/(SystemCoreClock/1000000U);
        }
        if (control.mode==CONTROL_ACTIVE && !history_getup_motor(&history_getup,&g_measurement,
                g_startup.torque_scale,g_rl.motor_torque)) fault(4);
    } else if (measurable && now-last_policy>=ROBOT_POLICY_MS && !g_seated_trial.used) {
        history_getup_anchor(&history_getup,&g_measurement);
        history_getup_observe(&history_getup,&g_measurement,&pose,g_estimator_quality.confidence,false,0);
        last_policy=now;
    }
    if (control.mode!=CONTROL_ACTIVE) memset(g_rl.motor_torque,0,sizeof(g_rl.motor_torque));
#else
    if (run_policy) {
        if (!shadow_started || (control.mode==CONTROL_ACTIVE && previous!=CONTROL_ACTIVE)) {
#ifdef RL_PROFILE_SEATED_RESIDUAL
            rl_seated_reset();
#endif
            rl_reset(&g_rl,&g_measurement); last_policy=now-ROBOT_POLICY_MS; shadow_started=true;
            rl_reset(&getup_controller,&g_measurement);
        }
        if (now-last_policy>=ROBOT_POLICY_MS) {
            float request[3]={0,0,ROBOT_HEIGHT_COMMAND_M};
            bool trusted=g_estimator_quality.confidence>=0.25f;
            if (control.mode==CONTROL_ACTIVE && g_startup.phase==STARTUP_BALANCE &&
                g_startup.torque_scale>=1.0f && trusted) remote_request(&rc,request);
            uint32_t inference_start=board_cycles();
            uint32_t policy_elapsed=now-last_policy;
            if (policy_elapsed>ROBOT_POLICY_MS+1) { ++g_chassis.overruns; fault(2); }
            rl_manage_reference(&g_rl,&g_measurement,trusted,g_estimator_quality.reference_realign);
            rl_manage_reference(&getup_controller,&g_measurement,trusted,g_estimator_quality.reference_realign);
            g_estimator_quality.reference_realign=false;
            bool paired=sequence_active && (g_startup.phase==STARTUP_GETUP || g_startup.phase==STARTUP_HANDOFF);
            bool ok=true;
            if (paired) {
                float stand[3]={0,0,ROBOT_HEIGHT_COMMAND_M};
                ok=rl_policy_step_actor(&getup_controller,&g_measurement,stand,(float)policy_elapsed*0.001f,getup_actor);
            }
            ok=ok && rl_policy_step(&g_rl,&g_measurement,request,(float)policy_elapsed*0.001f);
            if (paired) {
                float blended[6],weight=g_startup.balance_weight;
                for (unsigned i=0;i<6;++i) blended[i]=(1-weight)*getup_controller.action[i]+weight*g_rl.action[i];
                ok=ok && rl_set_action(&g_rl,blended) && rl_set_action(&getup_controller,blended);
            }
            g_chassis.inference_us=(board_cycles()-inference_start)/(SystemCoreClock/1000000U);
            last_policy=now; ++g_chassis.policy_runs;
            if (!ok) fault(3);
        }
        if (!rl_torque_step(&g_rl,&g_measurement)) fault(4);
    } else shadow_started=false;
#endif
    TelemetryFrame frame={0};
    frame.tick=now; frame.cycle=g_chassis.cycles;
    frame.control_version=ROBOT_CONTROL_VERSION; frame.model_version=ROBOT_MODEL_VERSION;
    frame.getup_model_version=getup_model_version; frame.phase=g_startup.phase; frame.failure=g_startup.failure;
    frame.inhibit=inhibit; frame.policy_age_ms=now-last_policy;
    memcpy(frame.quaternion,g_imu.quaternion,sizeof(frame.quaternion));
    memcpy(frame.omega,g_imu.omega,sizeof(frame.omega));
    memcpy(frame.acceleration,g_imu.accel,sizeof(frame.acceleration));
    memcpy(frame.bias,g_imu.bias,sizeof(frame.bias));
    memcpy(frame.xy,g_measurement.xy,sizeof(frame.xy));
    memcpy(frame.velocity,g_measurement.velocity,sizeof(frame.velocity));
    frame.imu_missed_edges=g_imu_timing.missed_edges;
    memcpy(frame.q,g_measurement.q,sizeof(frame.q)); memcpy(frame.qd,g_measurement.qd,sizeof(frame.qd));
    memcpy(frame.obs,g_rl.obs,sizeof(frame.obs)); memcpy(frame.action,g_rl.action,sizeof(frame.action));
    memcpy(frame.target_q,g_rl.target_q,sizeof(frame.target_q)); memcpy(frame.target_qd,g_rl.target_qd,sizeof(frame.target_qd));
#ifdef ROBOT_HISTORY_GETUP
    memcpy(frame.requested_motor_torque,history_getup.feedforward,sizeof(frame.requested_motor_torque));
#else
    float unused_speed[6];
    (void)rl_joint_to_motor(g_measurement.q,g_measurement.qd,g_rl.joint_torque,frame.requested_motor_torque,unused_speed);
#endif
    for (unsigned i=0;i<6;++i) {
        frame.motor_tick[i]=feedback_tick[i]; frame.motor_received[i]=g_motor_snapshot.motor[i].received;
        frame.feedback[i]=g_motor_snapshot.motor[i].current;
        frame.motor_raw[i]=g_motor_snapshot.motor[i].raw;
        frame.arm[i]=g_motor_snapshot.motor[i].arm;
        frame.motor_velocity[i]=g_motor_snapshot.motor[i].velocity;
        frame.unwrap_ambiguous[i]=g_motor_diagnostics.ambiguous[i];
#if ROBOT_SUPPORTED_SOFTWARE_TRIGGER
        if (i==2 || i==5) g_rl.motor_torque[i]=rl_clip(g_rl.motor_torque[i],
            -g_supported_session.applied_wheel_cap,g_supported_session.applied_wheel_cap);
#endif
#ifndef ROBOT_HISTORY_GETUP
        if (control.mode==CONTROL_ACTIVE) g_rl.motor_torque[i]*=g_startup.torque_scale;
#endif
    }
    memcpy(frame.limited_motor_torque,g_rl.motor_torque,sizeof(frame.limited_motor_torque));
    frame.odometry_confidence=g_estimator_quality.confidence; frame.wheel_residual=g_estimator_quality.residual;
    frame.accel_weight=g_imu_fusion.acceleration_weight; frame.imu_dt_s=g_imu_timing.sample_dt_s;
    frame.torque_scale=g_startup.torque_scale;
#ifdef ROBOT_HISTORY_GETUP
    frame.balance_weight=control.mode==CONTROL_ACTIVE ? history_getup.blend : 0;
#else
    frame.balance_weight=g_startup.balance_weight;
#endif
    frame.imu_tick=g_imu.tick; frame.remote_tick=rc.tick;
    /* Check elapsed wall time and remote AGAIN after inference, before any torque TX. */
    uint32_t spent=(board_cycles()-start)/(SystemCoreClock/1000000U);
    if (spent>g_chassis.max_loop_us) g_chassis.max_loop_us=spent;
    if (spent>=ROBOT_CONTROL_MS*1000U) { ++g_chassis.overruns; fault(2); }
    RemoteControl final_rc; board_remote_snapshot(&final_rc);
#ifdef ROBOT_SEATED_SWITCH_CAPTURE
    /* A switch change during inference must also appear in the frozen terminal sample. */
    if (sequence_active && (!remote_fresh(&final_rc,HAL_GetTick()) || final_rc.s1!=3 ||
                            !remote_sticks_centered(&final_rc))) {
        startup_step(&g_startup,now,false,false,false,false);
        shadow_started=false;
        frame.phase=g_startup.phase;
        frame.torque_scale=g_startup.torque_scale;
        frame.balance_weight=g_startup.balance_weight;
    }
#endif
    if ((control.mode==CONTROL_ACTIVE || control.mode==CONTROL_ENABLING) &&
        (!remote_fresh(&final_rc,HAL_GetTick()) || final_rc.s1==2)) {
        control.mode=CONTROL_STOP; control.down_seen=false; can2_cancel_pending();
        memset(&g_stand_entry,0,sizeof(g_stand_entry));
        g_supported_session.permit=0;
    }
#ifdef ROBOT_SEATED_SUPPORTED
    if ((control.mode==CONTROL_ACTIVE || control.mode==CONTROL_ENABLING) &&
        (final_rc.s1!=3 || !remote_sticks_centered(&final_rc))) {
        control.mode=CONTROL_STOP; control.down_seen=false;
        g_seated_trial.down_seen=0; g_seated_trial.stop_reason=1;
        can2_cancel_pending();
    }
    if (!remote_fresh(&final_rc,HAL_GetTick())) g_seated_trial.down_seen=0;
    if (sequence_active && control.mode!=CONTROL_ACTIVE) {
        startup_step(&g_startup,now,false,false,false,false);
        frame.phase=g_startup.phase; frame.torque_scale=0; frame.balance_weight=0;
        shadow_started=false;
    }
#endif
    if (ROBOT_STAND_ENTRY_ONLY && control.mode==CONTROL_ENABLING && !remote_sticks_centered(&final_rc)) {
        control.mode=CONTROL_STOP; control.down_seen=false; can2_cancel_pending();
        memset(&g_stand_entry,0,sizeof(g_stand_entry));
        g_supported_session.permit=0;
    }
#if ROBOT_SUPPORTED_SOFTWARE_TRIGGER
    if ((control.mode==CONTROL_ACTIVE || control.mode==CONTROL_ENABLING) &&
        (final_rc.s1!=3 || !remote_sticks_centered(&final_rc))) {
        control.mode=CONTROL_STOP; control.down_seen=false; can2_cancel_pending();
        memset(&g_stand_entry,0,sizeof(g_stand_entry));
        g_supported_session.permit=0;
    }
#endif
    if (ROBOT_ENABLE_OUTPUT && control.mode==CONTROL_ACTIVE) {
        uint8_t dm[8],dji[8];
        if (!motor_encode(g_rl.motor_torque,dm,dji)) fault(1);
        else {
            memcpy(frame.dm,dm,8); memcpy(frame.dji,dji,8);
            if (can2_send(0x3fe,dm)) frame.submitted_mask|=1;
            if (can2_send(0x200,dji)) frame.submitted_mask|=2;
            if (frame.submitted_mask!=3) fault(1);
        }
    } else {
        if (!zero_output()) fault(1);
        if (now-last_special>=20) {
            last_special=now;
            if (!special(ROBOT_ENABLE_OUTPUT && control.mode==CONTROL_ENABLING ? 0xfc : 0xfd)) fault(1);
        }
    }
    g_chassis.mode=control.mode;
    frame.mode=control.mode; frame.fault=g_chassis.fault; telemetry_publish(&frame);
    trial_trace_publish(&frame,g_measurement.gravity,g_stand_entry.stable_ms,
                        g_chassis.inference_us,(board_cycles()-start)/(SystemCoreClock/1000000U));
    if ((previous==CONTROL_ACTIVE || previous==CONTROL_ENABLING) &&
        control.mode!=CONTROL_ACTIVE && control.mode!=CONTROL_ENABLING) {
        telemetry_freeze(); g_trial_trace.frozen=1;
    }
    trial_trace_transfer(control.mode==CONTROL_STOP || control.mode==CONTROL_FAULT);
    spent=(board_cycles()-start)/(SystemCoreClock/1000000U);
    if (spent>g_chassis.max_loop_us) g_chassis.max_loop_us=spent;
    if (spent>=ROBOT_CONTROL_MS*1000U) {
        ++g_chassis.overruns; fault(2); g_chassis.mode=control.mode;
        frame.mode=control.mode; frame.fault=g_chassis.fault; telemetry_publish(&frame); telemetry_freeze();
        g_trial_trace.frozen=1;
    }
    board_watchdog_feed();
}
