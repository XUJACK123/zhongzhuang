/* Native-only tests. Reuse the current project's simulated HAL and CAN. */
#ifdef __arm__
#error "Host fixture must never be linked to the H723 application"
#endif
#include "test_chassis.c"
#include "algorithm/history_getup.h"
#include "can_command_allowed.h"
#include "episode_trace.h"
#include <stdio.h>
#include "joint_guard.h"

static void seated_fixture(void) {
    const uint16_t counts[6]={638,277,1263,4256,6667,5582};
    reset();
    memcpy(raw_counts,counts,sizeof(counts));
    g_imu.accel[2]=9.81f;
}

static void steps(unsigned first,unsigned last,unsigned s1) {
    for (unsigned t=first;t<=last;++t) step(t,s1,true,true);
}

static int test_history_chassis(void) {
    seated_fixture();
    steps(1,40,3);
    CHECK(g_chassis.actor_selftest && g_chassis.mode==CONTROL_STOP);
    CHECK(nonzero_frames==0 && enable_frames==0 && g_chassis.policy_runs==0);

    steps(41,60,2);
    steps(61,400,3);
    CHECK(g_chassis.mode==CONTROL_ACTIVE && g_startup.phase==STARTUP_GETUP);
    CHECK(g_seated_trial.used && g_chassis.policy_runs>=30 && g_episode_trace.count>0);
    CHECK(fabsf(g_measurement.q[0]-3.2199018f)<0.001f && fabsf(g_measurement.q[1]+2.6143904f)<0.001f);
    CHECK(fabsf(g_measurement.q[3]+3.2255452f)<0.001f && fabsf(g_measurement.q[4]-2.5687480f)<0.001f);
    CHECK(g_rl.obs[8]>.87f && g_rl.obs[8]<.88f);
    CHECK(fabsf(g_rl.motor_torque[1])>0.01f);
    CHECK((nonzero_frames>0)==ROBOT_ENABLE_OUTPUT && (enable_frames>0)==ROBOT_ENABLE_OUTPUT);
    uint32_t before=nonzero_frames, cancels=cancel_count;
    late_remote_change=1;
    steps(401,402,3);
    CHECK(g_chassis.mode==CONTROL_STOP && g_startup.phase==STARTUP_STOP);
    CHECK(nonzero_frames==before && cancel_count>cancels);
    late_remote_change=0;
    steps(403,430,2);
    steps(431,650,3);
#ifdef ROBOT_CONTINUOUS_STANDING
    CHECK(g_chassis.mode==CONTROL_ACTIVE && g_seated_trial.used);
    CHECK((nonzero_frames>before)==ROBOT_ENABLE_OUTPUT);
#else
    CHECK(g_chassis.mode==CONTROL_STOP && nonzero_frames==before);
#endif

    seated_fixture();
    steps(1,40,2);
    steps(41,160,3);
    before=nonzero_frames;
    CHECK(g_chassis.mode==CONTROL_ACTIVE);
    g_imu.initialized=false;
    steps(161,162,3);
    CHECK(g_chassis.mode!=CONTROL_ACTIVE && nonzero_frames==before && (g_chassis.inhibit&8));

    const uint8_t enable[8]={0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xfc};
    const uint8_t nonzero[8]={1};
    CHECK(can_command_allowed(1,enable)==ROBOT_ENABLE_OUTPUT);
    CHECK(can_command_allowed(0x3fe,nonzero)==ROBOT_ENABLE_OUTPUT);
    CHECK(can_command_allowed(0x200,nonzero)==ROBOT_ENABLE_OUTPUT);
    CHECK(!can_command_allowed(0x123,nonzero));
    return 0;
}

static int test_history_controller(void) {
    const float quat[4]={1,0,0,0};
    RlMeasurement m={.q={2.7819044f,-3.2736334f,0,-2.7819044f,3.2736334f,0},.gravity={0,0,-1}};
    HistoryGetup h;
    HistoryPose pose;
    CHECK(history_getup_pose(&m,quat,&pose));
#ifdef ROBOT_CONTINUOUS_STANDING
    /* Exercise the legacy readiness telemetry independently of V2 contact shape. */
    pose.clearance=.1750239164f;
#endif
    CHECK(history_getup_ready(&m,&pose,1));
    CHECK(!history_getup_ready(&m,&pose,.49f));
    history_getup_reset(&h,&m);
    CHECK(history_getup_selftest(&h));
#ifdef ROBOT_CONTINUOUS_STANDING
    float guard_limits[4];RlMeasurement guard_measurement=m;
    guard_measurement.q[4]=3.74727154f;
    CHECK(joint_guard_evaluate(&guard_measurement,true,guard_limits)==0);
    guard_measurement.q[4]=3.770f;
    CHECK(joint_guard_evaluate(&guard_measurement,true,guard_limits)==0);
    guard_measurement.q[4]=3.791f;
    CHECK(joint_guard_evaluate(&guard_measurement,true,guard_limits)==16);
    guard_measurement=m;guard_measurement.qd[1]=35.01f;
    CHECK(joint_guard_evaluate(&guard_measurement,true,guard_limits)==64);
    CHECK(joint_guard_evaluate(&m,false,guard_limits)==1);
#endif
    StartupControl s={0};
    startup_step(&s,2,true,false,true,true);
    CHECK(s.phase==STARTUP_GETUP);
    for (unsigned t=4;t<=1002;t+=2) startup_step(&s,t,true,true,true,true);
    CHECK(s.phase==STARTUP_GETUP);
    startup_step(&s,1004,true,true,true,true);
#ifdef ROBOT_CONTINUOUS_STANDING
    CHECK(s.phase==STARTUP_GETUP);
    CHECK(history_getup_policy(&h,&m,&pose,1,0,false,1.004f,s.phase) && h.blend==0);
    startup_step(&s,1304,true,true,true,true);
    startup_step(&s,11304,true,false,false,true);
    CHECK(s.phase==STARTUP_GETUP && s.torque_scale==1);
    startup_step(&s,11306,false,false,false,true);
    CHECK(s.phase==STARTUP_STOP && s.torque_scale==0);
    startup_step(&s,11308,true,false,false,true);
    CHECK(s.phase==STARTUP_GETUP && s.since==11308);
#else
    CHECK(s.phase==STARTUP_HANDOFF);
    CHECK(history_getup_policy(&h,&m,&pose,1,0,false,1.004f,s.phase) && h.blend==1);
    for (unsigned i=0;i<6;++i) CHECK(h.residual[i]==0);
    startup_step(&s,1304,true,true,true,true);
    CHECK(s.phase==STARTUP_BALANCE && !s.completed);
    startup_step(&s,11302,true,true,true,true);
    CHECK(!s.completed);
    startup_step(&s,11304,true,true,true,true);
    CHECK(s.completed);
    startup_step(&s,11306,true,false,false,true);
    CHECK(s.phase==STARTUP_FAILED && s.torque_scale==0);
#endif
    return 0;
}

int main(void) {
    int line=test_history_chassis();
    if (!line) line=test_history_controller();
    if (line) fprintf(stderr,"History get-up fixture failed at line %d\n",line);
    else printf("History get-up %s fixture passed\n",ROBOT_ENABLE_OUTPUT ? "supported" : "shadow");
    return !!line;
}
