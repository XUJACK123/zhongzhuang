/* Windows native test. Link only with tests/fake and the simulated transport. */
#ifdef __arm__
#error "This test must not be built for the board"
#endif
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#define can2_send fixture_send
#include "test_chassis.c"
#undef can2_send
#ifdef ROBOT_SEATED_SWITCH_CAPTURE
#include "episode_trace.h"
#endif

static unsigned groups, axes, enables;
bool can2_send(uint16_t id, const uint8_t bytes[8]) {
    if (id == 0x3fe || id == 0x200) {
        groups |= id == 0x3fe ? 1U : 2U;
        for (unsigned slot = 0; slot < 4; ++slot)
            if (bytes[2*slot] || bytes[2*slot+1])
                axes |= 1U << (slot + (id == 0x200 ? 4 : 0));
    } else if (id >= 1 && id <= 4 && bytes[7] == 0xfc) {
        ++enables;
    }
    return fixture_send(id, bytes);
}

#ifdef RL_PROFILE_SEATED_SHADOW
static void set_upright_encoders(void) {
    const float signs[] = ROBOT_ENCODER_SIGNS, refs[] = ROBOT_ENCODER_REFERENCE_RAD;
    const float arm_ref[] = ROBOT_ARM_REFERENCE_RAD;
    for (unsigned h = 0; h <= 3; h += 3) {
        float side = h == 0 ? 1.f : -1.f;
        float beta = side * rl_default_q[h+1] + RL_PI/2;
        float hip = side * rl_default_q[h];
        float arms[] = {hip, hip + 2*atan2f(sinf(beta), RL_LINK_RATIO+cosf(beta))};
        for (unsigned j=0; j<2; ++j) {
            long count = lroundf((refs[h+j] + signs[h+j]*(arms[j]-arm_ref[h+j]))*8192/(2*RL_PI));
            raw_counts[h+j] = (uint16_t)((count%8192+8192)%8192);
        }
    }
}
#endif

int main(int argc, char **argv) {
    if (argc != 3) return 2;
    const char *scenario = argv[1], *event = argv[2];
    bool down = strcmp(event, "down") == 0;
    bool stale = strcmp(event, "stale") == 0;
    bool late = strcmp(event, "late_down") == 0;
    if (!down && !stale && !late) return 2;
    reset();
    unsigned event_ms;
#ifdef RL_PROFILE_SEATED_SHADOW
    bool handoff = strcmp(scenario, "handoff") == 0;
    bool entry = strcmp(scenario, "requested_entry") == 0;
    bool balance = strcmp(scenario, "balance") == 0;
    if (handoff || balance) {
        set_upright_encoders();
        g_imu.accel[2] = 9.81f;
    } else {
        const uint16_t floor_counts[] = {654,284,3921,4253,6645,3621};
        memcpy(raw_counts, floor_counts, sizeof(raw_counts));
        g_imu.accel[2] = 9.81f;
    }
    event_ms = balance ? 1551 : (handoff ? 1181 : 101);
#else
    if (strcmp(scenario,"active_control")) return 2;
    event_ms = 101;
#endif
    printf("t_ms,mode,phase,policy_runs,can_groups,nonzero_slots,enable_frames,permit,cancels,inhibit");
#ifdef ROBOT_SEATED_SWITCH_CAPTURE
    printf(",record_count,frozen,terminal_phase");
#endif
    putchar('\n');
    for (unsigned t=1; t<=event_ms+260; ++t) {
        uint8_t s1 = 3;
        bool fresh = true;
#ifdef RL_PROFILE_SEATED_SHADOW
        s1 = entry && t>=event_ms ? 3 : 2;
#ifdef ROBOT_SEATED_SWITCH_CAPTURE
        bool cold_middle = strcmp(scenario,"boot_middle")==0;
        bool cold_up = strcmp(scenario,"boot_upper")==0;
        bool stale_edge = strcmp(scenario,"stale_edge")==0;
        s1 = cold_middle ? 3 : (cold_up ? 1 : (t<=20 ? 2 : 3));
        if (stale_edge) {
            s1 = t<=180 ? 2 : 3;
            fresh = t<=20 || t>180;
        }
#endif
        if (handoff || balance) g_imu.gravity[2] = t<=100 ? -.98f : -1.f;
#else
        if (t<=20) s1=2;
        if (t==81) g_supported_session.request=1;
#endif
        if (t>=event_ms) {
            if (stale) fresh = false;
            else if (late) late_remote_change = 1;
#if defined(ROBOT_SEATED_SWITCH_CAPTURE)
            else if (strcmp(scenario,"boot_middle") && strcmp(scenario,"boot_upper") &&
                     strcmp(scenario,"stale_edge") && !entry) s1=2;
#elif !defined(RL_PROFILE_SEATED_SHADOW)
            else s1=2;
#endif
        }
        if (t >= event_ms+141) {
            fresh=true; s1=3; late_remote_change=0;
        }
        groups=axes=enables=0;
        step(t,s1,true,fresh);
        printf("%u,%u,%u,%u,%u,%u,%u,%u,%u,%u",t,(unsigned)g_chassis.mode,
            (unsigned)g_startup.phase,g_chassis.policy_runs,groups,axes,enables,
            (unsigned)g_supported_session.permit,cancel_count,g_chassis.inhibit);
#ifdef ROBOT_SEATED_SWITCH_CAPTURE
        unsigned count=g_episode_trace.count;
        printf(",%u,%u,%u",count,(unsigned)g_episode_trace.complete,
               count ? (unsigned)g_episode_trace.samples[count-1].phase : 0);
#endif
        putchar('\n');
    }
    return 0;
}

