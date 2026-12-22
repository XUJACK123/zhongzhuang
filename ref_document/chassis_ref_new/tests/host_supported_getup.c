/* Native integration fixture. Physical HAL/CAN drivers are never linked. */
#ifdef __arm__
#error "Host test only"
#endif
#include <stdio.h>
#include <stdlib.h>
#define can2_send fixture_send
#include "test_chassis.c"
#undef can2_send
#include "episode_trace.h"
#include "can_command_allowed.h"
static unsigned groups, nonzero, enables, disables;
static bool reject_enable;
bool can2_send(uint16_t id,const uint8_t bytes[8]) {
    if (!can_command_allowed(id,bytes)) return false;
    if (reject_enable && id>=1 && id<=4 && bytes[7]==0xfc) return false;
    if (id==0x3fe || id==0x200) {
        groups|=id==0x3fe ? 1U : 2U;
        for (unsigned i=0;i<8;++i) if (bytes[i]) { nonzero|=id==0x3fe ? 1U : 2U; break; }
    } else if (id>=1 && id<=4) {
        enables+=bytes[7]==0xfc;
        disables+=bytes[7]==0xfd;
    }
    return fixture_send(id,bytes);
}
static void standing_counts(void) {
    const float signs[]=ROBOT_ENCODER_SIGNS,ref[]=ROBOT_ENCODER_REFERENCE_RAD;
    const float arms_ref[]=ROBOT_ARM_REFERENCE_RAD;
    for(unsigned h=0;h<=3;h+=3) {
        float side=h==0 ? 1 : -1;
        float beta=side*rl_default_q[h+1]+RL_PI/2;
        float a=side*rl_default_q[h];
        float arms[]={a,a+2*atan2f(sinf(beta),RL_LINK_RATIO+cosf(beta))};
        for(unsigned j=0;j<2;++j) {
            long n=lroundf((ref[h+j]+signs[h+j]*(arms[j]-arms_ref[h+j]))*8192/(2*RL_PI));
            raw_counts[h+j]=(uint16_t)((n%8192+8192)%8192);
        }
    }
}
int main(int argc,char **argv) {
    if(argc!=3 && argc!=4) return 2;
    const char *scenario=argv[1],*event=argv[2];
    reset();
    reject_enable=strcmp(scenario,"enable_failure")==0;
    const uint16_t floor[]={654,284,3921,4253,6645,3621};
    memcpy(raw_counts,floor,sizeof(floor)); g_imu.accel[2]=9.81f;
    unsigned event_ms=101,until=420;
    if(!strcmp(scenario,"handoff")) {event_ms=1801;until=2120;}
    if(!strcmp(scenario,"balance")) {event_ms=2301;until=2620;}
    if(!strcmp(scenario,"timeout")) {event_ms=13001;until=13200;}
    if(!strcmp(scenario,"total_timeout")) {event_ms=401;until=720;}
    if(!strcmp(scenario,"full_sequence")) {event_ms=13001;until=14000;}
    puts("t,mode,phase,runs,groups,nonzero,enables,disables,cancels,inhibit,fault,used,rejected,count,frozen,terminal_phase,terminal_mode,mask");
    for(unsigned t=1;t<=until;++t) {
        uint8_t s1=t<=20 ? 2 : 3;bool fresh=true,motors=true;
        if(!strcmp(scenario,"boot_middle")) s1=3;
        if(!strcmp(scenario,"boot_upper")) s1=1;
        if(!strcmp(scenario,"down_only")) s1=2;
        if(!strcmp(scenario,"upper_edge")) s1=t<=20 ? 2 : 1;
        if(!strcmp(scenario,"handoff") || !strcmp(scenario,"balance") || !strcmp(scenario,"full_sequence")) {
            if(t>=201 && t<=600) {
                standing_counts();
                for(unsigned i=0;i<6;++i) {
                    int delta=(int)raw_counts[i]-(int)floor[i];
                    if(delta>4096) delta-=8192;
                    if(delta< -4096) delta+=8192;
                    int n=(int)floor[i]+delta*(int)(t-200)/400;
                    raw_counts[i]=(uint16_t)((n%8192+8192)%8192);
                }
            }
        }
        if(!strcmp(scenario,"bad_pose")) {
            raw_counts[0]=1600;raw_counts[1]=1230;
        }
        if(!strcmp(scenario,"stale_edge")) {
            s1=t<=180 ? 2 : 3; fresh=t<=20 || t>180;
        } else if(t>=event_ms) {
            if(!strcmp(event,"down")) s1=2;
            if(!strcmp(event,"late_down")) late_remote_change=1;
            if(!strcmp(event,"late_loss")) late_remote_change=2;
            if(!strcmp(event,"stale")) fresh=false;
            if(!strcmp(event,"upper")) s1=1;
            if(!strcmp(event,"sticks")) g_remote.channel[1]=660;
            if(!strcmp(event,"motor_loss")) motors=false;
            if(!strcmp(event,"tilt")) g_imu.gravity[2]=-.6f;
            if(!strcmp(event,"tx_failure")) tx_fail=true;
        }
        if(strcmp(event,"keep") && t>=event_ms+141) {
            s1=3;fresh=motors=true;late_remote_change=0;
            g_remote.channel[1]=0;g_imu.gravity[2]=-1;tx_fail=false;
        }
        if(strcmp(event,"keep") && t>=event_ms+201 && t<=event_ms+220) s1=2;
        if(!strcmp(scenario,"default_standing")) standing_counts();
        if(!strcmp(scenario,"total_timeout") && t==401)
            g_seated_trial.started=(uint32_t)(t-ROBOT_SEATED_TOTAL_MS);
        groups=nonzero=enables=disables=0;
        step(t,s1,motors,fresh);
        unsigned count=g_episode_trace.count;
        printf("%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u\n",
            t,(unsigned)g_chassis.mode,(unsigned)g_startup.phase,g_chassis.policy_runs,
            groups,nonzero,enables,disables,cancel_count,g_chassis.inhibit,g_chassis.fault,
            (unsigned)g_seated_trial.used,(unsigned)g_seated_trial.entry_rejected,
            count,(unsigned)g_episode_trace.complete,
            count?(unsigned)g_episode_trace.samples[count-1].phase:0,
            count?(unsigned)g_episode_trace.samples[count-1].mode:0,
            count?(unsigned)g_episode_trace.samples[count-1].submitted_mask:0);
    }
    if(argc==4) {
        FILE *file=fopen(argv[3],"wb");
        if(!file) return 3;
        size_t written=fwrite((const void *)&g_episode_trace,1,sizeof(g_episode_trace),file);
        if(fclose(file) || written!=sizeof(g_episode_trace)) return 3;
    }
    return 0;
}

