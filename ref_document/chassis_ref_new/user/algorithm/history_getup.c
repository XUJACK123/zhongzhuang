#include "history_getup.h"
#include "../robot_config.h"
#include "history_getup_model.h"
#include <math.h>
#include <string.h>
#ifdef ROBOT_CONTINUOUS_STANDING
#include "continuous_standing.h"
#endif
#ifdef ROBOT_BOARD_FIELD_STAND
#ifdef ROBOT_HERO_CLOSED_LOOP
#include "hero_3084_model.h"
#else
#include "board_field_stand_model.h"
#endif
#ifdef ROBOT_HERO_GAIN1
const uint32_t g_board_field_checkpoint_update = 8U;
#else
const uint32_t g_board_field_checkpoint_update = BF_STAND_UPDATE;
#endif
#endif

static const float caps[6]={ROBOT_LEG_TORQUE_CAP_NM,ROBOT_LEG_TORQUE_CAP_NM,ROBOT_WHEEL_TORQUE_CAP_NM,
                            ROBOT_LEG_TORQUE_CAP_NM,ROBOT_LEG_TORQUE_CAP_NM,ROBOT_WHEEL_TORQUE_CAP_NM};
static const unsigned legs[]={0,1,3,4};

static float unit(float x) { return rl_clip(x,0,1); }
static float mix(float a,float b,float x) { return a+(b-a)*x; }
static float smooth(float x) { return x*x*(3-2*x); }

static void dense(float *output,const float *input,const float *weights,const float *bias,
                  unsigned width,unsigned count,bool elu) {
    for (unsigned i=0;i<count;++i) {
        float sum0=bias[i],sum1=0,sum2=0,sum3=0;
        const float *row=weights+i*width;
        unsigned j=0;
        /* Independent accumulators avoid the serial FMA dependency on Cortex-M7. */
        for (;j+3<width;j+=4) {
            sum0+=row[j]*input[j];
            sum1+=row[j+1]*input[j+1];
            sum2+=row[j+2]*input[j+2];
            sum3+=row[j+3]*input[j+3];
        }
        float value=(sum0+sum1)+(sum2+sum3);
        for (;j<width;++j) value+=row[j]*input[j];
        output[i]=elu && value<0 ? expm1f(value) : value;
    }
}

#ifdef ROBOT_HERO_CLOSED_LOOP
#ifndef ROBOT_HERO_GAIN1
static float sigmoid(float x) {
    return 1.0f/(1.0f+expf(-x));
}

static float hero_observed_gate(HistoryGetup *s,const float input[160],float age) {
    if (age<=HERO_EARLIEST_MS) return 0;
    float normalized[160],logit;
    for (unsigned i=0;i<160;++i)
        normalized[i]=rl_clip((input[i]-bf_support_center[i])/bf_support_scale[i],-8,8);
    dense(s->hidden,normalized,bf_support_0_weight,bf_support_0_bias,160,96,true);
    dense(s->scratch,s->hidden,bf_support_1_weight,bf_support_1_bias,96,48,true);
    /* Only the first estimator output (available support) enters the policy. */
    dense(&logit,s->scratch,bf_support_2_weight,bf_support_2_bias,48,1,false);
    float support=unit((sigmoid(logit)-HERO_SUPPORT_CUTOFF)/.05f);
    if (age>HERO_STANDING_START_MS) {
        unsigned k=0;
        for (unsigned frame=0;frame<5;++frame) {
            for (unsigned i=0;i<32;++i) {
                if (i<6 || (i>=9 && i<25) || i==29 || i==30) {
                    normalized[k]=rl_clip((input[frame*32+i]-bf_standing_center[k])/bf_standing_scale[k],-8,8);
                    ++k;
                }
            }
        }
        dense(s->hidden,normalized,bf_standing_0_weight,bf_standing_0_bias,120,64,true);
        dense(s->scratch,s->hidden,bf_standing_1_weight,bf_standing_1_bias,64,32,true);
        dense(&logit,s->scratch,bf_standing_2_weight,bf_standing_2_bias,32,1,false);
        float standing=unit((sigmoid(logit)-HERO_STANDING_CUTOFF)/.08f);
        support=fmaxf(support,standing*unit((age-HERO_STANDING_START_MS)/150.0f));
    }
    if (support<=0) return 0;
    dense(s->hidden,input,bf_load_gate_0_weight,bf_load_gate_0_bias,160,32,true);
    dense(&logit,s->hidden,bf_load_gate_1_weight,bf_load_gate_1_bias,32,1,false);
    return support*unit((age-HERO_EARLIEST_MS)/30.0f)*sigmoid(logit);
}

static void hero_correct_mean(HistoryGetup *s,const float input[160],float mean[6]) {
    const float epsilon_limit=.999999f;
    float age=3000.0f*input[159];
    float startup=.5f*unit((160.0f-age)/50.0f);
    if (startup>0) {
        float hold=rl_clip((input[138]-bf_startup_knee[0])/bf_startup_knee[1],-1,1);
        mean[1]=atanhf(rl_clip(mix(tanhf(mean[1]),hold,startup),-epsilon_limit,epsilon_limit));
    }
    float gate=unit((age-HERO_BALANCE_START_MS)/HERO_BALANCE_RAMP_MS);
    if (gate>0) {
        float correction[6];
        dense(s->hidden,input,bf_balance_0_weight,bf_balance_0_bias,160,64,true);
        dense(correction,s->hidden,bf_balance_1_weight,bf_balance_1_bias,64,6,false);
        for (unsigned i=0;i<6;++i) {
            float original=rl_clip(tanhf(mean[i]),-HERO_BALANCE_LIMIT,HERO_BALANCE_LIMIT);
            float corrected=rl_clip(original+HERO_BALANCE_BOUND*tanhf(correction[i])*gate,
                                    -HERO_BALANCE_LIMIT,HERO_BALANCE_LIMIT);
            mean[i]+=atanhf(corrected)-atanhf(original);
        }
    }
    gate=hero_observed_gate(s,input,age);
    s->blend=gate;
    if (gate>0) {
        float correction[6];
        dense(s->hidden,input,bf_correction_0_weight,bf_correction_0_bias,160,64,true);
        dense(correction,s->hidden,bf_correction_1_weight,bf_correction_1_bias,64,6,false);
        for (unsigned i=0;i<6;++i) {
            float original=rl_clip(tanhf(mean[i]),-epsilon_limit,epsilon_limit);
            float corrected=rl_clip(original+tanhf(correction[i])*gate,-epsilon_limit,epsilon_limit);
            mean[i]+=atanhf(corrected)-atanhf(original);
        }
    }
}

#endif
static float hero_spring(unsigned side,float q) {
    const unsigned nodes=(unsigned)(sizeof(bf_spring)/sizeof(float))/2;
    const float *ends=bf_spring_limits+2*side;
    float position=unit((q-ends[0])/(ends[1]-ends[0]))*(float)(nodes-1);
    unsigned lo=(unsigned)position;
    if (lo==nodes-1) --lo;
    const float *row=bf_spring+side*nodes;
    return mix(row[lo],row[lo+1],position-(float)lo);
}
#endif

#if defined(ROBOT_BOARD_FIELD_STAND) && !defined(ROBOT_HERO_GAIN1)
static void board_field_actor(HistoryGetup *s,const float input[160],float output[6]) {
    float features[131];
#ifdef ROBOT_HERO_CLOSED_LOOP
    /* #3084 was trained and evaluated with float32 history. */
    const float *rounded=input;
#else
    float rounded[160];
#if defined(__arm__)
    for (unsigned i=0;i<160;++i) {
        const __fp16 half = (__fp16)input[i];
        rounded[i] = (float)half;
    }
#else
    /* Host parity vectors have already been rounded by the exporter. */
    memcpy(rounded,input,sizeof(rounded));
#endif
#endif
    dense(s->hidden,rounded,bf_encoder_first_weight,bf_encoder_first_bias,160,192,true);
    dense(features,s->hidden,bf_encoder_second_weight,bf_encoder_second_bias,192,128,true);
    dense(features+128,features,bf_velocity_weight,bf_velocity_bias,128,3,false);
    dense(s->hidden,features,bf_action_hidden_weight,bf_action_hidden_bias,131,96,true);
    dense(output,s->hidden,bf_action_output_weight,bf_action_output_bias,96,6,false);
#ifdef ROBOT_HERO_CLOSED_LOOP
    hero_correct_mean(s,input,output);
#endif
    for (unsigned i=0;i<6;++i) output[i]=tanhf(output[i]);
}
#endif

static void rise(HistoryGetup *s,const float input[160],float output[6]) {
    float normalized[160];
    for (unsigned i=0;i<160;++i) normalized[i]=rl_clip((input[i]-rise_center[i])/rise_scale[i],-12,12);
    dense(s->hidden,normalized,rise_weight_0,rise_bias_0,160,256,true);
    dense(s->scratch,s->hidden,rise_weight_1,rise_bias_1,256,128,true);
    dense(s->hidden,s->scratch,rise_weight_2,rise_bias_2,128,64,true);
    dense(output,s->hidden,rise_weight_3,rise_bias_3,64,6,false);
    for (unsigned i=0;i<6;++i) output[i]=tanhf(output[i]);
}

static void balance(HistoryGetup *s,const float input[155],float output[6]) {
    float live[34];
    memcpy(live,input+124,31*sizeof(float));
    dense(s->hidden,input,encoder_weight_0,encoder_bias_0,155,128,true);
    dense(s->scratch,s->hidden,encoder_weight_1,encoder_bias_1,128,64,true);
    dense(live+31,s->scratch,encoder_weight_2,encoder_bias_2,64,3,false);
    dense(s->hidden,live,balance_weight_0,balance_bias_0,34,128,true);
    dense(s->scratch,s->hidden,balance_weight_1,balance_bias_1,128,64,true);
    dense(s->hidden,s->scratch,balance_weight_2,balance_bias_2,64,32,true);
    dense(output,s->hidden,balance_weight_3,balance_bias_3,32,6,false);
}

bool history_getup_selftest(HistoryGetup *s) {
#if defined(ROBOT_HERO_GAIN1)
    return gain1_selftest(&s->gain1);
#elif defined(ROBOT_BOARD_FIELD_STAND)
    float output[6];
    board_field_actor(s,bf_test_input,output);
    for (unsigned i=0;i<6;++i)
        if (!isfinite(output[i]) || fabsf(output[i]-bf_test_output[i])>0.001f) return false;
    return true;
#elif defined(ROBOT_CONTINUOUS_STANDING)
    (void)s;
    return continuous_standing_selftest();
#else
    float a[6],b[6];
    rise(s,rise_test_input,a);
    balance(s,balance_test_input,b);
    for (unsigned i=0;i<6;++i) {
        if (!isfinite(a[i]) || !isfinite(b[i]) || fabsf(a[i]-rise_test_expected[i])>0.001f ||
            fabsf(b[i]-balance_test_expected[i])>0.001f) return false;
    }
    return true;
#endif
}

void history_getup_anchor(HistoryGetup *s,const RlMeasurement *m) {
    memcpy(s->anchor_xy,m->xy,sizeof(s->anchor_xy));
    s->anchor_yaw=m->yaw;
}

void history_getup_reset(HistoryGetup *s,const RlMeasurement *m) {
    memset(s,0,sizeof(*s));
    history_getup_anchor(s,m);
#ifdef ROBOT_HERO_CLOSED_LOOP
    s->wheel_origin[0]=m->q[2];
    s->wheel_origin[1]=m->q[5];
#endif
    memcpy(s->motion_origin,m->xy,sizeof(s->motion_origin));
}

static float project(const float *row,const float *vector) {
    return row[0]*vector[0]+row[1]*vector[1]+row[2]*vector[2];
}

bool history_getup_pose(const RlMeasurement *m,const float quat[4],HistoryPose *pose) {
    const float w=quat[0],x=quat[1],y=quat[2],z=quat[3];
    float norm=w*w+x*x+y*y+z*z;
    if (!isfinite(norm) || fabsf(norm-1)>0.02f) return false;
    const float rotation[9]={1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y),
                             2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x),
                             2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)};
    float center[3],wheel[2][3];
    for (unsigned j=0;j<3;++j) center[j]=geometry_mass[0]*project(rotation+3*j,geometry_centers);
    for (unsigned side=0;side<2;++side) {
        float basis[9],position[3]={0};
        memcpy(basis,rotation,sizeof(basis));
        for (unsigned i=3*side;i<3*side+3;++i) {
            if (!isfinite(m->q[i])) return false;
            const float *local=geometry_rotation+9*i;
            const float cosine=cosf(m->q[i]),sine=sinf(m->q[i]);
            for (unsigned j=0;j<3;++j) {
                float *row=basis+3*j;
                position[j]+=project(row,geometry_offset+3*i);
                float a=row[0]*local[0]+row[1]*local[3]+row[2]*local[6];
                float b=row[0]*local[1]+row[1]*local[4]+row[2]*local[7];
                row[2]=row[0]*local[2]+row[1]*local[5]+row[2]*local[8];
                row[0]=a*cosine+b*sine;
                row[1]=-a*sine+b*cosine;
                center[j]+=geometry_mass[i+1]*(position[j]+project(row,geometry_centers+3*(i+1)));
            }
        }
        memcpy(wheel[side],position,sizeof(position));
    }
    float low=INFINITY;
    for (unsigned i=0;i<sizeof(belly_points)/sizeof(float);i+=3)
#ifdef ROBOT_CONTINUOUS_STANDING
        low=fminf(low,project(rotation+6,belly_points+i)-belly_radius[i/3]);
#else
        low=fminf(low,project(rotation+6,belly_points+i));
#endif
    pose->roll=atan2f(rotation[7],rotation[8]);
    pose->pitch=asinf(rl_clip(-rotation[6],-1,1));
    pose->yaw=atan2f(rotation[3],rotation[0]);
    pose->clearance=HG_WHEEL_RADIUS+low-fminf(wheel[0][2],wheel[1][2]);
    pose->wheel_spread=fabsf(wheel[0][2]-wheel[1][2]);
    pose->lead=center[0]-0.5f*(wheel[0][0]+wheel[1][0]);
    pose->com_height=center[2]-0.5f*(wheel[0][2]+wheel[1][2]);
    return true;
}

static float leg_error(const RlMeasurement *m,unsigned i) {
#ifdef ROBOT_BOARD_FIELD_STAND
    float x=m->q[i]-bf_rest[i];
#else
    float x=m->q[i]-rest[i];
#endif
    return i==0 || i==3 ? rl_wrap(x) : x;
}

static float max_leg_error(const RlMeasurement *m) {
    float peak=0;
    for (unsigned i=0;i<4;++i) peak=fmaxf(peak,fabsf(leg_error(m,legs[i])));
    return peak;
}

static float max_omega(const RlMeasurement *m) {
    return fmaxf(fabsf(m->omega[0]),fmaxf(fabsf(m->omega[1]),fabsf(m->omega[2])));
}

#ifdef ROBOT_BOARD_FIELD_STAND
bool history_getup_supported_pose(const RlMeasurement *m,const HistoryPose *pose) {
    if (max_omega(m)>.5f || fabsf(pose->roll)>.17f || fabsf(pose->pitch)>.17f ||
        fabsf(pose->clearance-.155f)>.045f || pose->wheel_spread>.045f) return false;
    for (unsigned i=0;i<4;++i) {
        unsigned index=legs[i];
        float error=m->q[index]-bf_supported_pose[index];
        if (!isfinite(error) || fabsf(error)>.20f) return false;
    }
    return true;
}

uint32_t history_getup_hip_guard(const RlMeasurement *m) {
    uint32_t reason=0;
    for (unsigned i=0;i<2;++i)
        if (m->q[i*3]<bf_hip_limits[i] || m->q[i*3]>bf_hip_limits[2+i])
            reason|=1U<<(11+i);
    return reason;
}
#endif

bool history_getup_ready(const RlMeasurement *m,const HistoryPose *pose,float confidence) {
    return confidence>=0.5f && fabsf(m->velocity[0])<=0.08f && max_omega(m)<=0.5f &&
           fabsf(pose->roll)<=0.13962634f && fabsf(pose->pitch)<=0.13962634f &&
           pose->wheel_spread<=0.030f && fabsf(pose->clearance-HG_STAND_HEIGHT)<=0.02f &&
           max_leg_error(m)<=0.15f;
}

void history_getup_observe(HistoryGetup *s,const RlMeasurement *m,const HistoryPose *pose,
                           float confidence,bool realign,float elapsed) {
#ifdef ROBOT_BOARD_FIELD_STAND
    (void)confidence;
    (void)realign;
#else
    if (confidence<0.25f || realign) history_getup_anchor(s,m);
#endif
    float dx=s->anchor_xy[0]-m->xy[0],dy=s->anchor_xy[1]-m->xy[1];
#ifndef ROBOT_BOARD_FIELD_STAND
    float distance=hypotf(dx,dy);
    if (distance>0.4f) {
        dx*=0.4f/distance; dy*=0.4f/distance;
        s->anchor_xy[0]=m->xy[0]+dx; s->anchor_xy[1]=m->xy[1]+dy;
    }
#endif
    const float c=cosf(pose->yaw),sn=sinf(pose->yaw),angle=s->anchor_yaw-pose->yaw;
    float live[31]={0},frame[32];
    for (unsigned i=0;i<3;++i) {
        live[i]=m->omega[i]*0.25f; live[3+i]=m->gravity[i];
    }
#ifdef ROBOT_BOARD_FIELD_STAND
    live[8]=5*BF_HEIGHT_COMMAND_M;
#else
    live[8]=5*HG_STAND_HEIGHT;
#endif
    for (unsigned i=0;i<4;++i) live[9+i]=leg_error(m,legs[i]);
    for (unsigned i=0;i<6;++i) {
        live[13+i]=m->qd[i]*0.05f; live[19+i]=s->policy_output[i];
    }
    live[25]=rl_clip(5*(c*dx+sn*dy),-2,2);
    live[26]=rl_clip(5*(c*dy-sn*dx),-2,2);
    live[27]=sinf(angle); live[28]=cosf(angle)-1;
    live[29]=2*m->velocity[0]; live[30]=2*m->velocity[1];
    for (unsigned i=0;i<31;++i) live[i]=rl_clip(live[i],-100,100);
    memcpy(frame,live,sizeof(live));
    memcpy(frame+19,s->previous_effort,sizeof(s->previous_effort));
    frame[31]=unit(elapsed/3);
    if (s->observed) {
        memmove(s->rise_history,s->rise_history+32,4*sizeof(frame));
        memmove(s->balance_history,s->balance_history+31,4*sizeof(live));
        memcpy(s->rise_history+128,frame,sizeof(frame));
        memcpy(s->balance_history+124,live,sizeof(live));
    } else {
        for (unsigned i=0;i<5;++i) {
            memcpy(s->rise_history+32*i,frame,sizeof(frame));
            memcpy(s->balance_history+31*i,live,sizeof(live));
        }
        s->observed=true;
    }
}

static bool reference_torque(const RlMeasurement *m,const HistoryPose *pose,float forward_world,
                             float t,float output[6]) {
    const float *u=teacher_u;
    unsigned part=0;
    while (part<3 && t>=pulse_ends[part]) ++part;
    float f=unit((t-(part ? pulse_ends[part-1] : 0))/0.055f);
    const float onset=.706f+.15f*u[16],time=fmaxf(t-onset,0),w=unit((t-onset)/(.12f+.08f*u[17]));
    const bool recovery=u[42]>0;
    const float qh=3.20f+.36f*u[18],qk=-3.56f+.29f*u[19];
    const float qh2=rest[0]+.22f*u[20],qk2=rest[1]+.26f*u[21];
    const float q1[6]={qh,qk,0,-qh+.15f*u[24],-qk+.15f*u[25],0};
    const float q2[6]={qh2,qk2,0,-qh2+rest[0]+rest[3]+.10f*u[26],-qk2+rest[1]+rest[4]+.10f*u[27],0};
    const float settle[6]={2.964f,-3.485f,0,-2.964f,3.485f,0};
    float progress=recovery ? (time-(.12f+.10f*u[44]))/(.43f+.36f*u[45]) :
        (time-(.36f+.28f*u[22]))/(.58f+.42f*u[23]);
    float fraction=smooth(unit(progress)),joint[6]={0},speed[6];
    for (unsigned side=0;side<2;++side) {
        const unsigned h=3*side,k=h+1;
        const float sign=side ? -1 : 1;
        const float first_h=recovery ? mix(settle[h],q1[h],.5f+.5f*u[43]) : q1[h];
        const float first_k=recovery ? mix(settle[k],q1[k],.5f+.5f*u[43]) : q1[k];
        joint[h]=(mix(first_h,q2[h],fraction)-m->q[h])*(35+20*u[28])-(2.7f+1.9f*u[30])*m->qd[h];
        joint[k]=(mix(first_k,q2[k],fraction)-m->q[k])*(50+24*u[29])-(2.6f+1.9f*u[31])*m->qd[k];
        joint[h]+=sign*(1.6f+3*u[34]);
        joint[k]+=sign*(-14+9*u[35])*(.8f+.6f*u[32+side])*(1-.22f*recovery*fraction);
        if (recovery) joint[k]+=10*(.8f+.6f*u[46])*(pose->roll+.12f*m->omega[0]);
    }
    float pitch_ref=mix(-.31f+.28f*u[36],.07f*u[37],fraction);
    float desired=(2+6*u[38])*pose->lead+(1.6f+4*u[39])*(pose->pitch-pitch_ref)+
        (.12f+.6f*u[40])*m->omega[1]-(.6f+1.6f*u[41])*forward_world;
    float lean=atan2f(pose->lead,fmaxf(pose->com_height,.11f));
    float catch_wheel=(4.5f+3.5f*u[47])*lean+(.55f+.52f*u[48])*m->omega[1]-
        (2.2f+2*u[49])*forward_world+.55f*u[50];
    float wheel=mix(desired,catch_wheel,recovery*unit((t-onset-.10f)/(.25f+.20f*u[51])));
    float yaw=(.07f+.08f*u[52])*m->omega[2]*recovery;
    joint[2]=wheel-yaw; joint[5]=wheel+yaw;
    if (!rl_joint_to_motor(m->q,m->qd,joint,output,speed)) return false;
    output[0]+=2*recovery*(1-fraction)*u[53];
    output[3]-=2*recovery*(1-fraction)*u[53];
    for (unsigned i=0;i<6;++i) {
        unsigned axis=i%3;
        float pulse=mix(pulse_motor[(part ? part-1 : 0)*3+axis],pulse_motor[part*3+axis],f);
        output[i]=mix(pulse,output[i],w);
    }
    return true;
}

bool history_getup_policy(HistoryGetup *s,const RlMeasurement *m,const HistoryPose *pose,
                          float confidence,float forward_world,bool realign,float elapsed,StartupPhase phase) {
    history_getup_observe(s,m,pose,confidence,realign,elapsed);
#if defined(ROBOT_BOARD_FIELD_STAND)
    (void)phase;
    (void)forward_world;
#ifdef ROBOT_HERO_GAIN1
    if (!gain1_step(&s->gain1,s->rise_history,s->residual)) return false;
    memcpy(s->policy_output,s->residual,sizeof(s->policy_output));
#else
    board_field_actor(s,s->rise_history,s->residual);
#endif
    for (unsigned i=0;i<6;++i) {
        if (!isfinite(s->residual[i])) return false;
#ifdef ROBOT_HERO_CLOSED_LOOP
        float target=bf_target_center[i]+bf_target_scale[i]*s->residual[i];
        bool wheel=i==2 || i==5;
        /* FoldTargets in the training run used wheel position. Its seated
         * wheel angles start at zero, so rebase the board encoders at enable. */
        s->target_q[i]=wheel ? s->wheel_origin[i/3]+target : target;
        s->target_qd[i]=0;
#else
        s->feedforward[i]=caps[i]*s->residual[i];
#endif
    }
    return true;
#elif defined(ROBOT_CONTINUOUS_STANDING)
    (void)phase;(void)forward_world;
    return continuous_standing_policy(s,m,pose,confidence,elapsed);
#endif
    const bool handed_off=phase==STARTUP_HANDOFF || phase==STARTUP_BALANCE;
    if (!handed_off && !s->parked) {
        const bool near=elapsed>.64f && pose->clearance>=HG_PARK_HEIGHT && pose->wheel_spread<.035f &&
            fabsf(pose->roll)<.43633f && fabsf(pose->pitch)<.43633f && max_leg_error(m)<.47f &&
            max_omega(m)<2.4f && fabsf(m->velocity[0])<.58f;
        s->park_steps=near ? s->park_steps+1 : 0;
        if (s->park_steps>=1U+(unsigned)lroundf(HG_PARK_DELAY*100)) {
            s->parked=true; s->parked_at=elapsed; history_getup_anchor(s,m);
        }
    }
    s->blend=handed_off ? 1 : (s->parked ? unit((elapsed-s->parked_at)/HG_BLEND_TIME) : 0);
    memset(s->residual,0,sizeof(s->residual));
    if (!handed_off) {
        rise(s,s->rise_history,s->residual);
        if (!reference_torque(m,pose,forward_world,elapsed,s->feedforward)) return false;
    }
    memset(s->policy_output,0,sizeof(s->policy_output));
    if (s->blend>0) balance(s,s->balance_history,s->policy_output);
    const float extra[]={.60f,.35f,0,.60f,.35f,0};
    for (unsigned i=0;i<6;++i) {
        bool wheel=i==2 || i==5;
        float bound=wheel ? 2 : 1;
        float action=rl_clip(s->policy_output[i]*s->blend,-bound,bound);
        s->policy_output[i]=action;
        s->target_q[i]=rest[i]+0.5f*action+copysignf(extra[i],action)*unit((fabsf(action)-.6f)/.4f);
        s->target_qd[i]=wheel ? 20*action : 0;
    }
    s->target_q[1]=rl_clip(s->target_q[1],target_knees[0],target_knees[1]);
    s->target_q[4]=rl_clip(s->target_q[4],target_knees[2],target_knees[3]);
    return true;
}

#ifdef ROBOT_HERO_CLOSED_LOOP
static bool hero_shaft_requests(const RlMeasurement *m,const float drive[6],float request[6],float shaft[6]) {
    request[2]=shaft[2]=drive[2];
    request[5]=shaft[5]=drive[5];
    for (unsigned side=0; side<2; ++side) {
        const unsigned h=3*side,k=h+1;
        const float sign=side ? -1.0f : 1.0f;
        const float beta=sign*m->q[k]+RL_PI*.5f;
        const float alpha_half=atan2f(sinf(beta),RL_LINK_RATIO+cosf(beta));
        const float sin_alpha=sinf(alpha_half);
        const float ratio=.5f+RL_LINK_RATIO*cosf(alpha_half)/
            (2.0f*sqrtf(1.0f-RL_LINK_RATIO*RL_LINK_RATIO*sin_alpha*sin_alpha));
        const float hip=sign*(drive[h]+drive[k]);
        const float knee=sign*drive[k]/ratio;

        const float u=bf_shaft_upper[side],v=bf_shaft_lower[side];
        const float bend=bf_shaft_bend_ref[side]+(m->q[k]-bf_shaft_knee_ref[side])*bf_shaft_knee_sign[side];
        const float cosine=cosf(bend),sine=sinf(bend);
        const float length_sq=u*u+v*v+2.0f*u*v*cosine;
        if (!isfinite(length_sq) || length_sq<=0) return false;
        const float length=sqrtf(length_sq);
        const float d_length=-u*v*sine/length*bf_shaft_knee_sign[side];
        const float d_polar=v*(v+u*cosine)/length_sq*bf_shaft_knee_sign[side];
        const float upper=HERO_PHYSICAL_UPPER_M,lower=HERO_PHYSICAL_LOWER_M;
        const float c=rl_clip((length_sq+upper*upper-lower*lower)/(2.0f*upper*length),-.999f,.999f);
        const float s=sqrtf(1.0f-c*c);
        const float d_source=-upper*s-upper*upper*s*c/sqrtf(lower*lower-(upper*s)*(upper*s));
        if (!isfinite(d_source) || d_source==0 || d_length==0) return false;
        const float polar=hip/bf_shaft_hip_sign[side];
        const float axial=(knee-polar*d_polar)/copysignf(fmaxf(fabsf(d_length),.025f),d_length);
        const float shaft_delta=.5f*axial*d_source;
        const float polar_rate=bf_shaft_hip_sign[side]*m->qd[h]+d_polar*m->qd[k];
        const float delta_rate=d_length*m->qd[k]/d_source;

        /* DM4/DM3 are right front/back. DM1/DM2 are left back/front. */
        const unsigned front=side ? k : h,back=side ? h : k;
        request[front]=-.5f*polar-shaft_delta;
        request[back]=-.5f*polar+shaft_delta;
        const float rate[2]={-polar_rate-delta_rate,-polar_rate+delta_rate};
        const unsigned axis[2]={front,back};
        for (unsigned i=0;i<2;++i) {
            const unsigned j=axis[i];
            if (!isfinite(request[j]) || !isfinite(rate[i])) return false;
            float limit=caps[j];
            if (request[j]*rate[i]>0) {
                float speed=fmaxf(0,fabsf(rate[i])-bf_shaft_speed_onset[j]);
                limit=fmaxf(12.0f,limit-bf_shaft_speed_slope[j]*speed);
            }
            shaft[j]=rl_clip(request[j],-limit,limit);
        }
    }
    return true;
}

static bool hero_getup_motor(HistoryGetup *s,const RlMeasurement *m,float ramp,float motor[6]) {
    float joint[6],drive[6],speed[6];
    for (unsigned i=0;i<6;++i) {
        if (!isfinite(m->q[i]) || !isfinite(m->qd[i]) || !isfinite(s->target_q[i])) return false;
        if (i==2 || i==5) {
            joint[i]=HERO_WHEEL_KP*(s->target_q[i]-m->q[i]);
        } else {
            float error=s->target_q[i]-m->q[i];
            if (i==0 || i==3) error=rl_wrap(error);
            joint[i]=HERO_KP*error-HERO_KD*m->qd[i];
            if (i==1 || i==4) joint[i]-=hero_spring(i/3,m->q[i]);
        }
    }
    if (!isfinite(ramp) || !rl_joint_to_motor(m->q,m->qd,joint,drive,speed)) return false;
#ifdef ROBOT_HERO_GAIN1
    if (!gain1_request(&s->gain1,drive)) return false;
#endif
    for (unsigned i=0;i<6;++i) {
        float width=bf_drive_free_speed[i]-bf_drive_rated_speed[i];
        float up=bf_drive_reference_caps[i]*unit((bf_drive_free_speed[i]-speed[i])/width);
        float low=-bf_drive_reference_caps[i]*unit((bf_drive_free_speed[i]+speed[i])/width);
        drive[i]=rl_clip(drive[i],low,up)*unit(ramp);
    }
    float request[6];
    if (!hero_shaft_requests(m,drive,request,motor)) return false;
    /* The actor's history contains the virtual drive signal in training axes. */
    for (unsigned i=0;i<6;++i) s->previous_effort[i]=drive[i]/bf_drive_reference_caps[i];
    memcpy(s->feedforward,request,sizeof(s->feedforward));
    return true;
}
#endif

bool history_getup_motor(HistoryGetup *s,const RlMeasurement *m,float ramp,float motor[6]) {
#if defined(ROBOT_HERO_CLOSED_LOOP)
    return hero_getup_motor(s,m,ramp,motor);
#elif defined(ROBOT_CONTINUOUS_STANDING)
    float zero[6]={0},unused[6],speed[6];
    if (!rl_joint_to_motor(m->q,m->qd,zero,unused,speed)) return false;
    for(unsigned i=0;i<6;++i) {
        if(!isfinite(s->feedforward[i])) return false;
        float width=joint_free_speed[i]-joint_rated_speed[i];
        float hi=caps[i]*unit((joint_free_speed[i]-speed[i])/width);
        float lo=-caps[i]*unit((joint_free_speed[i]+speed[i])/width);
        motor[i]=rl_clip(s->feedforward[i],lo,hi)*unit(ramp);
        s->previous_effort[i]=motor[i]/caps[i];
    }
    return true;
#else
    static const float kp[6]={40,60,0,40,60,0},kd[6]={2,2,HG_WHEEL_KD,2,2,HG_WHEEL_KD};
    float joint[6],speed[6];
    for (unsigned i=0;i<6;++i) {
        float e=s->target_q[i]-m->q[i];
        if (i==0 || i==3) e=rl_wrap(e);
        joint[i]=rl_clip(kp[i]*e+kd[i]*(s->target_qd[i]-m->qd[i]),-joint_effort_limit[i],joint_effort_limit[i]);
    }
    if (!rl_joint_to_motor(m->q,m->qd,joint,motor,speed)) return false;
    for (unsigned i=0;i<6;++i) {
        float width=joint_free_speed[i]-joint_rated_speed[i];
        float hi=caps[i]*unit((joint_free_speed[i]-speed[i])/width);
        float lo=-caps[i]*unit((joint_free_speed[i]+speed[i])/width);
        float value=mix(s->feedforward[i],motor[i],s->blend)+.22f*s->residual[i]*caps[i];
        if (!isfinite(value)) return false;
        value=rl_clip(value,lo,hi);
        motor[i]=value*unit(ramp);
        s->previous_effort[i]=ramp>0 ? value/caps[i] : 0;
    }
    return true;
#endif
}
