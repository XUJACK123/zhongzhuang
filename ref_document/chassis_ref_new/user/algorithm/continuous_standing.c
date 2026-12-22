#include "continuous_standing.h"
#include "continuous_standing_model.h"
#include <math.h>
#include <string.h>

static const float cap[6]={20,20,2,20,20,2};
static float clip(float x,float a,float b) { return rl_clip(x,a,b); }
static float unit(float x) { return clip(x,0,1); }
static float smooth(float x) { x=unit(x); return x*x*(3-2*x); }
static void linear(float *y,const float *x,const float *w,const float *b,unsigned n,unsigned m,int activation) {
    for (unsigned i=0;i<m;++i) {
        float v=b[i];
        for (unsigned j=0;j<n;++j) v+=w[i*n+j]*x[j];
        y[i]=activation==1 ? tanhf(v) : activation==2 ? v/(1+expf(-v)) : v;
    }
}
static void head(float *y,const float *x,const float *w0,const float *b0,const float *w1,const float *b1) {
    float h[48];linear(h,x,w0,b0,38,48,1);linear(y,h,w1,b1,48,6,0);
    for (unsigned i=0;i<6;++i) y[i]=tanhf(y[i]);
}
#define HEAD(name,y,x) head(y,x,cs_##name##_0_weight,cs_##name##_0_bias,cs_##name##_2_weight,cs_##name##_2_bias)
static void inputs(HistoryGetup *s,const float *nominal,float x[38]) {
    for (unsigned i=0;i<32;++i) x[i]=clip((s->rise_history[128+i]-cs_student_center[128+i])/cs_student_scale[128+i],-4,4);
    memcpy(x+32,nominal,6*sizeof(float));
}
static void student(HistoryGetup *s,float out[6]) {
    float x[192];
    for (unsigned i=0;i<160;++i) x[i]=clip((s->rise_history[i]-cs_student_center[i])/cs_student_scale[i],-6,6);
    float age=s->rise_history[159]*3;
    for (unsigned i=0;i<32;++i) { float d=(age-cs_student_centers[i])/.10f; x[160+i]=expf(-d*d); }
    linear(s->hidden,x,cs_student_net_0_weight,cs_student_net_0_bias,192,160,2);
    linear(s->scratch,s->hidden,cs_student_net_2_weight,cs_student_net_2_bias,160,128,2);
    linear(out,s->scratch,cs_student_net_4_weight,cs_student_net_4_bias,128,6,1);
}
bool continuous_standing_selftest(void) {
    for (unsigned row=0;row<64;++row) {
        float y[6];HEAD(standing,y,cs_test_x+38*row);
        for (unsigned i=0;i<6;++i) if (!isfinite(y[i]) || fabsf(.15f*y[i]-cs_test_y[6*row+i])>1e-5f) return false;
    }
    return true;
}
bool continuous_standing_policy(HistoryGetup *s,const RlMeasurement *m,const HistoryPose *p,
                                float confidence,float elapsed) {
    unsigned age=(unsigned)lroundf(elapsed*100);float action[6],x[38];
    student(s,action);inputs(s,action,x);
    if (age>=40 && age%10==0) HEAD(rise,s->cs_rise,x);
    if (age>=40) for (unsigned i=0;i<6;++i) action[i]=clip(action[i]+.28f*s->cs_rise[i],-1,1);
    inputs(s,action,x);
    if (age>=20 && age<70 && age%5==0) HEAD(prefix,s->cs_prefix,x);
    if (age>=20) for (unsigned i=0;i<6;++i) {
        float coached=clip(action[i]+.20f*s->cs_prefix[i],-1,1);
        action[i]+=(coached-action[i])*unit((70.f-age)/12);
    }
    inputs(s,action,x);
    if (age>=55 && age<120 && age%5==0) HEAD(hard,s->cs_hard,x);
    if (age>=40) for (unsigned i=0;i<6;++i) {
        float coached=clip(action[i]+.18f*s->cs_hard[i],-1,1);
        action[i]+=(coached-action[i])*unit((120.f-age)/15);
    }
    unsigned knot=age/10;if(knot>11) knot=11;
    unsigned next=knot<11 ? knot+1 : knot;float f=unit(age/10.f-knot);
    for (unsigned i=0;i<6;++i) action[i]+=cs_delta[6*knot+i]+f*(cs_delta[6*next+i]-cs_delta[6*knot+i]);
    if (!s->cs_started) { s->cs_home[0]=m->q[1];s->cs_home[1]=m->q[4];s->cs_started=true; }
    if (age>=45 && age<80 && !s->cs_knee_decided) {
        float a=fabsf(rl_wrap(m->q[1]-s->cs_home[0]))*57.2957795f/11;
        float b=fabsf(rl_wrap(m->q[4]-s->cs_home[1]))*57.2957795f/11;
        float k[6]={a,b,fminf(a,b),m->omega[1]/5,action[1],action[4]},h[24],y;
        for(unsigned i=0;i<6;++i) k[i]=clip(k[i],-4,4);
        linear(h,k,cs_knee_0_weight,cs_knee_0_bias,6,24,1);linear(&y,h,cs_knee_2_weight,cs_knee_2_bias,24,1,0);
        s->cs_knee_amplitude=1/(1+expf(-clip(y,-7,7)));s->cs_knee_decided=true;
    }
    float pulse=age>=45 && age<80 ? -.09f*s->cs_knee_amplitude*unit((age-45.f)/5)*unit((age-40.f)/10)*unit((80.f-age)/10) : 0;
    action[1]+=pulse;action[4]+=pulse;
    for(unsigned i=0;i<6;++i) s->feedforward[i]=cap[i]*clip(action[i],-1,1);
    const float *g=cs_params;
    bool high=age>=g[2] && p->clearance>=g[1] && p->wheel_spread<.033f &&
              fabsf(p->roll)<.20f && fabsf(p->pitch)<.20f && confidence>=.5f;
    s->cs_count=high ? s->cs_count+1 : 0;
    if (!s->cs_supported && s->cs_count>=g[14]) {
        s->cs_supported=true;s->cs_entry_tick=age;memcpy(s->cs_entry_q,m->q,sizeof(m->q));
        for(unsigned i=0;i<6;++i) s->cs_entry_drive[i]=s->previous_effort[i]*cap[i];
        memcpy(s->cs_entry_xy,m->xy,sizeof(m->xy));s->cs_entry_pitch=p->pitch;
    }
    s->cs_speed+=.12f*(clip(m->velocity[0],-1,1)-s->cs_speed);
    if (s->cs_supported) {
        float t=(float)(age-s->cs_entry_tick),b=smooth(t/fmaxf(g[3],1)),joint[6]={0},mapped[6],speed[6];
        for (unsigned side=0;side<2;++side) {
            unsigned hip=3*side,knee=hip+1;
            float qh=s->cs_entry_q[hip]+b*(cs_target[hip]-s->cs_entry_q[hip]);
            float qk=s->cs_entry_q[knee]+b*(cs_target[knee]-s->cs_entry_q[knee]);
            joint[hip]=g[4]*rl_wrap(qh-m->q[hip])-g[6]*m->qd[hip];
            joint[knee]=g[5]*(qk-m->q[knee])-g[7]*m->qd[knee];
        }
        if (!rl_joint_to_motor(m->q,m->qd,joint,mapped,speed)) return false;
        float pitch=s->cs_entry_pitch+b*(cs_target_pitch[0]+g[15]-s->cs_entry_pitch);
        float travel=(m->xy[0]-s->cs_entry_xy[0])*cosf(p->yaw)+(m->xy[1]-s->cs_entry_xy[1])*sinf(p->yaw);
        float wheel=g[8]*(p->pitch-pitch)+g[9]*m->omega[1]+g[10]*s->cs_speed+g[12]*travel;
        for(unsigned i=0;i<6;++i) {
            float drive=s->cs_entry_drive[i]+b*(cs_effort[i]*g[13]-s->cs_entry_drive[i])+mapped[i];
            if(i==2 || i==5) drive+=wheel-g[11]*m->qd[i]+(i==2 ? 1 : -1)*m->omega[2];
            s->feedforward[i]=s->cs_entry_drive[i]+unit(t/8)*(drive-s->cs_entry_drive[i]);
        }
        for(unsigned i=0;i<6;++i) action[i]=clip(s->feedforward[i]/cap[i],-1,1);
        if (age%10==0) {inputs(s,action,x);HEAD(standing,s->cs_standing,x);}
        for(unsigned i=0;i<6;++i) s->feedforward[i]=cap[i]*clip(action[i]+.15f*s->cs_standing[i],-1,1);
    }
    s->blend=0;memset(s->residual,0,sizeof(s->residual));
    for(unsigned i=0;i<6;++i) if(!isfinite(s->feedforward[i])) return false;
    return true;
}
