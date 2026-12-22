/* Generated PPO parameters are used by the capture and supported trial profiles. */
#include "algorithm/model/residual_parameters.h"
#if !defined(RL_PROFILE_SEATED_SHADOW) || (ROBOT_ENABLE_OUTPUT && !defined(ROBOT_SEATED_SUPPORTED))
#error "Residual seated profile requires capture or the explicit supported trial"
#endif
static struct {
    unsigned tick, teacher_tick, identifier_tick, balance_tick;
    bool identified;
    float history[4*IDENT_CHANNELS], estimate[5], local[6], residual[6], latent[5];
    float integral[2][4];
} seated;

void rl_seated_reset(void) { memset(&seated,0,sizeof(seated)); }

static void seated_identify(const float *obs, bool cold) {
    if (seated.identified) return;
    if (cold) {
        seated.identifier_tick=0;
        memset(seated.history,0,sizeof(seated.history));
    }
    unsigned t=seated.identifier_tick++;
    if (!t || t>32) return;
    unsigned offset=((t-1)/8)*IDENT_CHANNELS;
    for (unsigned i=0;i<IDENT_CHANNELS;i++) {
        seated.history[offset+i]+=(obs[id_channels[i]]-id_center[offset+i])/8.f;
    }
    if (t!=32) return;
    for (unsigned k=0;k<5;k++) {
        float sum=id_offset[k];
        for (unsigned j=0;j<4*IDENT_CHANNELS;j++)
            sum+=seated.history[j]/id_scale[j]*id_coef[j*5+k];
        seated.estimate[k]=sum;
    }
    seated.identified=true;
}

static void seated_compensate(const float *obs,float *a) {
    if (!seated.identified) return;
    for (unsigned side=0;side<2;side++) {
        unsigned h=side*3, k=h+1, idx=9+side*2;
        float q=comp_defaults[k]+obs[idx+1];
        float target=rl_clip(comp_defaults[k]+.5f*rl_clip(a[k],-1,1),comp_limits[2*side],comp_limits[2*side+1]);
        float th=rl_clip(40*(rl_wrap(.5f*rl_clip(a[h],-1,1)-obs[idx])-obs[13+h]),-comp_effort[h],comp_effort[h]);
        float tk=rl_clip(60*(target-q)-40*obs[13+k],-comp_effort[k],comp_effort[k]);
        float beta=(side ? -q : q)+RL_PI*.5f;
        float half=atan2f(sinf(beta),comp_ratio[0]+cosf(beta));
        float s=comp_ratio[0]*sinf(half);
        float r=.5f+.5f*comp_ratio[0]*cosf(half)/sqrtf(1-s*s);
        float new_k=tk/rl_clip(seated.estimate[2*side+1],.8f,1);
        float new_h=(th-r*tk)/rl_clip(seated.estimate[2*side],.8f,1)+r*new_k;
        a[h]+=(new_h-th)/20.f;
        a[k]+=(new_k-tk)/30.f;
    }
}

static void seated_trim(const float *obs,float *a,unsigned ticks,unsigned side_of_handoff) {
    if (ticks<200) return;
    float *integral=seated.integral[side_of_handoff];
    for (unsigned i=0;i<4;i++) if (fabsf(obs[9+i])>.35f) {
        memset(integral,0,4*sizeof(float));
        return;
    }
    for (unsigned i=0;i<4;i++) {
        integral[i]=rl_clip(integral[i]-.004f*obs[9+i],-.24f,.24f);
        a[i+(i>=2)]+=integral[i];
    }
}

static void seated_mix(const float *u,float *a,float scale) {
    for (unsigned i=0;i<6;i++) {
        float v=0;
        for (unsigned j=0;j<5;j++) v+=mix[i*5+j]*u[j];
        a[i]=scale*v;
    }
}

/* On entry a contains the shared-hip tracking actor's six raw actions. */
static bool seated_rise(const float *obs,float *a) {
    const unsigned tick=seated.tick++;
    bool cold=true;
    for (unsigned i=19;i<25;i++) cold &= fabsf(obs[i])<.001f;
    seated_identify(obs,cold);
    if (cold) seated.teacher_tick=0;
    unsigned stage=0, t=seated.teacher_tick++;
    while (stage<5 && t>=teacher_ends[stage]) stage++;
    if (stage<5) {
        const float *m=teacher_targets+3*stage;
        float h=m[0],w=m[2];
        if (stage>=2) {
            h+=.35f*tanhf(feedback[0]*obs[1]+feedback[1]*obs[3]);
            w+=1.2f*tanhf(feedback[2]*obs[29]+feedback[3]*obs[25]);
        }
        a[0]=h; a[1]=m[1]; a[2]=w; a[3]=-h; a[4]=-m[1]; a[5]=w;
    }
    seated_compensate(obs,a);
    if (tick>=32 && tick<172) {
        unsigned block=(tick-32)/5;
        if ((tick-32)%5==0) {
            if (!seated.identified) return false;
            float x[20],u[5];
            for (unsigned j=0;j<14;j++) x[j]=(obs[channels[j]]-local_ref[block*14+j])/scales[j];
            for (unsigned j=0;j<5;j++) x[14+j]=(seated.estimate[j]-local_ctx[j])/.1f;
            x[19]=1;
            for (unsigned i=0;i<5;i++) {
                float dot=0;
                for (unsigned j=0;j<20;j++) dot+=local_law[(block*5+i)*20+j]*x[j];
                u[i]=rl_clip(local_strength[0]*dot,-1,1);
            }
            seated_mix(u,seated.local,1);
        }
        for (unsigned i=0;i<6;i++) a[i]+=seated.local[i];
    }
    if (tick>=32 && tick<600 && seated.identified) {
        if ((tick-32)%6==0) {
            float x[34], h1[64],h2[64],out[5];
            float phase=fminf((tick-32)/228.f,1);
            for (unsigned j=0;j<14;j++) x[j]=obs[channels[j]]/scales[j];
            for (unsigned j=0;j<5;j++) x[14+j]=(seated.estimate[j]-(j==4?1.f:.9f))/.1f;
            x[19]=phase; x[20]=sinf(phase*2*RL_PI); x[21]=cosf(phase*2*RL_PI); x[22]=(tick>=100);
            memcpy(x+23,a,6*sizeof(float)); memcpy(x+29,seated.latent,5*sizeof(float));
            for (unsigned j=0;j<34;j++) x[j]=rl_clip(x[j],-6,6);
            if (!dense(x,34,h1,64,res_w0,res_b0,false)) return false;
            for (unsigned j=0;j<64;j++) h1[j]=tanhf(h1[j]);
            if (!dense(h1,64,h2,64,res_w1,res_b1,false)) return false;
            for (unsigned j=0;j<64;j++) h2[j]=tanhf(h2[j]);
            if (!dense(h2,64,out,5,res_w2,res_b2,false)) return false;
            for (unsigned j=0;j<5;j++) seated.latent[j]=tanhf(1.5f*tanhf(out[j]));
            seated_mix(seated.latent,seated.residual,.85f);
        }
        for (unsigned i=0;i<6;i++) a[i]+=seated.residual[i];
    }
    seated_trim(obs,a,tick+1,0);
    return finite_array(a,6);
}

static bool seated_balance(const float *obs,float *a) {
    a[0]-=rl_clip(hip_strength[0]*obs[9],-.3f,.3f);
    a[3]-=rl_clip(hip_strength[0]*obs[11],-.3f,.3f);
    seated_compensate(obs,a);
    seated_trim(obs,a,++seated.balance_tick,1);
    return finite_array(a,6);
}
