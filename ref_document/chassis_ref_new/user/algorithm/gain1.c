/* Gain1 minute 10. Input: oldest to newest, five 32-element board frames.
 * State is episode local. Clear it on enable, never at the balance handoff. */
#include "gain1.h"
#include <math.h>
#include <string.h>

typedef struct {
    int rows, cols;
    const int16_t *w;
    const float *scale, *bias, *fp;
} Layer;
#include "weights.h"

static float clip(float x,float lo,float hi) { return x<lo?lo:x>hi?hi:x; }
static float sat(float x,float m) { return clip(x,-m,m); }
static float unit(float x) { return clip(x,0,1); }
static float mix(float x,float y,float a) { return x+a*(y-x); }
static float sigmoid(float x) { return 1.f/(1.f+expf(-x)); }
static float ramp(float a,float b) { return unit(fminf(a,b)); }
enum Act { NONE, ELU, SILU, TANH };
static void run(const Layer *l,const float *x,float *y,enum Act fn) {
    const int16_t *w=l->w;
    for(int i=0;i<l->rows;i++) {
        float a=0,b=0,c=0,d=0;
        if(l->fp) {
            const float *r=l->fp+i*l->cols;
            for(int k=0;k<l->cols;k++) a+=x[k]*r[k];
        }
        int j=l->fp?l->cols:0;
        for(;j+3<l->cols;j+=4) {
            a+=x[j]*w[j]; b+=x[j+1]*w[j+1];
            c+=x[j+2]*w[j+2]; d+=x[j+3]*w[j+3];
        }
        for(;j<l->cols;j++) a+=x[j]*w[j];
        float u=l->bias[i]+(l->fp?a:((a+b)+(c+d))*l->scale[i]);
        if(fn==ELU && u<0) u=expm1f(u);
        if(fn==SILU) u*=sigmoid(u);
        if(fn==TANH) u=tanhf(u);
        y[i]=u;
        if(w) w+=l->cols;
    }
}
static void normalize(float *out,const float *h,const float *mu,const float *sd,float bound) {
    for(int j=0;j<160;j++) out[j]=sat((h[j]-mu[j])/sd[j],bound);
}
static float support_gate(Gain1 *s,const float *h,float age) {
    float z[4];
    normalize(s->x,h,sup_center,sup_scale,8);
    run(&sup0,s->x,s->a,ELU); run(&sup1,s->a,s->b,ELU); run(&sup2,s->b,z,NONE);
    float p=unit((sigmoid(z[0])-.85f)/.05f);
    if(age>1100) {
        int k=0;
        for(int i=0;i<160;i++) {
            int j=i%32;
            if(j<6 || (j>=9 && j<25) || j==29 || j==30) {
                s->x[k]=sat((h[i]-stand_center[k])/stand_scale[k],8);
                ++k;
            }
        }
        run(&stand0,s->x,s->a,ELU); run(&stand1,s->a,s->b,ELU); run(&stand2,s->b,z,NONE);
        p=fmaxf(p,unit((sigmoid(z[0])-.5f)/.08f)*unit((age-1100)/150));
    }
    run(&gate0,h,s->a,ELU); run(&gate1,s->a,z,NONE);
    return p*unit((age-680)/30)*sigmoid(z[0]);
}
/* The two extreme heads share the encoder and gates with the normal policy. */
static void actor(Gain1 *s,const float *h,float *out,float *lo,float *hi) {
    bool pre=s->tick<7;
    float age=h[159]*3000, delta[6], extra[6];
    run(pre?&pre0:&main0,h,s->a,ELU);
    run(pre?&pre1:&main1,s->a,s->b,ELU);
    run(pre?&pre2:&main2,s->b,s->b+128,NONE);
    run(pre?&pre3:&main3,s->b,s->a,ELU);
    run(pre?&pre4:&main4,s->a,out,NONE);
    if(pre) {
        float knee=sat((h[138]-startup[0])/startup[1],1);
        out[1]=atanhf(sat(mix(tanhf(out[1]),knee,.5f*unit((160-age)/50)),.999999f));
        run(&start0,h,s->a,ELU); run(&start1,s->a,delta,NONE);
        for(int i=0;i<6;i++) out[i]=tanhf(out[i]+delta[i]);
        return;
    }
    float g=support_gate(s,h,age);
    run(&bal0,h,s->a,ELU); run(&bal1,s->a,delta,TANH);
    for(int i=0;i<6;i++) {
        float u=sat(tanhf(out[i]),.999999f);
        out[i]+=atanhf(sat(u+.91422f*unit((age-350)/10)*delta[i],.999999f))-atanhf(u);
    }
    run(&corr0,h,s->a,ELU); run(&corr1,s->a,delta,TANH);
    run(&hold0,h,s->a,ELU); run(&hold1,s->a,extra,TANH);
    for(int i=0;i<6;i++) {
        float room=(i%3==2?.18f:.14f)*g*unit((age-950)/100);
        float u=sat(tanhf(out[i]),.999999f),bias=out[i]-atanhf(u);
        float *dst[]={lo,hi,out};
        for(int j=0;j<3;j++) {
            float sign=j==0?-.99999976f:.99999976f;
            float m=bias+atanhf(sat(u+g*(j==2?delta[i]:sign),.999999f));
            float v=sat(tanhf(m),.9999999f);
            dst[j][i]=tanhf(m+(atanhf(sat(v+room*(j==2?extra[i]:sign),.9999999f))-atanhf(v)));
        }
    }
}
static void fold_step(Gain1 *s,const float *h,int t,float *a) {
    if(t==39) {
        static const int col[]={0,1,3,4,5,9,10,11,12,13,14,15,16,17,18};
        float score=0;
        for(int i=0;i<15;i++) {
            float x=0;
            for(int j=0;j<5;j++) x+=h[j*32+col[i]];
            float u=(x*.2f-fold_good[i])/fold_board_scale[i];
            float v=(x*.2f-fold_bad[i])/fold_board_scale[i];
            score+=u*u-v*v;
        }
        s->fold_on=score>0;
    }
    memcpy(a,nominal+6*t,6*sizeof(float));
    if(s->fold_on) {
        normalize(s->x,h,fold_mean,fold_scale,8);
        run(&fold0,s->x,s->a,TANH); run(&fold1,s->a,s->b,TANH);
        float gain=.1f*ramp((t-39)/5.f,(70-t)/5.f);
        for(int i=0;i<6;i++) a[i]=sat(a[i]+gain*s->b[i],1);
    }
}

// Interpolate the six linear balance laws in estimated coordinates.
static float interp(const float *arr,int width,int k,int j,float w) {
    return mix(arr[k*width+j],arr[(k+1)*width+j],w);
}
static void feedback_step(Gain1 *s,const float *y,float height,float pitch,float strength,
                          bool capture,float fade,float *a) {
    int k=0;
    while(k<4 && height>=height_mm[k+1]) k++;
    float w=unit((height-height_mm[k])/(height_mm[k+1]-height_mm[k]));
    float goal[21]={0},error[21];
    goal[0]=capture?s->origin[0]:s->ascent[0];
    goal[1]=capture?s->origin[1]:s->ascent[1];
    goal[7]=capture?s->origin[7]:s->ascent[2];
    for(int i=0;i<6;i++) goal[i<2?5+i:9+i]=interp(vector,6,k,i,w);
    goal[6]+=pitch;
    if(capture) {
        float dq[21];
        for(int j=0;j<21;j++) {
            goal[j]=mix(s->origin[j],goal[j],fade);
            dq[j]=sat(100*(goal[j]-s->goal[j]),5);
            s->goal[j]=goal[j];
        }
        goal[8]=dq[5]; goal[9]=dq[6];
        for(int j=0;j<4;j++) goal[15+j]=dq[11+j];
    }
    for(int j=0;j<21;j++) error[j]=(y[j]-goal[j])/norm[j];
    for(int i=0;i<6;i++) {
        float sum=0;
        for(int j=0;j<21;j++) sum+=interp(matrix,126,k,21*i+j,w)*error[j];
        if(capture && i%3==2) sum*=1.55f;
        a[i]=sat(interp(targets,6,k,i,w)+strength*(interp(trim,6,k,i,w)-sum),1);
    }
}
static bool lift(Gain1 *s,const float *h,int t,float *a) {
    float y[28],lo[6],hi[6],v[6];
    actor(s,h,a,lo,hi);
    normalize(s->x,h,obs_x_mean,obs_x_std,20);
    run(&linear_obs,s->x,y,NONE);
    run(&res0,s->x,s->a,SILU); run(&res1,s->a,s->b,SILU); run(&res2,s->b,s->a,NONE);
    for(int j=0;j<28;j++) {
        y[j]=(y[j]+s->a[j])*obs_y_std[j]+obs_y_mean[j];
        if(!isfinite(y[j])) return false;
    }
    if(t==70) {
        s->ascent[0]=y[0]; s->ascent[1]=y[1]; s->ascent[2]=y[7];
    }
    if(t<96) {
        const float *r=recipe+(t-70)*11;
        static const float slew[3]={.19f,.21f,.36f};
        feedback_step(s,y,(y[21]+r[2])*1000,r[4],r[0],false,0,v);
        for(int i=0;i<6;i++) {
            float u=mix(a[i],v[i],r[1])+r[5+i];
            if(i%3==2) u+=r[3]*tanhf(y[9]*.5f);
            a[i]=sat(s->previous[i]+sat(u-s->previous[i],slew[i%3]),1);
        }
    }
    if(t>=85) {
        float tilt=fmaxf(fabsf(y[5]),fabsf(y[6])), rate=fmaxf(fabsf(y[8]),fabsf(y[9]));
        bool rec=t>=98 && !s->recentered && y[27]>.5f && y[21]>=.04f && tilt<.24f && rate<2.2f;
        if(t==85 || rec) {
            memcpy(s->origin,y,sizeof(s->origin));
            memcpy(s->goal,y,sizeof(s->goal));
            s->stage=clip(y[21]*1000-12,height_mm[0],height_mm[5]);
            s->recentered=rec;
        }
        if(t>93 && y[22]>.08f && y[23]>.08f && y[22]+y[23]>.45f &&
           tilt<.22f && rate<1.65f && y[21]*1000>s->stage-30)
            s->stage=fminf(height_mm[5],s->stage+.65f);
        float f=unit((t-85)/11.f);
        f=f*f*(3-2*f);
        feedback_step(s,y,s->stage,0,1.2f,true,f,v);
        for(int i=0;i<6;i++) a[i]=mix(a[i],v[i],f);
    }
    for(int i=0;i<6;i++) a[i]=clip(a[i],fminf(lo[i],hi[i]),fmaxf(lo[i],hi[i]));
    if(t>=85 && t<=97) {
        float knee=.16f*unit((98-t)/4.f)*fmaxf(unit((-y[9]-1)/3),unit((y[4]-.08f)/.45f));
        a[1]=sat(a[1]+knee,1); a[4]=sat(a[4]-knee,1);
    }
    return true;
}
static float regress(const float *h,const float *mu,const float *sd,const float *w,int n,int k) {
    float val=w[80*n+k];
    for(int i=0;i<80;i++) {
        int j=i/16*32+i%16+(i%16>=6?3:0);
        val+=sat((h[j]-mu[i])/sd[i],5)*w[i*n+k];
    }
    return val;
}
static void adapt(Gain1 *s,const float *h,int t) {
    if(t<4) { s->factor[0]=s->factor[1]=1; return; }
    if(t==4) {
        s->pred[0]=unit(regress(h,mu0,sd0,wt0,1,0));
        for(int i=0;i<3;i++) s->pred[1+i]=sat(s->pred[0]>.5f?
            regress(h,mu2,sd2,wt2,3,i):regress(h,mu1,sd1,wt1,3,i),1);
    }
    bool delayed=s->pred[0]>.5f;
    s->lag=delayed?params[1]+(t>=70?params[16]:0):0;
    float first=unit((73-t)/8.f), last=unit((t-96)/8.f);
    float z=s->pred[1], correction=copysignf(unit((fabsf(z)-params[14])/(1-params[14])),z);
    static const float margin[]={.12f,.16f,.18f,0};
    for(int m=0;m<2;m++) {
        float residual=0;
        for(int i=0;i<4;i++) {
            float x=i==3?(float)delayed:s->pred[i+1];
            float v=copysignf(unit((fabsf(x)-margin[i])/(1-margin[i])),x);
            const float *p=params+30+6*i+m;
            residual+=v*(p[0]*first+p[2]*(1-first-last)+p[4]*last);
        }
        float gain=params[0]+(t>=70?params[15]:0)+m*params[17];
        s->factor[m]=1/(1+.05f*correction*gain)/(1+.05f*sat(residual,1.6f)*unit((170-t)/30.f));
    }
}

static void bilateral(float *a,const float *v,float amp) {
    for(int i=0;i<6;i++) a[i]=sat(a[i]+(i==3||i==4?-amp:amp)*v[i%3],1);
}
static void adjust(Gain1 *s,const float *h,int t,float *a) {
    const float *x=h+128;
    if(t>85 && t<151) {
        normalize(s->x,h,asc_mean,asc_scale,8);
        run(&asc0,s->x,s->a,TANH); run(&asc1,s->a,s->b,TANH);
        float amp=.08f*ramp((t-85)/6.f,(151-t)/8.f);
        for(int i=0;i<6;i++) a[i]=sat(a[i]+amp*s->b[i],1);
    }
    if(t>=5 && t<=8) a[1]=sat(a[1]+right_knee[t-5],1);
    if(t>=90 && t<=116) {
        const float *f=feedback,*r=rate_reference+2*(t-90);
        float dx=sat(4*x[0]-r[0],1),dy=sat(4*x[1]-r[1],1);
        float ak=f[5]+f[7]*dx,k=f[2]+f[9]*dy,w=f[3]+f[8]*dy;
        float amp=ramp((t-f[0]+1)/3,(f[0]+f[1]-t)/3);
        for(int j=0;j<6;j+=3) {
            float sign=j?-1:1;
            a[j]=sat(a[j]+amp*sat(sign*f[4]+f[6],.06f),1);
            a[j+1]=sat(a[j+1]+amp*sat(sign*k+ak,.105f),1);
            a[j+2]=sat(a[j+2]+amp*sat(w,.14f),1);
        }
    }
    if(t>=66 && t<=134) {
        float w=ramp((t-blend[0]+1)/blend[8],(blend[1]-t+1)/blend[9]);
        for(int i=0;i<6;i++) {
            float d=(command_reference[6*(t-65)+i]-a[i])*blend[2+i%3];
            a[i]=sat(a[i]+w*sat(d,blend[5+i%3]),1);
        }
    }
    if(t==85) s->gate=unit((x[3]+.12f*x[1]-.116f)/.006f);
    if(t>85 && t<97) bilateral(a,params+11,s->gate*ramp((t-85)/3.f,(97-t)/3.f));
    if(t>=87 && t<=140) {
        const float *p=s->gate>0?pitch_control:params+3,*r=pitch_reference+2*(t-65);
        float e=(x[3]-r[1]+p[2]*(x[1]-r[0])*4)/p[3];
        bilateral(a,p+4,ramp((t-p[0]+1)/3,(p[0]+p[1]-t)/4)*clip(e,p[7]>0?0:-1,1));
    }
    if(t>=80 && t<110) {
        const float *r=tracking+2*(t-80);
        float e=sat((x[3]-r[1]+.12f*(x[1]-r[0]))/.035f,1),v[3];
        for(int i=0;i<3;i++) v[i]=sat(params[24+i]*e+params[27+i]*ramp((t-84)/3.f,(98-t)/3.f),.14f);
        bilateral(a,v,ramp((t-79)/5.f,(110-t)/6.f));
    }
}
bool gain1_step(Gain1 *s,const float h[160],float action[6]) {
    for(int i=0;i<160;i++) if(!isfinite(h[i])) return false;
    int t=(int)s->tick;
    adapt(s,h,t);
    if(t<7) actor(s,h,action,NULL,NULL);
    else if(t<70) fold_step(s,h,t,action);
    else if(!lift(s,h,t,action)) return false;
    memcpy(s->previous,action,sizeof(s->previous));
    if(t>=7) for(int i=0;i<6;i++) action[i]=sat(action[i],.9999999f);
    adjust(s,h,t,action);
    for(int i=0;i<6;i++) if(!isfinite(action[i])) return false;
    if(s->tick<1000000) s->tick++;
    return true;
}
bool gain1_request(Gain1 *s,float drive[6]) {
    if(!s->tick) return false;
    for(int i=0;i<6;i++) {
        float u=drive[i],old=s->requested?s->last[i]:u;
        s->last[i]=u;
        drive[i]=(u+s->lag*(u-old))*s->factor[i%3==2];
        if(!isfinite(drive[i])) return false;
    }
    s->requested=true;
    return true;
}
bool gain1_selftest(Gain1 *s) {
    float a[6];
    memset(s,0,sizeof(*s));
    bool ok=gain1_step(s,test_h,a);
    for(int i=0;ok && i<6;i++) ok=fabsf(a[i]-test_a[i])<.001f;
    memset(s,0,sizeof(*s));
    return ok;
}
