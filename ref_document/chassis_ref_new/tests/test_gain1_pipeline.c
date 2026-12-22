/* Offline only. Invert recorded board features to test the firmware frame builder.
 * Recorded effort is reinjected here: this is not a closed-loop plant simulation. */
#include "../user/algorithm/history_getup.c"
#include <stdio.h>
#include <assert.h>
_Static_assert(ROBOT_ENABLE_OUTPUT==0,"shadow required");
_Static_assert(ROBOT_CONTROL_VERSION==0xB1212008U,"wrong controller");

int main(void) {
    HistoryGetup state={0};
    HistoryPose pose={0};
    RlMeasurement m={0};
    FILE *f=fopen("model_bundles/gain1/reference.bin","rb");
    assert(f && history_getup_selftest(&state));
    float row[178],shaft[6],max_frame=0,max_action=0;
    for(int lane=0;lane<12;lane++) {
        memset(&m,0,sizeof(m));
        m.q[2]=37; m.q[5]=-24;
        history_getup_reset(&state,&m);
        assert(!state.gain1.tick && !state.gain1.requested && !state.observed);
        for(int t=0;t<650;t++) {
            assert(fread(row,sizeof(float),178,f)==178);
            float *x=row+128;
            for(int i=0;i<3;i++) {m.omega[i]=4*x[i]; m.gravity[i]=x[3+i];}
            for(int i=0;i<4;i++) m.q[legs[i]]=bf_rest[legs[i]]+x[9+i];
            for(int i=0;i<6;i++) {
                m.qd[i]=20*x[13+i];
                state.previous_effort[i]=x[19+i];
            }
            pose.yaw=-atan2f(x[27],1+x[28]);
            float c=cosf(pose.yaw),sn=sinf(pose.yaw);
            m.xy[0]=(-c*x[25]+sn*x[26])*.2f;
            m.xy[1]=(-sn*x[25]-c*x[26])*.2f;
            m.velocity[0]=x[29]*.5f; m.velocity[1]=x[30]*.5f;
            assert(history_getup_policy(&state,&m,&pose,1,0,false,t*.01f,STARTUP_GETUP));
            for(int j=0;j<160;j++) max_frame=fmaxf(max_frame,fabsf(state.rise_history[j]-row[j]));
            for(int j=0;j<6;j++) {
                max_action=fmaxf(max_action,fabsf(state.residual[j]-row[160+j]));
                float origin=j==2?37.f:j==5?-24.f:0;
                float expected=origin+bf_target_center[j]+bf_target_scale[j]*state.residual[j];
                assert(fabsf(expected-state.target_q[j])<.00001f);
            }
            for(int sub=0;sub<5;sub++) {
                assert(history_getup_motor(&state,&m,fminf(1,(t*5+sub)/100.f),shaft));
                for(int i=0;i<6;i++) assert(isfinite(shaft[i]) && fabsf(shaft[i])<=caps[i]+1e-6f);
            }
        }
    }
    fclose(f);
    m.qd[2]=NAN;
    assert(!history_getup_motor(&state,&m,1,shaft));
    printf("frame max=%g, integrated action max=%g, 39000 motor updates\n",max_frame,max_action);
    return max_frame>.00001f || max_action>.001f;
}
