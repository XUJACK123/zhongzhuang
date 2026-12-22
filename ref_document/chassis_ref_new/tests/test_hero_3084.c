#include "../user/algorithm/history_getup.c"
#include "../user/motor_io.h"

#include <assert.h>
#include <stdio.h>

static int16_t dm_command(const uint8_t payload[8],unsigned id) {
    return (int16_t)(payload[2*(id-1)] | (uint16_t)payload[2*(id-1)+1]<<8);
}

int main(void) {
    HistoryGetup state = {0};
    HistoryPose pose = {0};
    const unsigned count=sizeof(hero_parity_action)/sizeof(float)/6;
    float action_error=0, drive_error=0, shaft_error=0;
    uint8_t dm[8],dji[8];
    assert(g_board_field_checkpoint_update==3084 && history_getup_selftest(&state));
    assert(ROBOT_CONTROL_VERSION==0xB3084002U);
    assert(caps[0]==44.f && caps[1]==44.f && caps[2]==2.f);
    for (unsigned i=0;i<count;++i) {
        RlMeasurement m={0};
        float output[6],motor[6];
        memcpy(m.q,hero_parity_q+6*i,sizeof(m.q));
        memcpy(m.qd,hero_parity_qd+6*i,sizeof(m.qd));
        history_getup_reset(&state,&m);
        memcpy(state.rise_history,hero_parity_history+160*i,sizeof(state.rise_history));
        board_field_actor(&state,state.rise_history,output);
        for (unsigned j=0;j<6;++j) {
            assert(isfinite(output[j]));
            action_error=fmaxf(action_error,fabsf(output[j]-hero_parity_action[6*i+j]));
            float target=bf_target_center[j]+bf_target_scale[j]*output[j];
            assert(fabsf(target-hero_parity_command[6*i+j])<.0005f);
            state.target_q[j]=target;
        }
        assert(history_getup_motor(&state,&m,hero_parity_ramp[i],motor));
        for (unsigned j=0;j<6;++j) {
            float drive=state.previous_effort[j]*bf_drive_reference_caps[j];
            drive_error=fmaxf(drive_error,fabsf(drive-hero_parity_drive[6*i+j]));
            shaft_error=fmaxf(shaft_error,fabsf(motor[j]-hero_parity_shaft[6*i+j]));
            assert(fabsf(motor[j])<=caps[j]+1.e-6f);
        }
        assert(motor_encode(motor,dm,dji));
        assert(history_getup_motor(&state,&m,0,motor));
        for (unsigned j=0;j<6;++j) assert(motor[j]==0 && state.previous_effort[j]==0);
    }
    assert(action_error<1.e-4f && drive_error<.015f && shaft_error<.03f);

    /* Replay the 284 ms H723 sample through the corrected actuator chain. */
    RlMeasurement m={0};
    memcpy(m.q,hero_parity_field_q,sizeof(m.q));
    memcpy(m.qd,hero_parity_field_qd,sizeof(m.qd));
    history_getup_reset(&state,&m);
    memcpy(state.target_q,hero_parity_field_command,sizeof(state.target_q));
    float motor[6];
    assert(history_getup_motor(&state,&m,1,motor));
    for (unsigned j=0;j<6;++j) assert(fabsf(motor[j]-hero_parity_field_shaft[j])<.03f);
    assert(motor_encode(motor,dm,dji));
    const int16_t right_front=dm_command(dm,4),right_back=dm_command(dm,3);
    assert(right_front>8000 && right_back< -8000);
    const float legal[6]={44,-44,2,44,-44,-2};
    const float over_limit[6]={44.01f,0,0,0,0,0};
    assert(motor_encode(legal,dm,dji));
    assert(!motor_encode(over_limit,dm,dji));

    memset(&m,0,sizeof(m));
    memcpy(m.q,bf_rest,sizeof(m.q));
    m.q[2]=37.f; m.q[5]=-24.f;
    history_getup_reset(&state,&m);
    assert(history_getup_policy(&state,&m,&pose,0,0,false,0,STARTUP_GETUP));
    assert(state.target_qd[2]==0 && state.target_qd[5]==0);
    assert(fabsf(state.target_q[2]-37.f)<=10 && fabsf(state.target_q[5]+24.f)<=10);
    assert(history_getup_motor(&state,&m,1,motor));
    float prior_request=motor[2];
    m.q[2]+=1.f;
    assert(history_getup_motor(&state,&m,1,motor));
    assert(fabsf(motor[2]-prior_request+.1f)<1.e-6f);
    m.qd[2]=NAN;
    assert(!history_getup_motor(&state,&m,1,motor));

    printf("Hero #%u: %u vectors, action error %.8g, virtual drive error %.8g N m, physical shaft error %.8g N m\n",
           g_board_field_checkpoint_update,count,action_error,drive_error,shaft_error);
    printf("Field replay at 284 ms: DM4 CAN %+d, DM3 CAN %+d\n",right_front,right_back);
    return 0;
}

