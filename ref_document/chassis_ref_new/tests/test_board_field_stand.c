#include "../user/algorithm/history_getup.c"
#include <assert.h>
#include <stdio.h>

int main(void) {
    HistoryGetup state = {0};
    RlMeasurement m = {0};
    HistoryPose pose = {.clearance = .155f, .roll = -.14f};
    float max_error = 0.f;
    unsigned rows = sizeof(bf_test_output)/sizeof(float)/6;
    for (unsigned i=0;i<rows;++i) {
        float action[6];
        board_field_actor(&state,bf_test_input+160*i,action);
        for (unsigned j=0;j<6;++j) {
            assert(isfinite(action[j]));
            max_error=fmaxf(max_error,fabsf(action[j]-bf_test_output[i*6+j]));
        }
    }
    assert(max_error < 1e-5f);
    memcpy(m.q,bf_supported_pose,sizeof(m.q));
    assert(history_getup_supported_pose(&m,&pose));
    pose.clearance = 0.f;
    assert(!history_getup_supported_pose(&m,&pose));
    assert(history_getup_hip_guard(&m) == 0);
    m.q[0] = bf_hip_limits[2]+.001f;
    assert(history_getup_hip_guard(&m) == (1U<<11));
    m.q[3] = bf_hip_limits[1]-.001f;
    assert(history_getup_hip_guard(&m) == ((1U<<11)|(1U<<12)));
    printf("update %u: %u actor vectors, max error %.8g; pose gate and hip guards passed\n",
           g_board_field_checkpoint_update,rows,max_error);
    return 0;
}
