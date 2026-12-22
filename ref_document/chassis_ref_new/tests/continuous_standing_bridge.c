#include "algorithm/continuous_standing.h"
#include <string.h>
static HistoryGetup controller;
void cs_bridge_reset(void) { memset(&controller,0,sizeof(controller)); }
int cs_bridge(const float *history,const float *q,const float *qd,const float *omega,
              const float *xy,float velocity,float clearance,float pitch,float elapsed,float *out) {
    RlMeasurement m={0};HistoryPose p={.clearance=clearance,.pitch=pitch};
    memcpy(controller.rise_history,history,160*sizeof(float));
    memcpy(m.q,q,sizeof(m.q));memcpy(m.qd,qd,sizeof(m.qd));memcpy(m.omega,omega,sizeof(m.omega));
    memcpy(m.xy,xy,sizeof(m.xy));m.velocity[0]=velocity;
    if(!continuous_standing_policy(&controller,&m,&p,1,elapsed)) return 0;
    memcpy(out,controller.feedforward,6*sizeof(float));
    for(unsigned i=0;i<6;++i) controller.previous_effort[i]=out[i]/(i%3==2 ? 2 : 20);
    return 1;
}
