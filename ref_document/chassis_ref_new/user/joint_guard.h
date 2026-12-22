#ifndef JOINT_GUARD_H
#define JOINT_GUARD_H
#include "algorithm/rl.h"
#include "algorithm/model/model.h"
#include "robot_config.h"
#include <math.h>
#include <stdint.h>
/* First failing control sample. Reasons: geometry 1, RK low/high 2/4,
 * LK low/high 8/16, six speed channels 32..1024. */
typedef struct {
    uint32_t tick, reasons;
    float q[6], qd[6], limits[4];
} JointGuardDiagnostic;
static inline uint32_t joint_guard_evaluate(const RlMeasurement *m,bool geometry,float limits[4]) {
    for(unsigned i=0;i<4;++i) limits[i]=rl_physical_knee_limits[i]+(i%2 ? .02f : -.02f);
#ifdef ROBOT_CONTINUOUS_STANDING
    limits[3]=ROBOT_LEFT_KNEE_UPPER_RAD+.02f;
#endif
    if(!geometry) return 1;
    uint32_t why=0;
    if(m->q[1]<limits[0]) why|=2;
    if(m->q[1]>limits[1]) why|=4;
    if(m->q[4]<limits[2]) why|=8;
    if(m->q[4]>limits[3]) why|=16;
    for(unsigned i=0;i<6;++i) if(fabsf(m->qd[i])>(i==2 || i==5 ? 75 : 35)) why|=32U<<i;
    return why;
}
#endif
