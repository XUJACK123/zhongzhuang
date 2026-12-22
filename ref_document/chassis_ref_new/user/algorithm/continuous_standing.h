#ifndef CONTINUOUS_STANDING_H
#define CONTINUOUS_STANDING_H
#include "history_getup.h"
bool continuous_standing_policy(HistoryGetup *s,const RlMeasurement *m,const HistoryPose *p,
                                float confidence,float elapsed);
bool continuous_standing_selftest(void);
#endif
