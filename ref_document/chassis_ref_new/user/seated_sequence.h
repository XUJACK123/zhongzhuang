#ifndef SEATED_SEQUENCE_H
#define SEATED_SEQUENCE_H
#include <math.h>
#include <stdbool.h>

/* Frozen seated_contact_sequence_v1, in 31D observation coordinates.
 * A negative index selects the learned tracking network. */
static inline int seated_motion(const float obs[31], const float thresholds[6]) {
    float pitch = obs[3];
    float hip = (obs[9] - obs[11]) * 0.5f;
    float knee = (obs[10] - obs[12]) * 0.5f;
    float wheel = (obs[15] + obs[18]) * 0.5f;
    float previous_hip = (obs[19] - obs[22]) * 0.5f;
    float previous_knee = (obs[20] - obs[23]) * 0.5f;
    float previous_wheel = (obs[21] + obs[24]) * 0.5f;
    bool cold = true;
    for (unsigned i = 19; i < 25; ++i) cold &= fabsf(obs[i]) < 0.001f;
    bool reverse = cold || previous_wheel < -0.9f;
    bool finished = obs[25] > thresholds[1] && wheel < -0.55f;
    if (reverse && !finished)
        return (cold || (previous_knee > 0.53f && wheel > thresholds[0])) ? 0 : 1;
    if ((reverse && finished) || (previous_hip > -0.32f && previous_wheel > 0.35f && hip > thresholds[2]))
        return 2;
    if ((pitch > thresholds[4] && hip < -0.25f && wheel < thresholds[5]) || (knee < 0.43f && hip < 0.32f))
        return -1;
    return (pitch > thresholds[3] || (previous_hip < -0.80f && previous_knee > 0.15f && previous_knee < 0.55f)) ? 4 : 3;
}
#endif
