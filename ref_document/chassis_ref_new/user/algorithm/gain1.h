#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    unsigned tick;
    bool fold_on, recentered, requested;
    float previous[6], origin[21], goal[21], ascent[3], stage;
    float pred[4], factor[2], lag, last[6], gate;
    float x[160], a[192], b[160];
} Gain1;

bool gain1_step(Gain1 *s, const float h[160], float action[6]);
bool gain1_request(Gain1 *s, float drive[6]);
bool gain1_selftest(Gain1 *s);
