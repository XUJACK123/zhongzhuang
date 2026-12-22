/* Host-only bridge to the same readiness and startup code compiled for the board. */
#include "chassis.c"

bool replay_completed(void) { return g_startup.completed; }
int replay_gate(unsigned tick, const float inputs[15], bool first) {
    if (first) memset(&g_startup,0,sizeof(g_startup));
    memcpy(g_measurement.q,inputs,6*sizeof(float));
    memcpy(g_measurement.gravity,inputs+6,3*sizeof(float));
    memcpy(g_measurement.velocity,inputs+9,2*sizeof(float));
    memcpy(g_measurement.omega,inputs+11,3*sizeof(float));
    g_estimator_quality.confidence=inputs[14];
    bool ready=startup_ready();
    startup_step(&g_startup,tick,true,ready,ready,true);
    return g_startup.phase;
}
