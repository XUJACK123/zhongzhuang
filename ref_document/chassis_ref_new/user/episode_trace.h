/* Passive single-episode recorder. DTCM is readable while the H723 runs. */
#ifndef EPISODE_TRACE_H
#define EPISODE_TRACE_H
#include "telemetry.h"
#include "startup_control.h"
#include "control_state.h"
#include <string.h>

typedef struct {
    uint32_t tick, phase, mode, fault, submitted_mask;
    float q[6], quaternion[4], torque[6], feedback_a[6];
    uint8_t dm[8], dji[8];
#ifdef ROBOT_SEATED_SUPPORTED
    uint32_t inhibit;
    float omega[3], qd[6];
    uint32_t imu_tick, remote_tick;
#endif
} EpisodeSample;

typedef struct {
    uint32_t schema, sample_bytes, count, complete, full;
#ifdef ROBOT_SEATED_SUPPORTED
    EpisodeSample samples[448];
#else
    EpisodeSample samples[560];
#endif
} EpisodeTrace;

extern volatile EpisodeTrace g_episode_trace;

static inline void episode_record(const TelemetryFrame *frame) {
    static uint32_t balance_since;
#ifdef ROBOT_SEATED_SUPPORTED
    static bool stopped;
    static uint32_t stopped_at;
#endif
    volatile EpisodeTrace *trace=&g_episode_trace;
    uint32_t count=trace->count;
#ifdef ROBOT_SEATED_SUPPORTED
    if (trace->complete || (!count && frame->mode!=CONTROL_ENABLING && frame->phase!=STARTUP_GETUP && !frame->fault)) return;
#else
    if (trace->complete || (!count && frame->phase!=STARTUP_GETUP)) return;
#endif
    bool terminal=frame->fault || frame->phase==STARTUP_FAILED || frame->phase==STARTUP_STOP;
#ifdef ROBOT_SEATED_SUPPORTED
    terminal=frame->fault || frame->phase==STARTUP_FAILED ||
             (frame->phase==STARTUP_STOP && frame->mode!=CONTROL_ENABLING);
#endif
#ifdef ROBOT_SEATED_SUPPORTED
    if (!count) stopped=false;
    if (terminal && !stopped) { stopped=true; stopped_at=frame->tick; }
    terminal=stopped && frame->tick-stopped_at>=200U;
#endif
    if (count) {
        const volatile EpisodeSample *prev=&trace->samples[count-1];
        if (frame->phase==STARTUP_BALANCE) {
            if (prev->phase!=STARTUP_BALANCE) balance_since=frame->tick;
#ifndef ROBOT_SEATED_SUPPORTED
            else if (frame->tick-balance_since>=10000U) terminal=true;
#else
            (void)balance_since;
#endif
        }
#ifdef ROBOT_SEATED_SUPPORTED
#if defined(ROBOT_BOARD_FIELD_SEATED)
        /* 1.2 s trial plus 200 ms stop tail fits in 448 samples. */
        unsigned period=frame->tick-trace->samples[0].tick<=200U ? 2U : 4U;
#else
        unsigned period=(frame->tick-trace->samples[0].tick<=400U || stopped) ? 2U : 200U;
#endif
#else
        unsigned period=frame->tick-trace->samples[0].tick<=200U ? 2U : 50U;
#endif
        if (!terminal && frame->phase==prev->phase && frame->mode==prev->mode &&
            frame->tick-prev->tick<period) return;
    }
    if (count==sizeof(trace->samples)/sizeof(trace->samples[0])) {
        trace->full=1;
        trace->complete=1;
        return;
    }
    if (!count) {
#ifdef ROBOT_SEATED_SUPPORTED
        trace->schema=2;
#else
        trace->schema=1;
#endif
        trace->sample_bytes=sizeof(EpisodeSample);
    }
    EpisodeSample row={.tick=frame->tick,.phase=frame->phase,.mode=frame->mode,
                       .fault=frame->fault,.submitted_mask=frame->submitted_mask};
    memcpy(row.q,frame->q,sizeof(row.q));
    memcpy(row.quaternion,frame->quaternion,sizeof(row.quaternion));
    memcpy(row.torque,frame->limited_motor_torque,sizeof(row.torque));
    memcpy(row.feedback_a,frame->feedback,sizeof(row.feedback_a));
    memcpy(row.dm,frame->dm,sizeof(row.dm));
    memcpy(row.dji,frame->dji,sizeof(row.dji));
#ifdef ROBOT_SEATED_SUPPORTED
    row.inhibit=frame->inhibit;
    memcpy(row.omega,frame->omega,sizeof(row.omega));
    memcpy(row.qd,frame->qd,sizeof(row.qd));
    row.imu_tick=frame->imu_tick;
    row.remote_tick=frame->remote_tick;
#endif
    trace->samples[count]=row;
    __asm volatile("" ::: "memory");
    trace->count=count+1;
    if (terminal) trace->complete=1;
}
#endif
