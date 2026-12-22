#ifndef CAN_COMMAND_ALLOWED_H
#define CAN_COMMAND_ALLOWED_H
#include <stdbool.h>
#include <stdint.h>
#include "robot_config.h"

/* Keep output-disabled profiles disarmed at the transport boundary. */
static inline bool can_command_allowed(uint16_t id,const uint8_t data[8]) {
#if defined(RL_PROFILE_SEATED_SHADOW) || defined(ROBOT_HISTORY_GETUP)
    if (id==0x3fe || id==0x200) {
#if !defined(ROBOT_SEATED_SUPPORTED) || !ROBOT_ENABLE_OUTPUT
        for (unsigned i=0;i<8;++i) if (data[i]) return false;
#endif
        return true;
    }
    if (id<1 || id>4) return false;
#if defined(ROBOT_SEATED_SUPPORTED) && ROBOT_ENABLE_OUTPUT
    if (data[7]!=0xfc && data[7]!=0xfd) return false;
#else
    if (data[7]!=0xfd) return false;
#endif
    for (unsigned i=0;i<7;++i) if (data[i]!=0xff) return false;
#else
    (void)id; (void)data;
#endif
    return true;
}
#endif
