#include "can_command_allowed.h"
#include <assert.h>
#include <string.h>
int main(void) {
    uint8_t zero[8]={0}, torque[8]={1}, special[8];
    memset(special,0xff,8);special[7]=0xfd;
    assert(can_command_allowed(0x3fe,zero));
    assert(can_command_allowed(0x200,zero));
    for(unsigned id=1;id<=4;++id) assert(can_command_allowed(id,special));
    special[7]=0xfc;
#ifdef ROBOT_SEATED_SUPPORTED
    assert(can_command_allowed(0x3fe,torque));
    assert(can_command_allowed(0x200,torque));
    for(unsigned id=1;id<=4;++id) assert(can_command_allowed(id,special));
#else
    assert(!can_command_allowed(0x3fe,torque));
    assert(!can_command_allowed(0x200,torque));
    for(unsigned id=1;id<=4;++id) assert(!can_command_allowed(id,special));
#endif
    assert(!can_command_allowed(5,special));
    special[0]=0;
    assert(!can_command_allowed(1,special));
    special[0]=0xff; special[7]=0xfe;
    assert(!can_command_allowed(1,special));
    return 0;
}
