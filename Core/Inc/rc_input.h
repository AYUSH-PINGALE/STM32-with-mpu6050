#ifndef RC_INPUT_H
#define RC_INPUT_H

#include "ibus.h"
#include <stdint.h>
#include <stdbool.h>

typedef struct
{
    float roll;       // CH1: -1.0 to +1.0
    float pitch;      // CH2: -1.0 to +1.0
    float throttle;   // CH3:  0.0 to  1.0
    float yaw;        // CH4: -1.0 to +1.0

    bool switch_a;    // CH5
    bool switch_b;    // CH6

    bool valid;       // Receiver signal validity

} RC_Input_t;

void RC_Input_Update(const IBUS_Data_t *raw, RC_Input_t *processed);

#endif
