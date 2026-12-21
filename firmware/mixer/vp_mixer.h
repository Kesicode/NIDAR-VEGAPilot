#ifndef VP_MIXER_H
#define VP_MIXER_H

#include <stdbool.h>
#include "vp_types.h"

/*
 * Quad-X Motor Layout (Body frame: +X Forward, +Y Right, +Z Down):
 *   Motor 0: Front-Right (CCW)  -> thrust - roll + pitch + yaw
 *   Motor 1: Rear-Left   (CCW)  -> thrust + roll - pitch + yaw
 *   Motor 2: Front-Left  (CW)   -> thrust + roll + pitch - yaw
 *   Motor 3: Rear-Right  (CW)   -> thrust - roll - pitch - yaw
 */
vp_status_t vp_mixer_quad_x(
    bool armed,
    float thrust,
    float roll,
    float pitch,
    float yaw,
    vp_motor_output_t *out
);

void vp_mixer_output_disarmed(vp_motor_output_t *out);

#endif /* VP_MIXER_H */
