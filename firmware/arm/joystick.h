#ifndef INC_JOYSTICK_H_
#define INC_JOYSTICK_H_

#include <stdint.h>

void remote_task(const uint8_t *pkt, uint32_t now, double *x, double *y, double *z, double *claw);

#endif
