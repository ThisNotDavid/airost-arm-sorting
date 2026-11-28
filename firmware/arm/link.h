#ifndef INC_LINK_H_
#define INC_LINK_H_

#include <stdint.h>

#define LINK_SERVOS 6
#define LINK_REPORT 40

int link_feed(uint8_t c, double servo[LINK_SERVOS]);
void link_slew(double now[LINK_SERVOS], const double target[LINK_SERVOS], double step);
int link_report(const double servo[LINK_SERVOS], char buf[LINK_REPORT]);

#endif
