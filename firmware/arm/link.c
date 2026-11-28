#include <stdio.h>
#include <stdlib.h>

#include "link.h"

#define LINK_LINE 40
#define LINK_MAX_TENTHS 1800

static char line[LINK_LINE];
static uint8_t len;
static uint8_t overflow;

static int parse(double servo[LINK_SERVOS]) {
	long tenths[LINK_SERVOS];
	char *p = line;

	for (uint8_t i = 0; i < LINK_SERVOS; i++) {
		char *end;
		tenths[i] = strtol(p, &end, 10);
		if (end == p || tenths[i] < 0 || tenths[i] > LINK_MAX_TENTHS || (*end != ' ' && *end != '\0'))
			return 0;
		p = end;
	}
	while (*p == ' ')
		p++;
	if (*p != '\0')
		return 0;
	for (uint8_t i = 0; i < LINK_SERVOS; i++)
		servo[i] = tenths[i] / 10.0;
	return 1;
}

int link_feed(uint8_t c, double servo[LINK_SERVOS]) {
	if (c == '\r')
		return 0;
	if (c != '\n') {
		if (len < LINK_LINE - 1)
			line[len++] = (char)c;
		else
			overflow = 1;
		return 0;
	}
	line[len] = '\0';
	int ok = !overflow && parse(servo);
	len = 0;
	overflow = 0;
	return ok;
}

void link_slew(double now[LINK_SERVOS], const double target[LINK_SERVOS], double step) {
	for (uint8_t i = 0; i < LINK_SERVOS; i++) {
		double d = target[i] - now[i];
		if (d > step)
			d = step;
		if (d < -step)
			d = -step;
		now[i] += d;
	}
}

int link_report(const double servo[LINK_SERVOS], char buf[LINK_REPORT]) {
	int t[LINK_SERVOS];
	for (uint8_t i = 0; i < LINK_SERVOS; i++)
		t[i] = (int)(servo[i] * 10 + 0.5);
	return snprintf(buf, LINK_REPORT, "S %d %d %d %d %d %d\n", t[0], t[1], t[2], t[3], t[4], t[5]);
}
