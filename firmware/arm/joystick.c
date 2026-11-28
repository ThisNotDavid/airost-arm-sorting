#include <string.h>

#include "stm32f1xx_hal.h"
#include "joystick.h"

#define SENSITIVITY 0.18
#define LINK_TIMEOUT_MS 300
#define KEY_HOME 1

static double clamp_d(double v, double a, double b) {
    if (v < a) return a;
    if (v > b) return b;
    return v;
}

void remote_task(const uint8_t *pkt, uint32_t now, double *p_x, double *p_y, double *p_z, double *pClawAngle) {
	static int8_t sticks[4];
	static uint32_t last_rx;

	if (pkt && pkt[0] == 0) {
		sticks[0] = (int8_t)pkt[1];
		sticks[1] = (int8_t)pkt[2];
		sticks[2] = (int8_t)pkt[4];
		sticks[3] = (int8_t)pkt[3];
		last_rx = now;
		if (pkt[5] == KEY_HOME) {
			*p_x = 0.0;
			*p_y = 0.0;
			*p_z = 24.0;
		}
	}
	if (now - last_rx > LINK_TIMEOUT_MS)
		memset(sticks, 0, sizeof sticks);

	for (uint8_t i = 0; i < 4; i++) {
		double delta = sticks[i] / 100.0;

		switch (i) {
		case 0:
			*p_x += delta * SENSITIVITY;
			*p_x = clamp_d(*p_x, -24.0, 24.0);
			break;
		case 1:
			*p_y += delta * SENSITIVITY;
			*p_y = clamp_d(*p_y, 0.0, 24.0);
			break;
		case 2:
			*p_z += delta * SENSITIVITY;
			*p_z = clamp_d(*p_z, 0.0, 24.0);
			break;
		case 3:
			*pClawAngle += delta * SENSITIVITY * 10;
			*pClawAngle = clamp_d(*pClawAngle, 0.0, 90.0);
			break;
		}
	}
}
