#ifndef OLED_H
#define OLED_H

#include <stdint.h>

#define OLED_WIDTH 128
#define OLED_HEIGHT 64

extern uint8_t oled_fb[OLED_HEIGHT / 8][OLED_WIDTH];

uint8_t oled_init(void);
void oled_clear(void);
void oled_text(int x, int y, const char *s, int scale);
uint8_t oled_flush(void);

#endif
