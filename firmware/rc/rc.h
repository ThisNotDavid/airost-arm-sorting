#ifndef RC_H
#define RC_H

#include <stdint.h>

#define RC_FORMAT_WIDTH 8

int8_t rc_stick(uint16_t adc);
uint8_t rc_key_event(uint8_t pressed);
uint8_t rc_success_ratio(uint8_t ok);
void rc_packet(uint8_t *pkt, const uint16_t *adc, uint8_t key);
void rc_format(char *out, const char *label, int8_t value);

#endif
