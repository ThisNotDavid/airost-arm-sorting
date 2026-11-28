#include <string.h>

#include "radio.h"
#include "rc.h"

#define ADC_MID 2048
#define DEADZONE 100
#define ADC_SPAN (4095 - ADC_MID - DEADZONE)
#define HISTORY 10

int8_t rc_stick(uint16_t adc) {
    int32_t v = (int32_t)adc - ADC_MID;
    if (v > DEADZONE)
        v -= DEADZONE;
    else if (v < -DEADZONE)
        v += DEADZONE;
    else
        return 0;
    v = v * 100 / ADC_SPAN;
    if (v > 100)
        v = 100;
    if (v < -100)
        v = -100;
    return (int8_t)v;
}

uint8_t rc_key_event(uint8_t pressed) {
    static uint8_t previous;
    uint8_t released = pressed == 0 ? previous : 0;
    previous = pressed;
    return released;
}

uint8_t rc_success_ratio(uint8_t ok) {
    static uint8_t history[HISTORY];
    static uint8_t next;
    uint8_t count = 0;
    history[next] = ok ? 1 : 0;
    next = (next + 1) % HISTORY;
    for (int i = 0; i < HISTORY; i++)
        count += history[i];
    return count;
}

void rc_packet(uint8_t *pkt, const uint16_t *adc, uint8_t key) {
    memset(pkt, 0, RADIO_PACKET_WIDTH);
    for (int i = 0; i < 4; i++)
        pkt[1 + i] = (uint8_t)rc_stick(adc[i]);
    pkt[5] = key;
}

void rc_format(char *out, const char *label, int8_t value) {
    int v = value < 0 ? -value : value;
    char *p = out + RC_FORMAT_WIDTH - 1;
    *p = 0;
    do {
        *--p = (char)('0' + v % 10);
        v /= 10;
    } while (v);
    *--p = value < 0 ? '-' : '+';
    while (p > out + 3)
        *--p = ' ';
    out[0] = label[0];
    out[1] = label[1];
    out[2] = ' ';
}
