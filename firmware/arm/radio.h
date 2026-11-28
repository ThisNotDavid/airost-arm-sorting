#ifndef RADIO_H
#define RADIO_H

#include <stdint.h>

#define RADIO_PACKET_WIDTH 32

void radio_init_rx(void);
void radio_init_tx(void);
uint8_t radio_receive(uint8_t *pkt);
uint8_t radio_send(const uint8_t *pkt);

#endif
