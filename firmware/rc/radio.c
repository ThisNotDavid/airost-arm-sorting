#include "main.h"
#include "radio.h"

#define CONFIG 0x00
#define EN_AA 0x01
#define EN_RXADDR 0x02
#define SETUP_AW 0x03
#define SETUP_RETR 0x04
#define RF_CH 0x05
#define RF_SETUP 0x06
#define STATUS 0x07
#define RX_ADDR_P0 0x0A
#define TX_ADDR 0x10
#define RX_PW_P0 0x11

#define W_REGISTER 0x20
#define R_RX_PAYLOAD 0x61
#define W_TX_PAYLOAD 0xA0
#define FLUSH_TX 0xE1
#define FLUSH_RX 0xE2
#define NOP 0xFF

#define CONFIG_CRC 0x08
#define CONFIG_TX 0x0A
#define CONFIG_RX 0x0B
#define RX_DR 0x40
#define TX_DS 0x20
#define MAX_RT 0x10
#define STATUS_FLAGS 0x70
#define SEND_TIMEOUT_MS 5

static const uint8_t address[5] = {0xBB, 0xB1, 0x35, 0x0F, 0xEB};

static void write_pin(GPIO_TypeDef *port, uint16_t pin, int high) {
    HAL_GPIO_WritePin(port, pin, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void ce(int high) {
    write_pin(NRF_CE_GPIO_Port, NRF_CE_Pin, high);
}

static void csn(int high) {
    write_pin(NRF_CSN_GPIO_Port, NRF_CSN_Pin, high);
}

static void sck(int high) {
    write_pin(NRF_SCK_GPIO_Port, NRF_SCK_Pin, high);
}

static uint8_t swap(uint8_t b) {
    for (int i = 0; i < 8; i++) {
        write_pin(NRF_MOSI_GPIO_Port, NRF_MOSI_Pin, b & 0x80);
        b <<= 1;
        sck(1);
        b |= HAL_GPIO_ReadPin(NRF_MISO_GPIO_Port, NRF_MISO_Pin) == GPIO_PIN_SET;
        sck(0);
    }
    return b;
}

static uint8_t command(uint8_t cmd, const uint8_t *out, uint8_t *in, int n) {
    csn(0);
    uint8_t status = swap(cmd);
    for (int i = 0; i < n; i++) {
        uint8_t b = swap(out ? out[i] : NOP);
        if (in)
            in[i] = b;
    }
    csn(1);
    return status;
}

static void write_reg(uint8_t reg, uint8_t value) {
    command(W_REGISTER | reg, &value, NULL, 1);
}

static uint8_t read_reg(uint8_t reg) {
    uint8_t value;
    command(reg, NULL, &value, 1);
    return value;
}

static void init(uint8_t config) {
    ce(0);
    sck(0);
    csn(1);
    write_reg(CONFIG, CONFIG_CRC);
    write_reg(EN_AA, 0x01);
    write_reg(EN_RXADDR, 0x01);
    write_reg(SETUP_AW, 0x03);
    write_reg(SETUP_RETR, 0x03);
    write_reg(RF_CH, 0x02);
    write_reg(RF_SETUP, 0x0E);
    command(W_REGISTER | RX_ADDR_P0, address, NULL, 5);
    command(W_REGISTER | TX_ADDR, address, NULL, 5);
    write_reg(RX_PW_P0, RADIO_PACKET_WIDTH);
    write_reg(STATUS, STATUS_FLAGS);
    command(FLUSH_RX, NULL, NULL, 0);
    command(FLUSH_TX, NULL, NULL, 0);
    write_reg(CONFIG, config);
    HAL_Delay(2);
}

void radio_init_rx(void) {
    init(CONFIG_RX);
    ce(1);
}

void radio_init_tx(void) {
    init(CONFIG_TX);
}

uint8_t radio_receive(uint8_t *pkt) {
    if (read_reg(CONFIG) != CONFIG_RX) {
        radio_init_rx();
        return 0;
    }
    if (!(command(NOP, NULL, NULL, 0) & RX_DR))
        return 0;
    command(R_RX_PAYLOAD, NULL, pkt, RADIO_PACKET_WIDTH);
    write_reg(STATUS, RX_DR);
    command(FLUSH_RX, NULL, NULL, 0);
    return 1;
}

uint8_t radio_send(const uint8_t *pkt) {
    if (read_reg(CONFIG) != CONFIG_TX) {
        radio_init_tx();
        return 0;
    }
    command(W_TX_PAYLOAD, pkt, NULL, RADIO_PACKET_WIDTH);
    ce(1);
    uint32_t start = HAL_GetTick();
    uint8_t status;
    do {
        status = command(NOP, NULL, NULL, 0);
    } while (!(status & (TX_DS | MAX_RT)) && HAL_GetTick() - start < SEND_TIMEOUT_MS);
    ce(0);
    write_reg(STATUS, STATUS_FLAGS);
    if (status & TX_DS)
        return 1;
    command(FLUSH_TX, NULL, NULL, 0);
    return 0;
}
