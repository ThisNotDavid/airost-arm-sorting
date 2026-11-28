#include "stm32f1xx_hal.h"
#include "radio.h"

#define CE GPIO_PIN_0
#define CSN GPIO_PIN_1
#define SCK GPIO_PIN_2
#define MOSI GPIO_PIN_3
#define MISO GPIO_PIN_4

#define CONFIG 0x00
#define EN_AA 0x01
#define EN_RXADDR 0x02
#define SETUP_AW 0x03
#define RF_CH 0x05
#define RF_SETUP 0x06
#define STATUS 0x07
#define RX_ADDR_P0 0x0A
#define RX_PW_P0 0x11

#define W_REGISTER 0x20
#define R_RX_PAYLOAD 0x61
#define FLUSH_RX 0xE2
#define NOP 0xFF

#define CONFIG_CRC 0x08
#define CONFIG_RX 0x0B
#define RX_DR 0x40
#define STATUS_FLAGS 0x70

static void pin(uint16_t p, int high) {
    HAL_GPIO_WritePin(GPIOA, p, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static uint8_t swap(uint8_t b) {
    for (int i = 0; i < 8; i++) {
        pin(MOSI, b & 0x80);
        b <<= 1;
        pin(SCK, 1);
        b |= HAL_GPIO_ReadPin(GPIOA, MISO) == GPIO_PIN_SET;
        pin(SCK, 0);
    }
    return b;
}

static uint8_t command(uint8_t cmd, const uint8_t *out, uint8_t *in, int n) {
    pin(CSN, 0);
    uint8_t status = swap(cmd);
    for (int i = 0; i < n; i++) {
        uint8_t b = swap(out ? out[i] : NOP);
        if (in)
            in[i] = b;
    }
    pin(CSN, 1);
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

void radio_init(void) {
    static const uint8_t address[5] = {0x11, 0x22, 0x33, 0x44, 0x55};
    pin(CE, 0);
    pin(SCK, 0);
    pin(CSN, 1);
    write_reg(CONFIG, CONFIG_CRC);
    write_reg(EN_AA, 0x01);
    write_reg(EN_RXADDR, 0x01);
    write_reg(SETUP_AW, 0x03);
    write_reg(RF_CH, 0x02);
    write_reg(RF_SETUP, 0x0E);
    command(W_REGISTER | RX_ADDR_P0, address, NULL, 5);
    write_reg(RX_PW_P0, RADIO_PACKET_WIDTH);
    write_reg(STATUS, STATUS_FLAGS);
    command(FLUSH_RX, NULL, NULL, 0);
    write_reg(CONFIG, CONFIG_RX);
    HAL_Delay(2);
    pin(CE, 1);
}

uint8_t radio_receive(uint8_t *pkt) {
    if (read_reg(CONFIG) != CONFIG_RX) {
        radio_init();
        return 0;
    }
    if (!(command(NOP, NULL, NULL, 0) & RX_DR))
        return 0;
    command(R_RX_PAYLOAD, NULL, pkt, RADIO_PACKET_WIDTH);
    write_reg(STATUS, RX_DR);
    command(FLUSH_RX, NULL, NULL, 0);
    return 1;
}
