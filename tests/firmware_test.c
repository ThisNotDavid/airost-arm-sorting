#include <math.h>
#include <stdio.h>
#include <string.h>

#include "stm32f1xx_hal.h"
#include "joystick.h"
#include "radio.h"

#define CE GPIO_PIN_0
#define CSN GPIO_PIN_1
#define SCK GPIO_PIN_2
#define MOSI GPIO_PIN_3
#define MISO GPIO_PIN_4

#define CONFIG 0x00
#define EN_RXADDR 0x02
#define SETUP_AW 0x03
#define RF_CH 0x05
#define RF_SETUP 0x06
#define STATUS 0x07
#define RX_ADDR_P0 0x0A
#define RX_PW_P0 0x11

GPIO_TypeDef fake_gpioa;

static struct {
    uint8_t reg[0x20][5];
    uint8_t payload[RADIO_PACKET_WIDTH];
    int ce, csn, sck, mosi;
    int in_byte, in_bits, index;
    uint8_t cmd, out_byte, next_out;
    int out_bit;
} nrf;

static int failures;

#define CHECK(cond) do { if (!(cond)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #cond); failures++; } } while (0)

static void nrf_reset(void) {
    memset(&nrf, 0, sizeof nrf);
    memset(nrf.reg, 0xA5, sizeof nrf.reg);
    nrf.reg[STATUS][0] = 0x0E;
    nrf.csn = 1;
}

static void nrf_byte(uint8_t in) {
    int i = nrf.index;
    if (i == 0) {
        nrf.cmd = in;
    } else if ((nrf.cmd & 0xE0) == 0x20) {
        int r = nrf.cmd & 0x1F;
        if (r == STATUS)
            nrf.reg[STATUS][0] &= (uint8_t)~(in & 0x70);
        else if (i <= 5)
            nrf.reg[r][i - 1] = in;
    }
    if ((nrf.cmd & 0xE0) == 0x00 && i < 5)
        nrf.next_out = nrf.reg[nrf.cmd & 0x1F][i];
    else if (nrf.cmd == 0x61 && i < RADIO_PACKET_WIDTH)
        nrf.next_out = nrf.payload[i];
    else
        nrf.next_out = 0;
    nrf.index++;
}

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state) {
    int v = state == GPIO_PIN_SET;
    CHECK(port == GPIOA);
    if (pin == CE) {
        nrf.ce = v;
    } else if (pin == CSN) {
        if (nrf.csn && !v) {
            nrf.index = 0;
            nrf.in_bits = 0;
            nrf.out_byte = nrf.reg[STATUS][0];
            nrf.out_bit = 0;
        }
        nrf.csn = v;
    } else if (pin == SCK) {
        if (!nrf.csn && !nrf.sck && v) {
            nrf.in_byte = (nrf.in_byte << 1) | nrf.mosi;
            if (++nrf.in_bits == 8) {
                nrf_byte((uint8_t)nrf.in_byte);
                nrf.in_bits = 0;
            }
        } else if (!nrf.csn && nrf.sck && !v && ++nrf.out_bit == 8) {
            nrf.out_byte = nrf.next_out;
            nrf.out_bit = 0;
        }
        nrf.sck = v;
    } else if (pin == MOSI) {
        nrf.mosi = v;
    } else {
        CHECK(!"write to an unknown pin");
    }
}

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin) {
    CHECK(port == GPIOA && pin == MISO);
    if (nrf.csn)
        return GPIO_PIN_RESET;
    return (nrf.out_byte >> (7 - nrf.out_bit)) & 1 ? GPIO_PIN_SET : GPIO_PIN_RESET;
}

void HAL_Delay(uint32_t ms) {
    (void)ms;
}

static void test_init_matches_the_remote(void) {
    static const uint8_t address[5] = {0x11, 0x22, 0x33, 0x44, 0x55};
    nrf_reset();
    nrf.reg[STATUS][0] = 0x7E;
    radio_init();
    CHECK(nrf.reg[CONFIG][0] == 0x0B);
    CHECK(nrf.reg[EN_RXADDR][0] == 0x01);
    CHECK(nrf.reg[SETUP_AW][0] == 0x03);
    CHECK(nrf.reg[RF_CH][0] == 0x02);
    CHECK(nrf.reg[RF_SETUP][0] == 0x0E);
    CHECK(memcmp(nrf.reg[RX_ADDR_P0], address, 5) == 0);
    CHECK(nrf.reg[RX_PW_P0][0] == RADIO_PACKET_WIDTH);
    CHECK((nrf.reg[STATUS][0] & 0x70) == 0);
    CHECK(nrf.ce == 1);
    CHECK(nrf.csn == 1);
}

static void test_receive_without_a_packet(void) {
    uint8_t pkt[RADIO_PACKET_WIDTH] = {0};
    nrf_reset();
    radio_init();
    CHECK(radio_receive(pkt) == 0);
}

static void test_receive_a_packet(void) {
    uint8_t pkt[RADIO_PACKET_WIDTH] = {0};
    nrf_reset();
    radio_init();
    for (int i = 0; i < RADIO_PACKET_WIDTH; i++)
        nrf.payload[i] = (uint8_t)(i * 7 + 1);
    nrf.reg[STATUS][0] |= 0x40;
    CHECK(radio_receive(pkt) == 1);
    CHECK(memcmp(pkt, nrf.payload, RADIO_PACKET_WIDTH) == 0);
    CHECK((nrf.reg[STATUS][0] & 0x40) == 0);
    CHECK(radio_receive(pkt) == 0);
}

static void test_brownout_reinitialises(void) {
    uint8_t pkt[RADIO_PACKET_WIDTH] = {0};
    nrf_reset();
    radio_init();
    nrf.reg[CONFIG][0] = 0x08;
    nrf.reg[RF_CH][0] = 0xA5;
    nrf.reg[STATUS][0] |= 0x40;
    CHECK(radio_receive(pkt) == 0);
    CHECK(nrf.reg[CONFIG][0] == 0x0B);
    CHECK(nrf.reg[RF_CH][0] == 0x02);
}

#define NEAR(a, b) (fabs((a) - (b)) < 1e-9)

static uint32_t now = 10000;

static void packet(uint8_t *pkt, int8_t lh, int8_t lv, int8_t rh, int8_t rv, uint8_t key) {
    memset(pkt, 0, RADIO_PACKET_WIDTH);
    pkt[1] = (uint8_t)lh;
    pkt[2] = (uint8_t)lv;
    pkt[3] = (uint8_t)rh;
    pkt[4] = (uint8_t)rv;
    pkt[5] = key;
}

static void settle(double *x, double *y, double *z, double *claw) {
    now += 1000;
    remote_task(NULL, now, x, y, z, claw);
}

static void test_sticks_move_the_target(void) {
    uint8_t pkt[RADIO_PACKET_WIDTH];
    double x = 0, y = 10, z = 10, claw = 45;
    settle(&x, &y, &z, &claw);
    packet(pkt, 100, -100, 50, 100, 0);
    remote_task(pkt, now, &x, &y, &z, &claw);
    CHECK(NEAR(x, 0.18));
    CHECK(NEAR(y, 10 - 0.18));
    CHECK(NEAR(z, 10 + 0.18));
    CHECK(NEAR(claw, 45 + 0.9));
}

static void test_sticks_hold_between_packets(void) {
    uint8_t pkt[RADIO_PACKET_WIDTH];
    double x = 0, y = 10, z = 10, claw = 45;
    settle(&x, &y, &z, &claw);
    packet(pkt, 100, 0, 0, 0, 0);
    remote_task(pkt, now, &x, &y, &z, &claw);
    remote_task(NULL, now + 30, &x, &y, &z, &claw);
    remote_task(NULL, now + 300, &x, &y, &z, &claw);
    CHECK(NEAR(x, 3 * 0.18));
}

static void test_lost_link_stops_the_arm(void) {
    uint8_t pkt[RADIO_PACKET_WIDTH];
    double x = 0, y = 10, z = 10, claw = 45;
    settle(&x, &y, &z, &claw);
    packet(pkt, 100, 100, 100, 100, 0);
    remote_task(pkt, now, &x, &y, &z, &claw);
    x = 0;
    y = 10;
    z = 10;
    claw = 45;
    remote_task(NULL, now + 301, &x, &y, &z, &claw);
    CHECK(NEAR(x, 0) && NEAR(y, 10) && NEAR(z, 10) && NEAR(claw, 45));
}

static void test_k1_sends_the_target_home(void) {
    uint8_t pkt[RADIO_PACKET_WIDTH];
    double x = 5, y = 7, z = 3, claw = 45;
    settle(&x, &y, &z, &claw);
    packet(pkt, 0, 0, 0, 0, 1);
    remote_task(pkt, now, &x, &y, &z, &claw);
    CHECK(NEAR(x, 0) && NEAR(y, 0) && NEAR(z, 24) && NEAR(claw, 45));
}

static void test_target_stays_in_its_limits(void) {
    uint8_t pkt[RADIO_PACKET_WIDTH];
    double x = 23.9, y = 0.1, z = 0.1, claw = 89.5;
    settle(&x, &y, &z, &claw);
    packet(pkt, 100, -100, 100, -100, 0);
    remote_task(pkt, now, &x, &y, &z, &claw);
    CHECK(NEAR(x, 24) && NEAR(y, 0) && NEAR(z, 0) && NEAR(claw, 90));
    x = -23.9;
    packet(pkt, -100, 0, -100, 0, 0);
    claw = 0.5;
    remote_task(pkt, now, &x, &y, &z, &claw);
    CHECK(NEAR(x, -24) && NEAR(claw, 0));
}

static void test_other_packet_ids_are_ignored(void) {
    uint8_t pkt[RADIO_PACKET_WIDTH];
    double x = 0, y = 10, z = 10, claw = 45;
    settle(&x, &y, &z, &claw);
    packet(pkt, 100, 100, 100, 100, 1);
    pkt[0] = 0x02;
    remote_task(pkt, now, &x, &y, &z, &claw);
    CHECK(NEAR(x, 0) && NEAR(y, 10) && NEAR(z, 10) && NEAR(claw, 45));
}

int main(void) {
    test_init_matches_the_remote();
    test_receive_without_a_packet();
    test_receive_a_packet();
    test_brownout_reinitialises();
    test_sticks_move_the_target();
    test_sticks_hold_between_packets();
    test_lost_link_stops_the_arm();
    test_k1_sends_the_target_home();
    test_target_stays_in_its_limits();
    test_other_packet_ids_are_ignored();
    if (failures) {
        printf("firmware_test: %d failed\n", failures);
        return 1;
    }
    printf("firmware_test: all passed\n");
    return 0;
}
