#include <math.h>
#include <stdio.h>
#include <string.h>

#include "stm32f1xx_hal.h"
#include "joystick.h"
#include "link.h"
#include "oled.h"
#include "radio.h"
#include "rc.h"
#include "servo.h"

#define CE GPIO_PIN_0
#define CSN GPIO_PIN_1
#define SCK GPIO_PIN_2
#define MOSI GPIO_PIN_3
#define MISO GPIO_PIN_4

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

GPIO_TypeDef fake_gpioa;
TIM_HandleTypeDef htim1, htim4;
UART_HandleTypeDef huart1;
I2C_HandleTypeDef hi2c1;

static struct {
    int calls;
    uint16_t dev, mem[2], size[2];
    uint8_t data[2][1024];
    HAL_StatusTypeDef result;
} i2c;

static struct {
    uint8_t reg[0x20][5];
    uint8_t payload[RADIO_PACKET_WIDTH];
    uint8_t tx_payload[RADIO_PACKET_WIDTH];
    uint8_t delivered[RADIO_PACKET_WIDTH];
    int tx_loaded, ack, delivered_count;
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
    } else if (nrf.cmd == 0xA0 && i <= RADIO_PACKET_WIDTH) {
        nrf.tx_payload[i - 1] = in;
        nrf.tx_loaded = i == RADIO_PACKET_WIDTH;
    }
    if (i == 0 && in == 0xE1)
        nrf.tx_loaded = 0;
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
        if (!nrf.ce && v && (nrf.reg[CONFIG][0] & 0x03) == 0x02 && nrf.tx_loaded) {
            if (nrf.ack) {
                memcpy(nrf.delivered, nrf.tx_payload, RADIO_PACKET_WIDTH);
                nrf.delivered_count++;
                nrf.tx_loaded = 0;
                nrf.reg[STATUS][0] |= 0x20;
            } else {
                nrf.reg[STATUS][0] |= 0x10;
            }
        }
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

HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *hi2c, uint16_t DevAddress, uint16_t MemAddress, uint16_t MemAddSize, uint8_t *pData, uint16_t Size, uint32_t Timeout) {
    CHECK(hi2c == &hi2c1);
    CHECK(MemAddSize == I2C_MEMADD_SIZE_8BIT);
    CHECK(Size <= 1024 && Timeout > 0);
    memmove(i2c.data[0], i2c.data[1], sizeof i2c.data[0]);
    i2c.mem[0] = i2c.mem[1];
    i2c.size[0] = i2c.size[1];
    i2c.dev = DevAddress;
    i2c.mem[1] = MemAddress;
    i2c.size[1] = Size;
    memcpy(i2c.data[1], pData, Size);
    i2c.calls++;
    return i2c.result;
}

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t Channel) {
    (void)htim;
    (void)Channel;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *huart, const uint8_t *pData, uint16_t Size, uint32_t Timeout) {
    (void)huart;
    (void)pData;
    (void)Size;
    (void)Timeout;
    return HAL_OK;
}

uint32_t HAL_GetTick(void) {
    static uint32_t tick;
    return tick++;
}

static void test_rx_init(void) {
    static const uint8_t stock[5] = {0x11, 0x22, 0x33, 0x44, 0x55};
    nrf_reset();
    nrf.reg[STATUS][0] = 0x7E;
    radio_init_rx();
    CHECK(nrf.reg[CONFIG][0] == 0x0B);
    CHECK(nrf.reg[EN_RXADDR][0] == 0x01);
    CHECK(nrf.reg[SETUP_AW][0] == 0x03);
    CHECK(nrf.reg[RF_CH][0] == 0x02);
    CHECK(nrf.reg[RF_SETUP][0] == 0x0E);
    CHECK(memcmp(nrf.reg[RX_ADDR_P0], stock, 5) != 0);
    CHECK(nrf.reg[EN_AA][0] & 0x01);
    CHECK(nrf.reg[RX_PW_P0][0] == RADIO_PACKET_WIDTH);
    CHECK((nrf.reg[STATUS][0] & 0x70) == 0);
    CHECK(nrf.ce == 1);
    CHECK(nrf.csn == 1);
}

static void test_receive_without_a_packet(void) {
    uint8_t pkt[RADIO_PACKET_WIDTH] = {0};
    nrf_reset();
    radio_init_rx();
    CHECK(radio_receive(pkt) == 0);
}

static void test_receive_a_packet(void) {
    uint8_t pkt[RADIO_PACKET_WIDTH] = {0};
    nrf_reset();
    radio_init_rx();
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
    radio_init_rx();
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

static int feed(const char *s, double servo[LINK_SERVOS]) {
    int lines = 0;
    while (*s)
        lines += link_feed((uint8_t)*s++, servo);
    return lines;
}

static void test_link_line_sets_all_six(void) {
    double servo[LINK_SERVOS] = {0};
    CHECK(feed("900 1800 450 0 905 300\r", servo) == 0);
    CHECK(servo[0] == 0);
    CHECK(link_feed('\n', servo) == 1);
    CHECK(NEAR(servo[0], 90) && NEAR(servo[1], 180) && NEAR(servo[2], 45));
    CHECK(NEAR(servo[3], 0) && NEAR(servo[4], 90.5) && NEAR(servo[5], 30));
}

static void test_link_rejects_bad_lines(void) {
    const char *bad[] = {"900 900 450 900 900\n", "900 900 450 900 900 0 0\n", "900 900 450 900 900 1801\n",
                         "900 900 450 900 900 -1\n", "900 900 abc 900 900 0\n", "900 900 450 900 900 0x\n", "\n"};
    double servo[LINK_SERVOS] = {1, 2, 3, 4, 5, 6};
    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++)
        CHECK(feed(bad[i], servo) == 0);
    CHECK(servo[0] == 1 && servo[2] == 3 && servo[5] == 6);
}

static void test_link_drops_an_overlong_line(void) {
    double servo[LINK_SERVOS] = {0};
    for (int i = 0; i < 100; i++)
        link_feed('9', servo);
    CHECK(feed(" 900 900 450 900 900 0\n", servo) == 0);
    CHECK(servo[0] == 0);
    CHECK(feed("900 900 450 900 900 0\n", servo) == 1);
    CHECK(NEAR(servo[0], 90) && NEAR(servo[2], 45));
}

static void test_link_slew_limits_each_step(void) {
    double now[LINK_SERVOS] = {0, 90, 90, 45, 45.5, 10};
    const double target[LINK_SERVOS] = {90, 90, 0, 46, 45, 10};
    link_slew(now, target, 2);
    CHECK(NEAR(now[0], 2) && NEAR(now[1], 90) && NEAR(now[2], 88));
    CHECK(NEAR(now[3], 46) && NEAR(now[4], 45) && NEAR(now[5], 10));
    for (int i = 0; i < 50; i++)
        link_slew(now, target, 2);
    CHECK(NEAR(now[0], 90) && NEAR(now[2], 0));
}

static void test_link_report_parses_back_but_not_as_a_command(void) {
    const double servo[LINK_SERVOS] = {90.9, 0, 180, 45.04, 90.06, 30};
    char buf[LINK_REPORT];
    CHECK(link_report(servo, buf) == (int)strlen(buf));
    CHECK(strcmp(buf, "S 909 0 1800 450 901 300\n") == 0);
    double got[LINK_SERVOS] = {0};
    CHECK(feed(buf, got) == 0);
    CHECK(feed(buf + 2, got) == 1);
    CHECK(NEAR(got[0], 90.9) && NEAR(got[1], 0) && NEAR(got[2], 180));
    CHECK(NEAR(got[3], 45) && NEAR(got[4], 90.1) && NEAR(got[5], 30));
}

static void test_link_report_fits_its_buffer(void) {
    const double servo[LINK_SERVOS] = {180, 180, 180, 180, 180, 180};
    char buf[LINK_REPORT];
    CHECK(link_report(servo, buf) == 32 && strcmp(buf, "S 1800 1800 1800 1800 1800 1800\n") == 0);
}

static void test_servo_readback_holds_the_output(void) {
    for (double a = 0; a <= 180; a += 0.7) {
        double set[6] = {a, a, a, a, a, 180 - a}, got[6];
        setServos(set);
        TIM_HandleTypeDef t1 = htim1, t4 = htim4;
        getServos(got);
        CHECK(fabs(got[0] - a) <= 0.9 + 1e-9 && fabs(got[5] - (180 - a)) <= 0.9 + 1e-9);
        setServos(got);
        CHECK(memcmp(&t1, &htim1, sizeof t1) == 0 && memcmp(&t4, &htim4, sizeof t4) == 0);
    }
}

static void test_tx_init_matches_rx(void) {
    uint8_t rx[0x20][5];
    nrf_reset();
    radio_init_rx();
    memcpy(rx, nrf.reg, sizeof rx);
    nrf_reset();
    radio_init_tx();
    CHECK(nrf.reg[CONFIG][0] == 0x0A);
    CHECK(memcmp(nrf.reg[TX_ADDR], rx[RX_ADDR_P0], 5) == 0);
    CHECK(memcmp(nrf.reg[RX_ADDR_P0], rx[RX_ADDR_P0], 5) == 0);
    CHECK(nrf.reg[RF_CH][0] == rx[RF_CH][0]);
    CHECK(nrf.reg[RF_SETUP][0] == rx[RF_SETUP][0]);
    CHECK(nrf.reg[SETUP_AW][0] == rx[SETUP_AW][0]);
    CHECK(nrf.reg[RX_PW_P0][0] == rx[RX_PW_P0][0]);
    CHECK(nrf.reg[EN_AA][0] & 0x01);
    CHECK(nrf.reg[SETUP_RETR][0] == 0x03);
    CHECK(nrf.ce == 0);
}

static void test_send_with_an_ack(void) {
    uint8_t pkt[RADIO_PACKET_WIDTH];
    nrf_reset();
    radio_init_tx();
    nrf.ack = 1;
    for (int i = 0; i < RADIO_PACKET_WIDTH; i++)
        pkt[i] = (uint8_t)(200 - i * 5);
    CHECK(radio_send(pkt) == 1);
    CHECK(nrf.delivered_count == 1);
    CHECK(memcmp(nrf.delivered, pkt, RADIO_PACKET_WIDTH) == 0);
    CHECK((nrf.reg[STATUS][0] & 0x70) == 0);
    CHECK(nrf.ce == 0);
}

static void test_send_without_an_ack(void) {
    uint8_t pkt[RADIO_PACKET_WIDTH] = {1, 2, 3};
    nrf_reset();
    radio_init_tx();
    nrf.ack = 0;
    CHECK(radio_send(pkt) == 0);
    CHECK((nrf.reg[STATUS][0] & 0x70) == 0);
    CHECK(nrf.tx_loaded == 0);
    CHECK(nrf.ce == 0);
    nrf.ack = 1;
    CHECK(radio_send(pkt) == 1);
    CHECK(nrf.delivered_count == 1);
}

static void test_send_after_a_brownout_reinitialises(void) {
    uint8_t pkt[RADIO_PACKET_WIDTH] = {0};
    nrf_reset();
    radio_init_tx();
    nrf.ack = 1;
    nrf.reg[CONFIG][0] = 0x08;
    nrf.reg[RF_CH][0] = 0xA5;
    CHECK(radio_send(pkt) == 0);
    CHECK(nrf.reg[CONFIG][0] == 0x0A);
    CHECK(nrf.reg[RF_CH][0] == 0x02);
    CHECK(radio_send(pkt) == 1);
}

static void test_stick_mapping(void) {
    CHECK(rc_stick(2048) == 0);
    CHECK(rc_stick(2148) == 0);
    CHECK(rc_stick(1948) == 0);
    CHECK(rc_stick(4095) == 100);
    CHECK(rc_stick(0) == -100);
    CHECK(rc_stick(3000) > 0 && rc_stick(1000) < 0);
    int previous = rc_stick(0);
    for (int adc = 1; adc <= 4095; adc++) {
        int v = rc_stick((uint16_t)adc);
        CHECK(v >= previous);
        previous = v;
    }
}

static void test_key_reported_once_on_release(void) {
    CHECK(rc_key_event(0) == 0);
    CHECK(rc_key_event(3) == 0);
    CHECK(rc_key_event(3) == 0);
    CHECK(rc_key_event(0) == 3);
    CHECK(rc_key_event(0) == 0);
    CHECK(rc_key_event(5) == 0);
    CHECK(rc_key_event(7) == 0);
    CHECK(rc_key_event(0) == 7);
}

static void test_success_ratio_counts_the_last_ten(void) {
    uint8_t r = 0;
    for (int i = 0; i < 10; i++)
        r = rc_success_ratio(1);
    CHECK(r == 10);
    for (int i = 0; i < 3; i++)
        r = rc_success_ratio(0);
    CHECK(r == 7);
    for (int i = 0; i < 10; i++)
        r = rc_success_ratio(0);
    CHECK(r == 0);
}

static void test_packet_layout(void) {
    static const uint16_t adc[4] = {4095, 0, 2048, 4095};
    uint8_t pkt[RADIO_PACKET_WIDTH];
    memset(pkt, 0xEE, sizeof pkt);
    rc_packet(pkt, adc, 4);
    CHECK(pkt[0] == 0);
    CHECK((int8_t)pkt[1] == 100);
    CHECK((int8_t)pkt[2] == -100);
    CHECK((int8_t)pkt[3] == 0);
    CHECK((int8_t)pkt[4] == 100);
    CHECK(pkt[5] == 4);
    for (int i = 6; i < RADIO_PACKET_WIDTH; i++)
        CHECK(pkt[i] == 0);
}

static void test_format(void) {
    char out[RC_FORMAT_WIDTH];
    rc_format(out, "LH", 100);
    CHECK(strcmp(out, "LH +100") == 0);
    rc_format(out, "LV", 0);
    CHECK(strcmp(out, "LV   +0") == 0);
    rc_format(out, "RH", -35);
    CHECK(strcmp(out, "RH  -35") == 0);
    rc_format(out, "RV", -100);
    CHECK(strcmp(out, "RV -100") == 0);
    rc_format(out, "RV", 7);
    CHECK(strcmp(out, "RV   +7") == 0);
}

static const char *const font_art[][7] = {
    {".....", "..#..", "..#..", "#####", "..#..", "..#..", "....."},
    {".....", ".....", ".....", "#####", ".....", ".....", "....."},
    {".###.", "#...#", "#..##", "#.#.#", "##..#", "#...#", ".###."},
    {"..#..", ".##..", "..#..", "..#..", "..#..", "..#..", ".###."},
    {".###.", "#...#", "....#", "...#.", "..#..", ".#...", "#####"},
    {"#####", "...#.", "..#..", "...#.", "....#", "#...#", ".###."},
    {"...#.", "..##.", ".#.#.", "#..#.", "#####", "...#.", "...#."},
    {"#####", "#....", "####.", "....#", "....#", "#...#", ".###."},
    {"..##.", ".#...", "#....", "####.", "#...#", "#...#", ".###."},
    {"#####", "....#", "...#.", "..#..", ".#...", ".#...", ".#..."},
    {".###.", "#...#", "#...#", ".###.", "#...#", "#...#", ".###."},
    {".###.", "#...#", "#...#", ".####", "....#", "...#.", ".##.."},
    {".###.", "#...#", "#....", "#.###", "#...#", "#...#", ".####"},
    {"#...#", "#...#", "#...#", "#####", "#...#", "#...#", "#...#"},
    {".###.", "..#..", "..#..", "..#..", "..#..", "..#..", ".###."},
    {"#....", "#....", "#....", "#....", "#....", "#....", "#####"},
    {"####.", "#...#", "#...#", "####.", "#.#..", "#..#.", "#...#"},
    {".####", "#....", "#....", ".###.", "....#", "....#", "####."},
    {"#...#", "#...#", "#...#", "#...#", "#...#", ".#.#.", "..#.."},
};

static int lit(int x, int y) {
    return (oled_fb[y / 8][x] >> (y % 8)) & 1;
}

static void test_every_glyph_matches_its_art(void) {
    static const char text[] = "+-0123456789GHILRSV";
    oled_clear();
    oled_text(0, 0, text, 1);
    for (int g = 0; g < (int)strlen(text); g++)
        for (int r = 0; r < 8; r++)
            for (int c = 0; c < 6; c++) {
                int want = r < 7 && c < 5 && font_art[g][r][c] == '#';
                if (lit(g * 6 + c, r) != want) {
                    printf("FAIL glyph '%c' row %d col %d\n", text[g], r, c);
                    failures++;
                }
            }
}

static void test_scaled_text_and_unknown_characters(void) {
    oled_clear();
    oled_text(10, 20, "7?a", 2);
    for (int r = 0; r < 14; r++)
        for (int c = 0; c < 10; c++)
            CHECK(lit(10 + c, 20 + r) == (font_art[9][r / 2][c / 2] == '#'));
    for (int y = 0; y < OLED_HEIGHT; y++)
        for (int x = 0; x < OLED_WIDTH; x++)
            if (x < 10 || x >= 20 || y < 20 || y >= 34)
                CHECK(!lit(x, y));
    oled_text(120, 60, "88", 2);
    oled_clear();
    for (int y = 0; y < OLED_HEIGHT; y++)
        for (int x = 0; x < OLED_WIDTH; x++)
            CHECK(!lit(x, y));
}

static void test_oled_init_and_flush(void) {
    memset(&i2c, 0, sizeof i2c);
    i2c.result = HAL_OK;
    CHECK(oled_init() == 1);
    CHECK(i2c.dev == 0x78);
    CHECK(i2c.mem[1] == 0x00);
    CHECK(i2c.data[1][0] == 0xAE);
    CHECK(i2c.data[1][i2c.size[1] - 1] == 0xAF);
    int pump = 0, horizontal = 0;
    for (int i = 0; i + 1 < i2c.size[1]; i++) {
        pump |= i2c.data[1][i] == 0x8D && i2c.data[1][i + 1] == 0x14;
        horizontal |= i2c.data[1][i] == 0x20 && i2c.data[1][i + 1] == 0x00;
    }
    CHECK(pump && horizontal);
    oled_clear();
    oled_text(0, 0, "8", 1);
    CHECK(oled_flush() == 1);
    CHECK(i2c.mem[0] == 0x00 && i2c.size[0] == 6);
    CHECK(i2c.data[0][0] == 0x21 && i2c.data[0][2] == 127 && i2c.data[0][3] == 0x22 && i2c.data[0][5] == 7);
    CHECK(i2c.mem[1] == 0x40 && i2c.size[1] == 1024);
    CHECK(memcmp(i2c.data[1], oled_fb, 1024) == 0);
    i2c.result = HAL_ERROR;
    CHECK(oled_flush() == 0);
    CHECK(oled_init() == 0);
}

int main(void) {
    test_every_glyph_matches_its_art();
    test_scaled_text_and_unknown_characters();
    test_oled_init_and_flush();
    test_stick_mapping();
    test_key_reported_once_on_release();
    test_success_ratio_counts_the_last_ten();
    test_packet_layout();
    test_format();
    test_rx_init();
    test_tx_init_matches_rx();
    test_send_with_an_ack();
    test_send_without_an_ack();
    test_send_after_a_brownout_reinitialises();
    test_receive_without_a_packet();
    test_receive_a_packet();
    test_brownout_reinitialises();
    test_sticks_move_the_target();
    test_sticks_hold_between_packets();
    test_lost_link_stops_the_arm();
    test_k1_sends_the_target_home();
    test_target_stays_in_its_limits();
    test_other_packet_ids_are_ignored();
    test_link_line_sets_all_six();
    test_link_rejects_bad_lines();
    test_link_drops_an_overlong_line();
    test_link_slew_limits_each_step();
    test_link_report_parses_back_but_not_as_a_command();
    test_link_report_fits_its_buffer();
    test_servo_readback_holds_the_output();
    if (failures) {
        printf("firmware_test: %d failed\n", failures);
        return 1;
    }
    printf("firmware_test: all passed\n");
    return 0;
}
