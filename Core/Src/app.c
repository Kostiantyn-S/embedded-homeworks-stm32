/*
 * app.c — логіка вузла датчиків (STM32F411CEU6, "Black Pill").
 *
 *   I2C1  (PB6/PB7)            -> BME280 + DS1307            (читаємо датчики)
 *   SPI1  (PA5/PA6/PA7, CS=PA4) -> ESP32-S3 (SPI slave)       (бінарний кадр 32 Б раз на 1 с)
 *   USART1 (PA9/PA10)          <-> ESP32-S3 UART1            (текстові команди / відповіді)
 *
 * Команди по UART (рядок закінчується '\n'):
 *   PING                     -> PONG
 *   STAT                     -> OK rtc=1 bme=1 id=0x60 seq=17 ack=16
 *   SET hh:mm:ss dd.mm.yy    -> OK SET | ERR FORMAT | ERR RTC
 */
#include "app.h"
#include "main.h"
#include "bme280.h"
#include "ds1307.h"
#include "link_protocol.h"

#include <stdio.h>
#include <string.h>

extern I2C_HandleTypeDef  hi2c1;
extern SPI_HandleTypeDef  hspi1;
extern UART_HandleTypeDef huart1;

#define FRAME_PERIOD_MS 1000
#define CMD_MAX         48

/* ---------- стан ---------- */
static uint8_t  s_rtc_ok, s_bme_ok;
static uint8_t  s_seq;
static int16_t  s_last_ack = -1;     /* seq, який ESP32 підтвердив по MISO */
static uint32_t s_last_frame_ms;

/* ---------- UART прийом (переривання) ---------- */
static uint8_t           s_rx_byte;
static char              s_rx_line[CMD_MAX];
static uint8_t           s_rx_len;
static char              s_cmd[CMD_MAX];
static volatile uint8_t  s_cmd_ready;
static volatile uint8_t  s_rx_rearm;   /* якщо HAL_UART_Receive_IT повернув BUSY */

static void uart_rx_arm(void)
{
    s_rx_rearm = (HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1) != HAL_OK);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != &huart1) return;

    char c = (char)s_rx_byte;
    if (c == '\n' || c == '\r') {
        if (s_rx_len > 0 && !s_cmd_ready) {
            memcpy(s_cmd, s_rx_line, s_rx_len);
            s_cmd[s_rx_len] = '\0';
            s_cmd_ready = 1;            /* обробимо в app_loop(), не в ISR */
        }
        s_rx_len = 0;
    } else if (s_rx_len < CMD_MAX - 1) {
        s_rx_line[s_rx_len++] = c;
    } else {
        s_rx_len = 0;                   /* занадто довгий рядок — відкидаємо */
    }
    uart_rx_arm();
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart != &huart1) return;
    s_rx_len = 0;                       /* overrun/framing error — починаємо заново */
    uart_rx_arm();
}

static void uart_send(const char *s)
{
    HAL_UART_Transmit(&huart1, (const uint8_t *)s, (uint16_t)strlen(s), 100);
    HAL_UART_Transmit(&huart1, (const uint8_t *)"\n", 1, 10);
}

/* ---------- допоміжне ---------- */

/* Алгоритм Сакамото; повертає 1 = Пн ... 7 = Нд */
static uint8_t day_of_week(int y, int m, int d)
{
    static const int t[] = { 0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4 };
    if (m < 3) y -= 1;
    int s = (y + y / 4 - y / 100 + y / 400 + t[m - 1] + d) % 7;  /* 0 = Нд */
    return (uint8_t)(s == 0 ? 7 : s);
}

static void handle_cmd(const char *cmd)
{
    char reply[64];

    if (strcmp(cmd, "PING") == 0) {
        uart_send("PONG");
    }
    else if (strcmp(cmd, "STAT") == 0) {
        snprintf(reply, sizeof reply, "OK rtc=%u bme=%u id=0x%02X seq=%u ack=%d",
                 s_rtc_ok, s_bme_ok, bme280_chip_id(), s_seq, s_last_ack);
        uart_send(reply);
    }
    else if (strncmp(cmd, "SET ", 4) == 0) {
        unsigned hh, mm, ss, dd, mo, yy;
        if (sscanf(cmd + 4, "%u:%u:%u %u.%u.%u", &hh, &mm, &ss, &dd, &mo, &yy) == 6 &&
            hh < 24 && mm < 60 && ss < 60 && dd >= 1 && dd <= 31 &&
            mo >= 1 && mo <= 12 && yy <= 99)
        {
            ds1307_time_t t = {
                .sec = (uint8_t)ss, .min = (uint8_t)mm, .hour = (uint8_t)hh,
                .day = (uint8_t)dd, .month = (uint8_t)mo, .year = (uint8_t)yy,
                .dow = day_of_week(2000 + (int)yy, (int)mo, (int)dd),
            };
            if (ds1307_set(&t) == HAL_OK) {
                s_rtc_ok = 1;
                uart_send("OK SET");
            } else {
                uart_send("ERR RTC");
            }
        } else {
            uart_send("ERR FORMAT");
        }
    }
    else {
        uart_send("ERR UNKNOWN");
    }
}

/* ---------- SPI-кадр ---------- */

static void send_frame(void)
{
    link_frame_t f;
    memset(&f, 0, sizeof f);
    f.magic0  = LINK_MAGIC0;
    f.magic1  = LINK_MAGIC1;
    f.version = LINK_VERSION;
    f.seq     = s_seq;

    /* RTC (I2C) — якщо відвалився, пробуємо переініціалізувати */
    ds1307_time_t t;
    if (s_rtc_ok && ds1307_get(&t) == HAL_OK) {
        f.flags |= LINK_FLAG_RTC_OK;
        f.sec = t.sec;  f.min = t.min;  f.hour = t.hour;  f.dow = t.dow;
        f.day = t.day;  f.month = t.month;  f.year = t.year;
    } else {
        s_rtc_ok = (ds1307_init(&hi2c1) == HAL_OK);
    }

    /* BME280 (I2C) */
    if (s_bme_ok) {
        bme280_data_t d;
        HAL_StatusTypeDef st = bme280_read(&d);
        if (st == HAL_OK) {
            f.flags    |= LINK_FLAG_BME_OK;
            f.temp_x100 = d.temp_x100;
            f.press_pa  = d.press_pa;
            f.hum_x100  = d.hum_x100;
            if (d.has_hum) f.flags |= LINK_FLAG_HUM_OK;
        } else if (st == HAL_ERROR) {
            s_bme_ok = 0;
        }
    } else {
        s_bme_ok = (bme280_init(&hi2c1) == HAL_OK);
    }

    f.crc8 = link_crc8((const uint8_t *)&f, LINK_FRAME_SIZE - 1);

    /* SPI full-duplex: шлемо кадр по MOSI, одночасно забираємо ACK попереднього кадру з MISO */
    uint8_t rx[LINK_FRAME_SIZE];
    HAL_GPIO_WritePin(LINK_CS_GPIO_Port, LINK_CS_Pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef st = HAL_SPI_TransmitReceive(&hspi1, (uint8_t *)&f, rx, LINK_FRAME_SIZE, 50);
    HAL_GPIO_WritePin(LINK_CS_GPIO_Port, LINK_CS_Pin, GPIO_PIN_SET);

    if (st == HAL_OK && rx[0] == LINK_ACK_BYTE) {
        s_last_ack = rx[1];
    }

    s_seq++;
    HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);   /* "серцебиття" */
}

/* ---------- публічні ---------- */

void app_init(void)
{
    HAL_GPIO_WritePin(LINK_CS_GPIO_Port, LINK_CS_Pin, GPIO_PIN_SET);  /* CS неактивний */

    s_rtc_ok = (ds1307_init(&hi2c1) == HAL_OK);
    s_bme_ok = (bme280_init(&hi2c1) == HAL_OK);

    uart_rx_arm();

    char msg[48];
    snprintf(msg, sizeof msg, "BOOT rtc=%u bme=%u id=0x%02X", s_rtc_ok, s_bme_ok, bme280_chip_id());
    uart_send(msg);

    s_last_frame_ms = HAL_GetTick();
}

void app_loop(void)
{
    if (s_rx_rearm) uart_rx_arm();

    if (s_cmd_ready) {
        handle_cmd(s_cmd);
        s_cmd_ready = 0;
    }

    uint32_t now = HAL_GetTick();
    if (now - s_last_frame_ms >= FRAME_PERIOD_MS) {   /* неблокуючий таймер, безпечний до переповнення */
        s_last_frame_ms += FRAME_PERIOD_MS;
        send_frame();
    }
}
