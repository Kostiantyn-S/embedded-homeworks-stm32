/*
 * ds1307.c — мінімальний драйвер RTC DS1307 (I2C, адреса 0x68).
 *
 * Регістри 0x00..0x06 зберігають час у BCD:
 *   0x00 sec  (біт 7 = CH, "Clock Halt": 1 => годинник стоїть)
 *   0x01 min
 *   0x02 hour (біт 6 = 12/24, у 12h-режимі біт 5 = PM)
 *   0x03 day of week 1..7
 *   0x04 date, 0x05 month, 0x06 year
 */
#include "ds1307.h"

#define DS1307_ADDR   (0x68 << 1)   /* HAL очікує 8-бітну адресу */
#define DS1307_TO_MS  50

static I2C_HandleTypeDef *s_i2c;

static uint8_t bcd2bin(uint8_t v) { return (uint8_t)((v >> 4) * 10 + (v & 0x0F)); }
static uint8_t bin2bcd(uint8_t v) { return (uint8_t)(((v / 10) << 4) | (v % 10)); }

static HAL_StatusTypeDef rd(uint8_t reg, uint8_t *buf, uint16_t len)
{
    return HAL_I2C_Mem_Read(s_i2c, DS1307_ADDR, reg, I2C_MEMADD_SIZE_8BIT, buf, len, DS1307_TO_MS);
}

static HAL_StatusTypeDef wr(uint8_t reg, uint8_t *buf, uint16_t len)
{
    return HAL_I2C_Mem_Write(s_i2c, DS1307_ADDR, reg, I2C_MEMADD_SIZE_8BIT, buf, len, DS1307_TO_MS);
}

HAL_StatusTypeDef ds1307_init(I2C_HandleTypeDef *hi2c)
{
    s_i2c = hi2c;

    if (HAL_I2C_IsDeviceReady(s_i2c, DS1307_ADDR, 3, DS1307_TO_MS) != HAL_OK) {
        return HAL_ERROR;
    }

    /* 1. Якщо годинник зупинений (CH = 1) — запускаємо */
    uint8_t sec;
    if (rd(0x00, &sec, 1) != HAL_OK) return HAL_ERROR;
    if (sec & 0x80) {
        sec &= 0x7F;
        if (wr(0x00, &sec, 1) != HAL_OK) return HAL_ERROR;
    }

    /* 2. Переводимо в 24-годинний режим, якщо модуль був у 12h */
    uint8_t hr;
    if (rd(0x02, &hr, 1) != HAL_OK) return HAL_ERROR;
    if (hr & 0x40) {
        uint8_t h12 = bcd2bin(hr & 0x1F);
        uint8_t pm  = (hr & 0x20) ? 1 : 0;
        uint8_t h24 = (uint8_t)((h12 % 12) + (pm ? 12 : 0));
        hr = bin2bcd(h24);               /* біт 6 = 0 => 24h */
        if (wr(0x02, &hr, 1) != HAL_OK) return HAL_ERROR;
    }
    return HAL_OK;
}

HAL_StatusTypeDef ds1307_get(ds1307_time_t *t)
{
    uint8_t r[7];
    if (rd(0x00, r, sizeof r) != HAL_OK) return HAL_ERROR;

    t->sec   = bcd2bin(r[0] & 0x7F);
    t->min   = bcd2bin(r[1] & 0x7F);
    t->hour  = bcd2bin(r[2] & 0x3F);
    t->dow   = r[3] & 0x07;
    t->day   = bcd2bin(r[4] & 0x3F);
    t->month = bcd2bin(r[5] & 0x1F);
    t->year  = bcd2bin(r[6]);

    /* Захист від "сміття" (наприклад, модуль без батарейки) */
    if (t->sec > 59 || t->min > 59 || t->hour > 23 ||
        t->day < 1 || t->day > 31 || t->month < 1 || t->month > 12) {
        return HAL_ERROR;
    }
    return HAL_OK;
}

HAL_StatusTypeDef ds1307_set(const ds1307_time_t *t)
{
    uint8_t r[7] = {
        bin2bcd(t->sec) & 0x7F,   /* CH = 0 — годинник іде */
        bin2bcd(t->min),
        bin2bcd(t->hour) & 0x3F,  /* 24h */
        t->dow,
        bin2bcd(t->day),
        bin2bcd(t->month),
        bin2bcd(t->year),
    };
    return wr(0x00, r, sizeof r);
}
