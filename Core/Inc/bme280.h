#ifndef BME280_H
#define BME280_H

#include "main.h"   /* HAL */
#include <stdint.h>

typedef struct {
    int16_t  temp_x100;  /* °C * 100 */
    uint32_t press_pa;   /* Па */
    uint16_t hum_x100;   /* %RH * 100 (0, якщо has_hum == 0) */
    uint8_t  has_hum;    /* 1 — BME280, 0 — це BMP280 без вологості */
} bme280_data_t;

/* Шукає датчик на 0x76, потім 0x77. Розпізнає BME280 (ID 0x60) і BMP280 (ID 0x58). */
HAL_StatusTypeDef bme280_init(I2C_HandleTypeDef *hi2c);

/* HAL_OK — дані валідні; HAL_BUSY — перше вимірювання ще не готове; HAL_ERROR — помилка шини */
HAL_StatusTypeDef bme280_read(bme280_data_t *d);

uint8_t bme280_chip_id(void);
uint8_t bme280_address(void);  /* 7-бітна адреса, 0 якщо не знайдено */

#endif
