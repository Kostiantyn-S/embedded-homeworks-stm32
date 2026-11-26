#ifndef DS1307_H
#define DS1307_H

#include "main.h"   /* HAL */
#include <stdint.h>

typedef struct {
    uint8_t sec, min, hour;   /* 24h */
    uint8_t dow;              /* 1..7 (1 = Пн) */
    uint8_t day, month, year; /* year 0..99 */
} ds1307_time_t;

HAL_StatusTypeDef ds1307_init(I2C_HandleTypeDef *hi2c);
HAL_StatusTypeDef ds1307_get(ds1307_time_t *t);
HAL_StatusTypeDef ds1307_set(const ds1307_time_t *t);

#endif
