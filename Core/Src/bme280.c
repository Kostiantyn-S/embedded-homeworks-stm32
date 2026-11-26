/*
 * bme280.c — драйвер BME280/BMP280 по I2C.
 * Формули компенсації — цілочисельні, з даташиту Bosch (BST-BME280-DS002, розд. 4.2.3 / 8.2).
 */
#include "bme280.h"

#define REG_CALIB_00   0x88   /* 0x88..0xA1, 26 байт */
#define REG_ID         0xD0
#define REG_RESET      0xE0
#define REG_CALIB_26   0xE1   /* 0xE1..0xE7, 7 байт (тільки BME280) */
#define REG_CTRL_HUM   0xF2
#define REG_STATUS     0xF3
#define REG_CTRL_MEAS  0xF4
#define REG_CONFIG     0xF5
#define REG_DATA       0xF7   /* 0xF7..0xFE, 8 байт */

#define ID_BME280      0x60
#define ID_BMP280      0x58
#define TO_MS          50

static I2C_HandleTypeDef *s_i2c;
static uint16_t s_addr;    /* 8-бітна для HAL */
static uint8_t  s_id;

static struct {
    uint16_t T1; int16_t T2, T3;
    uint16_t P1; int16_t P2, P3, P4, P5, P6, P7, P8, P9;
    uint8_t  H1; int16_t H2; uint8_t H3; int16_t H4, H5; int8_t H6;
} cal;

static int32_t t_fine;

static HAL_StatusTypeDef rd(uint8_t reg, uint8_t *buf, uint16_t len)
{
    return HAL_I2C_Mem_Read(s_i2c, s_addr, reg, I2C_MEMADD_SIZE_8BIT, buf, len, TO_MS);
}

static HAL_StatusTypeDef wr(uint8_t reg, uint8_t val)
{
    return HAL_I2C_Mem_Write(s_i2c, s_addr, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, TO_MS);
}

uint8_t bme280_chip_id(void)  { return s_id; }
uint8_t bme280_address(void)  { return (uint8_t)(s_addr >> 1); }

HAL_StatusTypeDef bme280_init(I2C_HandleTypeDef *hi2c)
{
    s_i2c = hi2c;
    s_id = 0;

    /* 1. Пошук датчика: SDO -> GND => 0x76, SDO -> VCC => 0x77 */
    const uint16_t addrs[] = { 0x76 << 1, 0x77 << 1 };
    for (unsigned i = 0; i < 2 && !s_id; i++) {
        s_addr = addrs[i];
        uint8_t id;
        if (rd(REG_ID, &id, 1) == HAL_OK && (id == ID_BME280 || id == ID_BMP280)) {
            s_id = id;
        }
    }
    if (!s_id) { s_addr = 0; return HAL_ERROR; }

    /* 2. Soft reset і очікування копіювання калібровки з NVM */
    if (wr(REG_RESET, 0xB6) != HAL_OK) return HAL_ERROR;
    HAL_Delay(5);
    uint8_t st = 0x01;
    for (int i = 0; i < 20 && (st & 0x01); i++) {   /* біт im_update */
        if (rd(REG_STATUS, &st, 1) != HAL_OK) return HAL_ERROR;
        HAL_Delay(1);
    }

    /* 3. Калібрувальні коефіцієнти (little-endian) */
    uint8_t c[26];
    if (rd(REG_CALIB_00, c, sizeof c) != HAL_OK) return HAL_ERROR;
    cal.T1 = (uint16_t)(c[1]  << 8 | c[0]);
    cal.T2 = (int16_t) (c[3]  << 8 | c[2]);
    cal.T3 = (int16_t) (c[5]  << 8 | c[4]);
    cal.P1 = (uint16_t)(c[7]  << 8 | c[6]);
    cal.P2 = (int16_t) (c[9]  << 8 | c[8]);
    cal.P3 = (int16_t) (c[11] << 8 | c[10]);
    cal.P4 = (int16_t) (c[13] << 8 | c[12]);
    cal.P5 = (int16_t) (c[15] << 8 | c[14]);
    cal.P6 = (int16_t) (c[17] << 8 | c[16]);
    cal.P7 = (int16_t) (c[19] << 8 | c[18]);
    cal.P8 = (int16_t) (c[21] << 8 | c[20]);
    cal.P9 = (int16_t) (c[23] << 8 | c[22]);
    cal.H1 = c[25];                                   /* 0xA1 */

    if (s_id == ID_BME280) {
        uint8_t h[7];
        if (rd(REG_CALIB_26, h, sizeof h) != HAL_OK) return HAL_ERROR;
        cal.H2 = (int16_t)(h[1] << 8 | h[0]);
        cal.H3 = h[2];
        /* H4 = E4[7:0] E5[3:0], H5 = E6[7:0] E5[7:4] — 12-бітні знакові */
        cal.H4 = (int16_t)(((int16_t)(int8_t)h[3] * 16) | (h[4] & 0x0F));
        cal.H5 = (int16_t)(((int16_t)(int8_t)h[5] * 16) | (h[4] >> 4));
        cal.H6 = (int8_t)h[6];

        /* ctrl_hum треба писати ДО ctrl_meas — інакше не застосується */
        if (wr(REG_CTRL_HUM, 0x01) != HAL_OK) return HAL_ERROR;   /* osrs_h x1 */
    }

    /* config: t_standby = 1000 мс (101), filter off */
    if (wr(REG_CONFIG, 0xA0) != HAL_OK) return HAL_ERROR;
    /* ctrl_meas: osrs_t x1 (001), osrs_p x1 (001), mode normal (11) */
    if (wr(REG_CTRL_MEAS, 0x27) != HAL_OK) return HAL_ERROR;

    return HAL_OK;
}

/* ---- Компенсація (дослівно з даташиту) ---- */

static int32_t comp_temp(int32_t adc_T)   /* 0.01 °C */
{
    int32_t var1 = ((((adc_T >> 3) - ((int32_t)cal.T1 << 1))) * ((int32_t)cal.T2)) >> 11;
    int32_t var2 = (((((adc_T >> 4) - ((int32_t)cal.T1)) *
                      ((adc_T >> 4) - ((int32_t)cal.T1))) >> 12) * ((int32_t)cal.T3)) >> 14;
    t_fine = var1 + var2;
    return (t_fine * 5 + 128) >> 8;
}

static uint32_t comp_press(int32_t adc_P)  /* Q24.8, Па * 256 */
{
    int64_t var1 = ((int64_t)t_fine) - 128000;
    int64_t var2 = var1 * var1 * (int64_t)cal.P6;
    var2 = var2 + ((var1 * (int64_t)cal.P5) << 17);
    var2 = var2 + (((int64_t)cal.P4) << 35);
    var1 = ((var1 * var1 * (int64_t)cal.P3) >> 8) + ((var1 * (int64_t)cal.P2) << 12);
    var1 = (((((int64_t)1) << 47) + var1)) * ((int64_t)cal.P1) >> 33;
    if (var1 == 0) return 0;   /* захист від ділення на 0 */
    int64_t p = 1048576 - adc_P;
    p = (((p << 31) - var2) * 3125) / var1;
    var1 = (((int64_t)cal.P9) * (p >> 13) * (p >> 13)) >> 25;
    var2 = (((int64_t)cal.P8) * p) >> 19;
    p = ((p + var1 + var2) >> 8) + (((int64_t)cal.P7) << 4);
    return (uint32_t)p;
}

static uint32_t comp_hum(int32_t adc_H)    /* Q22.10, %RH * 1024 */
{
    int32_t v = t_fine - ((int32_t)76800);
    v = (((((adc_H << 14) - (((int32_t)cal.H4) << 20) - (((int32_t)cal.H5) * v)) +
           ((int32_t)16384)) >> 15) *
         (((((((v * ((int32_t)cal.H6)) >> 10) *
              (((v * ((int32_t)cal.H3)) >> 11) + ((int32_t)32768))) >> 10) +
            ((int32_t)2097152)) * ((int32_t)cal.H2) + 8192) >> 14));
    v = (v - (((((v >> 15) * (v >> 15)) >> 7) * ((int32_t)cal.H1)) >> 4));
    v = (v < 0) ? 0 : v;
    v = (v > 419430400) ? 419430400 : v;
    return (uint32_t)(v >> 12);
}

HAL_StatusTypeDef bme280_read(bme280_data_t *d)
{
    if (!s_id) return HAL_ERROR;

    /* Burst-read усіх даних за раз => T/P/H з одного вимірювання */
    uint8_t r[8];
    if (rd(REG_DATA, r, sizeof r) != HAL_OK) return HAL_ERROR;

    int32_t adc_P = (int32_t)((uint32_t)r[0] << 12 | (uint32_t)r[1] << 4 | (r[2] >> 4));
    int32_t adc_T = (int32_t)((uint32_t)r[3] << 12 | (uint32_t)r[4] << 4 | (r[5] >> 4));
    int32_t adc_H = (int32_t)((uint32_t)r[6] << 8  | r[7]);

    if (adc_T == 0x80000) return HAL_BUSY;   /* ще не було жодного вимірювання */

    d->temp_x100 = (int16_t)comp_temp(adc_T);         /* спочатку T — рахує t_fine */
    d->press_pa  = comp_press(adc_P) >> 8;
    if (s_id == ID_BME280) {
        d->hum_x100 = (uint16_t)((comp_hum(adc_H) * 100u) >> 10);
        d->has_hum  = 1;
    } else {
        d->hum_x100 = 0;
        d->has_hum  = 0;
    }
    return HAL_OK;
}
