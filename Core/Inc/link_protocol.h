/*
 * link_protocol.h — спільний формат SPI-кадру STM32 -> ESP32-S3.
 * ФАЙЛ МАЄ БУТИ ОДНАКОВИМ в обох проєктах (stm32_sensor_node і esp32_display_node).
 *
 * Обидва МК little-endian (Cortex-M4 і Xtensa LX7), тому структуру можна
 * передавати "як є" байтами без перестановки.
 */
#ifndef LINK_PROTOCOL_H
#define LINK_PROTOCOL_H

#include <stdint.h>
#include <stddef.h>

#define LINK_MAGIC0      0xA5
#define LINK_MAGIC1      0x5A
#define LINK_VERSION     1
#define LINK_FRAME_SIZE  32   /* кратно 4 — вимога DMA SPI-slave на ESP32 */

#define LINK_FLAG_RTC_OK (1u << 0)  /* час з DS1307 валідний              */
#define LINK_FLAG_BME_OK (1u << 1)  /* температура/тиск валідні           */
#define LINK_FLAG_HUM_OK (1u << 2)  /* вологість є (BME280, не BMP280)    */

/* Відповідь ESP32 по MISO (приходить у НАСТУПНІЙ транзакції) */
#define LINK_ACK_BYTE    0xAC

typedef struct __attribute__((packed)) {
    uint8_t  magic0;      /* 0xA5 */
    uint8_t  magic1;      /* 0x5A */
    uint8_t  version;     /* LINK_VERSION */
    uint8_t  seq;         /* лічильник кадрів, 0..255 */
    uint8_t  flags;       /* LINK_FLAG_* */

    uint8_t  sec, min, hour;   /* 24-годинний формат */
    uint8_t  dow;              /* 1 = Пн ... 7 = Нд   */
    uint8_t  day, month, year; /* year: 0..99 => 2000..2099 */

    int16_t  temp_x100;   /* °C * 100   (2345 = 23.45 °C) */
    uint32_t press_pa;    /* Па         (101325 = 1013.25 гПа) */
    uint16_t hum_x100;    /* %RH * 100  (4567 = 45.67 %) */

    uint8_t  reserved[11];
    uint8_t  crc8;        /* CRC-8 (poly 0x07) по перших 31 байтах */
} link_frame_t;

_Static_assert(sizeof(link_frame_t) == LINK_FRAME_SIZE, "link_frame_t must be 32 bytes");

static inline uint8_t link_crc8(const uint8_t *data, size_t len)
{
    uint8_t crc = 0x00;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

#endif /* LINK_PROTOCOL_H */
