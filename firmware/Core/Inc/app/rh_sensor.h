/**
 * @file    rh_sensor.h
 * @brief   Humidity / temperature sensors on I2C: SHT85, SHT41, HDC3022.
 *          Portable, no HAL calls (I2C goes through rh_i2c_t).
 *
 * Two command sets cover all three parts:
 *   RH_SHT3X  (SHT85, HDC302x): 16-bit command 0x2400 = single shot, high
 *             repeatability, no clock stretching. Ready within 20 ms.
 *             T = -45 + 175 * S / 65535,  RH = 100 * S / 65535
 *   RH_SHT4X  (SHT41): 8-bit command 0xFD = high precision. Ready within 10 ms.
 *             T = -45 + 175 * S / 65535,  RH = -6 + 125 * S / 65535 (clamped 0..100)
 * Both answer with 6 bytes: T_msb T_lsb CRC RH_msb RH_lsb CRC
 * (CRC-8, poly 0x31, init 0xFF).
 *
 * ADDRESSES (checked against the Sensirion and TI datasheets):
 *   SHT85   0x44, fixed.
 *   SHT41   0x44, fixed (every SHT41 / SHT41A variant; only the SHT40 has a
 *           0x45 version). It clashes with the SHT85, so it gets its own bus.
 *   HDC3022 0x44..0x47 from its ADDR / ADDR1 pins; ADDR = GND, ADDR1 = VDD
 *           gives 0x46, which can share the SHT85's bus.
 * Each sensor is given its own rh_i2c_t, so sensors can sit on different buses.
 */
#ifndef APP_RH_SENSOR_H
#define APP_RH_SENSOR_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define RH_ADDR_SHT85    0x44u  /* fixed */
#define RH_ADDR_SHT41    0x44u  /* fixed: must be on a different bus from the SHT85 */
#define RH_ADDR_HDC3022  0x46u  /* ADDR = GND, ADDR1 = VDD */

typedef enum { RH_SHT3X = 0, RH_SHT4X } rh_kind_t;

#define RH_OK        0
#define RH_ERR_NAK  (-1)   /* no ACK: sensor missing or wrong address */
#define RH_ERR_CRC  (-2)   /* data corrupted on the bus */
#define RH_ERR_ARG  (-3)

typedef struct {
    /* 7-bit address. Return 0 on ACK, non-zero on NAK / bus error. */
    int  (*write)(void *ctx, uint8_t addr, const uint8_t *buf, size_t n);
    int  (*read)(void *ctx, uint8_t addr, uint8_t *buf, size_t n);
    void (*delay_ms)(void *ctx, uint32_t ms);
    void *ctx;
} rh_i2c_t;

typedef struct {
    const rh_i2c_t *io;
    rh_kind_t kind;
    uint8_t   addr;
    bool      present;     /* answered at init */
} rh_sensor_t;

typedef struct {
    float    temp_c;
    float    rh_pct;
    uint16_t raw_t;
    uint16_t raw_rh;
} rh_reading_t;

/* Longest wait between rh_start() and rh_read() for any supported part. */
#define RH_MEAS_WAIT_MS 20u

/* Soft-reset the sensor and check it answers. Sets s->present. */
int  rh_init(rh_sensor_t *s, const rh_i2c_t *io, rh_kind_t kind, uint8_t addr);

/* Start one measurement. Wait RH_MEAS_WAIT_MS, then call rh_read(). Starting
 * all sensors first and reading them after one wait keeps the loop short. */
int  rh_start(rh_sensor_t *s);
int  rh_read(rh_sensor_t *s, rh_reading_t *out);

/* Sensirion CRC-8 (poly 0x31, init 0xFF). */
uint8_t rh_crc8(const uint8_t *data, size_t n);

/* Raw word -> engineering units (exposed for tests). */
float rh_raw_to_temp(uint16_t raw);
float rh_raw_to_rh(rh_kind_t kind, uint16_t raw);

#endif /* APP_RH_SENSOR_H */
