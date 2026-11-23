/**
 * @file    rh_sensor.c
 * @brief   SHT85 / SHT41 / HDC3022 driver. See rh_sensor.h.
 */
#include "app/rh_sensor.h"

#define SHT3X_CMD_RESET_MSB   0x30u
#define SHT3X_CMD_RESET_LSB   0xA2u
#define SHT3X_CMD_MEAS_MSB    0x24u   /* single shot, high repeatability, no clock stretch */
#define SHT3X_CMD_MEAS_LSB    0x00u
#define SHT4X_CMD_RESET       0x94u
#define SHT4X_CMD_MEAS_HIGH   0xFDu
#define RH_RESET_WAIT_MS      2u

uint8_t rh_crc8(const uint8_t *data, size_t n)
{
    uint8_t crc = 0xFFu;
    for (size_t i = 0; i < n; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 0x31u) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

float rh_raw_to_temp(uint16_t raw)
{
    return -45.0f + 175.0f * (float)raw / 65535.0f;
}

float rh_raw_to_rh(rh_kind_t kind, uint16_t raw)
{
    float rh = (kind == RH_SHT4X) ? -6.0f + 125.0f * (float)raw / 65535.0f
                                  : 100.0f * (float)raw / 65535.0f;
    if (rh < 0.0f) rh = 0.0f;       /* SHT4x formula can step past 0..100 */
    if (rh > 100.0f) rh = 100.0f;
    return rh;
}

static int send_cmd(rh_sensor_t *s, bool reset)
{
    uint8_t cmd[2];
    size_t n;
    if (s->kind == RH_SHT4X) {
        cmd[0] = reset ? SHT4X_CMD_RESET : SHT4X_CMD_MEAS_HIGH;
        n = 1u;
    } else {
        cmd[0] = reset ? SHT3X_CMD_RESET_MSB : SHT3X_CMD_MEAS_MSB;
        cmd[1] = reset ? SHT3X_CMD_RESET_LSB : SHT3X_CMD_MEAS_LSB;
        n = 2u;
    }
    return (s->io->write(s->io->ctx, s->addr, cmd, n) == 0) ? RH_OK : RH_ERR_NAK;
}

int rh_init(rh_sensor_t *s, const rh_i2c_t *io, rh_kind_t kind, uint8_t addr)
{
    if (s == NULL || io == NULL || io->write == NULL || io->read == NULL ||
        io->delay_ms == NULL || addr > 0x7Fu) {
        return RH_ERR_ARG;
    }
    s->io = io;
    s->kind = kind;
    s->addr = addr;
    s->present = false;

    int rc = send_cmd(s, true);
    if (rc != RH_OK) {
        return rc;
    }
    io->delay_ms(io->ctx, RH_RESET_WAIT_MS);

    /* One full measurement proves the part answers and its CRC checks. */
    rc = rh_start(s);
    if (rc == RH_OK) {
        io->delay_ms(io->ctx, RH_MEAS_WAIT_MS);
        rh_reading_t r;
        rc = rh_read(s, &r);
    }
    s->present = (rc == RH_OK);
    return rc;
}

int rh_start(rh_sensor_t *s)
{
    if (s == NULL || s->io == NULL) {
        return RH_ERR_ARG;
    }
    return send_cmd(s, false);
}

int rh_read(rh_sensor_t *s, rh_reading_t *out)
{
    if (s == NULL || s->io == NULL || out == NULL) {
        return RH_ERR_ARG;
    }
    uint8_t b[6];
    if (s->io->read(s->io->ctx, s->addr, b, sizeof b) != 0) {
        return RH_ERR_NAK;
    }
    if (rh_crc8(&b[0], 2) != b[2] || rh_crc8(&b[3], 2) != b[5]) {
        return RH_ERR_CRC;
    }
    out->raw_t  = (uint16_t)((b[0] << 8) | b[1]);
    out->raw_rh = (uint16_t)((b[3] << 8) | b[4]);
    out->temp_c = rh_raw_to_temp(out->raw_t);
    out->rh_pct = rh_raw_to_rh(s->kind, out->raw_rh);
    return RH_OK;
}
