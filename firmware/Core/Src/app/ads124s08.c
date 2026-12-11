/**
 * @file    ads124s08.c
 * @brief   Portable ADS124S08 driver. See ads124s08.h.
 */
#include "app/ads124s08.h"

#include <string.h>

/* Datasheet 9.3.13: the CRC covers the STATUS byte (when SENDSTAT is on) and
 * the 3 data bytes; it is plain polynomial division, i.e. seed 0x00. */
#ifndef ADS_CRC_INCLUDES_STATUS
#define ADS_CRC_INCLUDES_STATUS 1
#endif

#define ADS_MAX_FRAME        (2u + ADS_NUM_REGS)
#define ADS_RESET_PULSE_US   10u    /* RESET low >= 4 tCLK (~1 us) */
#define ADS_RESET_WAIT_US    2200u  /* wait 4096 tCLK (~1 ms) after reset */
#define ADS_READY_POLLS      20u
#define ADS_START_PULSE_US   2u

/* ------------------------------------------------------------ helpers */

static int xfer(ads124s08_t *dev, const uint8_t *tx, uint8_t *rx, size_t n)
{
    const ads124s08_io_t *io = dev->io;
    io->cs(io->ctx, false);
    int rc = io->spi_xfer(io->ctx, tx, rx, n);
    io->cs(io->ctx, true);
    return (rc == 0) ? ADS_OK : ADS_ERR_IO;
}

static int gain_to_bits(uint8_t gain, uint8_t *bits)
{
    for (uint8_t b = 0; b < 8u; b++) {
        if ((uint8_t)(1u << b) == gain) {
            *bits = b;
            return ADS_OK;
        }
    }
    return ADS_ERR_ARG;
}

uint8_t ads_crc8(const uint8_t *data, size_t n)
{
    uint8_t crc = 0x00u;
    for (size_t i = 0; i < n; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 0x07u) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

const char *ads_strerror(int err)
{
    switch (err) {
    case ADS_OK:            return "OK";
    case ADS_ERR_IO:        return "SPI error";
    case ADS_ERR_TIMEOUT:   return "DRDY timeout";
    case ADS_ERR_CRC:       return "CRC mismatch";
    case ADS_ERR_VERIFY:    return "register readback mismatch";
    case ADS_ERR_ID:        return "wrong device ID";
    case ADS_ERR_ARG:       return "bad argument";
    case ADS_ERR_NOT_READY: return "device not ready after reset";
    default:                return "unknown error";
    }
}

/* ------------------------------------------------------ register access */

int ads_read_regs(ads124s08_t *dev, uint8_t addr, uint8_t *buf, uint8_t n)
{
    if (dev == NULL || buf == NULL || n == 0u || (uint32_t)addr + n > ADS_NUM_REGS) {
        return ADS_ERR_ARG;
    }
    uint8_t tx[ADS_MAX_FRAME] = {0};
    uint8_t rx[ADS_MAX_FRAME] = {0};
    tx[0] = (uint8_t)(ADS_CMD_RREG | addr);
    tx[1] = (uint8_t)(n - 1u);
    int rc = xfer(dev, tx, rx, 2u + n);
    if (rc != ADS_OK) {
        return rc;
    }
    memcpy(buf, &rx[2], n);
    return ADS_OK;
}

int ads_write_regs(ads124s08_t *dev, uint8_t addr, const uint8_t *buf, uint8_t n)
{
    if (dev == NULL || buf == NULL || n == 0u || (uint32_t)addr + n > ADS_NUM_REGS) {
        return ADS_ERR_ARG;
    }
    uint8_t tx[ADS_MAX_FRAME] = {0};
    uint8_t rx[ADS_MAX_FRAME] = {0};
    tx[0] = (uint8_t)(ADS_CMD_WREG | addr);
    tx[1] = (uint8_t)(n - 1u);
    memcpy(&tx[2], buf, n);
    return xfer(dev, tx, rx, 2u + n);
}

int ads_read_reg(ads124s08_t *dev, uint8_t addr, uint8_t *val)
{
    return ads_read_regs(dev, addr, val, 1u);
}

int ads_write_reg(ads124s08_t *dev, uint8_t addr, uint8_t val)
{
    return ads_write_regs(dev, addr, &val, 1u);
}

/* Write registers, read them back, compare. */
static int write_verify(ads124s08_t *dev, uint8_t addr, const uint8_t *buf, uint8_t n)
{
    int rc = ads_write_regs(dev, addr, buf, n);
    if (rc != ADS_OK) {
        return rc;
    }
    uint8_t rb[ADS_NUM_REGS];
    rc = ads_read_regs(dev, addr, rb, n);
    if (rc != ADS_OK) {
        return rc;
    }
    return (memcmp(buf, rb, n) == 0) ? ADS_OK : ADS_ERR_VERIFY;
}

int ads_send_cmd(ads124s08_t *dev, uint8_t cmd)
{
    if (dev == NULL) {
        return ADS_ERR_ARG;
    }
    uint8_t rx;
    return xfer(dev, &cmd, &rx, 1u);
}

/* ------------------------------------------------------------------ init */

int ads_init(ads124s08_t *dev, const ads124s08_io_t *io, const ads_cfg_t *cfg)
{
    if (dev == NULL || io == NULL || cfg == NULL ||
        io->spi_xfer == NULL || io->cs == NULL || io->start == NULL ||
        io->reset == NULL || io->drdy_wait == NULL || io->delay_us == NULL ||
        (cfg->sys & ADS_SYS_MON_MASK) != 0u) {
        return ADS_ERR_ARG;
    }

    memset(dev, 0, sizeof(*dev));
    dev->io   = io;
    dev->cfg  = *cfg;
    dev->gain = 1u;

    /* Idle pin states, then a hardware reset pulse. */
    io->cs(io->ctx, true);
    io->start(io->ctx, false);
    io->reset(io->ctx, false);
    io->delay_us(io->ctx, ADS_RESET_PULSE_US);
    io->reset(io->ctx, true);
    io->delay_us(io->ctx, ADS_RESET_WAIT_US);

    /* Wait until STATUS says ready (nRDY = 0). */
    uint8_t status = 0xFFu;
    int rc = ADS_OK;
    uint32_t i;
    for (i = 0; i < ADS_READY_POLLS; i++) {
        rc = ads_read_reg(dev, ADS_REG_STATUS, &status);
        if (rc != ADS_OK) {
            return rc;
        }
        if ((status & ADS_STATUS_NRDY) == 0u) {
            break;
        }
        io->delay_us(io->ctx, 1000u);
    }
    if (i == ADS_READY_POLLS) {
        return ADS_ERR_NOT_READY;
    }

    /* Check it's an ADS124S08 that just reset (FL_POR set). */
    rc = ads_read_reg(dev, ADS_REG_ID, &dev->dev_id);
    if (rc != ADS_OK) {
        return rc;
    }
    if ((dev->dev_id & ADS_ID_DEV_MASK) != ADS_ID_ADS124S08 ||
        (status & ADS_STATUS_FL_POR) == 0u) {
        return ADS_ERR_ID;
    }

    /* INPMUX..REF in one burst: AIN0 vs AINCOM, PGA bypassed, data rate, reference. */
    const uint8_t block[4] = { (uint8_t)((ADS_AIN(0) << 4) | ADS_AINCOM), 0x00u,
                               cfg->datarate, cfg->ref };
    rc = write_verify(dev, ADS_REG_INPMUX, block, sizeof(block));
    if (rc != ADS_OK) {
        return rc;
    }
    rc = write_verify(dev, ADS_REG_SYS, &cfg->sys, 1u);
    if (rc != ADS_OK) {
        return rc;
    }

    /* Clear FL_POR so a later FL_POR means the chip reset itself. */
    return ads_write_reg(dev, ADS_REG_STATUS, 0x00u);
}

/* ---------------------------------------------------------------- select */

int ads_select(ads124s08_t *dev, uint8_t ainp, uint8_t ainn, uint8_t gain)
{
    if (dev == NULL || ainp > ADS_AINCOM || ainn > ADS_AINCOM || ainp == ainn) {
        return ADS_ERR_ARG;
    }
    uint8_t bits;
    if (gain_to_bits(gain, &bits) != ADS_OK) {
        return ADS_ERR_ARG;
    }
    uint8_t pga = (gain == 1u) ? 0x00u : (uint8_t)(ADS_PGA_EN | bits);
    const uint8_t block[2] = { (uint8_t)((ainp << 4) | ainn), pga };
    int rc = write_verify(dev, ADS_REG_INPMUX, block, sizeof(block));
    if (rc == ADS_OK) {
        dev->gain = gain;
    }
    return rc;
}

/* --------------------------------------------------------------- convert */

int ads_convert(ads124s08_t *dev, int32_t *code, uint8_t *status)
{
    if (dev == NULL || code == NULL) {
        return ADS_ERR_ARG;
    }
    const ads124s08_io_t *io = dev->io;
    const bool has_stat = (dev->cfg.sys & ADS_SYS_SENDSTAT) != 0u;
    const bool has_crc  = (dev->cfg.sys & ADS_SYS_CRC) != 0u;

    /* Single-shot: a rising edge on START begins one conversion. */
    io->start(io->ctx, true);
    io->delay_us(io->ctx, ADS_START_PULSE_US);
    io->start(io->ctx, false);

    if (!io->drdy_wait(io->ctx, ADS_CONV_TIMEOUT_MS)) {
        return ADS_ERR_TIMEOUT;
    }

    /* RDATA, then clock out [STATUS] MSB MID LSB [CRC]. */
    uint8_t tx[6] = { ADS_CMD_RDATA, 0, 0, 0, 0, 0 };
    uint8_t rx[6] = { 0 };
    const size_t n = 1u + (has_stat ? 1u : 0u) + 3u + (has_crc ? 1u : 0u);
    int rc = xfer(dev, tx, rx, n);
    if (rc != ADS_OK) {
        return rc;
    }

    const uint8_t *p = &rx[1];
    uint8_t st = 0u;
    if (has_stat) {
        st = *p++;
    }
    const uint8_t *data = p;
    memcpy(dev->last_frame, &rx[1], n - 1u);   /* for debugging a CRC mismatch */
    dev->last_frame_len = (uint8_t)(n - 1u);

    if (has_crc) {
        const uint8_t *crc_start = (has_stat && ADS_CRC_INCLUDES_STATUS) ? &rx[1] : data;
        size_t crc_len = (size_t)(data + 3 - crc_start);
        if (ads_crc8(crc_start, crc_len) != data[3]) {
            return ADS_ERR_CRC;
        }
    }

    uint32_t raw = ((uint32_t)data[0] << 16) | ((uint32_t)data[1] << 8) | data[2];
    if (raw & 0x800000u) {
        raw |= 0xFF000000u; /* sign-extend 24 -> 32 bits */
    }
    *code = (int32_t)raw;

    dev->last_status = st;
    if (status != NULL) {
        *status = st;
    }
    return ADS_OK;
}

float ads_code_to_volts(const ads124s08_t *dev, int32_t code)
{
    /* Full scale = +/- Vref / gain over +/- 2^23 codes. */
    return ((float)code * dev->cfg.vref) / ((float)dev->gain * 8388608.0f);
}

/* ----------------------------------------------------------- temperature */

int ads_read_temperature(ads124s08_t *dev, float *deg_c)
{
    if (dev == NULL || deg_c == NULL) {
        return ADS_ERR_ARG;
    }
    /* Temperature sensor needs the PGA enabled at gain 1. */
    const uint8_t pga = ADS_PGA_EN;
    int rc = write_verify(dev, ADS_REG_PGA, &pga, 1u);
    if (rc != ADS_OK) {
        return rc;
    }
    const uint8_t sys_temp = (uint8_t)((dev->cfg.sys & (uint8_t)~ADS_SYS_MON_MASK) | ADS_SYS_MON_TEMP);
    rc = write_verify(dev, ADS_REG_SYS, &sys_temp, 1u);
    if (rc != ADS_OK) {
        return rc;
    }
    dev->gain = 1u;

    int32_t code;
    int conv_rc = ads_convert(dev, &code, NULL);

    /* Always restore SYS, even if the conversion failed. */
    rc = write_verify(dev, ADS_REG_SYS, &dev->cfg.sys, 1u);
    if (conv_rc != ADS_OK) {
        return conv_rc;
    }
    if (rc != ADS_OK) {
        return rc;
    }

    /* Datasheet: ~129 mV at 25 C, 403 uV/C. Verify before trusting absolute values. */
    const float v = ads_code_to_volts(dev, code);
    *deg_c = 25.0f + (v - 0.129f) / 0.000403f;
    return ADS_OK;
}