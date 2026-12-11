/**
 * @file    ads124s08.h
 * @brief   Portable driver for the TI ADS124S08 24-bit ADC.
 *
 * The driver never calls the STM32 HAL directly. All hardware access goes
 * through the ads124s08_io_t function table (see ads124s08_port_stm32.c).
 *
 * H3-DAQ defaults: internal 4.096 MHz clock, internal 2.5 V reference,
 * 20 SPS, low-latency filter, single-shot mode, STATUS byte + CRC enabled.
 */
#ifndef APP_ADS124S08_H
#define APP_ADS124S08_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ---------------------------------------------------------------- Commands */
#define ADS_CMD_NOP       0x00u
#define ADS_CMD_WAKEUP    0x02u
#define ADS_CMD_POWERDOWN 0x04u
#define ADS_CMD_RESET     0x06u
#define ADS_CMD_START     0x08u
#define ADS_CMD_STOP      0x0Au
#define ADS_CMD_SYOCAL    0x16u
#define ADS_CMD_SYGCAL    0x17u
#define ADS_CMD_SFOCAL    0x19u
#define ADS_CMD_RDATA     0x12u
#define ADS_CMD_RREG      0x20u /* | address, then (count - 1) */
#define ADS_CMD_WREG      0x40u /* | address, then (count - 1) */

/* --------------------------------------------------------------- Registers */
#define ADS_REG_ID        0x00u
#define ADS_REG_STATUS    0x01u
#define ADS_REG_INPMUX    0x02u
#define ADS_REG_PGA       0x03u
#define ADS_REG_DATARATE  0x04u
#define ADS_REG_REF       0x05u
#define ADS_REG_IDACMAG   0x06u
#define ADS_REG_IDACMUX   0x07u
#define ADS_REG_VBIAS     0x08u
#define ADS_REG_SYS       0x09u
#define ADS_REG_OFCAL0    0x0Au
#define ADS_REG_FSCAL0    0x0Du
#define ADS_REG_GPIODAT   0x10u
#define ADS_REG_GPIOCON   0x11u
#define ADS_NUM_REGS      0x12u

/* ID register: DEV_ID[2:0] = 000 for ADS124S08 */
#define ADS_ID_DEV_MASK   0x07u
#define ADS_ID_ADS124S08  0x00u

/* STATUS register bits */
#define ADS_STATUS_FL_POR    0x80u
#define ADS_STATUS_NRDY      0x40u
#define ADS_STATUS_RAIL_MASK 0x3Cu /* input near a supply rail */
#define ADS_STATUS_REF_MASK  0x03u /* reference voltage low */

/* PGA register */
#define ADS_PGA_EN        0x08u /* PGA_EN = 01 (bits 4:3) */

/* DATARATE register */
#define ADS_DR_SINGLESHOT 0x20u
#define ADS_DR_LOWLATENCY 0x10u
#define ADS_DR_20SPS      0x04u

/* REF register: internal 2.5 V ref, always on, reference buffers bypassed */
#define ADS_REF_INTERNAL_ON 0x3Au

/* SYS register */
#define ADS_SYS_MON_MASK  0xE0u
#define ADS_SYS_MON_TEMP  0x40u /* SYS_MON = 010: internal temperature sensor */
#define ADS_SYS_CALSAMP8  0x10u
#define ADS_SYS_CRC       0x02u
#define ADS_SYS_SENDSTAT  0x01u

/* Input mux codes */
#define ADS_AIN(n)        ((uint8_t)(n))  /* AIN0..AIN11 = 0..11 */
#define ADS_AINCOM        0x0Cu

/* Internal 2.5 V reference */
#define ADS_VREF_INTERNAL 2.5f

/* ----------------------------------------------------------- Return codes */
typedef enum {
    ADS_OK            =  0,
    ADS_ERR_IO        = -1, /* SPI transfer failed */
    ADS_ERR_TIMEOUT   = -2, /* DRDY never fell */
    ADS_ERR_CRC       = -3, /* CRC mismatch on conversion data */
    ADS_ERR_VERIFY    = -4, /* register readback mismatch */
    ADS_ERR_ID        = -5, /* wrong or missing device */
    ADS_ERR_ARG       = -6, /* bad argument */
    ADS_ERR_NOT_READY = -7  /* device did not come out of reset */
} ads_err_t;

/* ---------------------------------------------------------- Hardware glue */
typedef struct {
    /* Full-duplex transfer of n bytes. CS is handled separately. Return 0 on success. */
    int  (*spi_xfer)(void *ctx, const uint8_t *tx, uint8_t *rx, size_t n);
    void (*cs)(void *ctx, bool level);        /* pin level (false = selected) */
    void (*start)(void *ctx, bool level);     /* START pin level */
    void (*reset)(void *ctx, bool level);     /* RESET pin level (false = in reset) */
    bool (*drdy_wait)(void *ctx, uint32_t timeout_ms); /* true when DRDY fell */
    void (*delay_us)(void *ctx, uint32_t us);
    void *ctx;                                /* passed back to every call */
} ads124s08_io_t;

/* ------------------------------------------------------------ Configuration */
typedef struct {
    uint8_t datarate; /* DATARATE register value */
    uint8_t ref;      /* REF register value */
    uint8_t sys;      /* SYS register value (SYS_MON bits must be 0) */
    float   vref;     /* reference voltage in volts */
} ads_cfg_t;

#define ADS_CFG_DEFAULT {                                                   \
    .datarate = ADS_DR_SINGLESHOT | ADS_DR_LOWLATENCY | ADS_DR_20SPS,       \
    .ref      = ADS_REF_INTERNAL_ON,                                        \
    .sys      = ADS_SYS_CALSAMP8 | ADS_SYS_CRC | ADS_SYS_SENDSTAT,          \
    .vref     = ADS_VREF_INTERNAL }

/* One 20 SPS conversion is ~50 ms, so 200 ms means something is wrong. */
#define ADS_CONV_TIMEOUT_MS 200u

/* ------------------------------------------------------------ Device handle */
typedef struct {
    const ads124s08_io_t *io;
    ads_cfg_t cfg;
    uint8_t   gain;        /* current PGA gain (1..128) */
    uint8_t   last_status; /* STATUS byte from the last conversion */
    uint8_t   last_frame[5];  /* bytes after RDATA: [STATUS] data x3 [CRC] */
    uint8_t   last_frame_len;
    uint8_t   dev_id;      /* ID register read at init */
} ads124s08_t;

/* -------------------------------------------------------------------- API */
int   ads_init(ads124s08_t *dev, const ads124s08_io_t *io, const ads_cfg_t *cfg);
int   ads_read_regs(ads124s08_t *dev, uint8_t addr, uint8_t *buf, uint8_t n);
int   ads_write_regs(ads124s08_t *dev, uint8_t addr, const uint8_t *buf, uint8_t n);
int   ads_read_reg(ads124s08_t *dev, uint8_t addr, uint8_t *val);
int   ads_write_reg(ads124s08_t *dev, uint8_t addr, uint8_t val);
int   ads_send_cmd(ads124s08_t *dev, uint8_t cmd);

/* Select the input pair and PGA gain (1,2,4,...,128; 1 = PGA bypassed).
 * For H3-DAQ: Vsense = AIN0 vs AINCOM, Isense = AIN1 vs AINCOM, gain 1. */
int   ads_select(ads124s08_t *dev, uint8_t ainp, uint8_t ainn, uint8_t gain);

/* Start one conversion, wait for DRDY, read the result (signed 24-bit). */
int   ads_convert(ads124s08_t *dev, int32_t *code, uint8_t *status);

/* Raw code -> volts at the ADC input, using the current gain. */
float ads_code_to_volts(const ads124s08_t *dev, int32_t code);

/* Internal temperature sensor (deg C). Call ads_select() again afterwards. */
int   ads_read_temperature(ads124s08_t *dev, float *deg_c);

/* CRC-8 used by the ADS124S08 (x^8 + x^2 + x + 1, seed 0x00). */
uint8_t ads_crc8(const uint8_t *data, size_t n);

/* Error code -> text for logs. */
const char *ads_strerror(int err);

#endif /* APP_ADS124S08_H */