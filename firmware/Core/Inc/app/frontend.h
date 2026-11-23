/**
 * @file    frontend.h
 * @brief   H3-DAQ analog front end: gain ranges, auto-ranging, unit conversion,
 *          zero calibration.
 *
 * Everything that depends on the front-end circuit lives in fe_board_t, so
 * when the schematic changes only the FE_BOARD_* values below change.
 * Matches the v3 LTspice draft:
 *   V-sense: 200 Meg / 10k divider -> AD8628, gain x1.174 (GS3 = 1) or x94.1 (GS3 = 0)
 *   I-sense: 200 ohm shunt -> AD8628, gain x10.9 (GS2 = 1), x91.9 (GS1 = 1), x1001 (both 0)
 *
 * Like the ADC driver, this file never calls the HAL: the hardware is reached
 * through fe_io_t, so it can be tested on a PC.
 */
#ifndef APP_FRONTEND_H
#define APP_FRONTEND_H

#include <stdbool.h>
#include <stdint.h>

/* Ranges, ordered least sensitive (index 0) to most sensitive. */
typedef enum { FE_V_40KV = 0, FE_V_500V, FE_V_NUM } fe_vrange_t;
typedef enum { FE_I_1MA = 0, FE_I_130UA, FE_I_12UA, FE_I_NUM } fe_irange_t;

/* Measurement channels passed to read_adc(). */
#define FE_CH_VSENSE 0u
#define FE_CH_ISENSE 1u

/* Gain-select pins. */
typedef enum { FE_PIN_GS1 = 0, FE_PIN_GS2, FE_PIN_GS3 } fe_pin_t;

/* Error codes. ADC driver errors (negative ADS_ERR_* values) are passed through. */
#define FE_OK      0
#define FE_ERR_ARG (-100)

/* ---------------------------------------------------------- Hardware glue */
typedef struct {
    /* Read one channel (FE_CH_*). volts = voltage at the ADC input. Return 0 on success. */
    int  (*read_adc)(void *ctx, uint8_t channel, float *volts, uint8_t *status);
    void (*set_pin)(void *ctx, fe_pin_t pin, bool level);
    void (*delay_ms)(void *ctx, uint32_t ms);
    void *ctx;
} fe_io_t;

/* ---------------------------------------------------------- Board values */
typedef struct {
    float    k_div;               /* V-sense divider: V_tap / V_DUT */
    float    r_shunt;             /* I-sense shunt, ohms */
    float    v_gain[FE_V_NUM];    /* amp gain per voltage range */
    float    i_gain[FE_I_NUM];    /* amp gain per current range */
    float    up_threshold;        /* ADC volts: above this, go less sensitive */
    float    down_threshold;      /* go more sensitive if the reading there stays below this */
    uint32_t settle_ms;           /* wait after a range change */
    uint8_t  zero_samples;        /* readings averaged per range during zero cal */
} fe_board_t;

/* Real board: 200 Meg / 10k divider (40 kV -> 2.000 V at the tap). */
#define FE_BOARD_REAL {                                         \
    .k_div          = 10.0e3f / (200.0e6f + 10.0e3f),           \
    .r_shunt        = 200.0f,                                   \
    .v_gain         = { 1.174f, 94.1f },                        \
    .i_gain         = { 10.9f, 91.9f, 1001.0f },                \
    .up_threshold   = 2.45f,                                    \
    .down_threshold = 2.20f,                                    \
    .settle_ms      = 50u,                                      \
    .zero_samples   = 8u }

/* 25 V prototype: 115k / 10k divider (25 V -> 2.000 V at the tap). */
#define FE_BOARD_PROTO_25V {                                    \
    .k_div          = 10.0e3f / (115.0e3f + 10.0e3f),           \
    .r_shunt        = 200.0f,                                   \
    .v_gain         = { 1.174f, 94.1f },                        \
    .i_gain         = { 10.9f, 91.9f, 1001.0f },                \
    .up_threshold   = 2.45f,                                    \
    .down_threshold = 2.20f,                                    \
    .settle_ms      = 50u,                                      \
    .zero_samples   = 8u }

/* ----------------------------------------------------------- Calibration */
typedef struct {
    float v_offset[FE_V_NUM];     /* ADC volts read with 0 V at the DUT */
    float i_offset[FE_I_NUM];     /* ADC volts read with 0 A through the shunt */
    float v_gain_corr[FE_V_NUM];  /* multiplier from a known-voltage check, default 1 */
    float i_gain_corr[FE_I_NUM];  /* multiplier from a known-current check, default 1 */
} fe_cal_t;

/* ---------------------------------------------------------------- Result */
typedef struct {
    float   value;      /* volts or amps at the DUT */
    float   adc_v;      /* voltage at the ADC input */
    uint8_t range;      /* fe_vrange_t or fe_irange_t used */
    uint8_t adc_status; /* ADS124S08 STATUS byte */
    bool    overrange;  /* above up_threshold on the least sensitive range */
} fe_reading_t;

/* ---------------------------------------------------------------- Handle */
typedef struct {
    const fe_io_t *io;
    fe_board_t     board;
    fe_cal_t       cal;
    fe_vrange_t    vrange;
    fe_irange_t    irange;
} fe_t;

/* Store the board values, clear calibration, start on the least sensitive ranges. */
int  fe_init(fe_t *fe, const fe_io_t *io, const fe_board_t *board);

/* Switch range and wait settle_ms. */
int  fe_set_vrange(fe_t *fe, fe_vrange_t r);
int  fe_set_irange(fe_t *fe, fe_irange_t r);

/* Measure DUT voltage / current. With autorange, the range is adjusted
 * (with a settle wait after each change) until the reading fits. */
int  fe_read_voltage(fe_t *fe, bool autorange, fe_reading_t *out);
int  fe_read_current(fe_t *fe, bool autorange, fe_reading_t *out);

/* Zero calibration: run with HV OFF. Measures the offset on every range and
 * stores it in fe->cal, then returns to the range that was active. */
int  fe_zero_voltage(fe_t *fe);
int  fe_zero_current(fe_t *fe);

#endif /* APP_FRONTEND_H */
