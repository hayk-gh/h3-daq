/**
 * @file    frontend.h
 * @brief   H3-DAQ analog front end: gain switches, auto-ranging, unit conversion,
 *          zero calibration.
 *
 * Matches the switched-gain schematic (Dec 2026). Each amp is non-inverting:
 *   gain = 1 + Rf / (Rg parallel with the resistor of every closed switch)
 *   V-sense (AD8628):  Rf 100k, Rg 1M,  SW1 10k   SW2 1.15k  SW3 100
 *   I-sense (OPAx182): Rf 100k, Rg 1M,  SW4 47k   SW5 10k    SW6 200   SW7 100
 * Any combination of a channel's switches may be closed. All open = lowest gain.
 *
 * Resistor values are fixed (fe_board_t). What the user controls at run time:
 *   - the exact switches closed on a channel (fe_set_switches; manual mode)
 *   - the range list auto-ranging steps through (fe_set_range_list): up to
 *     FE_MAX_RANGES switch combinations, kept sorted least -> most sensitive.
 *
 * Switch masks: bit (n-1) = switch n, built with FE_SW(n), e.g. FE_SW(6) | FE_SW(7).
 *
 * This file never calls the HAL: hardware is reached through fe_io_t, so it
 * can be tested on a PC.
 */
#ifndef APP_FRONTEND_H
#define APP_FRONTEND_H

#include <stdbool.h>
#include <stdint.h>

/* Channels (also the read_adc() channel numbers). */
#define FE_CH_VSENSE      0u
#define FE_CH_ISENSE      1u
#define FE_NUM_CH         2u

#define FE_NUM_SW         7u                    /* SW1..SW7 = V_switch_1..7 */
#define FE_SW(n)          ((uint8_t)(1u << ((n) - 1u)))
#define FE_MAX_SW_PER_CH  4u
#define FE_NUM_COMBOS     (1u << FE_MAX_SW_PER_CH) /* switch combinations per channel */
#define FE_MAX_RANGES     8u

/* Error codes. ADC driver errors (negative ADS_ERR_* values) are passed through. */
#define FE_OK      0
#define FE_ERR_ARG (-100)

/* ---------------------------------------------------------- Hardware glue */
typedef struct {
    /* Read one channel (FE_CH_*). volts = voltage at the ADC input. Return 0 on success. */
    int  (*read_adc)(void *ctx, uint8_t channel, float *volts, uint8_t *status);
    /* Close (on = true) or open gain switch sw, 1..FE_NUM_SW. */
    void (*set_switch)(void *ctx, uint8_t sw, bool on);
    void (*delay_ms)(void *ctx, uint32_t ms);
    void *ctx;
} fe_io_t;

/* ---------------------------------------------------------- Board values */
typedef struct {
    float   rf;                          /* feedback resistor, ohms */
    float   rg;                          /* always-connected resistor to ground */
    uint8_t nsw;                         /* switches on this amp (<= FE_MAX_SW_PER_CH) */
    uint8_t sw[FE_MAX_SW_PER_CH];        /* their numbers, 1..FE_NUM_SW */
    float   r_sw[FE_MAX_SW_PER_CH];      /* resistor each one puts in parallel with rg */
} fe_amp_t;

typedef struct {
    float    k_div;                      /* V-sense divider: V_tap / V_DUT */
    float    r_shunt;                    /* I-sense shunt, ohms */
    fe_amp_t amp[FE_NUM_CH];
    uint8_t  nranges[FE_NUM_CH];         /* default range lists (any order; sorted at init) */
    uint8_t  ranges[FE_NUM_CH][FE_MAX_RANGES];
    float    up_threshold;               /* ADC volts: above this, go less sensitive */
    float    down_threshold;             /* go more sensitive if the reading there stays below this */
    uint32_t settle_ms;                  /* wait after a switch change */
    uint8_t  zero_samples;               /* readings averaged per combination during zero cal */
} fe_board_t;

/* Resistor values and default range lists shared by both boards. */
#define FE_AMPS_DEC2026                                                         \
    .amp = {                                                                    \
        { .rf = 100e3f, .rg = 1e6f, .nsw = 3u, .sw = { 1u, 2u, 3u },            \
          .r_sw = { 10e3f, 1.15e3f, 100.0f } },                                 \
        { .rf = 100e3f, .rg = 1e6f, .nsw = 4u, .sw = { 4u, 5u, 6u, 7u },        \
          .r_sw = { 47e3f, 10e3f, 200.0f, 100.0f } } },                         \
    /* V: x1.1, x11.1, x88.1, x1001.   I full scale: 11 mA, 3.8 mA, 1.1 mA,   */ \
    /* 24 uA, 12 uA, 8.2 uA (SW6+SW7).                                        */ \
    .nranges = { 4u, 6u },                                                      \
    .ranges  = { { 0u, FE_SW(1), FE_SW(2), FE_SW(3) },                          \
                 { 0u, FE_SW(4), FE_SW(5), FE_SW(6), FE_SW(7),                  \
                   (uint8_t)(FE_SW(6) | FE_SW(7)) } },                          \
    .r_shunt        = 200.0f,                                                   \
    .up_threshold   = 2.45f,                                                    \
    .down_threshold = 2.20f,                                                    \
    .settle_ms      = 50u,                                                      \
    .zero_samples   = 8u

/* Real board: 200 Meg / 10k divider. */
#define FE_BOARD_REAL      { .k_div = 10.0e3f / (200.0e6f + 10.0e3f),  FE_AMPS_DEC2026 }
/* 25 V prototype: 115k / 10k divider. */
#define FE_BOARD_PROTO_25V { .k_div = 10.0e3f / (115.0e3f + 10.0e3f),  FE_AMPS_DEC2026 }

/* --------------------------------------------------------- Channel state */
typedef struct {
    uint8_t  n;                          /* range list length */
    uint8_t  list[FE_MAX_RANGES];        /* switch masks, least -> most sensitive */
    float    gain[FE_MAX_RANGES];        /* gain of each list entry */
    int8_t   idx;                        /* list position of sw, or -1 if not in the list */
    uint8_t  sw;                         /* switches closed now (mask) */
    /* Calibration, per switch combination of this channel. */
    float    offset[FE_NUM_COMBOS];      /* ADC volts with 0 V / 0 A at the DUT */
    float    gain_corr[FE_NUM_COMBOS];   /* multiplier from a known-input check, default 1 */
    uint16_t zeroed;                     /* bit set once that combination's offset was measured */
} fe_chan_t;

typedef struct {
    float   value;      /* volts or amps at the DUT */
    float   adc_v;      /* voltage at the ADC input */
    float   gain;       /* amp gain used */
    uint8_t sw;         /* switches closed during the reading */
    int8_t  idx;        /* list position, -1 = manual combination not in the list */
    uint8_t adc_status; /* ADS124S08 STATUS byte */
    bool    overrange;  /* saturated and cannot (or may not) go less sensitive */
    bool    cal_ok;     /* this combination has a measured zero offset */
} fe_reading_t;

typedef struct {
    const fe_io_t *io;
    fe_board_t     board;
    fe_chan_t      ch[FE_NUM_CH];
} fe_t;

/* Check the board values, load the default range lists, open every switch,
 * then select the first list entry on each channel. */
int     fe_init(fe_t *fe, const fe_io_t *io, const fe_board_t *board);

/* All switches that belong to a channel (mask). */
uint8_t fe_channel_switches(const fe_t *fe, uint8_t ch);

/* Gain for a switch combination; 0 if the mask has switches of another channel. */
float   fe_gain(const fe_t *fe, uint8_t ch, uint8_t sw);

/* Close exactly the switches in sw (any combination of this channel's switches)
 * and wait settle_ms. Opens before closing, so the in-between gain is lower. */
int     fe_set_switches(fe_t *fe, uint8_t ch, uint8_t sw);

/* Select entry idx of the range list. */
int     fe_set_range(fe_t *fe, uint8_t ch, uint8_t idx);

/* Replace the range list: 1..FE_MAX_RANGES distinct combinations of this
 * channel's switches. Stored sorted by gain. Calibration is kept. */
int     fe_set_range_list(fe_t *fe, uint8_t ch, const uint8_t *masks, uint8_t n);

/* Measure. With autorange the switches step through the range list until the
 * reading fits; without it the current switches are used as they are. */
int     fe_read(fe_t *fe, uint8_t ch, bool autorange, fe_reading_t *out);
static inline int fe_read_voltage(fe_t *fe, bool autorange, fe_reading_t *out)
{ return fe_read(fe, FE_CH_VSENSE, autorange, out); }
static inline int fe_read_current(fe_t *fe, bool autorange, fe_reading_t *out)
{ return fe_read(fe, FE_CH_ISENSE, autorange, out); }

/* Zero calibration (HV OFF): measures the offset of every list entry and of
 * the current switches, then restores the switches. */
int     fe_zero(fe_t *fe, uint8_t ch);
static inline int fe_zero_voltage(fe_t *fe) { return fe_zero(fe, FE_CH_VSENSE); }
static inline int fe_zero_current(fe_t *fe) { return fe_zero(fe, FE_CH_ISENSE); }

/* Index into offset[] / gain_corr[] for a switch mask of channel ch. */
uint8_t fe_combo(const fe_t *fe, uint8_t ch, uint8_t sw);

#endif /* APP_FRONTEND_H */
