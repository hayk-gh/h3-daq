/**
 * @file    cmd.h
 * @brief   Host -> board commands (frame types 0x80..). Portable, no HAL calls.
 *
 * Every command frame gets one RESPONSE frame (type 0x03):
 *   cmd u8 | result u8 | request seq u16 | return data...
 *
 * Command payloads (little-endian). "ch" = channel ID 0x01 (V_DUT) or 0x02 (I_DUT).
 *   0x80 PING          -                          -> -
 *   0x81 GET_INFO      -                          -> fw u16, board u8, k_div f32, r_shunt f32,
 *                                                    adc u8 (CMD_ADC_*: which ADC is in use)
 *   0x82 START_ACQ     -                          -> -
 *   0x83 STOP_ACQ      -                          -> -
 *   0x84 SET_RATE      ch u8, rate_mHz u16        -> period_ms u32   (0 = channel off, max 10 Hz)
 *   0x85 SET_RANGE     ch u8, idx u8              -> idx u8, sw u8   (list entry; 0xFF = auto-range)
 *   0x86 SELF_TEST     -                          -> NOT_SUPPORTED (no self-test hardware in v3)
 *   0x87 CAL_OFFSET    ch u8                      -> n u8, offset f32 per list entry  (HV OFF!)
 *   0x88 CAL_GAIN      ch u8, ref f32             -> sw u8, factor f32  (known input applied,
 *                                                    corrects the switches closed now)
 *   0x89 SAVE_CAL      -  or  0x00                -> erased u8  (no payload: save settings +
 *                                                    calibration to flash; 0x00: erase them)
 *   0x8A SET_LIMIT     ch u8, low f32, high f32   -> -   (low == high turns the limit off)
 *   0x8B SET_SWITCHES  ch u8, sw u8               -> sw u8, gain f32  (any combination of the
 *                                                    channel's switches; turns auto-range off)
 *   0x8C SET_RANGES    ch u8, n u8, sw u8 x n     -> n u8, sw u8 x n  (auto-range list, 1..8
 *                                                    combinations; stored sorted by gain)
 *   0x8D GET_RANGES    ch u8                      -> auto u8, sw u8, idx i8, n u8,
 *                                                    (sw u8, gain f32) x n
 * Switch masks: bit n-1 = SWn (V: SW1-3, I: SW4-7).
 *   0x8E ADC_READ_REG  addr u8                    -> value u8
 *   0x8F ADC_WRITE_REG addr u8, value u8          -> -
 *   0x90 REBOOT        -                          -> -   (response sent, then reset)
 *   0x91 SET_ADC       mode u8                    -> mode u8  (CMD_ADC_AUTO / _EXT / _INT;
 *                                                    restarts the ADC and re-zeroes - HV OFF!)
 */
#ifndef APP_CMD_H
#define APP_CMD_H

#include <stdbool.h>
#include <stdint.h>

#include "app/frontend.h"
#include "app/proto.h"

/* Command codes */
#define CMD_PING          0x80u
#define CMD_GET_INFO      0x81u
#define CMD_START_ACQ     0x82u
#define CMD_STOP_ACQ      0x83u
#define CMD_SET_RATE      0x84u
#define CMD_SET_RANGE     0x85u
#define CMD_SELF_TEST     0x86u
#define CMD_CAL_OFFSET    0x87u
#define CMD_CAL_GAIN      0x88u
#define CMD_SAVE_CAL      0x89u
#define CMD_SET_LIMIT     0x8Au
#define CMD_SET_SWITCHES  0x8Bu
#define CMD_SET_RANGES    0x8Cu
#define CMD_GET_RANGES    0x8Du
#define CMD_ADC_READ_REG  0x8Eu
#define CMD_ADC_WRITE_REG 0x8Fu
#define CMD_REBOOT        0x90u
#define CMD_SET_ADC       0x91u

/* ADC modes (SET_ADC) and the ADC in use (GET_INFO). */
#define CMD_ADC_AUTO      0u      /* ADS124S08, fall back to the internal ADC */
#define CMD_ADC_EXT       1u      /* ADS124S08 only */
#define CMD_ADC_INT       2u      /* STM32 internal ADC only */
#define CMD_ADC_NONE      0u      /* GET_INFO: no ADC working yet */

/* Result codes */
#define CMD_OK            0u
#define CMD_BAD_ARG       1u
#define CMD_BUSY          2u
#define CMD_HW_FAULT      3u
#define CMD_NOT_SUPPORTED 4u
#define CMD_UNKNOWN       5u

#define CMD_RANGE_AUTO    0xFFu
#define CMD_MAX_RATE_MHZ  10000u   /* 10 Hz: one auto-ranged reading takes up to ~100 ms */

/* Measurement channels the commands act on. */
enum { ACQ_V = 0, ACQ_I = 1, ACQ_NUM = 2 };

/* What the acquisition loop does; commands change it. */
typedef struct {
    bool     running;
    uint32_t period_ms[ACQ_NUM];  /* 0 = channel off */
    bool     autorange[ACQ_NUM];
    bool     limit_on[ACQ_NUM];
    float    limit_lo[ACQ_NUM];
    float    limit_hi[ACQ_NUM];
} acq_settings_t;

#define ACQ_SETTINGS_DEFAULT {                 \
    .running   = true,                         \
    .period_ms = { 500u, 500u },               \
    .autorange = { true, true },               \
    .limit_on  = { false, false } }

/* Hardware actions the dispatcher needs but must not do itself. */
typedef struct {
    int  (*adc_read_reg)(void *ctx, uint8_t addr, uint8_t *val);
    int  (*adc_write_reg)(void *ctx, uint8_t addr, uint8_t val);
    void (*reboot)(void *ctx);        /* called after the response is sent */
    int  (*set_adc_mode)(void *ctx, uint8_t mode);   /* CMD_ADC_*; 0 = accepted */
    uint8_t (*adc_in_use)(void *ctx);                /* CMD_ADC_NONE / _EXT / _INT */
    int  (*save_settings)(void *ctx, bool erase);    /* 0 = done; NULL = not supported */
    void *ctx;
} cmd_hw_t;

typedef struct {
    acq_settings_t *acq;
    fe_t           *fe;
    proto_t        *out;      /* where responses go */
    const cmd_hw_t *hw;
    uint16_t        fw_version;
    uint8_t         board_kind; /* 0 = 25 V prototype, 1 = real HV board */
} cmd_ctx_t;

/* Handle one received frame. Frames below 0x80 are ignored. */
void cmd_dispatch(cmd_ctx_t *c, const proto_frame_t *f);

/* Check a value against its channel limit. Returns true if outside. */
bool acq_limit_exceeded(const acq_settings_t *a, int ch, float value);

#endif /* APP_CMD_H */
