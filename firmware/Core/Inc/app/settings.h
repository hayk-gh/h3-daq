/**
 * @file    settings.h
 * @brief   Settings kept in flash across resets. Portable, no HAL calls.
 *
 * Saved by SAVE_CAL ("save" in the logger), loaded at boot:
 *   - acquisition settings: rates, auto-range on/off, limits, running
 *   - per channel: auto-range list, manual switches
 *   - ADC mode (auto / ext / int)
 *   - calibration: zero offsets and gain corrections, tagged with the ADC
 *     they were measured on. They are only used with that same ADC.
 *
 * With valid saved calibration the board does NOT re-zero at start-up, so a
 * reset during an HV test (power glitch, watchdog) keeps the test's offsets
 * instead of zeroing with HV on. Run "zero V" / "zero I" with HV off, then
 * "save", whenever the offsets should be redone.
 *
 * The image is the raw struct. Bump SETTINGS_VERSION whenever the struct
 * or anything in it (acq_settings_t, FE_* sizes) changes, so old flash
 * contents are ignored instead of misread.
 */
#ifndef APP_SETTINGS_H
#define APP_SETTINGS_H

#include <stdbool.h>
#include <stdint.h>

#include "app/cmd.h"
#include "app/frontend.h"

#define SETTINGS_MAGIC    0x46433348u   /* "H3CF" */
#define SETTINGS_VERSION  1u

typedef struct {
    uint8_t  n;                          /* auto-range list */
    uint8_t  list[FE_MAX_RANGES];
    uint8_t  sw;                         /* switches (used when auto-range is off) */
    uint16_t zeroed;
    float    offset[FE_NUM_COMBOS];
    float    gain_corr[FE_NUM_COMBOS];
} settings_chan_t;

typedef struct {
    uint32_t        magic;
    uint16_t        version;
    uint16_t        size;                /* sizeof(settings_t) */
    uint8_t         adc_req;             /* CMD_ADC_AUTO / _EXT / _INT */
    uint8_t         cal_adc;             /* ADC the calibration was measured on; NONE = no cal */
    uint8_t         reserved[2];
    acq_settings_t  acq;
    settings_chan_t ch[FE_NUM_CH];
    uint32_t        crc;                 /* CRC-16/CCITT-FALSE of everything above */
} settings_t;

/* Fill s from the live state. cal_adc = ADC in use now (CMD_ADC_NONE: no cal saved). */
void settings_capture(settings_t *s, const fe_t *fe, const acq_settings_t *acq,
                      uint8_t adc_req, uint8_t cal_adc);

/* Magic, version, size and CRC all match. */
bool settings_valid(const settings_t *s);

/* Apply everything except the calibration. Entries that no longer fit the
 * board (e.g. a changed switch layout) are skipped. Returns the number of
 * items that were rejected (0 = all applied). */
int settings_apply(const settings_t *s, fe_t *fe, acq_settings_t *acq, uint8_t *adc_req);

/* Apply offsets + gain corrections if they were measured on adc_in_use and
 * both channels have been zeroed. Returns true if applied. */
bool settings_apply_cal(const settings_t *s, fe_t *fe, uint8_t adc_in_use);

#endif /* APP_SETTINGS_H */
