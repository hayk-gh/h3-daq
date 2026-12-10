/**
 * @file    settings.c
 * @brief   Settings image: capture, check, apply. See settings.h.
 */
#include "app/settings.h"

#include <stddef.h>
#include <string.h>

#include "app/proto.h"

static uint32_t image_crc(const settings_t *s)
{
    return proto_crc16((const uint8_t *)s, offsetof(settings_t, crc));
}

void settings_capture(settings_t *s, const fe_t *fe, const acq_settings_t *acq,
                      uint8_t adc_req, uint8_t cal_adc)
{
    memset(s, 0, sizeof *s);            /* padding bytes too, so the CRC is stable */
    s->magic   = SETTINGS_MAGIC;
    s->version = SETTINGS_VERSION;
    s->size    = (uint16_t)sizeof *s;
    s->adc_req = adc_req;
    s->cal_adc = cal_adc;
    s->acq     = *acq;
    for (uint8_t ch = 0; ch < FE_NUM_CH; ch++) {
        const fe_chan_t *c = &fe->ch[ch];
        settings_chan_t *o = &s->ch[ch];
        o->n = c->n;
        memcpy(o->list, c->list, sizeof o->list);
        o->sw = c->sw;
        if (cal_adc != CMD_ADC_NONE) {
            o->zeroed = c->zeroed;
            memcpy(o->offset, c->offset, sizeof o->offset);
            memcpy(o->gain_corr, c->gain_corr, sizeof o->gain_corr);
        }
    }
    s->crc = image_crc(s);
}

bool settings_valid(const settings_t *s)
{
    return s != NULL && s->magic == SETTINGS_MAGIC && s->version == SETTINGS_VERSION &&
           s->size == sizeof *s && s->crc == image_crc(s);
}

static bool finite_f(float f) { return f == f && f < 3.0e38f && f > -3.0e38f; }

int settings_apply(const settings_t *s, fe_t *fe, acq_settings_t *acq, uint8_t *adc_req)
{
    if (!settings_valid(s)) {
        return -1;
    }
    int rejected = 0;

    if (s->adc_req <= CMD_ADC_INT) {
        *adc_req = s->adc_req;
    } else {
        rejected++;
    }

    acq_settings_t a = s->acq;
    for (int ch = 0; ch < ACQ_NUM; ch++) {
        if (a.period_ms[ch] != 0u && a.period_ms[ch] < 1000u / (CMD_MAX_RATE_MHZ / 1000u)) {
            a.period_ms[ch] = acq->period_ms[ch];
            rejected++;
        }
        if (!finite_f(a.limit_lo[ch]) || !finite_f(a.limit_hi[ch])) {
            a.limit_on[ch] = false;
            rejected++;
        }
    }
    *acq = a;

    for (uint8_t ch = 0; ch < FE_NUM_CH; ch++) {
        const settings_chan_t *c = &s->ch[ch];
        if (c->n == 0u || c->n > FE_MAX_RANGES ||
            fe_set_range_list(fe, ch, c->list, c->n) != FE_OK) {
            rejected++;
        }
        if (!acq->autorange[ch] && fe_set_switches(fe, ch, c->sw) != FE_OK) {
            acq->autorange[ch] = true;  /* bad saved switches: fall back to auto */
            rejected++;
        }
    }
    return rejected;
}

bool settings_apply_cal(const settings_t *s, fe_t *fe, uint8_t adc_in_use)
{
    if (!settings_valid(s) || adc_in_use == CMD_ADC_NONE || s->cal_adc != adc_in_use) {
        return false;
    }
    for (uint8_t ch = 0; ch < FE_NUM_CH; ch++) {
        const settings_chan_t *c = &s->ch[ch];
        if (c->zeroed == 0u) {
            return false;
        }
        for (uint8_t k = 0; k < FE_NUM_COMBOS; k++) {
            if (!finite_f(c->offset[k]) || !finite_f(c->gain_corr[k]) ||
                c->gain_corr[k] < 0.5f || c->gain_corr[k] > 2.0f) {
                return false;
            }
        }
    }
    for (uint8_t ch = 0; ch < FE_NUM_CH; ch++) {
        fe_chan_t *f = &fe->ch[ch];
        f->zeroed = s->ch[ch].zeroed;
        memcpy(f->offset, s->ch[ch].offset, sizeof f->offset);
        memcpy(f->gain_corr, s->ch[ch].gain_corr, sizeof f->gain_corr);
    }
    return true;
}
