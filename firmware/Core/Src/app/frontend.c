/**
 * @file    frontend.c
 * @brief   H3-DAQ analog front end. See frontend.h.
 */
#include "app/frontend.h"

#include <stddef.h>
#include <string.h>

#define MAX_RANGE_STEPS ((int)FE_MAX_RANGES + 1) /* enough to cross the whole list */

/* ------------------------------------------------------------ helpers */

uint8_t fe_channel_switches(const fe_t *fe, uint8_t ch)
{
    if (fe == NULL || ch >= FE_NUM_CH) {
        return 0u;
    }
    const fe_amp_t *a = &fe->board.amp[ch];
    uint8_t m = 0u;
    for (uint8_t k = 0; k < a->nsw; k++) {
        m |= FE_SW(a->sw[k]);
    }
    return m;
}

static bool mask_ok(const fe_t *fe, uint8_t ch, uint8_t sw)
{
    return ch < FE_NUM_CH && (sw & (uint8_t)~fe_channel_switches(fe, ch)) == 0u;
}

uint8_t fe_combo(const fe_t *fe, uint8_t ch, uint8_t sw)
{
    const fe_amp_t *a = &fe->board.amp[ch];
    uint8_t c = 0u;
    for (uint8_t k = 0; k < a->nsw; k++) {
        if (sw & FE_SW(a->sw[k])) {
            c |= (uint8_t)(1u << k);
        }
    }
    return c;
}

float fe_gain(const fe_t *fe, uint8_t ch, uint8_t sw)
{
    if (fe == NULL || !mask_ok(fe, ch, sw)) {
        return 0.0f;
    }
    const fe_amp_t *a = &fe->board.amp[ch];
    float g = 1.0f / a->rg;                       /* conductance to ground */
    for (uint8_t k = 0; k < a->nsw; k++) {
        if (sw & FE_SW(a->sw[k])) {
            g += 1.0f / a->r_sw[k];
        }
    }
    return 1.0f + a->rf * g;
}

static int8_t find_in_list(const fe_chan_t *c, uint8_t sw)
{
    for (uint8_t k = 0; k < c->n; k++) {
        if (c->list[k] == sw) {
            return (int8_t)k;
        }
    }
    return -1;
}

/* Change the closed switches of channel ch to `want`. Opens first, then
 * closes: opening a gain switch only ever lowers the gain, so the amp never
 * passes through a more sensitive setting than the target. */
static void apply_switches(fe_t *fe, uint8_t ch, uint8_t want)
{
    fe_chan_t *c = &fe->ch[ch];
    for (uint8_t sw = 1u; sw <= FE_NUM_SW; sw++) {
        const uint8_t bit = FE_SW(sw);
        if ((c->sw & bit) && !(want & bit)) {
            fe->io->set_switch(fe->io->ctx, sw, false);
            c->sw &= (uint8_t)~bit;
        }
    }
    for (uint8_t sw = 1u; sw <= FE_NUM_SW; sw++) {
        const uint8_t bit = FE_SW(sw);
        if ((want & bit) && !(c->sw & bit)) {
            fe->io->set_switch(fe->io->ctx, sw, true);
            c->sw |= bit;
        }
    }
}

static bool amp_ok(const fe_amp_t *a, uint8_t *used)
{
    if (a->nsw > FE_MAX_SW_PER_CH || !(a->rf > 0.0f) || !(a->rg > 0.0f)) {
        return false;
    }
    for (uint8_t k = 0; k < a->nsw; k++) {
        if (a->sw[k] < 1u || a->sw[k] > FE_NUM_SW || (*used & FE_SW(a->sw[k])) ||
            !(a->r_sw[k] > 0.0f)) {
            return false;                          /* bad number, shared switch, bad R */
        }
        *used |= FE_SW(a->sw[k]);
    }
    return true;
}

/* ------------------------------------------------------------ init / switches */

int fe_init(fe_t *fe, const fe_io_t *io, const fe_board_t *board)
{
    if (fe == NULL || io == NULL || board == NULL ||
        io->read_adc == NULL || io->set_switch == NULL || io->delay_ms == NULL ||
        !(board->k_div > 0.0f) || !(board->r_shunt > 0.0f) ||
        board->down_threshold >= board->up_threshold) {
        return FE_ERR_ARG;
    }
    uint8_t used = 0u;
    for (uint8_t ch = 0; ch < FE_NUM_CH; ch++) {
        if (!amp_ok(&board->amp[ch], &used)) {
            return FE_ERR_ARG;
        }
    }
    memset(fe, 0, sizeof(*fe));
    fe->io    = io;
    fe->board = *board;

    /* Open every switch first: lowest gain on both amps. */
    for (uint8_t sw = 1u; sw <= FE_NUM_SW; sw++) {
        io->set_switch(io->ctx, sw, false);
    }
    for (uint8_t ch = 0; ch < FE_NUM_CH; ch++) {
        fe_chan_t *c = &fe->ch[ch];
        for (uint8_t k = 0; k < FE_NUM_COMBOS; k++) {
            c->gain_corr[k] = 1.0f;
        }
        c->sw = 0u;
        int rc = fe_set_range_list(fe, ch, board->ranges[ch], board->nranges[ch]);
        if (rc != FE_OK) {
            return rc;
        }
        apply_switches(fe, ch, c->list[0]);
        c->idx = 0;
    }
    io->delay_ms(io->ctx, board->settle_ms);
    return FE_OK;
}

int fe_set_switches(fe_t *fe, uint8_t ch, uint8_t sw)
{
    if (fe == NULL || !mask_ok(fe, ch, sw)) {
        return FE_ERR_ARG;
    }
    fe_chan_t *c = &fe->ch[ch];
    c->idx = find_in_list(c, sw);
    if (sw != c->sw) {
        apply_switches(fe, ch, sw);
        fe->io->delay_ms(fe->io->ctx, fe->board.settle_ms);
    }
    return FE_OK;
}

int fe_set_range(fe_t *fe, uint8_t ch, uint8_t idx)
{
    if (fe == NULL || ch >= FE_NUM_CH || idx >= fe->ch[ch].n) {
        return FE_ERR_ARG;
    }
    return fe_set_switches(fe, ch, fe->ch[ch].list[idx]);
}

int fe_set_range_list(fe_t *fe, uint8_t ch, const uint8_t *masks, uint8_t n)
{
    if (fe == NULL || masks == NULL || ch >= FE_NUM_CH || n == 0u || n > FE_MAX_RANGES) {
        return FE_ERR_ARG;
    }
    uint8_t list[FE_MAX_RANGES];
    float gain[FE_MAX_RANGES];
    for (uint8_t k = 0; k < n; k++) {
        if (!mask_ok(fe, ch, masks[k])) {
            return FE_ERR_ARG;
        }
        /* Insertion sort by gain; equal gains (within 0.1 %) are rejected. */
        const float g = fe_gain(fe, ch, masks[k]);
        uint8_t j = k;
        while (j > 0u && gain[j - 1u] > g) {
            list[j] = list[j - 1u];
            gain[j] = gain[j - 1u];
            j--;
        }
        list[j] = masks[k];
        gain[j] = g;
    }
    for (uint8_t k = 1; k < n; k++) {
        if (gain[k] < gain[k - 1u] * 1.001f) {
            return FE_ERR_ARG;
        }
    }
    fe_chan_t *c = &fe->ch[ch];
    c->n = n;
    memcpy(c->list, list, n);
    memcpy(c->gain, gain, n * sizeof gain[0]);
    c->idx = find_in_list(c, c->sw);
    return FE_OK;
}

/* ------------------------------------------------------------ measuring */

static float offset_of(const fe_t *fe, uint8_t ch, uint8_t sw)
{
    const fe_chan_t *c = &fe->ch[ch];
    const uint8_t k = fe_combo(fe, ch, sw);
    return (c->zeroed & (1u << k)) ? c->offset[k] : 0.0f;
}

int fe_read(fe_t *fe, uint8_t ch, bool autorange, fe_reading_t *out)
{
    if (fe == NULL || out == NULL || ch >= FE_NUM_CH) {
        return FE_ERR_ARG;
    }
    fe_chan_t *c = &fe->ch[ch];
    const fe_board_t *b = &fe->board;
    int rc;

    if (autorange && c->idx < 0) {
        /* Switches were set by hand: continue from the most sensitive list
         * entry that is not more sensitive than what is closed now. */
        const float g_now = fe_gain(fe, ch, c->sw);
        uint8_t k = 0u;
        for (uint8_t j = 0; j < c->n; j++) {
            if (c->gain[j] <= g_now) k = j;
        }
        if ((rc = fe_set_range(fe, ch, k)) != FE_OK) {
            return rc;
        }
    }

    float adc_v = 0.0f;
    uint8_t status = 0u;
    for (int step = 0; step <= MAX_RANGE_STEPS; step++) {
        rc = fe->io->read_adc(fe->io->ctx, ch, &adc_v, &status);
        if (rc != 0) {
            return rc;
        }
        if (!autorange || step == MAX_RANGE_STEPS) {
            break;
        }
        const int k = c->idx;
        if (adc_v > b->up_threshold && k > 0) {
            rc = fe_set_range(fe, ch, (uint8_t)(k - 1));          /* too big */
        } else if (k < (int)c->n - 1 &&
                   (adc_v - offset_of(fe, ch, c->list[k])) * (c->gain[k + 1] / c->gain[k]) +
                       offset_of(fe, ch, c->list[k + 1]) < b->down_threshold) {
            rc = fe_set_range(fe, ch, (uint8_t)(k + 1));          /* fits higher gain */
        } else {
            break;                                                /* right range */
        }
        if (rc != FE_OK) {
            return rc;
        }
    }

    const float gain  = fe_gain(fe, ch, c->sw);
    const float scale = ((ch == FE_CH_VSENSE) ? b->k_div : b->r_shunt) * gain;
    const uint8_t k   = fe_combo(fe, ch, c->sw);
    out->adc_v      = adc_v;
    out->gain       = gain;
    out->sw         = c->sw;
    out->idx        = c->idx;
    out->adc_status = status;
    out->cal_ok     = (c->zeroed & (1u << k)) != 0u;
    out->value      = (adc_v - offset_of(fe, ch, c->sw)) / scale * c->gain_corr[k];
    out->overrange  = adc_v > b->up_threshold && (!autorange || c->idx <= 0);
    return FE_OK;
}

/* ------------------------------------------------------------ zero cal */

static int zero_here(fe_t *fe, uint8_t ch)
{
    const uint8_t n = (fe->board.zero_samples > 0u) ? fe->board.zero_samples : 1u;
    float sum = 0.0f;
    for (uint8_t i = 0; i < n; i++) {
        float v;
        uint8_t st;
        int rc = fe->io->read_adc(fe->io->ctx, ch, &v, &st);
        if (rc != 0) {
            return rc;
        }
        sum += v;
    }
    fe_chan_t *c = &fe->ch[ch];
    const uint8_t k = fe_combo(fe, ch, c->sw);
    c->offset[k] = sum / (float)n;
    c->zeroed |= (uint16_t)(1u << k);
    return FE_OK;
}

int fe_zero(fe_t *fe, uint8_t ch)
{
    if (fe == NULL || ch >= FE_NUM_CH) {
        return FE_ERR_ARG;
    }
    const uint8_t keep = fe->ch[ch].sw;
    int rc = FE_OK;
    for (uint8_t k = 0; k < fe->ch[ch].n && rc == FE_OK; k++) {
        rc = fe_set_range(fe, ch, k);
        if (rc == FE_OK) {
            rc = zero_here(fe, ch);
        }
    }
    if (rc == FE_OK && find_in_list(&fe->ch[ch], keep) < 0) {
        rc = fe_set_switches(fe, ch, keep);   /* manual combination: zero it too */
        if (rc == FE_OK) {
            rc = zero_here(fe, ch);
        }
    }
    const int rc2 = fe_set_switches(fe, ch, keep);
    return (rc != FE_OK) ? rc : rc2;
}
