/**
 * @file    frontend.c
 * @brief   H3-DAQ analog front end. See frontend.h.
 */
#include "app/frontend.h"

#include <stddef.h>
#include <string.h>

#define MAX_RANGE_STEPS 4 /* enough to cross every range once */

/* ------------------------------------------------------------ pins */

static void apply_vrange(fe_t *fe, fe_vrange_t r)
{
    /* GS3 high = 40 kV range (x1.174), low = 500 V range (x94.1). */
    fe->io->set_pin(fe->io->ctx, FE_PIN_GS3, r == FE_V_40KV);
}

static void apply_irange(fe_t *fe, fe_irange_t r)
{
    /* 1.1 mA: GS2 = 1 | 130 uA: GS1 = 1 | 12 uA: both 0.
     * Drive the pin that goes low first, so GS1 and GS2 are never high together. */
    const bool gs1 = (r == FE_I_130UA);
    const bool gs2 = (r == FE_I_1MA);
    if (!gs1) fe->io->set_pin(fe->io->ctx, FE_PIN_GS1, false);
    if (!gs2) fe->io->set_pin(fe->io->ctx, FE_PIN_GS2, false);
    if (gs1)  fe->io->set_pin(fe->io->ctx, FE_PIN_GS1, true);
    if (gs2)  fe->io->set_pin(fe->io->ctx, FE_PIN_GS2, true);
}

/* ------------------------------------------------------------ init / ranges */

int fe_init(fe_t *fe, const fe_io_t *io, const fe_board_t *board)
{
    if (fe == NULL || io == NULL || board == NULL ||
        io->read_adc == NULL || io->set_pin == NULL || io->delay_ms == NULL ||
        board->k_div <= 0.0f || board->r_shunt <= 0.0f ||
        board->down_threshold >= board->up_threshold) {
        return FE_ERR_ARG;
    }
    memset(fe, 0, sizeof(*fe));
    fe->io    = io;
    fe->board = *board;
    for (int i = 0; i < FE_V_NUM; i++) fe->cal.v_gain_corr[i] = 1.0f;
    for (int i = 0; i < FE_I_NUM; i++) fe->cal.i_gain_corr[i] = 1.0f;

    /* Least sensitive ranges: nothing saturates at power-up. */
    fe->vrange = FE_V_40KV;
    fe->irange = FE_I_1MA;
    apply_vrange(fe, fe->vrange);
    apply_irange(fe, fe->irange);
    io->delay_ms(io->ctx, board->settle_ms);
    return FE_OK;
}

int fe_set_vrange(fe_t *fe, fe_vrange_t r)
{
    if (fe == NULL || (int)r < 0 || r >= FE_V_NUM) {
        return FE_ERR_ARG;
    }
    if (r != fe->vrange) {
        fe->vrange = r;
        apply_vrange(fe, r);
        fe->io->delay_ms(fe->io->ctx, fe->board.settle_ms);
    }
    return FE_OK;
}

int fe_set_irange(fe_t *fe, fe_irange_t r)
{
    if (fe == NULL || (int)r < 0 || r >= FE_I_NUM) {
        return FE_ERR_ARG;
    }
    if (r != fe->irange) {
        fe->irange = r;
        apply_irange(fe, r);
        fe->io->delay_ms(fe->io->ctx, fe->board.settle_ms);
    }
    return FE_OK;
}

/* ------------------------------------------------------------ measuring */

/* Generic auto-ranging read for one channel.
 * gains[] runs least -> most sensitive; *range is updated in place. */
static int read_ranged(fe_t *fe, uint8_t channel, const float *gains, const float *offsets,
                       int nranges, int *range, bool autorange,
                       int (*set_range)(fe_t *, int), float *adc_v, uint8_t *status)
{
    int rc = FE_OK;
    for (int step = 0; step <= MAX_RANGE_STEPS; step++) {
        rc = fe->io->read_adc(fe->io->ctx, channel, adc_v, status);
        if (rc != 0) {
            return rc;
        }
        if (!autorange || step == MAX_RANGE_STEPS) {
            break;
        }
        const int r = *range;
        if (*adc_v > fe->board.up_threshold && r > 0) {
            rc = set_range(fe, r - 1);            /* too big: less sensitive */
        } else if (r < nranges - 1 &&
                   (*adc_v - offsets[r]) * (gains[r + 1] / gains[r]) + offsets[r + 1]
                       < fe->board.down_threshold) {
            rc = set_range(fe, r + 1);            /* fits on a more sensitive range */
        } else {
            break;                                /* this range is right */
        }
        if (rc != FE_OK) {
            return rc;
        }
        *range = (channel == FE_CH_VSENSE) ? (int)fe->vrange : (int)fe->irange;
    }
    return FE_OK;
}

static int set_v(fe_t *fe, int r) { return fe_set_vrange(fe, (fe_vrange_t)r); }
static int set_i(fe_t *fe, int r) { return fe_set_irange(fe, (fe_irange_t)r); }

int fe_read_voltage(fe_t *fe, bool autorange, fe_reading_t *out)
{
    if (fe == NULL || out == NULL) {
        return FE_ERR_ARG;
    }
    int range = (int)fe->vrange;
    float adc_v = 0.0f;
    uint8_t status = 0;
    int rc = read_ranged(fe, FE_CH_VSENSE, fe->board.v_gain, fe->cal.v_offset, FE_V_NUM,
                         &range, autorange, set_v, &adc_v, &status);
    if (rc != FE_OK) {
        return rc;
    }
    const float scale = fe->board.k_div * fe->board.v_gain[range];
    out->adc_v      = adc_v;
    out->range      = (uint8_t)range;
    out->adc_status = status;
    out->value      = (adc_v - fe->cal.v_offset[range]) / scale * fe->cal.v_gain_corr[range];
    out->overrange  = (range == 0 && adc_v > fe->board.up_threshold);
    return FE_OK;
}

int fe_read_current(fe_t *fe, bool autorange, fe_reading_t *out)
{
    if (fe == NULL || out == NULL) {
        return FE_ERR_ARG;
    }
    int range = (int)fe->irange;
    float adc_v = 0.0f;
    uint8_t status = 0;
    int rc = read_ranged(fe, FE_CH_ISENSE, fe->board.i_gain, fe->cal.i_offset, FE_I_NUM,
                         &range, autorange, set_i, &adc_v, &status);
    if (rc != FE_OK) {
        return rc;
    }
    const float scale = fe->board.r_shunt * fe->board.i_gain[range];
    out->adc_v      = adc_v;
    out->range      = (uint8_t)range;
    out->adc_status = status;
    out->value      = (adc_v - fe->cal.i_offset[range]) / scale * fe->cal.i_gain_corr[range];
    out->overrange  = (range == 0 && adc_v > fe->board.up_threshold);
    return FE_OK;
}

/* ------------------------------------------------------------ zero cal */

static int average_adc(fe_t *fe, uint8_t channel, float *avg)
{
    const uint8_t n = (fe->board.zero_samples > 0u) ? fe->board.zero_samples : 1u;
    float sum = 0.0f;
    for (uint8_t i = 0; i < n; i++) {
        float v;
        uint8_t st;
        int rc = fe->io->read_adc(fe->io->ctx, channel, &v, &st);
        if (rc != 0) {
            return rc;
        }
        sum += v;
    }
    *avg = sum / (float)n;
    return FE_OK;
}

int fe_zero_voltage(fe_t *fe)
{
    if (fe == NULL) {
        return FE_ERR_ARG;
    }
    const fe_vrange_t keep = fe->vrange;
    int rc = FE_OK;
    for (int r = 0; r < FE_V_NUM && rc == FE_OK; r++) {
        rc = fe_set_vrange(fe, (fe_vrange_t)r);
        if (rc == FE_OK) {
            rc = average_adc(fe, FE_CH_VSENSE, &fe->cal.v_offset[r]);
        }
    }
    int rc2 = fe_set_vrange(fe, keep);
    return (rc != FE_OK) ? rc : rc2;
}

int fe_zero_current(fe_t *fe)
{
    if (fe == NULL) {
        return FE_ERR_ARG;
    }
    const fe_irange_t keep = fe->irange;
    int rc = FE_OK;
    for (int r = 0; r < FE_I_NUM && rc == FE_OK; r++) {
        rc = fe_set_irange(fe, (fe_irange_t)r);
        if (rc == FE_OK) {
            rc = average_adc(fe, FE_CH_ISENSE, &fe->cal.i_offset[r]);
        }
    }
    int rc2 = fe_set_irange(fe, keep);
    return (rc != FE_OK) ? rc : rc2;
}
