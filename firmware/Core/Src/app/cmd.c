/**
 * @file    cmd.c
 * @brief   Host -> board command dispatcher. See cmd.h.
 */
#include "app/cmd.h"

#include <string.h>

/* ------------------------------------------------------------ byte helpers */

static uint16_t rd_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static float rd_f32(const uint8_t *p)
{
    uint32_t u = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
    float f;
    memcpy(&f, &u, sizeof f);
    return f;
}
static uint8_t *wr_u16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); return p + 2; }
static uint8_t *wr_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
    return p + 4;
}
static uint8_t *wr_f32(uint8_t *p, float f)
{
    uint32_t u;
    memcpy(&u, &f, sizeof u);
    return wr_u32(p, u);
}

static bool is_finite(float f) { return f == f && f - f == 0.0f; } /* not NaN, not inf */

/* Channel ID (0x01 / 0x02) -> ACQ_V / ACQ_I, or -1. */
static int chan_index(uint8_t ch)
{
    return (ch == PROTO_CH_VDUT) ? ACQ_V : (ch == PROTO_CH_IDUT) ? ACQ_I : -1;
}

/* ------------------------------------------------------------ response */

#define CMD_MAX_DATA 64u

static void respond(cmd_ctx_t *c, const proto_frame_t *f, uint8_t result,
                    const uint8_t *data, uint8_t n)
{
    uint8_t pl[4 + CMD_MAX_DATA];
    pl[0] = f->type;
    pl[1] = result;
    wr_u16(&pl[2], f->seq);
    if (n > CMD_MAX_DATA) {
        n = CMD_MAX_DATA;
    }
    if (n > 0u) {
        memcpy(&pl[4], data, n);
    }
    proto_send(c->out, PROTO_T_RESPONSE, pl, (uint8_t)(4u + n));
}

/* ------------------------------------------------------------ limits */

bool acq_limit_exceeded(const acq_settings_t *a, int ch, float value)
{
    if (ch < 0 || ch >= ACQ_NUM || !a->limit_on[ch]) {
        return false;
    }
    return value < a->limit_lo[ch] || value > a->limit_hi[ch];
}

/* ------------------------------------------------------------ dispatcher */

void cmd_dispatch(cmd_ctx_t *c, const proto_frame_t *f)
{
    if (f->type < PROTO_T_CMD_FIRST) {
        return; /* not a command */
    }
    const uint8_t *p = f->payload;
    const uint8_t n = f->len;
    uint8_t out[CMD_MAX_DATA];
    uint8_t *w = out;
    uint8_t result = CMD_OK;
    int ch;
    int rc;

    switch (f->type) {
    case CMD_PING:
        break;

    case CMD_GET_INFO:
        w = wr_u16(w, c->fw_version);
        *w++ = c->board_kind;
        w = wr_f32(w, c->fe->board.k_div);
        w = wr_f32(w, c->fe->board.r_shunt);
        *w++ = (c->hw->adc_in_use != NULL) ? c->hw->adc_in_use(c->hw->ctx) : CMD_ADC_NONE;
        break;

    case CMD_START_ACQ:
        c->acq->running = true;
        break;

    case CMD_STOP_ACQ:
        c->acq->running = false;
        break;

    case CMD_SET_RATE: {
        if (n < 3u || (ch = chan_index(p[0])) < 0) { result = CMD_BAD_ARG; break; }
        const uint16_t mhz = rd_u16(&p[1]);
        if (mhz > CMD_MAX_RATE_MHZ) { result = CMD_BAD_ARG; break; }
        c->acq->period_ms[ch] = (mhz == 0u) ? 0u : (uint32_t)(1000000u / mhz);
        w = wr_u32(w, c->acq->period_ms[ch]);
        break;
    }

    case CMD_SET_RANGE:
        if (n < 2u || (ch = chan_index(p[0])) < 0) { result = CMD_BAD_ARG; break; }
        if (p[1] == CMD_RANGE_AUTO) {
            c->acq->autorange[ch] = true;
        } else if (fe_set_range(c->fe, (uint8_t)ch, p[1]) == FE_OK) {
            c->acq->autorange[ch] = false;
        } else {
            result = CMD_BAD_ARG;
            break;
        }
        *w++ = p[1];
        *w++ = c->fe->ch[ch].sw;
        break;

    case CMD_SET_SWITCHES:
        if (n < 2u || (ch = chan_index(p[0])) < 0 ||
            fe_set_switches(c->fe, (uint8_t)ch, p[1]) != FE_OK) {
            result = CMD_BAD_ARG;
            break;
        }
        c->acq->autorange[ch] = false;
        *w++ = p[1];
        w = wr_f32(w, fe_gain(c->fe, (uint8_t)ch, p[1]));
        break;

    case CMD_SET_RANGES:
        if (n < 2u || (ch = chan_index(p[0])) < 0 || n < 2u + p[1] ||
            fe_set_range_list(c->fe, (uint8_t)ch, &p[2], p[1]) != FE_OK) {
            result = CMD_BAD_ARG;
            break;
        }
        *w++ = c->fe->ch[ch].n;
        memcpy(w, c->fe->ch[ch].list, c->fe->ch[ch].n);
        w += c->fe->ch[ch].n;
        break;

    case CMD_GET_RANGES: {
        if (n < 1u || (ch = chan_index(p[0])) < 0) { result = CMD_BAD_ARG; break; }
        const fe_chan_t *fc = &c->fe->ch[ch];
        *w++ = c->acq->autorange[ch] ? 1u : 0u;
        *w++ = fc->sw;
        *w++ = (uint8_t)fc->idx;
        *w++ = fc->n;
        for (uint8_t k = 0; k < fc->n; k++) {
            *w++ = fc->list[k];
            w = wr_f32(w, fc->gain[k]);
        }
        break;
    }

    case CMD_CAL_OFFSET: {
        if (n < 1u || (ch = chan_index(p[0])) < 0) { result = CMD_BAD_ARG; break; }
        if (fe_zero(c->fe, (uint8_t)ch) != FE_OK) { result = CMD_HW_FAULT; break; }
        const fe_chan_t *fc = &c->fe->ch[ch];
        *w++ = fc->n;
        for (uint8_t k = 0; k < fc->n; k++) {
            w = wr_f32(w, fc->offset[fe_combo(c->fe, (uint8_t)ch, fc->list[k])]);
        }
        break;
    }

    case CMD_CAL_GAIN: {
        /* A known voltage/current is applied; scale the current range so the
         * reading matches it. Uses the range that is active now. */
        if (n < 5u || (ch = chan_index(p[0])) < 0) { result = CMD_BAD_ARG; break; }
        const float ref = rd_f32(&p[1]);
        if (!is_finite(ref) || ref == 0.0f) { result = CMD_BAD_ARG; break; }
        fe_reading_t rd;
        rc = fe_read(c->fe, (uint8_t)ch, false, &rd);
        if (rc != FE_OK) { result = CMD_HW_FAULT; break; }
        float *corr = &c->fe->ch[ch].gain_corr[fe_combo(c->fe, (uint8_t)ch, rd.sw)];
        const float uncorrected = rd.value / *corr;
        /* Reject readings too small to calibrate against, or a >20 % correction. */
        const float factor = (uncorrected != 0.0f) ? ref / uncorrected : 0.0f;
        if (!is_finite(factor) || factor < 0.8f || factor > 1.2f || rd.overrange) {
            result = CMD_BAD_ARG;
            break;
        }
        *corr = factor;
        *w++ = rd.sw;
        w = wr_f32(w, factor);
        break;
    }

    case CMD_SET_LIMIT: {
        if (n < 9u || (ch = chan_index(p[0])) < 0) { result = CMD_BAD_ARG; break; }
        const float lo = rd_f32(&p[1]);
        const float hi = rd_f32(&p[5]);
        if (!is_finite(lo) || !is_finite(hi) || lo > hi) { result = CMD_BAD_ARG; break; }
        c->acq->limit_on[ch] = (lo != hi);
        c->acq->limit_lo[ch] = lo;
        c->acq->limit_hi[ch] = hi;
        break;
    }

    case CMD_ADC_READ_REG: {
        uint8_t v = 0;
        if (n < 1u) { result = CMD_BAD_ARG; break; }
        if (c->hw->adc_read_reg(c->hw->ctx, p[0], &v) != 0) { result = CMD_HW_FAULT; break; }
        *w++ = v;
        break;
    }

    case CMD_ADC_WRITE_REG:
        if (n < 2u) { result = CMD_BAD_ARG; break; }
        if (c->hw->adc_write_reg(c->hw->ctx, p[0], p[1]) != 0) { result = CMD_HW_FAULT; }
        break;

    case CMD_REBOOT:
        respond(c, f, CMD_OK, NULL, 0);
        c->hw->reboot(c->hw->ctx);
        return;

    case CMD_SET_ADC:
        if (n < 1u || p[0] > CMD_ADC_INT || c->hw->set_adc_mode == NULL ||
            c->hw->set_adc_mode(c->hw->ctx, p[0]) != 0) {
            result = CMD_BAD_ARG;
            break;
        }
        *w++ = p[0];
        break;

    case CMD_SELF_TEST:
        result = CMD_NOT_SUPPORTED;
        break;

    case CMD_SAVE_CAL:
        if (c->hw->save_settings == NULL) { result = CMD_NOT_SUPPORTED; break; }
        if (n > 1u || (n == 1u && p[0] != 0u)) { result = CMD_BAD_ARG; break; }
        if (c->hw->save_settings(c->hw->ctx, n == 1u) != 0) { result = CMD_HW_FAULT; break; }
        *w++ = (n == 1u) ? 1u : 0u;     /* 0 = saved, 1 = erased */
        break;

    default:
        result = CMD_UNKNOWN;
        break;
    }

    respond(c, f, result, out, (result == CMD_OK) ? (uint8_t)(w - out) : 0u);
}
