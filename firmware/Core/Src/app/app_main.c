/**
 * @file    app_main.c
 * @brief   H3-DAQ application: measure DUT voltage and leakage current,
 *          stream them to the host, and obey host commands (see cmd.h).
 *
 * Link: USB serial (LPUART1) and RS-485 (USART1), 115200 8N1, binary frames
 * (proto.h). Use host/h3daq_logger.py on the PC.
 *
 * Default after boot: running, V and I every 500 ms, auto-ranging, no limits.
 * The host can change all of that with commands.
 *
 * Chamber sensors, once a second while running (temperature + humidity each):
 *   SHT85   on I2C3, 0x44      SHT41 on I2C1, 0x44 (own bus: same fixed address)
 *   HDC3022 on I2C3, 0x46      A missing sensor is retried every 10 s.
 *
 * Settings + calibration: "save" (SAVE_CAL) stores them in the last flash page
 * (settings.h); they are loaded at boot. With saved calibration for the ADC in
 * use, the board does NOT re-zero at start-up, so a reset during an HV test
 * keeps the right offsets. Without it, the front end is zero-calibrated at
 * start-up: HV MUST BE OFF then.
 *
 * Watchdog (IWDG, ~4 s): if the firmware hangs, the board resets and the
 * first status frame reports WATCHDOG_RESET. Paused while halted in the debugger.
 *
 * ADC: the ADS124S08 is the primary ADC. In AUTO mode (default) the board
 * falls back to the STM32's own ADC1 (Vsense PA0, Isense PA1) after the
 * ADS124S08 fails to start EXT_TRIES times in a row. Samples taken with the
 * internal ADC carry PROTO_SF_INTERNAL_ADC. The host can force a mode with
 * SET_ADC ("adc auto|ext|int" in the logger).
 *
 * LED LD2: slow blink (1 Hz) = running
 *          fast blink (5 Hz) = ADC not found / error (retries every 2 s)
 */
#include "app/app_main.h"

#include <stdarg.h>
#include <stdio.h>

#include "main.h"
#include "i2c.h"
#include "app/adc_internal.h"
#include "app/flash_store.h"
#include "app/settings.h"
#include "app/ads124s08.h"
#include "app/ads124s08_port_stm32.h"
#include "app/cmd.h"
#include "app/frontend.h"
#include "app/link_stm32.h"
#include "app/proto.h"
#include "app/rh_sensor.h"

/* Which front end is connected: FE_BOARD_PROTO_25V (115k / 10k divider)
 * or FE_BOARD_REAL (200 Meg / 10k divider). Keep BOARD_KIND in step. */
#define H3DAQ_BOARD       FE_BOARD_PROTO_25V
#define H3DAQ_BOARD_KIND  0u        /* 0 = 25 V prototype, 1 = real HV board */

#define FW_VERSION        0x0008u   /* major << 8 | minor -> "0.8" */
#define STATUS_PERIOD_MS  1000u
#define RETRY_PERIOD_MS   2000u
#define RH_PERIOD_MS      1000u     /* HDC302x: no faster than 1/s (self-heating) */
#define RH_RETRY_MS       10000u
#define I2C_TIMEOUT_MS    10u
#define H3DAQ_WATCHDOG    1         /* 0 = no watchdog (e.g. long debug sessions) */
#define EXT_TRIES         3u        /* ADS124S08 start attempts before AUTO falls back */

/* 1 = no ADS124S08 fitted: fake the ADC so everything above it can be tested.
 * Set back to 0 when the real ADC is wired. */
#define H3DAQ_SIM_ADC     0

/* ADC inputs from the v3 front end (single-ended against AINCOM). */
#define AIN_VSENSE ADS_AIN(0)
#define AIN_ISENSE ADS_AIN(8)

static ads124s08_t s_adc;
static const ads124s08_io_t *s_adc_io;
static fe_t           s_fe;
static proto_t        s_proto;
static acq_settings_t s_acq = ACQ_SETTINGS_DEFAULT;
static cmd_ctx_t      s_cmd;
static proto_parser_t s_rx[LINK_NUM_PORTS];
static bool     s_ok;
static uint32_t s_faults;           /* PROTO_F_* seen since the last status frame */
static uint32_t s_last_ms[ACQ_NUM];
static uint32_t s_last_status_ms;
static uint32_t s_last_retry_ms;
static uint32_t s_last_blink_ms;
static uint32_t s_last_rh_ms;
static uint32_t s_last_rh_retry_ms;
static uint8_t  s_adc_req    = CMD_ADC_AUTO;   /* mode asked for (CMD_ADC_*) */
static uint8_t  s_adc_in_use = CMD_ADC_NONE;   /* ADC actually running */
static uint8_t  s_ext_fails;                   /* ADS124S08 start failures in a row */
static uint8_t  s_cal_adc    = CMD_ADC_NONE;   /* ADC the offsets in RAM belong to */
static bool     s_force_zero;                  /* next start re-zeroes (SET_ADC) */
static settings_t s_saved;                     /* settings image from flash */
static bool     s_saved_ok;

/* ------------------------------------------------------------ watchdog */

static void wdg_kick(void)
{
#if H3DAQ_WATCHDOG
    IWDG->KR = 0xAAAAu;
#endif
}

/* IWDG from the 32 kHz LSI: /256 -> 125 Hz, reload 500 -> ~4 s. */
static void wdg_start(void)
{
#if H3DAQ_WATCHDOG
    DBGMCU->APB1FZR1 |= DBGMCU_APB1FZR1_DBG_IWDG_STOP;   /* stop it at breakpoints */
    IWDG->KR  = 0xCCCCu;                /* start (also turns on the LSI) */
    IWDG->KR  = 0x5555u;                /* unlock PR/RLR */
    IWDG->PR  = 6u;                     /* /256 */
    IWDG->RLR = 500u;
    const uint32_t t0 = HAL_GetTick();
    while (IWDG->SR != 0u && (HAL_GetTick() - t0) < 100u) {
    }
    IWDG->KR = 0xAAAAu;
#endif
}

/* ------------------------------------------------------------ logging */

/* printf-style message to the host, sent as a LOG frame. */
static void app_log(const char *fmt, ...)
{
    char text[PROTO_MAX_PAYLOAD + 1];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(text, sizeof text, fmt, ap);
    va_end(ap);
    proto_send_log(&s_proto, text);
}

/* printf() is not used: raw text would corrupt the binary stream.
 * Kept so a stray printf() does nothing instead of crashing. Use app_log(). */
int __io_putchar(int ch)
{
    return ch;
}

/* After a CRC mismatch, log the raw frame so the CRC rule can be checked. */
static void log_crc_frame(int rc)
{
    if (rc != ADS_ERR_CRC || s_adc.last_frame_len == 0u) {
        return;
    }
    const uint8_t *f = s_adc.last_frame;
    char buf[48];
    int len = snprintf(buf, sizeof buf, "ADC frame:");
    for (uint8_t i = 0; i < s_adc.last_frame_len && len > 0 && len < (int)sizeof buf; i++) {
        len += snprintf(&buf[len], sizeof buf - (size_t)len, " %02X", f[i]);
    }
    app_log("%s", buf);
}

static uint32_t fault_for(int rc)
{
    switch (rc) {
    case ADS_ERR_TIMEOUT:   return PROTO_F_ADC_TIMEOUT;
    case ADS_ERR_CRC:       return PROTO_F_ADC_CRC;
    case ADS_ERR_VERIFY:
    case ADS_ERR_NOT_READY:
    case ADS_ERR_ID:        return PROTO_F_ADC_CONFIG_LOST;
    default:                return PROTO_F_ADC_TIMEOUT;
    }
}

/* ------------------------------------------------ front-end hardware glue */

#if H3DAQ_SIM_ADC
/* Pretend test: HV off for the first 10 s (so the boot zero-cal sees 0 V),
 * then the DUT voltage ramps 0 -> 25 V over 60 s and repeats. DUT = 2.49 Mohm,
 * so the current ramps 0 -> 10 uA. Each amp adds a 20 uV offset that the zero
 * calibration should remove. Uses the real gain switches, so
 * auto-ranging, limits and unit conversion all run for real. */
static float sim_adc_volts(uint8_t channel)
{
    const uint32_t ms = HAL_GetTick();
    float v_dut = 0.0f;
    if (ms > 10000u) {
        v_dut = 25.0f * (float)((ms - 10000u) % 60000u) / 60000.0f;
    }
    const float gain = fe_gain(&s_fe, channel, s_fe.ch[channel].sw); /* switches as set now */
    float out;
    if (channel == FE_CH_VSENSE) {
        out = v_dut * s_fe.board.k_div * gain;
    } else {
        out = (v_dut / 2.49e6f) * s_fe.board.r_shunt * gain;
    }
    out += 20e-6f;
    return (out > 2.5f) ? 2.5f : out;   /* ADC full scale */
}
#endif

static int fe_hw_read_adc(void *ctx, uint8_t channel, float *volts, uint8_t *status)
{
    (void)ctx;
    wdg_kick();                         /* zero cal can take seconds */
#if H3DAQ_SIM_ADC
    *volts = sim_adc_volts(channel);
    *status = 0u;
    HAL_Delay(50);                      /* one 20 SPS conversion */
    return ADS_OK;
#endif
    if (s_adc_in_use == CMD_ADC_INT) {
        *status = 0u;
        return adci_read(channel, volts);
    }
    const uint8_t ain = (channel == FE_CH_VSENSE) ? AIN_VSENSE : AIN_ISENSE;
    int rc = ads_select(&s_adc, ain, ADS_AINCOM, 1u); /* gain 1 = PGA bypassed */
    int32_t code = 0;
    if (rc == ADS_OK) {
        rc = ads_convert(&s_adc, &code, status);
    }
    if (rc == ADS_OK) {
        *volts = ads_code_to_volts(&s_adc, code);
    }
    return rc;
}

/* Gain switches SW1..SW7: CubeMX pin labels match the schematic's V_switch_1..7. */
static void fe_hw_set_switch(void *ctx, uint8_t sw, bool on)
{
    (void)ctx;
    static GPIO_TypeDef *const port[FE_NUM_SW] = {
        SW1_GPIO_Port, SW2_GPIO_Port, SW3_GPIO_Port, SW4_GPIO_Port,
        SW5_GPIO_Port, SW6_GPIO_Port, SW7_GPIO_Port,
    };
    static const uint16_t pin[FE_NUM_SW] = {
        SW1_Pin, SW2_Pin, SW3_Pin, SW4_Pin, SW5_Pin, SW6_Pin, SW7_Pin,
    };
    if (sw >= 1u && sw <= FE_NUM_SW) {
        HAL_GPIO_WritePin(port[sw - 1u], pin[sw - 1u], on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
}

static void fe_hw_delay_ms(void *ctx, uint32_t ms)
{
    (void)ctx;
    wdg_kick();
    HAL_Delay(ms);
}

static const fe_io_t s_fe_io = {
    .read_adc = fe_hw_read_adc,
    .set_switch = fe_hw_set_switch,
    .delay_ms = fe_hw_delay_ms,
    .ctx      = NULL,
};

/* ------------------------------------------------ command hardware glue */

static int hw_adc_read_reg(void *ctx, uint8_t addr, uint8_t *val)
{
    (void)ctx;
    if (s_adc.io == NULL) {
        return -1;                      /* ADC never started */
    }
    return ads_read_reg(&s_adc, addr, val);
}

static int hw_adc_write_reg(void *ctx, uint8_t addr, uint8_t val)
{
    (void)ctx;
    if (s_adc.io == NULL) {
        return -1;
    }
    return ads_write_reg(&s_adc, addr, val);
}

static void hw_reboot(void *ctx)
{
    (void)ctx;
    HAL_Delay(20);              /* let the response finish sending */
    NVIC_SystemReset();
}

/* SET_ADC: restart the ADC in the new mode (and re-zero) on the next loop. */
static int hw_set_adc_mode(void *ctx, uint8_t mode)
{
    (void)ctx;
    s_adc_req    = mode;
    s_adc_in_use = CMD_ADC_NONE;
    s_force_zero = true;
    s_ext_fails  = 0u;
    s_ok         = false;
    s_last_retry_ms = HAL_GetTick() - RETRY_PERIOD_MS;   /* retry right away */
    return 0;
}

static uint8_t hw_adc_in_use(void *ctx)
{
    (void)ctx;
    return s_adc_in_use;
}

/* SAVE_CAL: store settings + calibration (or erase them). */
static int hw_save_settings(void *ctx, bool erase)
{
    (void)ctx;
    int rc;
    if (erase) {
        rc = flash_store_erase();
        if (rc == FLASH_STORE_OK) {
            s_saved_ok = false;
            app_log("Saved settings erased - defaults at next boot");
        }
    } else {
        /* Calibration is only saved if it belongs to the ADC running now. */
        const uint8_t cal = (s_ok && s_cal_adc == s_adc_in_use) ? s_adc_in_use : CMD_ADC_NONE;
        settings_capture(&s_saved, &s_fe, &s_acq, s_adc_req, cal);
        rc = flash_store_write(&s_saved, sizeof s_saved);
        s_saved_ok = (rc == FLASH_STORE_OK);
        if (s_saved_ok) {
            app_log("Settings saved%s", (cal != CMD_ADC_NONE) ?
                    (cal == CMD_ADC_INT ? " (cal: internal ADC)" : " (cal: ADS124S08)") :
                    " (no calibration - ADC not running)");
        }
    }
    if (rc != FLASH_STORE_OK) {
        app_log("flash write failed (%d)", rc);
    }
    return rc;
}

static const cmd_hw_t s_cmd_hw = {
    .adc_read_reg  = hw_adc_read_reg,
    .adc_write_reg = hw_adc_write_reg,
    .reboot        = hw_reboot,
    .set_adc_mode  = hw_set_adc_mode,
    .adc_in_use    = hw_adc_in_use,
    .save_settings = hw_save_settings,
    .ctx           = NULL,
};

/* Feed received bytes to the parsers and run any complete commands. */
static void poll_commands(void)
{
    link_service();
    for (uint8_t port = 0; port < LINK_NUM_PORTS; port++) {
        uint8_t b;
        proto_frame_t f;
        while (link_read(port, &b)) {
            if (proto_parser_feed(&s_rx[port], b, &f)) {
                cmd_dispatch(&s_cmd, &f);
            }
        }
    }
}

/* ------------------------------------------------ chamber RH / T sensors */

static int i2c_hw_write(void *ctx, uint8_t addr, const uint8_t *buf, size_t n)
{
    I2C_HandleTypeDef *h = (I2C_HandleTypeDef *)ctx;
    return (HAL_I2C_Master_Transmit(h, (uint16_t)(addr << 1), (uint8_t *)buf, (uint16_t)n,
                                    I2C_TIMEOUT_MS) == HAL_OK) ? 0 : -1;
}

static int i2c_hw_read(void *ctx, uint8_t addr, uint8_t *buf, size_t n)
{
    I2C_HandleTypeDef *h = (I2C_HandleTypeDef *)ctx;
    return (HAL_I2C_Master_Receive(h, (uint16_t)(addr << 1), buf, (uint16_t)n,
                                   I2C_TIMEOUT_MS) == HAL_OK) ? 0 : -1;
}

static void i2c_hw_delay(void *ctx, uint32_t ms)
{
    (void)ctx;
    HAL_Delay(ms);
}

static const rh_i2c_t s_i2c3 = { i2c_hw_write, i2c_hw_read, i2c_hw_delay, &hi2c3 };
static const rh_i2c_t s_i2c1 = { i2c_hw_write, i2c_hw_read, i2c_hw_delay, &hi2c1 };

typedef struct {
    const char     *name;
    uint8_t         channel;   /* PROTO_CH_* */
    rh_kind_t       kind;
    uint8_t         addr;
    const rh_i2c_t *bus;
    rh_sensor_t     dev;
    bool            warned;    /* "not found" already logged */
} rh_slot_t;

static rh_slot_t s_rh[] = {
    { "SHT85",   PROTO_CH_SHT85,   RH_SHT3X, RH_ADDR_SHT85,   &s_i2c3, {0}, false },
    { "SHT41",   PROTO_CH_SHT41,   RH_SHT4X, RH_ADDR_SHT41,   &s_i2c1, {0}, false },
    { "HDC3022", PROTO_CH_HDC3022, RH_SHT3X, RH_ADDR_HDC3022, &s_i2c3, {0}, false },
};
#define RH_COUNT (sizeof s_rh / sizeof s_rh[0])

static uint32_t rh_fault(int rc)
{
    return (rc == RH_ERR_CRC) ? PROTO_F_SENSOR_CRC : PROTO_F_I2C_NAK;
}

/* (Re)try any sensor that has not answered yet. */
static void rh_init_missing(void)
{
    for (size_t k = 0; k < RH_COUNT; k++) {
        rh_slot_t *r = &s_rh[k];
        if (r->dev.present) {
            continue;
        }
        int rc = rh_init(&r->dev, r->bus, r->kind, r->addr);
        if (rc == RH_OK) {
            app_log("%s found at 0x%02X", r->name, r->addr);
            r->warned = false;
        } else {
            if (!r->warned) {             /* say it once, not every retry */
                app_log("%s not found at 0x%02X (%s)", r->name, r->addr,
                        rc == RH_ERR_CRC ? "CRC error" : "no answer");
                r->warned = true;
            }
            s_faults |= rh_fault(rc);
        }
    }
}

static void send_rh_sample(const rh_slot_t *r, const rh_reading_t *m, uint32_t ts)
{
    proto_sample_t t = { .timestamp_us = ts, .channel = r->channel, .flags = 0,
                         .raw = m->raw_t, .value = m->temp_c };
    proto_sample_t h = { .timestamp_us = ts, .channel = r->channel, .flags = PROTO_SF_RH,
                         .raw = m->raw_rh, .value = m->rh_pct };
    proto_send_sample(&s_proto, &t);
    proto_send_sample(&s_proto, &h);
}

/* Start every present sensor, wait once, then read them all. */
static void rh_cycle(void)
{
    bool started[RH_COUNT] = { false };
    bool any = false;
    for (size_t k = 0; k < RH_COUNT; k++) {
        if (s_rh[k].dev.present) {
            int rc = rh_start(&s_rh[k].dev);
            started[k] = (rc == RH_OK);
            any |= started[k];
            if (rc != RH_OK) {
                s_faults |= rh_fault(rc);
                if (rc == RH_ERR_NAK) {
                    s_rh[k].dev.present = false;   /* unplugged? retry later */
                    app_log("%s stopped answering", s_rh[k].name);
                }
            }
        }
    }
    if (!any) {
        return;
    }
    HAL_Delay(RH_MEAS_WAIT_MS);
    const uint32_t ts = ads_port_micros();
    for (size_t k = 0; k < RH_COUNT; k++) {
        if (!started[k]) {
            continue;
        }
        rh_reading_t m;
        int rc = rh_read(&s_rh[k].dev, &m);
        if (rc == RH_OK) {
            send_rh_sample(&s_rh[k], &m, ts);
        } else {
            s_faults |= rh_fault(rc);
            if (rc == RH_ERR_NAK) {
                s_rh[k].dev.present = false;   /* unplugged? retry later */
                app_log("%s stopped answering", s_rh[k].name);
            }
        }
    }
}

/* ------------------------------------------------------------ samples */

static void send_sample(int ch, const fe_reading_t *r)
{
    proto_sample_t s = {
        .timestamp_us = ads_port_micros(),
        .channel      = (ch == ACQ_V) ? PROTO_CH_VDUT : PROTO_CH_IDUT,
        .flags        = (uint8_t)((r->cal_ok ? 0u : PROTO_SF_CAL_INVALID) |
                                  (s_adc_in_use == CMD_ADC_INT ? PROTO_SF_INTERNAL_ADC : 0u)),
        .sw           = r->sw,
        .raw          = (int32_t)(r->adc_v * 1.0e6f),   /* ADC input, microvolts */
        .value        = r->value,
    };
    if (r->overrange) {
        s.flags |= PROTO_SF_OVERRANGE;
        s_faults |= PROTO_F_ADC_OVERRANGE;
    }
    if (acq_limit_exceeded(&s_acq, ch, r->value)) {
        s.flags |= PROTO_SF_LIMIT;
        s_faults |= PROTO_F_LIMIT;
    }
    proto_send_sample(&s_proto, &s);
}

static void send_status(uint32_t now)
{
    proto_status_t st = {
        .uptime_s   = now / 1000u,
        .faults     = s_faults,
        .dropped    = s_proto.dropped,
        .fw_version = FW_VERSION,
    };
    proto_send_status(&s_proto, &st);
    s_faults = 0; /* report each fault in at least one status frame, then clear */
}

/* Measure one channel and send it. Returns the error code. */
static int measure(int ch)
{
    fe_reading_t r;
    int rc = (ch == ACQ_V) ? fe_read_voltage(&s_fe, s_acq.autorange[ACQ_V], &r)
                           : fe_read_current(&s_fe, s_acq.autorange[ACQ_I], &r);
    if (rc != FE_OK) {
        return rc;
    }
    send_sample(ch, &r);
    if (s_adc_in_use == CMD_ADC_EXT && (r.adc_status & ADS_STATUS_FL_POR)) {
        app_log("ADC reset itself - re-initialising");
        return ADS_ERR_NOT_READY;
    }
    return FE_OK;
}

/* ------------------------------------------------------------ start-up */

/* "offsets uV I: none=20 SW4=20 ..." for every range-list entry. */
static void log_offsets(uint8_t ch, const char *name)
{
    char buf[160];
    int len = snprintf(buf, sizeof buf, "offsets uV %s:", name);
    const fe_chan_t *c = &s_fe.ch[ch];
    for (uint8_t k = 0; k < c->n && len > 0 && len < (int)sizeof buf; k++) {
        len += snprintf(&buf[len], sizeof buf - (size_t)len, " ");
        if (c->list[k] == 0u) {
            len += snprintf(&buf[len], sizeof buf - (size_t)len, "none");
        }
        for (uint8_t sw = 1u; sw <= FE_NUM_SW && len < (int)sizeof buf; sw++) {
            if (c->list[k] & FE_SW(sw)) {
                len += snprintf(&buf[len], sizeof buf - (size_t)len, "%sSW%u",
                                (c->list[k] & (FE_SW(sw) - 1u)) ? "+" : "", sw);
            }
        }
        if (len < (int)sizeof buf) {
            len += snprintf(&buf[len], sizeof buf - (size_t)len, "=%ld",
                            (long)(c->offset[fe_combo(&s_fe, ch, c->list[k])] * 1e6f));
        }
    }
    app_log("%s", buf);
}

/* A start attempt failed. In AUTO mode, give up on the ADS124S08 after
 * EXT_TRIES failures in a row; the next retry then uses the internal ADC. */
static void start_failed(bool was_ext)
{
    s_ok = false;
    s_adc_in_use = CMD_ADC_NONE;
    if (!was_ext || s_ext_fails >= EXT_TRIES) {
        return;
    }
    s_ext_fails++;
    if (s_adc_req == CMD_ADC_AUTO && s_ext_fails == EXT_TRIES) {
        app_log("ADS124S08 failed %u times - switching to the internal ADC", EXT_TRIES);
    }
}

/* Bring up the ADC, then zero-calibrate the front end (HV must be off). */
static void try_start(void)
{
    int rc;
#if H3DAQ_SIM_ADC
    app_log("SIMULATED ADC - test values only, no ADS124S08");
    const bool ext = true;
    s_adc_in_use = CMD_ADC_EXT;
#else
    const bool ext = (s_adc_req == CMD_ADC_EXT) ||
                     (s_adc_req == CMD_ADC_AUTO && s_ext_fails < EXT_TRIES);
    if (ext) {
        const ads_cfg_t cfg = ADS_CFG_DEFAULT;
        rc = ads_init(&s_adc, s_adc_io, &cfg);
        if (rc != ADS_OK) {
            app_log("ADS124S08 init failed: %s (%d)", ads_strerror(rc), rc);
            s_faults |= fault_for(rc);
            start_failed(true);
            return;
        }
        app_log("ADS124S08 ready (ID reg 0x%02X)", s_adc.dev_id);
        s_adc_in_use = CMD_ADC_EXT;
    } else {
        rc = adci_init();
        if (rc != ADCI_OK) {
            app_log("internal ADC calibration failed (%d)", rc);
            s_faults |= PROTO_F_ADC_TIMEOUT;
            start_failed(false);
            return;
        }
        app_log("Using the internal ADC (STM32, Vsense PA0, Isense PA1) - lower precision");
        s_adc_in_use = CMD_ADC_INT;
    }
#endif

    /* Offsets: keep the ones already measured on this ADC (restart after a
     * read error), else load saved ones, else zero now (HV must be off). */
    if (!s_force_zero && s_cal_adc == s_adc_in_use) {
        app_log("Keeping the zero offsets measured earlier");
    } else if (!s_force_zero && s_saved_ok && settings_apply_cal(&s_saved, &s_fe, s_adc_in_use)) {
        app_log("Using saved calibration from flash - no zero at start-up");
    } else {
        if (s_saved_ok && s_saved.cal_adc != CMD_ADC_NONE && s_saved.cal_adc != s_adc_in_use) {
            app_log("Saved calibration is for the other ADC - not used");
        }
        app_log("Zero calibration - HV must be OFF");
        rc = fe_zero_voltage(&s_fe);
        if (rc == FE_OK) {
            rc = fe_zero_current(&s_fe);
        }
        if (rc != FE_OK) {
            app_log("zero cal failed: %s (%d)", ads_strerror(rc), rc);
            log_crc_frame(rc);
            s_faults |= fault_for(rc) | PROTO_F_CAL_INVALID;
            start_failed(ext);
            return;
        }
    }
    s_cal_adc    = s_adc_in_use;
    s_force_zero = false;
    log_offsets(FE_CH_VSENSE, "V");
    log_offsets(FE_CH_ISENSE, "I");
    if (ext) {
        s_ext_fails = 0u;
    }
    s_ok = true;
}

/* ------------------------------------------------------------ app entry */

void app_init(void)
{
    proto_init(&s_proto, link_write, NULL);
    for (uint8_t p = 0; p < LINK_NUM_PORTS; p++) {
        proto_parser_init(&s_rx[p]);
    }
    link_init();

    app_log("H3-DAQ firmware %u.%u boot", FW_VERSION >> 8, FW_VERSION & 0xFFu);
    if (RCC->CSR & RCC_CSR_IWDGRSTF) {
        app_log("Reset by the WATCHDOG - firmware hung");
        s_faults |= PROTO_F_WATCHDOG_RESET;
    }
    RCC->CSR |= RCC_CSR_RMVF;             /* clear the reset-cause flags */
    wdg_start();

    const fe_board_t board = H3DAQ_BOARD;
    fe_init(&s_fe, &s_fe_io, &board);     /* least sensitive ranges first */

    flash_store_read(&s_saved, sizeof s_saved);
    s_saved_ok = settings_valid(&s_saved);
    if (s_saved_ok) {
        const int bad = settings_apply(&s_saved, &s_fe, &s_acq, &s_adc_req);
        app_log("Settings loaded from flash%s", bad ? " (some entries invalid - defaults used)" : "");
    } else {
        app_log("No saved settings - defaults");
    }

    s_cmd = (cmd_ctx_t){
        .acq        = &s_acq,
        .fe         = &s_fe,
        .out        = &s_proto,
        .hw         = &s_cmd_hw,
        .fw_version = FW_VERSION,
        .board_kind = H3DAQ_BOARD_KIND,
    };

    s_adc_io = ads_port_init();
    try_start();
    rh_init_missing();
    s_last_retry_ms = HAL_GetTick();
    s_last_rh_retry_ms = s_last_retry_ms;
}

void app_loop(void)
{
    wdg_kick();
    poll_commands();

    const uint32_t now = HAL_GetTick();

    /* Heartbeat LED: slow = OK, fast = problem */
    const uint32_t blink = s_ok ? 500u : 100u;
    if ((now - s_last_blink_ms) >= blink) {
        s_last_blink_ms = now;
        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
    }

    /* Status frame every second, even when stopped or the ADC is down. */
    if ((now - s_last_status_ms) >= STATUS_PERIOD_MS) {
        s_last_status_ms = now;
        if (link_rx_overflows() != 0u) {
            s_faults |= PROTO_F_TX_OVERFLOW;
        }
        send_status(now);
    }

    /* Chamber sensors: independent of the ADC, so they keep logging even
     * if the HV front end is down. */
    if (s_acq.running && (now - s_last_rh_ms) >= RH_PERIOD_MS) {
        s_last_rh_ms = now;
        rh_cycle();
    }
    if ((now - s_last_rh_retry_ms) >= RH_RETRY_MS) {
        s_last_rh_retry_ms = now;
        rh_init_missing();
    }

    if (!s_ok) {
        if ((now - s_last_retry_ms) >= RETRY_PERIOD_MS) {
            s_last_retry_ms = now;
            try_start();
        }
        return;
    }

    if (!s_acq.running) {
        return;
    }

    for (int ch = 0; ch < ACQ_NUM; ch++) {
        const uint32_t period = s_acq.period_ms[ch];
        if (period == 0u || (now - s_last_ms[ch]) < period) {
            continue;
        }
        s_last_ms[ch] = now;
        int rc = measure(ch);
        if (rc != FE_OK) {
            app_log("measure failed: %s (%d)", ads_strerror(rc), rc);
            log_crc_frame(rc);
            s_faults |= fault_for(rc);
            start_failed(s_adc_in_use == CMD_ADC_EXT);   /* re-init + re-zero on retry */
            s_last_retry_ms = now;
            return;
        }
        poll_commands();                /* stay responsive between channels */
    }
}
