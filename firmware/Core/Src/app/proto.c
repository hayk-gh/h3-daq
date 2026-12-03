/**
 * @file    proto.c
 * @brief   H3-DAQ binary frame format. See proto.h.
 */
#include "app/proto.h"

#include <string.h>

/* ------------------------------------------------------------ helpers */

static void put_u16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static uint16_t get_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }

uint16_t proto_crc16(const uint8_t *data, size_t n)
{
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < n; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

/* ------------------------------------------------------------ encoding */

void proto_init(proto_t *p, int (*write)(void *, const uint8_t *, size_t), void *ctx)
{
    memset(p, 0, sizeof(*p));
    p->write = write;
    p->ctx   = ctx;
}

size_t proto_build(uint8_t *out, uint8_t type, uint16_t seq, const uint8_t *payload, uint8_t len)
{
    if (len > PROTO_MAX_PAYLOAD || (len > 0u && payload == NULL)) {
        return 0;
    }
    out[0] = PROTO_SYNC0;
    out[1] = PROTO_SYNC1;
    out[2] = PROTO_VERSION;
    out[3] = type;
    put_u16(&out[4], seq);
    out[6] = len;
    if (len > 0u) {
        memcpy(&out[PROTO_HEADER_LEN], payload, len);
    }
    const uint16_t crc = proto_crc16(&out[2], (size_t)(PROTO_HEADER_LEN - 2u) + len);
    put_u16(&out[PROTO_HEADER_LEN + len], crc);
    return PROTO_HEADER_LEN + len + PROTO_CRC_LEN;
}

int proto_send(proto_t *p, uint8_t type, const uint8_t *payload, uint8_t len)
{
    uint8_t frame[PROTO_MAX_FRAME];
    const size_t n = proto_build(frame, type, p->seq, payload, len);
    if (n == 0u) {
        return -1;
    }
    p->seq++; /* counts every attempt, so the host also sees frames we failed to send */
    if (p->write(p->ctx, frame, n) != 0) {
        p->dropped++;
        return -1;
    }
    return 0;
}

void proto_pack_sample(uint8_t out[PROTO_SAMPLE_LEN], const proto_sample_t *s)
{
    put_u32(&out[0], s->timestamp_us);
    out[4] = s->channel;
    out[5] = s->flags;
    out[6] = s->sw;
    put_u32(&out[7], (uint32_t)s->raw);
    uint32_t f;
    memcpy(&f, &s->value, sizeof(f)); /* IEEE-754 single, little-endian */
    put_u32(&out[11], f);
}

void proto_pack_status(uint8_t out[PROTO_STATUS_LEN], const proto_status_t *s)
{
    put_u32(&out[0], s->uptime_s);
    put_u32(&out[4], s->faults);
    put_u16(&out[8], s->dropped);
    put_u16(&out[10], s->fw_version);
}

int proto_send_sample(proto_t *p, const proto_sample_t *s)
{
    uint8_t pl[PROTO_SAMPLE_LEN];
    proto_pack_sample(pl, s);
    return proto_send(p, PROTO_T_SAMPLE, pl, PROTO_SAMPLE_LEN);
}

int proto_send_status(proto_t *p, const proto_status_t *s)
{
    uint8_t pl[PROTO_STATUS_LEN];
    proto_pack_status(pl, s);
    return proto_send(p, PROTO_T_STATUS, pl, PROTO_STATUS_LEN);
}

int proto_send_log(proto_t *p, const char *text)
{
    size_t n = strlen(text);
    if (n > PROTO_MAX_PAYLOAD) {
        n = PROTO_MAX_PAYLOAD;
    }
    return proto_send(p, PROTO_T_LOG, (const uint8_t *)text, (uint8_t)n);
}

/* ------------------------------------------------------------ parser */

void proto_parser_init(proto_parser_t *ps)
{
    memset(ps, 0, sizeof(*ps));
}

/* Drop the first byte of the buffer and look for the next sync in what is left. */
static void resync(proto_parser_t *ps)
{
    size_t i;
    for (i = 1; i < ps->n; i++) {
        if (ps->buf[i] == PROTO_SYNC0 && (i + 1 >= ps->n || ps->buf[i + 1] == PROTO_SYNC1)) {
            break;
        }
    }
    const size_t keep = ps->n - i;
    memmove(ps->buf, &ps->buf[i], keep);
    ps->n = keep;
}

bool proto_parser_feed(proto_parser_t *ps, uint8_t byte, proto_frame_t *out)
{
    if (ps->n == 0u && byte != PROTO_SYNC0) {
        return false;
    }
    ps->buf[ps->n++] = byte;

    for (;;) {
        if (ps->n >= 2u && (ps->buf[0] != PROTO_SYNC0 || ps->buf[1] != PROTO_SYNC1)) {
            resync(ps);
            continue;
        }
        if (ps->n >= PROTO_HEADER_LEN &&
            (ps->buf[2] != PROTO_VERSION || ps->buf[6] > PROTO_MAX_PAYLOAD)) {
            resync(ps);
            continue;
        }
        if (ps->n < PROTO_HEADER_LEN) {
            return false;
        }
        const uint8_t len = ps->buf[6];
        const size_t total = PROTO_HEADER_LEN + len + PROTO_CRC_LEN;
        if (ps->n < total) {
            return false;
        }
        const uint16_t want = get_u16(&ps->buf[PROTO_HEADER_LEN + len]);
        if (proto_crc16(&ps->buf[2], (size_t)(PROTO_HEADER_LEN - 2u) + len) != want) {
            ps->crc_errors++;
            resync(ps);
            continue;
        }
        out->type    = ps->buf[3];
        out->seq     = get_u16(&ps->buf[4]);
        out->len     = len;
        out->payload = &ps->buf[PROTO_HEADER_LEN];
        ps->n = 0;
        return true;
    }
}
