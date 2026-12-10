/**
 * @file    proto.h
 * @brief   H3-DAQ board <-> host binary frame format (see Firmware Interface Spec).
 *
 * Frame (all fields little-endian):
 *   off 0  sync     u16  0x55AA  (bytes AA 55 on the wire)
 *   off 2  version  u8   0x02  (v2: sample payload has a gain-switch byte)
 *   off 3  type     u8   PROTO_T_*
 *   off 4  seq      u16  +1 per frame sent; a gap means frames were lost
 *   off 6  len      u8   payload bytes (0..PROTO_MAX_PAYLOAD)
 *   off 7  payload  len bytes
 *   off 7+len crc   u16  CRC-16/CCITT-FALSE over bytes 2 .. 6+len
 *
 * Portable: no HAL calls. Bytes go out through proto_t.write().
 */
#ifndef APP_PROTO_H
#define APP_PROTO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define PROTO_SYNC0        0xAAu
#define PROTO_SYNC1        0x55u
#define PROTO_VERSION      0x02u
#define PROTO_HEADER_LEN   7u
#define PROTO_CRC_LEN      2u
#define PROTO_MAX_PAYLOAD  240u
#define PROTO_MAX_FRAME    (PROTO_HEADER_LEN + PROTO_MAX_PAYLOAD + PROTO_CRC_LEN)

/* Frame types */
#define PROTO_T_SAMPLE     0x01u
#define PROTO_T_STATUS     0x02u
#define PROTO_T_RESPONSE   0x03u
#define PROTO_T_LOG        0x04u  /* UTF-8 text, for humans */
#define PROTO_T_CMD_FIRST  0x80u  /* 0x80.. = host commands */

/* Channel IDs */
#define PROTO_CH_VDUT      0x01u
#define PROTO_CH_IDUT      0x02u
#define PROTO_CH_BOARD_T   0x05u
#define PROTO_CH_SHT85     0x10u
#define PROTO_CH_SHT41     0x11u
#define PROTO_CH_HDC3022   0x12u

/* Per-sample flags (u8) */
#define PROTO_SF_OVERRANGE    0x01u
#define PROTO_SF_ADC_CRC      0x02u
#define PROTO_SF_LIMIT        0x04u
#define PROTO_SF_CAL_INVALID  0x08u
#define PROTO_SF_SENSOR_CRC   0x10u
#define PROTO_SF_RH           0x20u
#define PROTO_SF_INTERNAL_ADC 0x40u   /* measured with the STM32's ADC, not the ADS124S08 */
/* bit 7 reserved */

/* Board fault flags (u32, status frame) */
#define PROTO_F_ADC_TIMEOUT     (1u << 0)
#define PROTO_F_ADC_CRC         (1u << 1)
#define PROTO_F_ADC_OVERRANGE   (1u << 2)
#define PROTO_F_ADC_CONFIG_LOST (1u << 3)
#define PROTO_F_I2C_NAK         (1u << 4)
#define PROTO_F_SENSOR_CRC      (1u << 5)
#define PROTO_F_LIMIT           (1u << 6)
#define PROTO_F_CAL_INVALID     (1u << 7)
#define PROTO_F_WATCHDOG_RESET  (1u << 8)
#define PROTO_F_TX_OVERFLOW     (1u << 9)

/* Payload sizes.
 * Sample: ts_us u32 | channel u8 | flags u8 | sw u8 | raw i32 | value f32 */
#define PROTO_SAMPLE_LEN   15u
#define PROTO_STATUS_LEN   12u

typedef struct {
    uint32_t timestamp_us; /* TIM2 microseconds (wraps ~71.6 min; host unwraps) */
    uint8_t  channel;      /* PROTO_CH_* */
    uint8_t  flags;        /* PROTO_SF_* */
    uint8_t  sw;           /* gain switches closed, bit n-1 = SWn (0 for sensors) */
    int32_t  raw;          /* ADC input in microvolts, or sensor raw word */
    float    value;        /* SI units: V, A, degC, %RH */
} proto_sample_t;

typedef struct {
    uint32_t uptime_s;
    uint32_t faults;       /* PROTO_F_* */
    uint16_t dropped;      /* frames that could not be sent */
    uint16_t fw_version;   /* major << 8 | minor */
} proto_status_t;

typedef struct {
    /* Send n bytes. Return 0 on success. */
    int  (*write)(void *ctx, const uint8_t *buf, size_t n);
    void *ctx;
    uint16_t seq;          /* next sequence number */
    uint16_t dropped;      /* write() failures */
} proto_t;

void     proto_init(proto_t *p, int (*write)(void *, const uint8_t *, size_t), void *ctx);

/* Build a frame into out[] (size >= PROTO_HEADER_LEN + len + PROTO_CRC_LEN).
 * Returns the frame length, or 0 if len is too big. */
size_t   proto_build(uint8_t *out, uint8_t type, uint16_t seq, const uint8_t *payload, uint8_t len);

/* Build and send. Return 0 on success. */
int      proto_send(proto_t *p, uint8_t type, const uint8_t *payload, uint8_t len);
int      proto_send_sample(proto_t *p, const proto_sample_t *s);
int      proto_send_status(proto_t *p, const proto_status_t *s);
int      proto_send_log(proto_t *p, const char *text); /* truncated to PROTO_MAX_PAYLOAD */

/* Payload packing (little-endian), exposed for tests. */
void     proto_pack_sample(uint8_t out[PROTO_SAMPLE_LEN], const proto_sample_t *s);
void     proto_pack_status(uint8_t out[PROTO_STATUS_LEN], const proto_status_t *s);

/* CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no final XOR. */
uint16_t proto_crc16(const uint8_t *data, size_t n);

/* ---------------------------------------------------------------- Parser */
/* Byte-at-a-time decoder for incoming frames (host commands). Resyncs on
 * the next sync bytes after any bad length or CRC. */
typedef struct {
    uint8_t  buf[PROTO_MAX_FRAME];
    size_t   n;
    uint32_t crc_errors;
} proto_parser_t;

typedef struct {
    uint8_t  type;
    uint16_t seq;
    uint8_t  len;
    const uint8_t *payload; /* points into the parser buffer; valid until the next byte */
} proto_frame_t;

void proto_parser_init(proto_parser_t *ps);

/* Feed one byte. Returns true when a complete, CRC-valid frame is in *out. */
bool proto_parser_feed(proto_parser_t *ps, uint8_t byte, proto_frame_t *out);

#endif /* APP_PROTO_H */
