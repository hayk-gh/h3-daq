/**
 * @file    link_stm32.h
 * @brief   Host link on the STM32: USB serial (LPUART1) + RS-485 (USART1).
 *
 * TX: every frame goes out on both ports (blocking).
 * RX: each port receives one byte at a time by interrupt into its own ring
 *     buffer; the main loop drains the rings with link_read().
 *
 * Needs "LPUART1 global interrupt" and "USART1 global interrupt" enabled in
 * CubeMX (Connectivity -> LPUART1 / USART1 -> NVIC Settings).
 */
#ifndef APP_LINK_STM32_H
#define APP_LINK_STM32_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define LINK_PORT_USB   0u
#define LINK_PORT_RS485 1u
#define LINK_NUM_PORTS  2u

/* Start receiving on both ports and enable the RS-485 driver. */
void link_init(void);

/* proto_t write callback: send n bytes on both ports. Returns 0 if USB succeeded. */
int  link_write(void *ctx, const uint8_t *buf, size_t n);

/* Call every main-loop pass: restarts reception on a port if an interrupt
 * could not re-arm it (e.g. the UART was busy at that moment). */
void link_service(void);

/* Take one received byte from a port's buffer. Returns false if empty. */
bool link_read(uint8_t port, uint8_t *byte);

/* Bytes lost because a ring buffer was full (for the TX_OVERFLOW-style fault). */
uint32_t link_rx_overflows(void);

#endif /* APP_LINK_STM32_H */
