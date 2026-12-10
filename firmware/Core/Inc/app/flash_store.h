/**
 * @file    flash_store.h
 * @brief   One block of bytes kept in the last 2 KB flash page (STM32G431RB:
 *          page 63, 0x0801F800). The linker script must stop the program
 *          before that page (FLASH LENGTH = 126K).
 */
#ifndef APP_FLASH_STORE_H
#define APP_FLASH_STORE_H

#include <stddef.h>
#include <stdint.h>

#define FLASH_STORE_OK       0
#define FLASH_STORE_ERR_ARG  -30
#define FLASH_STORE_ERR_HAL  -31
#define FLASH_STORE_ERR_VERIFY -32

/* Copy n bytes from the store (erased flash reads 0xFF). */
void flash_store_read(void *buf, size_t n);

/* Erase the page and write n bytes (n <= 2048). Takes ~25 ms. */
int  flash_store_write(const void *buf, size_t n);

/* Erase the page. */
int  flash_store_erase(void);

#endif /* APP_FLASH_STORE_H */
