/**
 * @file    flash_store.c
 * @brief   Last flash page as a small settings store. See flash_store.h.
 */
#include "app/flash_store.h"

#include <string.h>

#include "main.h"

#define STORE_PAGE_SIZE  2048u
#define STORE_PAGE       63u                                   /* last page of 128 KB */
#define STORE_ADDR       (0x08000000u + STORE_PAGE * STORE_PAGE_SIZE)  /* 0x0801F800 */

void flash_store_read(void *buf, size_t n)
{
    if (n > STORE_PAGE_SIZE) {
        n = STORE_PAGE_SIZE;
    }
    memcpy(buf, (const void *)STORE_ADDR, n);
}

static int erase_page(void)
{
    FLASH_EraseInitTypeDef e = {
        .TypeErase = FLASH_TYPEERASE_PAGES,
        .Banks     = FLASH_BANK_1,
        .Page      = STORE_PAGE,
        .NbPages   = 1u,
    };
    uint32_t bad_page = 0u;
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);
    return (HAL_FLASHEx_Erase(&e, &bad_page) == HAL_OK) ? FLASH_STORE_OK : FLASH_STORE_ERR_HAL;
}

int flash_store_erase(void)
{
    HAL_FLASH_Unlock();
    const int rc = erase_page();
    HAL_FLASH_Lock();
    return rc;
}

int flash_store_write(const void *buf, size_t n)
{
    if (buf == NULL || n == 0u || n > STORE_PAGE_SIZE) {
        return FLASH_STORE_ERR_ARG;
    }
    HAL_FLASH_Unlock();
    int rc = erase_page();
    const uint8_t *src = buf;
    for (size_t off = 0; rc == FLASH_STORE_OK && off < n; off += 8u) {
        uint64_t dw = UINT64_MAX;                  /* flash is written 8 bytes at a time */
        memcpy(&dw, &src[off], (n - off < 8u) ? (n - off) : 8u);
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, STORE_ADDR + off, dw) != HAL_OK) {
            rc = FLASH_STORE_ERR_HAL;
        }
    }
    HAL_FLASH_Lock();
    if (rc == FLASH_STORE_OK && memcmp((const void *)STORE_ADDR, buf, n) != 0) {
        rc = FLASH_STORE_ERR_VERIFY;
    }
    return rc;
}
