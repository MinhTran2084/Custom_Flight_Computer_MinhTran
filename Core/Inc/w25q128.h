#ifndef W25Q128_H
#define W25Q128_H

#include <stdint.h>

#define W25Q_PAGE_SIZE     256
#define W25Q_SECTOR_SIZE   4096
#define W25Q_TOTAL_SIZE    0x1000000   /* 16 MB */

uint8_t  w25q_init(void);                     /* 1 = found */
uint32_t w25q_read_id(void);                  /* e.g. 0xEF4018 */
uint8_t  w25q_sector_erase(uint32_t addr);    /* erase 4 KB, 1 = OK */
uint8_t  w25q_page_program(uint32_t addr, const uint8_t *data, uint16_t len);  /* <= 256 bytes, within one page */
void     w25q_read(uint32_t addr, uint8_t *buf, uint16_t len);

/* start an operation and return straight away (check w25q_is_busy() for when it's done) */
uint8_t  w25q_is_busy(void);
void     w25q_sector_erase_start(uint32_t addr);
void     w25q_page_program_start(uint32_t addr, const uint8_t *data, uint16_t len);

#endif