#include "w25q128.h"
#include "main.h"
#include "spi.h"

#define CMD_WRITE_ENABLE   0x06
#define CMD_READ_STATUS1   0x05
#define CMD_READ_DATA      0x03
#define CMD_PAGE_PROGRAM   0x02
#define CMD_SECTOR_ERASE   0x20
#define CMD_JEDEC_ID       0x9F
#define CMD_ENABLE_RESET   0x66
#define CMD_RESET          0x99

#define STATUS_BUSY        0x01        /* status register 1, bit 0 */

#define CS_LOW()   HAL_GPIO_WritePin(FLASH_CS_GPIO_Port, FLASH_CS_Pin, GPIO_PIN_RESET)
#define CS_HIGH()  HAL_GPIO_WritePin(FLASH_CS_GPIO_Port, FLASH_CS_Pin, GPIO_PIN_SET)

static void send_cmd(uint8_t cmd)
{
    CS_LOW();
    HAL_SPI_Transmit(&hspi1, &cmd, 1, 100);
    CS_HIGH();
}

static uint8_t read_status(void)
{
    uint8_t tx[2] = { CMD_READ_STATUS1, 0x00 };
    uint8_t rx[2];

    CS_LOW();
    HAL_SPI_TransmitReceive(&hspi1, tx, rx, 2, 100);
    CS_HIGH();
    return rx[1];
}

/* wait until the chip finishes a program/erase, 1 = done, 0 = timed out */
static uint8_t wait_ready(uint32_t timeout_ms)
{
    uint32_t start = HAL_GetTick();

    while (read_status() & STATUS_BUSY)
    {
        if (HAL_GetTick() - start > timeout_ms)
        {
            return 0;
        }
    }
    return 1;
}

uint32_t w25q_read_id(void)
{
    uint8_t tx[4] = { CMD_JEDEC_ID, 0, 0, 0 };
    uint8_t rx[4];

    CS_LOW();
    HAL_SPI_TransmitReceive(&hspi1, tx, rx, 4, 100);
    CS_HIGH();
    return ((uint32_t)rx[1] << 16) | ((uint32_t)rx[2] << 8) | rx[3];   /* rx[0] is junk */
}

uint8_t w25q_init(void)
{
    __HAL_SPI_ENABLE(&hspi1);           /* clock idles in the right state before CS goes low */
    HAL_Delay(5);                       /* tPUW: 5 ms after power-up before writes are accepted */

    send_cmd(CMD_ENABLE_RESET);         /* software reset: 66h then 99h */
    send_cmd(CMD_RESET);
    HAL_Delay(1);                       /* tRST = 30 us */

    uint32_t id = w25q_read_id();
    return (id == 0xEF4018) || (id == 0xEF7018);   /* IQ or IM version */
}

uint8_t w25q_sector_erase(uint32_t addr)
{
    uint8_t tx[4] = { CMD_SECTOR_ERASE, addr >> 16, addr >> 8, addr };

    send_cmd(CMD_WRITE_ENABLE);
    CS_LOW();
    HAL_SPI_Transmit(&hspi1, tx, 4, 100);
    CS_HIGH();
    return wait_ready(500);             /* max 400 ms */
}

uint8_t w25q_page_program(uint32_t addr, const uint8_t *data, uint16_t len)
{
    uint8_t hdr[4] = { CMD_PAGE_PROGRAM, addr >> 16, addr >> 8, addr };

    if (len == 0 || ((addr & 0xFF) + len) > W25Q_PAGE_SIZE)
    {
        return 0;                       /* would wrap around inside the page */
    }

    send_cmd(CMD_WRITE_ENABLE);
    CS_LOW();
    HAL_SPI_Transmit(&hspi1, hdr, 4, 100);
    HAL_SPI_Transmit(&hspi1, (uint8_t *)data, len, 100);
    CS_HIGH();
    return wait_ready(5);               /* max 3 ms */
}

void w25q_read(uint32_t addr, uint8_t *buf, uint16_t len)
{
    uint8_t hdr[4] = { CMD_READ_DATA, addr >> 16, addr >> 8, addr };

    CS_LOW();
    HAL_SPI_Transmit(&hspi1, hdr, 4, 100);
    HAL_SPI_Receive(&hspi1, buf, len, 1000);
    CS_HIGH();
}


uint8_t w25q_is_busy(void)
{
    return read_status() & STATUS_BUSY;
}

void w25q_sector_erase_start(uint32_t addr)
{
    uint8_t tx[4] = { CMD_SECTOR_ERASE, addr >> 16, addr >> 8, addr };

    send_cmd(CMD_WRITE_ENABLE);
    CS_LOW();
    HAL_SPI_Transmit(&hspi1, tx, 4, 100);
    CS_HIGH();
}

void w25q_page_program_start(uint32_t addr, const uint8_t *data, uint16_t len)
{
    uint8_t hdr[4] = { CMD_PAGE_PROGRAM, addr >> 16, addr >> 8, addr };

    if (len == 0 || ((addr & 0xFF) + len) > W25Q_PAGE_SIZE)
    {
        return;                         /* would wrap around inside the page */
    }

    send_cmd(CMD_WRITE_ENABLE);
    CS_LOW();
    HAL_SPI_Transmit(&hspi1, hdr, 4, 100);
    HAL_SPI_Transmit(&hspi1, (uint8_t *)data, len, 100);
    CS_HIGH();
}