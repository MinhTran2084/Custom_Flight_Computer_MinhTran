#include "lsm6dso32.h"
#include "main.h"
#include "spi.h"
#include <string.h>

#define REG_COUNTER_BDR1  0x0B      // bit 7 = dataready_pulsed
#define REG_INT1_CTRL     0x0D      // what drives the INT1 pin
#define REG_WHO_AM_I      0x0F
#define REG_CTRL1_XL      0x10
#define REG_CTRL2_G       0x11
#define REG_CTRL3_C       0x12
#define REG_CTRL4_C       0x13      // bit 2 = I2C_disable
#define REG_CTRL9_XL      0x18      // bit 1 = I3C_disable (other bits have defaults, so read-modify-write)
#define REG_OUTX_L_G      0x22      // gyro X low; gyro then accel follow, 12 bytes total
#define WHO_AM_I_VALUE    0x6C
#define SPI_READ          0x80

#define CS_LOW()   HAL_GPIO_WritePin(LSM_CS_GPIO_Port, LSM_CS_Pin, GPIO_PIN_RESET)
#define CS_HIGH()  HAL_GPIO_WritePin(LSM_CS_GPIO_Port, LSM_CS_Pin, GPIO_PIN_SET)

static uint8_t read_reg(uint8_t reg)
{
    uint8_t tx[2] = { reg | SPI_READ, 0x00 };
    uint8_t rx[2];

    CS_LOW();
    HAL_SPI_TransmitReceive(&hspi1, tx, rx, 2, 100);
    CS_HIGH();
    return rx[1];
}

static void write_reg(uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = { reg & 0x7F, value };

    CS_LOW();
    HAL_SPI_Transmit(&hspi1, tx, 2, 100);
    CS_HIGH();
}

static void read_burst(uint8_t reg, uint8_t *buf, uint8_t len)
{
    uint8_t tx[13] = { 0 };
    uint8_t rx[13];

    if (len > 12)
    {
        len = 12;                       // buffer is 13 bytes: 1 command + 12 data
    }

    tx[0] = reg | SPI_READ;
    CS_LOW();
    HAL_SPI_TransmitReceive(&hspi1, tx, rx, len + 1, 100);
    CS_HIGH();
    memcpy(buf, &rx[1], len);           // skip rx[0], the junk byte
}

uint8_t lsm6dso32_init(void)
{
    __HAL_SPI_ENABLE(&hspi1);           // SCK settles high before CS ever goes low
    HAL_Delay(50);                      // datasheet turn-on time: 35 ms

    for (uint8_t tries = 0; read_reg(REG_WHO_AM_I) != WHO_AM_I_VALUE; tries++)
    {
        if (tries >= 5)
        {
            return 0;                   // not found
        }
        HAL_Delay(10);
    }

    write_reg(REG_CTRL3_C, 0x01);       // software reset: back to known defaults
    HAL_Delay(10);
    write_reg(REG_CTRL3_C, 0x44);       // BDU + IF_INC
    write_reg(REG_CTRL4_C, 0x04);                                   // I2C off: SPI only
    write_reg(REG_CTRL9_XL, read_reg(REG_CTRL9_XL) | 0x02);     // I3C off
    write_reg(REG_COUNTER_BDR1, 0x80);  // data-ready as 75 us pulses (can't get stuck high)
    write_reg(REG_CTRL1_XL, 0x40);      // accel: 104 Hz, ±4 g
    write_reg(REG_CTRL2_G, 0x40);       // gyro:  104 Hz, ±250 dps
    write_reg(REG_INT1_CTRL, 0x02);     // INT1_DRDY_G: pulse INT1 on every new gyro sample
    return 1;
}

void lsm6dso32_read(lsm6dso32_raw_t *d)
{
    uint8_t b[12];

    read_burst(REG_OUTX_L_G, b, 12);    // GX GY GZ AX AY AZ, each low byte first

    d->gx = (int16_t)((b[1]  << 8) | b[0]);
    d->gy = (int16_t)((b[3]  << 8) | b[2]);
    d->gz = (int16_t)((b[5]  << 8) | b[4]);
    d->ax = (int16_t)((b[7]  << 8) | b[6]);
    d->ay = (int16_t)((b[9]  << 8) | b[8]);
    d->az = (int16_t)((b[11] << 8) | b[10]);
}