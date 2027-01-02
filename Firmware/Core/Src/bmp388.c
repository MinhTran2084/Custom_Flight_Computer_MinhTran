#include "bmp388.h"
#include "main.h"
#include "i2c.h"
#include <math.h>

#define BMP_ADDR        (0x77 << 1)   /* HAL wants the 7-bit address shifted left by 1 */

#define REG_CHIP_ID     0x00
#define REG_ERR         0x02          /* bit 2 = conf_err */
#define REG_STATUS      0x03          /* bit 5 = drdy_press, cleared when the data is read */
#define REG_DATA        0x04          /* press xlsb, lsb, msb, temp xlsb, lsb, msb: 6 bytes */
#define REG_PWR_CTRL    0x1B
#define REG_OSR         0x1C
#define REG_ODR         0x1D
#define REG_CONFIG      0x1F
#define REG_CALIB       0x31          /* 21 bytes, 0x31..0x45 */
#define REG_CMD         0x7E

#define CHIP_ID_VALUE   0x50
#define CMD_SOFTRESET   0xB6

/* factory calibration, converted to float once at boot */
static float par_t1, par_t2, par_t3;
static float par_p1, par_p2, par_p3, par_p4, par_p5, par_p6;
static float par_p7, par_p8, par_p9, par_p10, par_p11;
static float t_lin;                   /* temperature, carried over into the pressure formula */

static uint8_t read_regs(uint8_t reg, uint8_t *buf, uint16_t len)
{
    return HAL_I2C_Mem_Read(&hi2c1, BMP_ADDR, reg, I2C_MEMADD_SIZE_8BIT, buf, len, 100) == HAL_OK;
}

static uint8_t write_reg(uint8_t reg, uint8_t value)
{
    return HAL_I2C_Mem_Write(&hi2c1, BMP_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &value, 1, 100) == HAL_OK;
}

static uint8_t read_calibration(void)
{
    uint8_t c[21];

    if (!read_regs(REG_CALIB, c, 21))
    {
        return 0;
    }

    /* raw values: low byte first, sizes and signs from Table 23 */
    uint16_t t1  = (uint16_t)((c[1]  << 8) | c[0]);
    uint16_t t2  = (uint16_t)((c[3]  << 8) | c[2]);
    int8_t   t3  = (int8_t)c[4];
    int16_t  p1  = (int16_t)((c[6]  << 8) | c[5]);
    int16_t  p2  = (int16_t)((c[8]  << 8) | c[7]);
    int8_t   p3  = (int8_t)c[9];
    int8_t   p4  = (int8_t)c[10];
    uint16_t p5  = (uint16_t)((c[12] << 8) | c[11]);
    uint16_t p6  = (uint16_t)((c[14] << 8) | c[13]);
    int8_t   p7  = (int8_t)c[15];
    int8_t   p8  = (int8_t)c[16];
    int16_t  p9  = (int16_t)((c[18] << 8) | c[17]);
    int8_t   p10 = (int8_t)c[19];
    int8_t   p11 = (int8_t)c[20];

    /* scaling from datasheet 9.1. ldexpf(x, n) = x * 2^n */
    par_t1  = ldexpf((float)t1, 8);                 /* / 2^-8  */
    par_t2  = ldexpf((float)t2, -30);               /* / 2^30  */
    par_t3  = ldexpf((float)t3, -48);               /* / 2^48  */
    par_p1  = ldexpf((float)p1 - 16384.0f, -20);    /* (P1 - 2^14) / 2^20 */
    par_p2  = ldexpf((float)p2 - 16384.0f, -29);    /* (P2 - 2^14) / 2^29 */
    par_p3  = ldexpf((float)p3, -32);
    par_p4  = ldexpf((float)p4, -37);
    par_p5  = ldexpf((float)p5, 3);                 /* / 2^-3  */
    par_p6  = ldexpf((float)p6, -6);
    par_p7  = ldexpf((float)p7, -8);
    par_p8  = ldexpf((float)p8, -15);
    par_p9  = ldexpf((float)p9, -48);
    par_p10 = ldexpf((float)p10, -48);
    par_p11 = ldexpf((float)p11, -65);
    return 1;
}

/* datasheet 9.2 */
static float compensate_temperature(uint32_t raw)
{
    float d1 = (float)raw - par_t1;
    float d2 = d1 * par_t2;

    t_lin = d2 + (d1 * d1) * par_t3;
    return t_lin;
}

/* datasheet 9.3 (needs t_lin, so temperature must be done first) */
static float compensate_pressure(uint32_t raw)
{
    float p = (float)raw;
    float t = t_lin;

    float out1 = par_p5 + par_p6 * t + par_p7 * t * t + par_p8 * t * t * t;
    float out2 = p * (par_p1 + par_p2 * t + par_p3 * t * t + par_p4 * t * t * t);
    float out3 = p * p * (par_p9 + par_p10 * t) + p * p * p * par_p11;

    return out1 + out2 + out3;
}

uint8_t bmp388_init(void)
{
    uint8_t id = 0;
    uint8_t err = 0;

    if (!read_regs(REG_CHIP_ID, &id, 1) || id != CHIP_ID_VALUE)
    {
        return 0;                       /* not found */
    }

    write_reg(REG_CMD, CMD_SOFTRESET);  /* back to known defaults */
    HAL_Delay(10);

    if (!read_calibration())
    {
        return 0;
    }

    /* settings first (sensor is in sleep after reset), mode last */
    write_reg(REG_OSR, 0x03);           /* pressure x8, temperature x1 */
    write_reg(REG_ODR, 0x03);           /* 25 Hz (40 ms) */
    write_reg(REG_CONFIG, 0x08);        /* IIR filter coefficient 15 */
    write_reg(REG_PWR_CTRL, 0x33);      /* pressure on + temperature on + normal mode */
    HAL_Delay(50);                      /* wait for the first measurement */

    read_regs(REG_ERR, &err, 1);
    if (err & 0x04)
    {
        return 2;                       /* settings rejected */
    }
    return 1;
}

uint8_t bmp388_read(float *pressure_pa, float *temp_c)
{
    uint8_t b[6];

    if (!read_regs(REG_DATA, b, 6))     /* one burst: P and T from the same measurement */
    {
        return 0;
    }

    uint32_t raw_p = ((uint32_t)b[2] << 16) | ((uint32_t)b[1] << 8) | b[0];
    uint32_t raw_t = ((uint32_t)b[5] << 16) | ((uint32_t)b[4] << 8) | b[3];

    *temp_c      = compensate_temperature(raw_t);   /* first: sets t_lin */
    *pressure_pa = compensate_pressure(raw_p);
    return 1;
}

uint8_t bmp388_data_ready(void)
{
    uint8_t s = 0;

    if (!read_regs(REG_STATUS, &s, 1))
    {
        return 0;
    }
    return (s & 0x20) != 0;
}