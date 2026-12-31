#ifndef BMP388_H
#define BMP388_H

#include <stdint.h>

/* 0 = not found, 1 = OK, 2 = configuration error */
uint8_t bmp388_init(void);

/* 1 = OK, 0 = I2C failed */
uint8_t bmp388_read(float *pressure_pa, float *temp_c);
/* 1 = a new pressure sample is waiting (STATUS drdy_press) */
uint8_t bmp388_data_ready(void);

#endif