#ifndef LSM6DSO32_H
#define LSM6DSO32_H

#include <stdint.h>

typedef struct {
    int16_t ax, ay, az;     // accel raw counts
    int16_t gx, gy, gz;     // gyro raw counts
} lsm6dso32_raw_t;

uint8_t lsm6dso32_init(void);               // 1 = found and configured, 0 = not found
void lsm6dso32_read(lsm6dso32_raw_t *d);    // read gyro + accel in one burst

#endif