#ifndef MAHONY_H
#define MAHONY_H

typedef struct
{
    float q0, q1, q2, q3;   /* orientation (quaternion) */
    float ix, iy, iz;       /* I part: learned bias correction, rad/s */
    float kp, ki;           /* gains */
} mahony_t;

/* start from the accel so it begins at the right tilt (accel in g) */
void mahony_init(mahony_t *m, float kp, float ki, float ax, float ay, float az);

/* one step: gyro in rad/s, accel in g, dt in seconds */
void mahony_update(mahony_t *m, float gx, float gy, float gz,
                   float ax, float ay, float az, float dt);

/* quaternion -> roll and pitch in degrees */
void mahony_get_angles(const mahony_t *m, float *roll_deg, float *pitch_deg);

/* the "up" direction in board axes (the v vector), unit length */
void mahony_get_up(const mahony_t *m, float *ux, float *uy, float *uz);

#endif