#include "mahony.h"
#include <math.h>

#define RAD_TO_DEG_F    57.29578f
#define ACC_TRUST_G     0.15f       /* ignore the accel if |a| is more than 0.15 g away from 1 g */

void mahony_init(mahony_t *m, float kp, float ki, float ax, float ay, float az)
{
    /* starting roll and pitch from gravity (same formulas as before) */
    float roll  = atan2f(ay, az);
    float pitch = atan2f(-ax, sqrtf(ay * ay + az * az));

    /* roll + pitch (yaw = 0) -> quaternion */
    float cr = cosf(roll * 0.5f),  sr = sinf(roll * 0.5f);
    float cp = cosf(pitch * 0.5f), sp = sinf(pitch * 0.5f);

    m->q0 =  cr * cp;
    m->q1 =  sr * cp;
    m->q2 =  cr * sp;
    m->q3 = -sr * sp;

    m->ix = m->iy = m->iz = 0.0f;
    m->kp = kp;
    m->ki = ki;
}

void mahony_update(mahony_t *m, float gx, float gy, float gz,
                   float ax, float ay, float az, float dt)
{
    float q0 = m->q0, q1 = m->q1, q2 = m->q2, q3 = m->q3;

    float n = sqrtf(ax * ax + ay * ay + az * az);

    /* only use the accel if it's feeling roughly just gravity */
    if (n > 0.0f && fabsf(n - 1.0f) < ACC_TRUST_G)
    {
        /* 1. measured down: normalise the accel */
        ax /= n;  ay /= n;  az /= n;

        /* 2. expected down: from the quaternion */
        float vx = 2.0f * (q1 * q3 - q0 * q2);
        float vy = 2.0f * (q0 * q1 + q2 * q3);
        float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

        /* 3. error = measured x expected (how wrong, per axis) */
        float ex = ay * vz - az * vy;
        float ey = az * vx - ax * vz;
        float ez = ax * vy - ay * vx;

        /* 4. I part: slowly learn the bias */
        m->ix += m->ki * ex * dt;
        m->iy += m->ki * ey * dt;
        m->iz += m->ki * ez * dt;

        /* 5. corrected rate = gyro + P pull + I correction */
        gx += m->kp * ex + m->ix;
        gy += m->kp * ey + m->iy;
        gz += m->kp * ez + m->iz;
    }

    /* 6. rotate the quaternion by the corrected rate */
    m->q0 += 0.5f * (-q1 * gx - q2 * gy - q3 * gz) * dt;
    m->q1 += 0.5f * ( q0 * gx + q2 * gz - q3 * gy) * dt;
    m->q2 += 0.5f * ( q0 * gy - q1 * gz + q3 * gx) * dt;
    m->q3 += 0.5f * ( q0 * gz + q1 * gy - q2 * gx) * dt;

    /* 7. normalise so it stays a valid rotation */
    n = sqrtf(m->q0 * m->q0 + m->q1 * m->q1 + m->q2 * m->q2 + m->q3 * m->q3);
    m->q0 /= n;  m->q1 /= n;  m->q2 /= n;  m->q3 /= n;
}

void mahony_get_angles(const mahony_t *m, float *roll_deg, float *pitch_deg)
{
    float q0 = m->q0, q1 = m->q1, q2 = m->q2, q3 = m->q3;

    *roll_deg = atan2f(2.0f * (q0 * q1 + q2 * q3),
                       1.0f - 2.0f * (q1 * q1 + q2 * q2)) * RAD_TO_DEG_F;

    float s = 2.0f * (q0 * q2 - q3 * q1);
    if (s >  1.0f) s =  1.0f;          /* rounding can push it just past 1 */
    if (s < -1.0f) s = -1.0f;
    *pitch_deg = asinf(s) * RAD_TO_DEG_F;
}

void mahony_get_up(const mahony_t *m, float *ux, float *uy, float *uz)
{
    *ux = 2.0f * (m->q1 * m->q3 - m->q0 * m->q2);
    *uy = 2.0f * (m->q0 * m->q1 + m->q2 * m->q3);
    *uz = m->q0 * m->q0 - m->q1 * m->q1 - m->q2 * m->q2 + m->q3 * m->q3;
}