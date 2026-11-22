#include "speed_pid.h"
#include "app_config.h"

static float clampf(float v, float lo, float hi)
{
    if (v > hi) return hi;
    if (v < lo) return lo;
    return v;
}

void PI_Init(PI_t *p, float kp, float ki, float imax)
{
    p->kp = kp;
    p->ki = ki;
    p->imax = imax;
    p->integral = 0.0f;
    p->out = 0.0f;
}

void PI_Reset(PI_t *p)
{
    p->integral = 0.0f;
    p->out = 0.0f;
}

float PI_Update(PI_t *p, float target, float measured)
{
    float err = target - measured;

    /* I 项：一直差一点点就慢慢再补一点，但要设天花板，
     * 否则轮子被卡住时会攒出很大的劲，一松手就猛冲。 */
    p->integral = clampf(p->integral + err, -p->imax, p->imax);

    p->out = clampf(p->kp * err + p->ki * p->integral,
                    -APP_PI_OUT_MAX, APP_PI_OUT_MAX);
    return p->out;
}
