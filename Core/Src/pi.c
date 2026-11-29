#include "pi.h"

#include <math.h>

#define PI_OUTPUT_MIN       0.0f
#define PI_OUTPUT_MAX       100.0f
#define PI_ERROR_COEFF      0.04342f
#define PI_PREV_ERROR_COEFF 0.03102f

static float PI_Clamp(float value)
{
    if (value < PI_OUTPUT_MIN)
    {
        return PI_OUTPUT_MIN;
    }

    if (value > PI_OUTPUT_MAX)
    {
        return PI_OUTPUT_MAX;
    }

    return value;
}

void PI_Init(PI_Controller_t *pi)
{
    if (pi == NULL)
    {
        return;
    }

    PI_Reset(pi);
}

void PI_Reset(PI_Controller_t *pi)
{
    if (pi == NULL)
    {
        return;
    }

    pi->previous_error = 0.0f;
    pi->output = 0.0f;
}

int16_t PI_Update(PI_Controller_t *pi, float setpoint_rpm, float measured_rpm)
{
    if ((pi == NULL) || !isfinite(setpoint_rpm) || !isfinite(measured_rpm))
    {
        return 0;
    }

    const float error = setpoint_rpm - measured_rpm;
    const float output = PI_Clamp(pi->output +
                                  PI_ERROR_COEFF * error -
                                  PI_PREV_ERROR_COEFF * pi->previous_error);

    pi->previous_error = error;
    pi->output = output;

    return (int16_t)(output * 10.0f);
}
