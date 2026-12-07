#include "app_motor.h"

#include "motor.h"
#include "stm32f1xx_hal.h"

#include <stdio.h>

#define APP_SAMPLE_PERIOD_MS       10U
#define APP_PRBS_SAMPLE_COUNT      1533U
#define APP_PRBS_SEED              0x1A5U

#ifndef REF_VEL_RPM
#define REF_VEL_RPM                200.0f
#endif
#ifndef REF_POS_DEG
#define REF_POS_DEG                180.0f
#endif

#ifndef A1_VEL
#define A1_VEL                    (-1.0f)
#endif
#ifndef B0_VEL
#define B0_VEL                     0.04342f
#endif
#ifndef B1_VEL
#define B1_VEL                    (-0.03102f)
#endif

#ifndef A1_POS
#define A1_POS                     0.0f
#endif
#ifndef B0_POS
#define B0_POS                     0.15f
#endif
#ifndef B1_POS
#define B1_POS                     0.0f
#endif

#if (ACTIVE_TEST_MODE < 1U) || (ACTIVE_TEST_MODE > 4U)
#error "ACTIVE_TEST_MODE must be between 1 and 4"
#endif

static uint32_t next_sample_ms;
static uint32_t sample_index;
static uint16_t prbs_lfsr;
static uint8_t experiment_done;
static float velocity_u_previous;
static float velocity_e_previous;
static float position_u_previous;
static float position_e_previous;

#if ACTIVE_TEST_MODE == 3U || ACTIVE_TEST_MODE == 4U
static float Clamp(float value, float minimum, float maximum)
{
    if (value < minimum)
    {
        return minimum;
    }

    if (value > maximum)
    {
        return maximum;
    }

    return value;
}
#endif

#if ACTIVE_TEST_MODE == 3U
static float UpdateVelocityController(float reference, float measured)
{
    const float error = reference - measured;
    const float output = Clamp((-A1_VEL * velocity_u_previous) +
                               (B0_VEL * error) +
                               (B1_VEL * velocity_e_previous),
                               0.0f, 100.0f);

    velocity_u_previous = output;
    velocity_e_previous = error;
    return output;
}
#endif

#if ACTIVE_TEST_MODE == 4U
static float UpdatePositionController(float reference, float measured)
{
    const float error = reference - measured;
    const float output = Clamp((-A1_POS * position_u_previous) +
                               (B0_POS * error) +
                               (B1_POS * position_e_previous),
                               -100.0f, 100.0f);

    position_u_previous = output;
    position_e_previous = error;
    return output;
}
#endif

static void SetSampleOutput(App_Motor_Sample_t *sample, float reference,
                            float pwm, const Motor_EncoderSample_t *encoder)
{
    sample->elapsed_ms = sample_index * APP_SAMPLE_PERIOD_MS;
    sample->reference = reference;
    sample->pwm = pwm;
    sample->rpm = encoder->rpm;
    sample->position_deg = encoder->position_deg;
    sample->total_counts = encoder->total_counts;
}

#if ACTIVE_TEST_MODE == 2U
static void AdvancePrbs(void)
{
    const uint16_t feedback =
        (uint16_t)((prbs_lfsr ^ (prbs_lfsr >> 4U)) & 1U);

    prbs_lfsr = (uint16_t)((prbs_lfsr >> 1U) | (feedback << 8U));
}
#endif

void App_Motor_Init(void)
{
    next_sample_ms = HAL_GetTick();
    sample_index = 0U;
    prbs_lfsr = APP_PRBS_SEED;
    experiment_done = 0U;
    velocity_u_previous = 0.0f;
    velocity_e_previous = 0.0f;
    position_u_previous = 0.0f;
    position_e_previous = 0.0f;

    Motor_ResetEncoder();
    Motor_SetPWM(0.0f);
}

const char *App_Motor_GetCsvHeader(void)
{
#if ACTIVE_TEST_MODE == 1U || ACTIVE_TEST_MODE == 2U
    return "t_s,pwm,rpm\r\n";
#elif ACTIVE_TEST_MODE == 3U
    return "t_s,ref,rpm,pwm\r\n";
#else
    return "t_s,ref,pos_deg,pwm\r\n";
#endif
}

uint8_t App_Motor_Run(App_Motor_Sample_t *sample)
{
    Motor_EncoderSample_t encoder;
    const uint32_t now = HAL_GetTick();
    const uint32_t elapsed_ms = sample_index * APP_SAMPLE_PERIOD_MS;
    float reference = 0.0f;
    float pwm = 0.0f;

    if ((sample == NULL) || (experiment_done != 0U))
    {
        return 0U;
    }

    if ((int32_t)(now - next_sample_ms) < 0)
    {
        return 0U;
    }

    if ((ACTIVE_TEST_MODE == 1U && elapsed_ms >= 2500U) ||
        (ACTIVE_TEST_MODE == 3U && elapsed_ms >= 2300U) ||
        (ACTIVE_TEST_MODE == 4U && elapsed_ms >= 2300U) ||
        (ACTIVE_TEST_MODE == 2U && sample_index >= APP_PRBS_SAMPLE_COUNT))
    {
        Motor_SetPWM(0.0f);
        experiment_done = 1U;
        return 0U;
    }

    Motor_GetEncoderSample(&encoder);

#if ACTIVE_TEST_MODE == 1U
    if (elapsed_ms >= 500U)
    {
        pwm = 65.0f;
    }
#elif ACTIVE_TEST_MODE == 2U
    pwm = ((prbs_lfsr & 1U) != 0U) ? 80.0f : 30.0f;
    AdvancePrbs();
#elif ACTIVE_TEST_MODE == 3U
    if (elapsed_ms >= 300U)
    {
        reference = REF_VEL_RPM;
    }
    pwm = UpdateVelocityController(reference, encoder.rpm);
#else
    if (elapsed_ms >= 300U)
    {
        reference = REF_POS_DEG;
    }
    pwm = UpdatePositionController(reference, encoder.position_deg);
#endif

    Motor_SetPWM(pwm);
    SetSampleOutput(sample, reference, pwm, &encoder);

    sample_index++;
    next_sample_ms += APP_SAMPLE_PERIOD_MS;
    return 1U;
}

static int FormatFixed2(char *buffer, size_t capacity, int64_t value_x100)
{
    const uint64_t magnitude =
        (value_x100 < 0) ? (uint64_t)(-value_x100) : (uint64_t)value_x100;
    const int written = snprintf(buffer, capacity, "%s%lu.%02lu",
                                 (value_x100 < 0) ? "-" : "",
                                 (unsigned long)(magnitude / 100U),
                                 (unsigned long)(magnitude % 100U));

    return (written >= 0 && (size_t)written < capacity) ? written : -1;
}

int App_Motor_FormatCsv(const App_Motor_Sample_t *sample, char *buffer,
                        size_t capacity)
{
    char time_text[16];
#if ACTIVE_TEST_MODE == 3U || ACTIVE_TEST_MODE == 4U
    char reference_text[20];
#endif
    char rpm_text[20];
    char pwm_text[16];
#if ACTIVE_TEST_MODE == 4U
    char position_text[24];
#endif
    int written;

    if ((sample == NULL) || (buffer == NULL) || (capacity == 0U))
    {
        return -1;
    }

    if (FormatFixed2(time_text, sizeof(time_text),
                     (int64_t)(sample->elapsed_ms / 10U)) < 0 ||
        FormatFixed2(rpm_text, sizeof(rpm_text),
                     (int64_t)(sample->rpm * 100.0f)) < 0 ||
        FormatFixed2(pwm_text, sizeof(pwm_text),
                     (int64_t)(sample->pwm * 100.0f)) < 0)
    {
        return -1;
    }

#if ACTIVE_TEST_MODE == 1U || ACTIVE_TEST_MODE == 2U
    written = snprintf(buffer, capacity, "%s,%s,%s\r\n",
                       time_text, pwm_text, rpm_text);
#elif ACTIVE_TEST_MODE == 3U
    if (FormatFixed2(reference_text, sizeof(reference_text),
                     (int64_t)(sample->reference * 100.0f)) < 0)
    {
        return -1;
    }
    written = snprintf(buffer, capacity, "%s,%s,%s,%s\r\n",
                       time_text, reference_text, rpm_text, pwm_text);
#else
    if (FormatFixed2(reference_text, sizeof(reference_text),
                     (int64_t)(sample->reference * 100.0f)) < 0 ||
        FormatFixed2(position_text, sizeof(position_text),
                     (int64_t)(sample->position_deg * 100.0f)) < 0)
    {
        return -1;
    }
    written = snprintf(buffer, capacity, "%s,%s,%s,%s\r\n",
                       time_text, reference_text, position_text, pwm_text);
#endif

    return (written >= 0 && (size_t)written < capacity) ? written : -1;
}
