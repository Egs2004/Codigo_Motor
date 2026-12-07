#include "motor.h"

#include "main.h"

#include <math.h>
#include <stddef.h>

#define MOTOR_PWM_MIN_PERCENT            0.0f
#define MOTOR_PWM_MAX_PERCENT            100.0f
#define MOTOR_PWM_SCALE                  100.0f
#define MOTOR_LEGACY_SPEED_SCALE         10.0f
#define MOTOR_ENCODER_COUNTS_PER_REV     1135.0f
#define MOTOR_ENCODER_SAMPLE_SECONDS     0.01f
#define MOTOR_ENCODER_RPM_SCALE          (60.0f / MOTOR_ENCODER_SAMPLE_SECONDS)
#define MOTOR_ENCODER_RPM_FILTER_SAMPLES 5U

static TIM_HandleTypeDef *pwm_timer;
static TIM_HandleTypeDef *enc_timer;
static int32_t encoder_position;
static uint16_t encoder_position_last_counter;
static uint16_t encoder_speed_last_counter;
static uint16_t encoder_sample_last_counter;
static volatile int32_t total_counts;
static uint32_t encoder_last_time;
static int16_t encoder_count_deltas[MOTOR_ENCODER_RPM_FILTER_SAMPLES];
static uint32_t encoder_elapsed_times[MOTOR_ENCODER_RPM_FILTER_SAMPLES];
static uint8_t encoder_filter_index;
static uint8_t encoder_filter_count;
static int32_t encoder_filtered_count_sum;
static uint32_t encoder_filtered_elapsed_sum;
static float encoder_rpm;

void Motor_Init(TIM_HandleTypeDef *htim_pwm, TIM_HandleTypeDef *htim_encoder)
{
    pwm_timer = htim_pwm;
    enc_timer = htim_encoder;

    if ((pwm_timer == NULL) || (enc_timer == NULL))
    {
        Error_Handler();
    }

    if (HAL_TIM_PWM_Start(pwm_timer, TIM_CHANNEL_1) != HAL_OK ||
        HAL_TIM_PWM_Start(pwm_timer, TIM_CHANNEL_2) != HAL_OK ||
        HAL_TIM_Encoder_Start(enc_timer, TIM_CHANNEL_ALL) != HAL_OK)
    {
        Error_Handler();
    }

    Motor_ResetEncoder();
    Motor_SetPWM(0.0f);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);
}

void Motor_SetPWM(float duty_percent)
{
    uint32_t period_counts;
    uint32_t compare;
    float magnitude;

    if (pwm_timer == NULL)
    {
        Error_Handler();
    }

    if (!isfinite(duty_percent))
    {
        duty_percent = MOTOR_PWM_MIN_PERCENT;
    }

    if (duty_percent > MOTOR_PWM_MAX_PERCENT)
    {
        duty_percent = MOTOR_PWM_MAX_PERCENT;
    }
    else if (duty_percent < -MOTOR_PWM_MAX_PERCENT)
    {
        duty_percent = -MOTOR_PWM_MAX_PERCENT;
    }

    magnitude = (duty_percent < MOTOR_PWM_MIN_PERCENT) ?
                fabsf(duty_percent) : duty_percent;
    period_counts = __HAL_TIM_GET_AUTORELOAD(pwm_timer) + 1U;
    compare = (uint32_t)((magnitude * (float)period_counts) /
                         MOTOR_PWM_SCALE);

    if (duty_percent >= MOTOR_PWM_MIN_PERCENT)
    {
        __HAL_TIM_SET_COMPARE(pwm_timer, TIM_CHANNEL_1, compare);
        __HAL_TIM_SET_COMPARE(pwm_timer, TIM_CHANNEL_2, 0U);
    }
    else
    {
        __HAL_TIM_SET_COMPARE(pwm_timer, TIM_CHANNEL_1, 0U);
        __HAL_TIM_SET_COMPARE(pwm_timer, TIM_CHANNEL_2, compare);
    }
}

void Motor_SetSpeed(int16_t speed)
{
    if (speed > 1000)
    {
        speed = 1000;
    }
    else if (speed < -1000)
    {
        speed = -1000;
    }

    Motor_SetPWM((float)speed / MOTOR_LEGACY_SPEED_SCALE);
}

void Motor_Stop(void)
{
    Motor_SetPWM(0.0f);
}

int32_t Motor_GetEncoderValue(void)
{
    return (int32_t)(uint16_t)__HAL_TIM_GET_COUNTER(enc_timer);
}

int32_t Motor_GetEncoderPosition(void)
{
    const uint16_t current_counter =
        (uint16_t)__HAL_TIM_GET_COUNTER(enc_timer);
    const int16_t delta =
        (int16_t)(current_counter - encoder_position_last_counter);

    encoder_position -= delta;
    encoder_position_last_counter = current_counter;

    return encoder_position;
}

void Motor_ResetEncoder(void)
{
    const uint32_t current_time = HAL_GetTick();
    const uint32_t interrupt_state = __get_PRIMASK();
    __disable_irq();

    if (enc_timer != NULL)
    {
        __HAL_TIM_SET_COUNTER(enc_timer, 0U);
    }
    encoder_position_last_counter = 0U;
    encoder_speed_last_counter = 0U;
    encoder_sample_last_counter = 0U;
    encoder_position = 0;
    total_counts = 0;
    encoder_last_time = current_time;
    encoder_filter_index = 0U;
    encoder_filter_count = 0U;
    encoder_filtered_count_sum = 0;
    encoder_filtered_elapsed_sum = 0U;
    for (uint8_t i = 0U; i < MOTOR_ENCODER_RPM_FILTER_SAMPLES; i++)
    {
        encoder_count_deltas[i] = 0;
        encoder_elapsed_times[i] = 0U;
    }
    encoder_rpm = 0.0f;

    __set_PRIMASK(interrupt_state);
}

void Motor_GetEncoderSample(Motor_EncoderSample_t *sample)
{
    uint16_t current_counter;
    int16_t raw_delta_counts;
    int32_t delta_counts;
    int32_t current_total_counts;
    uint32_t interrupt_state;

    if ((sample == NULL) || (enc_timer == NULL))
    {
        return;
    }

    interrupt_state = __get_PRIMASK();
    __disable_irq();
    current_counter = (uint16_t)__HAL_TIM_GET_COUNTER(enc_timer);
    raw_delta_counts =
        (int16_t)(current_counter - encoder_sample_last_counter);
    encoder_sample_last_counter = current_counter;

    /* Forward PWM (TIM3 CH1) counts downward on this encoder wiring. */
    delta_counts = -(int32_t)raw_delta_counts;
    total_counts += delta_counts;
    current_total_counts = total_counts;
    __set_PRIMASK(interrupt_state);

    sample->delta_counts = delta_counts;
    sample->total_counts = current_total_counts;
    sample->rpm = ((float)delta_counts / MOTOR_ENCODER_COUNTS_PER_REV) *
                  MOTOR_ENCODER_RPM_SCALE;
    sample->position_deg =
        ((float)current_total_counts / MOTOR_ENCODER_COUNTS_PER_REV) *
        360.0f;
}

void Motor_UpdateEncoderRPM(void)
{
    const uint32_t current_time = HAL_GetTick();
    const uint32_t elapsed_ms = current_time - encoder_last_time;
    const uint16_t current_counter =
        (uint16_t)__HAL_TIM_GET_COUNTER(enc_timer);
    const int16_t count_delta =
        (int16_t)(current_counter - encoder_speed_last_counter);

    if (elapsed_ms == 0U)
    {
        return;
    }

    if (encoder_filter_count == MOTOR_ENCODER_RPM_FILTER_SAMPLES)
    {
        encoder_filtered_count_sum -=
            encoder_count_deltas[encoder_filter_index];
        encoder_filtered_elapsed_sum -=
            encoder_elapsed_times[encoder_filter_index];
    }
    else
    {
        encoder_filter_count++;
    }

    encoder_count_deltas[encoder_filter_index] = count_delta;
    encoder_elapsed_times[encoder_filter_index] = elapsed_ms;
    encoder_filtered_count_sum += count_delta;
    encoder_filtered_elapsed_sum += elapsed_ms;
    encoder_filter_index =
        (uint8_t)((encoder_filter_index + 1U) %
                  MOTOR_ENCODER_RPM_FILTER_SAMPLES);

    encoder_rpm = (-(float)encoder_filtered_count_sum * 60000.0f) /
                  ((float)encoder_filtered_elapsed_sum *
                   MOTOR_ENCODER_COUNTS_PER_REV);
    encoder_speed_last_counter = current_counter;
    encoder_last_time = current_time;
}

float Motor_GetEncoderRPM(void)
{
    return encoder_rpm;
}
