#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>
#include "stm32f1xx_hal.h"

typedef struct
{
    int32_t delta_counts;
    int32_t total_counts;
    float rpm;
    float position_deg;
} Motor_EncoderSample_t;

void Motor_Init(TIM_HandleTypeDef *htim_pwm, TIM_HandleTypeDef *htim_encoder);
void Motor_SetPWM(float duty_percent);
void Motor_SetSpeed(int16_t speed);
void Motor_Stop(void);
int32_t Motor_GetEncoderValue(void);
int32_t Motor_GetEncoderPosition(void);
void Motor_ResetEncoder(void);
void Motor_UpdateEncoderRPM(void);
float Motor_GetEncoderRPM(void);
void Motor_GetEncoderSample(Motor_EncoderSample_t *sample);

#endif