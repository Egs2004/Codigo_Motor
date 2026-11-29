#include "app_motor.h"
#include "motor.h"
#include "pi.h"
#include "stm32f1xx_hal.h"

#define APP_MOTOR_CONTROL_PERIOD_MS 10U
#define APP_MOTOR_RAMP_RATE_RPM_PER_SECOND 100.0f
#define APP_MOTOR_ZERO_SPEED_THRESHOLD_RPM 5.0f

static PI_Controller_t speed_controller;
static volatile int16_t target_rpm;
static float ramped_target_rpm;
static int8_t previous_direction;
static uint32_t last_control_time;

static float App_MoveToward(float current, float target, float max_step)
{
    if (current < target)
    {
        const float next = current + max_step;
        return (next > target) ? target : next;
    }

    if (current > target)
    {
        const float next = current - max_step;
        return (next < target) ? target : next;
    }

    return current;
}

void App_Motor_Init(void)
{
    PI_Init(&speed_controller);
    target_rpm = 0;
    ramped_target_rpm = 0.0f;
    previous_direction = 0;
    last_control_time = HAL_GetTick();
}

void App_Motor_SetTargetRPM(int16_t rpm)
{
    target_rpm = rpm;
}

void App_Motor_Run(void)
{
    const uint32_t current_time = HAL_GetTick();
    if (current_time - last_control_time < APP_MOTOR_CONTROL_PERIOD_MS)
    {
        return;
    }

    last_control_time = current_time;
    Motor_UpdateEncoderRPM();

    const int16_t command_rpm = target_rpm;
    const int8_t command_direction =
        (command_rpm < 0) ? -1 : ((command_rpm > 0) ? 1 : 0);
    const int8_t ramp_direction =
        (ramped_target_rpm < 0.0f) ? -1 :
        ((ramped_target_rpm > 0.0f) ? 1 : 0);
    const float max_ramp_step =
        APP_MOTOR_RAMP_RATE_RPM_PER_SECOND *
        ((float)APP_MOTOR_CONTROL_PERIOD_MS / 1000.0f);

    if (ramp_direction != 0 && command_direction != ramp_direction)
    {
        ramped_target_rpm = App_MoveToward(ramped_target_rpm, 0.0f,
                                           max_ramp_step);
    }
    else if (ramp_direction != 0)
    {
        ramped_target_rpm = App_MoveToward(ramped_target_rpm,
                                           (float)command_rpm,
                                           max_ramp_step);
    }
    else if (command_direction != 0)
    {
        float measured_speed = Motor_GetEncoderRPM();
        if (measured_speed < 0.0f)
        {
            measured_speed = -measured_speed;
        }

        if (measured_speed > APP_MOTOR_ZERO_SPEED_THRESHOLD_RPM)
        {
            PI_Reset(&speed_controller);
            previous_direction = 0;
            Motor_Stop();
            return;
        }

        const float target_speed =
            (command_rpm < 0) ? -(float)command_rpm : (float)command_rpm;
        const float ramped_speed =
            (target_speed < max_ramp_step) ? target_speed : max_ramp_step;
        ramped_target_rpm = (float)command_direction * ramped_speed;
    }

    if (ramped_target_rpm == 0.0f)
    {
        PI_Reset(&speed_controller);
        previous_direction = 0;
        Motor_Stop();
        return;
    }

    const int8_t direction = (ramped_target_rpm < 0.0f) ? -1 : 1;
    if (direction != previous_direction)
    {
        PI_Reset(&speed_controller);
        previous_direction = direction;
    }

    const float setpoint_rpm =
        (ramped_target_rpm < 0.0f) ? -ramped_target_rpm : ramped_target_rpm;
    const float measured_rpm =
        (float)direction * Motor_GetEncoderRPM();
    const int16_t pwm = PI_Update(&speed_controller, setpoint_rpm, measured_rpm);

    Motor_SetSpeed((int16_t)(direction * pwm));
}