#ifndef APP_MOTOR_H
#define APP_MOTOR_H

#include <stdint.h>

void App_Motor_Init(void);
void App_Motor_Run(void); // Se llamará continuamente en el while(1)
void App_Motor_SetTargetRPM(int16_t target_rpm);

#endif