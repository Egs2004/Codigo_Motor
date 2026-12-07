#ifndef APP_MOTOR_H
#define APP_MOTOR_H

#include <stddef.h>
#include <stdint.h>

#ifndef ACTIVE_TEST_MODE
#define ACTIVE_TEST_MODE 2U
#endif

typedef struct
{
    uint32_t elapsed_ms;
    float reference;
    float pwm;
    float rpm;
    float position_deg;
    int32_t total_counts;
} App_Motor_Sample_t;

void App_Motor_Init(void);
uint8_t App_Motor_Run(App_Motor_Sample_t *sample);
const char *App_Motor_GetCsvHeader(void);
int App_Motor_FormatCsv(const App_Motor_Sample_t *sample, char *buffer,
                        size_t capacity);

#endif