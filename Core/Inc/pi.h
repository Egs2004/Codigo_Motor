#ifndef PI_H
#define PI_H

#include <stdint.h>

typedef struct {
    float previous_error;
    float output;
} PI_Controller_t;

// Inicializa el controlador con salida y error previos en cero.
void PI_Init(PI_Controller_t *pi);

// Reinicia la salida y el error anterior.
void PI_Reset(PI_Controller_t *pi);

// Ejecutar cada 10 ms. Devuelve PWM de 0 a 1000 (0% a 100%); la dirección
// del motor debe seleccionarse por separado.
int16_t PI_Update(PI_Controller_t *pi, float setpoint_rpm, float measured_rpm);

#endif /* PI_H */
