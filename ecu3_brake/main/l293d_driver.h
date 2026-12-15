/*
 * l293d_driver.h
 *
 * Driver de baixo nível da ponte H L293D (2 motores DC).
 * Usa GPIO para as entradas de direção (IN1..IN4) e LEDC para os PWMs de
 * habilitação (EN1,2 e EN3,4).
 */

#ifndef L293D_DRIVER_H
#define L293D_DRIVER_H

#include <stdint.h>
#include "esp_err.h"

typedef enum {
    L293D_MOTOR_LEFT = 0,
    L293D_MOTOR_RIGHT,
    L293D_MOTOR_COUNT,
} l293d_motor_t;

typedef enum {
    L293D_DIR_FORWARD = 0,  /* IN1=1, IN2=0 */
    L293D_DIR_REVERSE,      /* IN1=0, IN2=1 */
    L293D_DIR_BRAKE,        /* IN1=1, IN2=1 (frenagem dinâmica, opcional) */
    L293D_DIR_COAST,        /* IN1=0, IN2=0 (roda livre) */
} l293d_dir_t;

/* Resolução do PWM (LEDC 10 bits). duty em 0..L293D_DUTY_MAX. */
#define L293D_DUTY_MAX 1023U

/* Inicializa GPIOs de direção e canais LEDC de PWM. */
esp_err_t l293d_init(void);

/* Configura direção + duty (0..L293D_DUTY_MAX) de um motor. */
esp_err_t l293d_motor_set(l293d_motor_t motor, l293d_dir_t dir, uint32_t duty);

/* Para um motor (duty=0, coast). */
esp_err_t l293d_motor_stop(l293d_motor_t motor);

/* Desabilita os dois motores (entradas baixas + duty 0). */
void l293d_disable(void);

#endif /* L293D_DRIVER_H */
