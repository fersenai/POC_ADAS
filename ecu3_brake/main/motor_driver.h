/*
 * motor_driver.h
 *
 * Controle dos dois motores DC (sobre o l293d_driver).
 *
 * Responsabilidades:
 *   - velocidade/sentido por motor (comando -100..+100 % PWM);
 *   - rampa progressiva de aceleração/desaceleração (slew rate);
 *   - comando sincronizado dos dois motores;
 *   - estado de cada motor;
 *   - parada imediata / emergencial.
 *
 * Sem encoders: controle em MALHA ABERTA. Motores DC "idênticos" não têm a
 * mesma velocidade exata para o mesmo PWM — esta limitação está documentada e
 * interfaces para futura integração de encoders podem ser adicionadas.
 */

#ifndef MOTOR_DRIVER_H
#define MOTOR_DRIVER_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "aeb_types.h"

typedef enum {
    MOTOR_LEFT = 0,
    MOTOR_RIGHT,
    MOTOR_COUNT,
} motor_t;

/* Slew rate (PROVISÓRIO): % de PWM por tick do laço de controle. */
#define MOTOR_SLEW_ACCEL_PCT 5
#define MOTOR_SLEW_DECEL_PCT 10

esp_err_t motor_driver_init(void);

/* Define o alvo por motor (-100..+100 %; sinal = sentido). */
void motor_driver_set_target(int8_t left_pct, int8_t right_pct);

/* Aplica a rampa em direção ao alvo (chamar a cada tick do laço). */
void motor_driver_update(void);

/* Parada imediata (coast) sem rampa. */
void motor_driver_stop(void);

/* Desabilita os motores (uso emergencial/FAULT). */
void motor_driver_emergency_stop(void);

/* Limpa a condição de falha e reabilita os motores (recuperação de FAULT). */
void motor_driver_clear_fault(void);

int8_t motor_driver_get_pwm(motor_t motor);
motor_state_t motor_driver_get_state(motor_t motor);

#endif /* MOTOR_DRIVER_H */
