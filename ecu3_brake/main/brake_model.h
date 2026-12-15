/*
 * brake_model.h
 *
 * Modelo matemático de movimento longitudinal do carrinho (MALHA ABERTA, sem
 * encoder). Módulo PURO (testável em host).
 *
 * A velocidade é ESTIMADA a partir do PWM aplicado (relação PWM->velocidade
 * configurável para calibração experimental) com uma dinâmica de 1ª ordem
 * (constante de tempo tau_s) que simula a inércia do carrinho.
 *
 *   v(t+dt) = v(t) + (v_alvo - v(t)) * min(1, dt/tau)
 *   v_alvo   = pwm_pct * pwm_to_speed_k
 *
 * A desaceleração efetiva é estimada por:  a = (v_prev - v) / dt
 * (positiva quando reduzindo a velocidade).
 */

#ifndef BRAKE_MODEL_H
#define BRAKE_MODEL_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    float pwm_to_speed_k;  /* (m/s) por % de PWM  (ex.: 0.0083 => 60% = 0,5 m/s) */
    float tau_s;           /* constante de tempo da resposta de velocidade (s)   */
} brake_model_config_t;

typedef struct {
    brake_model_config_t cfg;
    float speed_mps;
    float prev_speed_mps;
    float eff_decel_mps2;
} brake_model_t;

void brake_model_init(brake_model_t *m);

/* Atualiza a velocidade estimada a partir do PWM médio (0..100 %) e dt. */
void brake_model_update(brake_model_t *m, float avg_pwm_pct, float dt_s);

float brake_model_get_speed_mps(const brake_model_t *m);
float brake_model_get_eff_decel_mps2(const brake_model_t *m);

#endif /* BRAKE_MODEL_H */
