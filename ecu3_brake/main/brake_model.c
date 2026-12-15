/*
 * brake_model.c
 *
 * Modelo de movimento longitudinal (malha aberta). Módulo PURO.
 */

#include "brake_model.h"

void brake_model_init(brake_model_t *m)
{
    m->cfg.pwm_to_speed_k = 0.00833f; /* PROVISÓRIO: calibrar experimentalmente */
    m->cfg.tau_s = 0.3f;              /* PROVISÓRIO: inércia equivalente */
    m->speed_mps = 0.0f;
    m->prev_speed_mps = 0.0f;
    m->eff_decel_mps2 = 0.0f;
}

void brake_model_update(brake_model_t *m, float avg_pwm_pct, float dt_s)
{
    if (avg_pwm_pct < 0.0f) {
        avg_pwm_pct = 0.0f;
    }
    if (avg_pwm_pct > 100.0f) {
        avg_pwm_pct = 100.0f;
    }

    float target_speed = avg_pwm_pct * m->cfg.pwm_to_speed_k;

    float alpha = dt_s / m->cfg.tau_s;
    if (alpha > 1.0f) {
        alpha = 1.0f;
    }
    if (alpha < 0.0f) {
        alpha = 0.0f;
    }

    m->prev_speed_mps = m->speed_mps;
    m->speed_mps += (target_speed - m->speed_mps) * alpha;

    if (dt_s > 1e-3f) {
        m->eff_decel_mps2 = (m->prev_speed_mps - m->speed_mps) / dt_s;
    } else {
        m->eff_decel_mps2 = 0.0f;
    }
}

float brake_model_get_speed_mps(const brake_model_t *m)
{
    return m->speed_mps;
}

float brake_model_get_eff_decel_mps2(const brake_model_t *m)
{
    return m->eff_decel_mps2;
}
