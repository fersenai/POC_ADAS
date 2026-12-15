/*
 * aeb_logic.c
 *
 * Lógica de decisão do AEB: máquina de estados + cálculo de TTC + risco.
 * Módulo PURO (portável para host).
 */

#include "aeb_logic.h"

void aeb_logic_init(aeb_logic_t *l)
{
    l->state = AEB_STATE_INACTIVE;
    l->decision.ttc_s = AEB_TTC_NONE;
    l->decision.brake_request = false;
    l->decision.req_decel_mps2 = 0.0f;
    l->last_distance_m = 0.0f;
    l->last_rel_vel_mps = 0.0f;
    l->good_streak = 0;
    l->bad_streak = 0;
}

static void reset_decision(aeb_logic_t *l)
{
    l->decision.ttc_s = AEB_TTC_NONE;
    l->decision.brake_request = false;
    l->decision.req_decel_mps2 = 0.0f;
}

void aeb_logic_update(aeb_logic_t *l, float distance_m, float rel_vel_mps, bool input_valid)
{
    if (input_valid) {
        l->good_streak++;
        l->bad_streak = 0;
    } else {
        l->bad_streak++;
        l->good_streak = 0;
    }

    /* ---- Ausência de dados confiáveis -> FAULT (não é "sem risco"). ---- */
    if (!input_valid) {
        if (l->state != AEB_STATE_INACTIVE) {
            l->state = AEB_STATE_FAULT;
        }
        reset_decision(l);
        return;
    }

    /* ---- Recuperação de FAULT: exige N ticks válidos (debounce). ---- */
    if (l->state == AEB_STATE_FAULT) {
        if (l->good_streak >= AEB_FAULT_RECOVER_SAMPLES) {
            l->state = AEB_STATE_MONITORING;
        } else {
            reset_decision(l);
            return;
        }
    }

    if (l->state == AEB_STATE_INACTIVE) {
        l->state = AEB_STATE_MONITORING;
    }

    /* ---- Avaliação de risco. ---- */
    bool approaching = (rel_vel_mps > AEB_MIN_REL_VEL_TTC_MPS);
    float ttc_s = approaching ? (distance_m / rel_vel_mps) : AEB_TTC_NONE;

    bool risk_warning = approaching &&
                        (ttc_s < AEB_TTC_WARNING_S || distance_m < AEB_DIST_WARNING_M);
    bool risk_braking = approaching &&
                        (ttc_s < AEB_TTC_BRAKING_S || distance_m < AEB_DIST_BRAKING_M);

    switch (l->state) {
    case AEB_STATE_MONITORING:
        if (risk_braking) {
            l->state = AEB_STATE_BRAKING;
        } else if (risk_warning) {
            l->state = AEB_STATE_WARNING;
        }
        break;

    case AEB_STATE_WARNING:
        if (risk_braking) {
            l->state = AEB_STATE_BRAKING;
        } else if (!risk_warning &&
                   distance_m > AEB_DIST_WARNING_M * AEB_HYSTERESIS_FACTOR) {
            l->state = AEB_STATE_MONITORING; /* risco removido (histerese) */
        }
        break;

    case AEB_STATE_BRAKING:
        /* Mantém BRAKING até o risco ser totalmente removido (histerese).
         * Parar perto do obstáculo (v_rel ~ 0) NÃO libera o freio: a
         * distância precisa sair da zona de frenagem com folga. */
        if (distance_m > AEB_DIST_BRAKING_M * AEB_HYSTERESIS_FACTOR &&
            (!approaching || ttc_s > AEB_TTC_BRAKING_S * AEB_HYSTERESIS_FACTOR)) {
            l->state = AEB_STATE_MONITORING;
        }
        break;

    default:
        break;
    }

    l->decision.ttc_s = ttc_s;
    l->decision.brake_request = (l->state == AEB_STATE_BRAKING);
    l->decision.req_decel_mps2 = (l->state == AEB_STATE_BRAKING) ? AEB_REQ_DECEL_MPS2 : 0.0f;

    l->last_distance_m = distance_m;
    l->last_rel_vel_mps = rel_vel_mps;
}

aeb_state_t aeb_logic_get_state(const aeb_logic_t *l)
{
    return l->state;
}

const aeb_decision_t *aeb_logic_get_decision(const aeb_logic_t *l)
{
    return &l->decision;
}
