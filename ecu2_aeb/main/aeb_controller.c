/*
 * aeb_controller.c
 *
 * Controlador da ECU 2 (AEB Controller). Módulo PURO (portável para host).
 *
 * Política de falha:
 *   - Timeout da ECU1 (sem dados utilizáveis por AEB_ECU1_TIMEOUT_US) -> FAULT.
 *     Ausência de dados NÃO é interpretada como ausência de risco.
 *   - Alive counter travado (AEB_ALIVE_STUCK_LIMIT msgs) -> dados obsoletos.
 *   - Timeout da ECU3 durante BRAKING -> FAULT (não é possível confirmar a
 *     frenagem). O "latch" só é limpo quando a ECU3 volta a responder.
 *   - Medição com validity INVALID/SENSOR_ERROR ou valores saturados -> não
 *     utilizável (o timeout subsequente leva a FAULT).
 *   - validity OUT_OF_RANGE -> "sem obstáculo" (seguro), distância = far,
 *     velocidade relativa = 0.
 */

#include <string.h>
#include "aeb_controller.h"

void aeb_controller_init(aeb_controller_t *c)
{
    memset(c, 0, sizeof(*c));
    aeb_logic_init(&c->logic);
}

void aeb_controller_rx_distance(aeb_controller_t *c, const aeb_msg_distance_t *msg, int64_t now_us)
{
    uint8_t alive = aeb_alive_get(msg->alive);

    /* Rastreia o alive counter em TODO o tráfego (detecta transmissor congelado). */
    if (c->ecu1_has_data && alive == c->ecu1_alive) {
        if (c->ecu1_alive_same < UINT8_MAX) {
            c->ecu1_alive_same++; /* satura: não pode voltar a 0 e "destravar" */
        }
    } else {
        c->ecu1_alive_same = 0;
    }
    c->ecu1_alive = alive;
    c->ecu1_stale = (c->ecu1_alive_same >= AEB_ALIVE_STUCK_LIMIT);

    /* Valores fora dos limites representáveis (saturação) -> não utilizável. */
    bool limits_ok = (msg->distance_m_raw != UINT16_MAX) &&
                     (msg->rel_vel_raw != INT16_MIN && msg->rel_vel_raw != INT16_MAX);

    bool validity_ok   = (msg->validity == 0x00);                        /* medição válida */
    bool out_of_range  = (msg->validity == AEB_VALIDITY_OUT_OF_RANGE);   /* sem obstáculo */

    if (c->ecu1_stale || !limits_ok || !(validity_ok || out_of_range)) {
        return; /* amostra não utilizável; o timeout em run() tratará. */
    }

    c->ecu1_has_data = true;
    c->ecu1_last_us = now_us;

    if (validity_ok) {
        c->distance_m   = msg->distance_m_raw * AEB_DIST_SCALE_M;
        c->rel_vel_mps  = msg->rel_vel_raw * AEB_REL_VEL_SCALE_MPS;
    } else {
        /* OUT_OF_RANGE: sem obstáculo à vista -> seguro. */
        c->distance_m   = AEB_NO_OBSTACLE_DISTANCE_M;
        c->rel_vel_mps  = 0.0f;
    }
}

void aeb_controller_rx_brake_status(aeb_controller_t *c, const aeb_msg_brake_status_t *msg, int64_t now_us)
{
    c->ecu3_has_data = true;
    c->ecu3_last_us = now_us;
    c->ecu3_alive = aeb_alive_get(msg->alive);
    c->ecu3_brake_state = msg->brake_state;
    c->ecu3_eff_decel_mps2 = msg->eff_decel_raw * AEB_DECEL_SCALE_MPS2;
    c->ecu3_speed_kph = msg->speed_raw * AEB_SPEED_SCALE_KPH;
}

void aeb_controller_run(aeb_controller_t *c, int64_t now_us)
{
    c->faults = AEB_FAULT_NONE;

    bool ecu1_fresh = c->ecu1_has_data && ((now_us - c->ecu1_last_us) <= AEB_ECU1_TIMEOUT_US);
    if (c->ecu1_has_data && !ecu1_fresh) {
        c->faults |= AEB_FAULT_ECU1_TIMEOUT;
    }
    if (c->ecu1_stale) {
        c->faults |= AEB_FAULT_ECU1_STALE;
    }

    bool ecu3_fresh = c->ecu3_has_data && ((now_us - c->ecu3_last_us) <= AEB_ECU3_TIMEOUT_US);

    /* ECU3: latch de falha durante BRAKING. */
    if (c->logic.state == AEB_STATE_BRAKING && !ecu3_fresh) {
        c->ecu3_latch_fault = true;
    }
    if (c->ecu3_latch_fault && ecu3_fresh) {
        c->ecu3_latch_fault = false;
    }
    if (c->ecu3_latch_fault) {
        c->faults |= AEB_FAULT_ECU3_TIMEOUT;
    }

    bool input_valid = ecu1_fresh && !c->ecu3_latch_fault;
    aeb_logic_update(&c->logic, c->distance_m, c->rel_vel_mps, input_valid);
}

void aeb_controller_get_brake_command(aeb_controller_t *c, aeb_msg_brake_command_t *out)
{
    memset(out, 0, sizeof(*out));

    out->aeb_state = (uint8_t)c->logic.state;
    out->flags = c->logic.decision.brake_request ? AEB_BRAKE_FLAG_REQUEST : 0;

    float decel = c->logic.decision.req_decel_mps2;
    int32_t raw = (int32_t)(decel / AEB_DECEL_SCALE_MPS2 + 0.5f);
    if (raw > INT16_MAX) {
        raw = INT16_MAX;
    }
    out->req_decel_raw = (int16_t)raw;

    out->validity = (c->logic.state == AEB_STATE_FAULT) ? AEB_CMD_VALIDITY_FAULT
                                                        : AEB_CMD_VALIDITY_OK;
}

void aeb_controller_get_aeb_status(aeb_controller_t *c, aeb_msg_aeb_status_t *out)
{
    memset(out, 0, sizeof(*out));
    out->state = (uint8_t)c->logic.state;
}

aeb_state_t aeb_controller_get_state(const aeb_controller_t *c)
{
    return c->logic.state;
}

const aeb_decision_t *aeb_controller_get_decision(const aeb_controller_t *c)
{
    return aeb_logic_get_decision(&c->logic);
}

uint32_t aeb_controller_get_faults(const aeb_controller_t *c)
{
    return c->faults;
}
