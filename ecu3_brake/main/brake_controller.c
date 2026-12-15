/*
 * brake_controller.c
 *
 * Controlador da ECU 3. Política de falha (documentada):
 *   - Perda de comunicação com a ECU2 (timeout/alive travado) -> FAULT e
 *     desabilitação controlada dos motores. NÃO é interpretada como
 *     solicitação válida de frenagem.
 *   - Comando com validity=FAULT ou desaceleração fora dos limites -> ignorado.
 *   - E-STOP (botão) -> FAULT imediato.
 *   - Recuperação de FAULT: comando válido da ECU2 + E-STOP solto + botão START.
 */

#include <string.h>
#include "brake_controller.h"
#include "motor_driver.h"
#include "esp_log.h"

#define TAG "brake_ctl"

static int16_t clamp_i16(float v)
{
    if (v > 32767.0f) {
        return 32767;
    }
    if (v < -32768.0f) {
        return -32768;
    }
    return (int16_t)v;
}

void brake_controller_init(brake_controller_t *c)
{
    memset(c, 0, sizeof(*c));
    c->state = DRIVE_STATE_IDLE;
    c->drive_enabled = false;
    c->fault = false;
    brake_model_init(&c->model);
    /* Relação PWM->velocidade consistente com o cruzeiro (PROVISÓRIO). */
    c->model.cfg.pwm_to_speed_k = AEB_CRUISE_SPEED_MPS / AEB_CRUISE_PWM_PCT;
    c->last_tick_us = 0;
}

void brake_controller_rx_command(brake_controller_t *c, const aeb_msg_brake_command_t *msg, int64_t now_us)
{
    uint8_t alive = aeb_alive_get(msg->alive);

    if (c->cmd_last_us != 0 && alive == c->cmd_alive) {
        if (c->cmd_alive_same < UINT8_MAX) {
            c->cmd_alive_same++; /* satura: não pode voltar a 0 e "destravar" */
        }
    } else {
        c->cmd_alive_same = 0;
    }
    c->cmd_alive = alive;

    bool alive_ok = (c->cmd_alive_same < AEB_ALIVE_STUCK_LIMIT);
    bool validity_ok = (msg->validity == AEB_CMD_VALIDITY_OK);
    bool limits_ok = (msg->req_decel_raw != INT16_MIN && msg->req_decel_raw != INT16_MAX);

    if (!alive_ok || !validity_ok || !limits_ok) {
        return; /* comando não utilizável; timeout em tick() tratará. */
    }

    c->cmd_valid = true;
    c->cmd_last_us = now_us;
    c->brake_request = (msg->flags & AEB_BRAKE_FLAG_REQUEST) != 0;
    c->req_decel_mps2 = msg->req_decel_raw * AEB_DECEL_SCALE_MPS2;
}

void brake_controller_signal_start(brake_controller_t *c)
{
    c->start_pressed = true;
}

void brake_controller_signal_estop(brake_controller_t *c)
{
    c->estop_pressed = true;
}

void brake_controller_set_estop_held(brake_controller_t *c, bool held)
{
    c->estop_held = held;
}

void brake_controller_tick(brake_controller_t *c, int64_t now_us)
{
    float dt_s = (c->last_tick_us == 0) ? 0.01f : ((now_us - c->last_tick_us) / 1e6f);
    c->last_tick_us = now_us;

    bool ecu2_fresh = (c->cmd_last_us != 0) && ((now_us - c->cmd_last_us) <= AEB_ECU2_TIMEOUT_US);
    bool ecu2_stale = (c->cmd_alive_same >= AEB_ALIVE_STUCK_LIMIT);

    /* ---- Entrada em FAULT ---- */
    if (c->estop_pressed || (c->estop_held && !c->fault)) {
        c->estop_pressed = false;
        c->fault = true;
        c->drive_enabled = false;
        c->state = DRIVE_STATE_FAULT;
        motor_driver_emergency_stop();
        ESP_LOGW(TAG, "E-STOP: motores desabilitados");
    }

    if (!c->fault && ((c->cmd_last_us != 0 && !ecu2_fresh) || ecu2_stale)) {
        c->fault = true;
        c->drive_enabled = false;
        c->state = DRIVE_STATE_FAULT;
        motor_driver_emergency_stop();
        ESP_LOGW(TAG, "FAULT: perda de comunicação com a ECU2 (timeout/alive)");
    }

    if (c->fault) {
        if (ecu2_fresh && !ecu2_stale && !c->estop_held && c->start_pressed) {
            c->fault = false;
            c->start_pressed = false;
            c->drive_enabled = false;
            c->state = DRIVE_STATE_IDLE;
            motor_driver_clear_fault();
            ESP_LOGI(TAG, "recuperado de FAULT -> IDLE");
        } else {
            c->start_pressed = false; /* consome o pulso */
            brake_model_update(&c->model, 0.0f, dt_s);
            return;
        }
    }

    /* ---- Botão START (liga/desliga o acionamento) ---- */
    if (c->start_pressed) {
        c->start_pressed = false;
        if (c->drive_enabled) {
            c->drive_enabled = false;
            c->state = DRIVE_STATE_IDLE;
            ESP_LOGI(TAG, "START: parar (IDLE)");
        } else if (ecu2_fresh) {
            c->drive_enabled = true;
            ESP_LOGI(TAG, "START: iniciar acionamento");
        }
    }

    /* ---- Sem acionamento: força IDLE e motores parados ---- */
    if (!c->drive_enabled) {
        if (c->state != DRIVE_STATE_IDLE) {
            c->state = DRIVE_STATE_IDLE;
        }
        motor_driver_set_target(0, 0);
        motor_driver_update();
        brake_model_update(&c->model, 0.0f, dt_s);
        return;
    }

    /* ---- Máquina de estados de acionamento ---- */
    int8_t target = 0;
    switch (c->state) {
    case DRIVE_STATE_IDLE:
        c->state = DRIVE_STATE_ACCELERATING;
        target = AEB_CRUISE_PWM_PCT;
        break;

    case DRIVE_STATE_ACCELERATING:
        if (c->brake_request) {
            c->state = DRIVE_STATE_BRAKING;
            target = 0;
        } else {
            target = AEB_CRUISE_PWM_PCT;
            if (c->model.speed_mps >= AEB_CRUISE_SPEED_MPS) {
                c->state = DRIVE_STATE_RUNNING;
            }
        }
        break;

    case DRIVE_STATE_RUNNING:
        if (c->brake_request) {
            c->state = DRIVE_STATE_BRAKING;
            target = 0;
        } else {
            target = AEB_CRUISE_PWM_PCT;
        }
        break;

    case DRIVE_STATE_BRAKING:
        target = 0;
        if (c->model.speed_mps <= AEB_STOP_SPEED_MPS) {
            c->state = DRIVE_STATE_STOPPED;
            ESP_LOGI(TAG, "frenagem concluída -> STOPPED");
        }
        break;

    case DRIVE_STATE_STOPPED:
        target = 0;
        if (!c->brake_request) {
            c->state = DRIVE_STATE_RELEASE;
        }
        break;

    case DRIVE_STATE_RELEASE:
        c->state = DRIVE_STATE_ACCELERATING;
        target = AEB_CRUISE_PWM_PCT;
        break;

    default:
        target = 0;
        break;
    }

    /* Aplica comando sincronizado aos dois motores e avança a rampa. */
    motor_driver_set_target(target, target);
    motor_driver_update();

    /* Atualiza o modelo com o PWM médio efetivamente aplicado. */
    int8_t pl = motor_driver_get_pwm(MOTOR_LEFT);
    int8_t pr = motor_driver_get_pwm(MOTOR_RIGHT);
    float avg_pwm = (pl + pr) / 2.0f;
    brake_model_update(&c->model, avg_pwm, dt_s);
}

void brake_controller_get_brake_status(brake_controller_t *c, aeb_msg_brake_status_t *out)
{
    memset(out, 0, sizeof(*out));

    switch (c->state) {
    case DRIVE_STATE_BRAKING:
        out->brake_state = BRAKE_STATE_APPLYING;
        break;
    case DRIVE_STATE_STOPPED:
        out->brake_state = BRAKE_STATE_HOLDING;
        break;
    case DRIVE_STATE_FAULT:
        out->brake_state = BRAKE_STATE_FAULT;
        break;
    default:
        out->brake_state = BRAKE_STATE_IDLE;
        break;
    }

    float eff = c->model.eff_decel_mps2;
    if (eff < 0.0f) {
        eff = 0.0f;
    }
    out->eff_decel_raw = clamp_i16(eff / AEB_DECEL_SCALE_MPS2);

    float speed_kph = c->model.speed_mps * 3.6f;
    out->speed_raw = clamp_i16(speed_kph / AEB_SPEED_SCALE_KPH);

    out->validity = c->fault ? AEB_CMD_VALIDITY_FAULT : AEB_CMD_VALIDITY_OK;
}

void brake_controller_get_brake_diag(brake_controller_t *c, aeb_msg_brake_diag_t *out)
{
    memset(out, 0, sizeof(*out));

    int8_t pl = motor_driver_get_pwm(MOTOR_LEFT);
    int8_t pr = motor_driver_get_pwm(MOTOR_RIGHT);
    out->pwm_left  = (uint8_t)(pl < 0 ? -pl : pl);
    out->pwm_right = (uint8_t)(pr < 0 ? -pr : pr);

    out->motor_state_left  = (uint8_t)motor_driver_get_state(MOTOR_LEFT);
    out->motor_state_right = (uint8_t)motor_driver_get_state(MOTOR_RIGHT);

    out->validity = c->fault ? AEB_CMD_VALIDITY_FAULT : AEB_CMD_VALIDITY_OK;
}

drive_state_t brake_controller_get_state(const brake_controller_t *c)
{
    return c->state;
}
