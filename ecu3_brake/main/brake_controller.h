/*
 * brake_controller.h
 *
 * Controlador da ECU 3 (Brake Controller): orquestra a máquina de estados de
 * acionamento, o controle dos motores (motor_driver) e o modelo de velocidade
 * (brake_model), a partir dos comandos CAN recebidos da ECU 2.
 *
 * Máquina de estados: IDLE -> ACCELERATING -> RUNNING -> BRAKING -> STOPPED
 * -> RELEASE -> (ACCELERATING), mais FAULT.
 */

#ifndef BRAKE_CONTROLLER_H
#define BRAKE_CONTROLLER_H

#include <stdint.h>
#include <stdbool.h>
#include "aeb_types.h"
#include "aeb_messages.h"
#include "brake_model.h"

/* ============================================================================
 * PARÂMETROS DE CONTROLE (PROVISÓRIOS)
 * ========================================================================== */
#define AEB_ECU2_TIMEOUT_US    (200 * 1000)  /* sem comando válido da ECU2 */
#define AEB_ALIVE_STUCK_LIMIT  5             /* comandos com alive travado  */
#define AEB_CRUISE_PWM_PCT     60            /* PWM de cruzeiro (%)         */
#define AEB_CRUISE_SPEED_MPS   0.5f          /* velocidade de cruzeiro (m/s) */
#define AEB_STOP_SPEED_MPS     0.01f         /* limiar de "parado" (m/s)    */

typedef struct {
    /* entrada CAN (ECU2) */
    bool    cmd_valid;
    bool    brake_request;
    float   req_decel_mps2;
    int64_t cmd_last_us;
    uint8_t cmd_alive;
    uint8_t cmd_alive_same;

    /* botões (pulsos setados pelo main) */
    bool    start_pressed;
    bool    estop_pressed;
    bool    estop_held;      /* nível atual do E-STOP (debounced) */

    /* estado */
    drive_state_t state;
    bool    drive_enabled;
    bool    fault;

    brake_model_t model;
    int64_t last_tick_us;
} brake_controller_t;

void brake_controller_init(brake_controller_t *c);

/* Chamado pela task RX ao receber um comando de freio (ECU2). Valida. */
void brake_controller_rx_command(brake_controller_t *c, const aeb_msg_brake_command_t *msg, int64_t now_us);

/* Sinais dos botões (pulso, com debounce feito no main). */
void brake_controller_signal_start(brake_controller_t *c);
void brake_controller_signal_estop(brake_controller_t *c);

/* Nível atual do E-STOP (true = pressionado). Enquanto pressionado, o
 * controlador permanece em FAULT e START não o recupera. */
void brake_controller_set_estop_held(brake_controller_t *c, bool held);

/* Tick periódico: máquina de estados + motores + modelo. */
void brake_controller_tick(brake_controller_t *c, int64_t now_us);

/* Preenche os payloads a transmitir (alive é adicionado por can_driver). */
void brake_controller_get_brake_status(brake_controller_t *c, aeb_msg_brake_status_t *out);
void brake_controller_get_brake_diag(brake_controller_t *c, aeb_msg_brake_diag_t *out);

drive_state_t brake_controller_get_state(const brake_controller_t *c);

#endif /* BRAKE_CONTROLLER_H */
