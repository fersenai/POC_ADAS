/*
 * aeb_controller.h
 *
 * Controlador da ECU 2 (AEB Controller): faz a ponte entre a recepção CAN e a
 * lógica de decisão (aeb_logic). Responsável por validar os dados recebidos
 * (alive counter, validade, limites), monitorar timeouts e acionar a lógica.
 *
 * Módulo PURO (testável em host): o tempo é injetado por parâmetro (us).
 */

#ifndef AEB_CONTROLLER_H
#define AEB_CONTROLLER_H

#include <stdint.h>
#include <stdbool.h>
#include "aeb_messages.h"
#include "aeb_logic.h"

/* ============================================================================
 * PARÂMETROS DO CONTROLADOR (PROVISÓRIOS)
 * ========================================================================== */
#define AEB_ECU1_TIMEOUT_US        (200 * 1000)  /* sem dados úteis da ECU1  */
#define AEB_ECU3_TIMEOUT_US        (200 * 1000)  /* sem status do freio      */
#define AEB_ALIVE_STUCK_LIMIT      5             /* msgs com alive travado    */
#define AEB_NO_OBSTACLE_DISTANCE_M 100.0f        /* "sem obstáculo" (out of range) */

/* Falhas detectadas (bitmask para diagnóstico/log). */
typedef enum {
    AEB_FAULT_NONE         = 0,
    AEB_FAULT_ECU1_TIMEOUT = (1U << 0),
    AEB_FAULT_ECU1_STALE   = (1U << 1),  /* alive counter travado */
    AEB_FAULT_ECU3_TIMEOUT = (1U << 2),  /* freio sem status durante BRAKING */
} aeb_fault_t;

typedef struct {
    /* ---- Entrada ECU1 (distância) ---- */
    bool    ecu1_has_data;
    int64_t ecu1_last_us;        /* último instante com dados utilizáveis */
    float   distance_m;
    float   rel_vel_mps;
    uint8_t ecu1_alive;          /* último alive (nibble) */
    uint8_t ecu1_alive_same;     /* msgs consecutivas com mesmo alive */
    bool    ecu1_stale;

    /* ---- Entrada ECU3 (freio) ---- */
    bool    ecu3_has_data;
    int64_t ecu3_last_us;
    uint8_t ecu3_alive;
    uint8_t ecu3_brake_state;
    float   ecu3_eff_decel_mps2;
    float   ecu3_speed_kph;
    bool    ecu3_latch_fault;    /* latch: falhou durante BRAKING */

    /* ---- Lógica ---- */
    aeb_logic_t logic;

    /* ---- Falhas atuais (para log) ---- */
    uint32_t faults;
} aeb_controller_t;

void aeb_controller_init(aeb_controller_t *c);

/* Chamado na recepção da mensagem Distance (ECU1). Valida e armazena. */
void aeb_controller_rx_distance(aeb_controller_t *c, const aeb_msg_distance_t *msg, int64_t now_us);

/* Chamado na recepção da mensagem Brake Status (ECU3). */
void aeb_controller_rx_brake_status(aeb_controller_t *c, const aeb_msg_brake_status_t *msg, int64_t now_us);

/* Chamado periodicamente: avalia timeouts e atualiza a máquina de estados. */
void aeb_controller_run(aeb_controller_t *c, int64_t now_us);

/* Preenche os payloads a transmitir (alive counter é preenchido por can_driver). */
void aeb_controller_get_brake_command(aeb_controller_t *c, aeb_msg_brake_command_t *out);
void aeb_controller_get_aeb_status(aeb_controller_t *c, aeb_msg_aeb_status_t *out);

aeb_state_t aeb_controller_get_state(const aeb_controller_t *c);
const aeb_decision_t *aeb_controller_get_decision(const aeb_controller_t *c);
uint32_t aeb_controller_get_faults(const aeb_controller_t *c);

#endif /* AEB_CONTROLLER_H */
