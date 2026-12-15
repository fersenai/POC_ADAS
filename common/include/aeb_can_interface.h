/*
 * aeb_can_interface.h
 *
 * Interface CAN centralizada do projeto AEB (camada dependente de ESP-IDF).
 *
 * Inclui as mensagens (aeb_messages.h), os tipos (aeb_types.h) e a
 * configuração do barramento TWAI + prioridades de task.
 *
 * IMPORTANTE: TODOS os valores são PROVISÓRIOS e devem ser validados.
 */

#ifndef AEB_CAN_INTERFACE_H
#define AEB_CAN_INTERFACE_H

#include <stdint.h>
#include "driver/twai.h"
#include "aeb_types.h"
#include "aeb_messages.h"

/* ============================================================================
 * CONFIGURAÇÃO DO BARRAMENTO (PROVISÓRIO)
 * ========================================================================== */

/* Bitrate do barramento. PROVISÓRIO: 500 kbit/s. */
#define AEB_CAN_TIMING_CONFIG   TWAI_TIMING_CONFIG_500KBITS()
/* Aceita qualquer mensagem; o filtro por ID é feito em software (como no
 * exemplo original). PROVISÓRIO: avaliar acceptance filter por ECU. */
#define AEB_CAN_FILTER_CONFIG   TWAI_FILTER_CONFIG_ACCEPT_ALL()

/* ============================================================================
 * PRIORIDADES E STACK DAS TASKS (PROVISÓRIOS)
 * ========================================================================== */

#define AEB_TX_TASK_PRIO   9
#define AEB_RX_TASK_PRIO   8
#define AEB_TASK_STACK     4096

#endif /* AEB_CAN_INTERFACE_H */
