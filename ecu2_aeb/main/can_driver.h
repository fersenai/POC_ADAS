/*
 * can_driver.h
 *
 * Camada de comunicação CAN da ECU 2 (AEB Controller).
 *
 * Utiliza o driver TWAI nativo (via wrapper comum aeb_twai_*) e a interface
 * centralizada. NÃO reimplementa o driver TWAI nem duplica a inicialização.
 */

#ifndef CAN_DRIVER_H
#define CAN_DRIVER_H

#include "esp_err.h"
#include "driver/twai.h"
#include "aeb_messages.h"

/* Inicializa o TWAI (install + start). Deve ser chamado UMA única vez. */
esp_err_t can_driver_init(void);

/* Recebe uma mensagem (bloqueante). */
esp_err_t can_driver_receive(twai_message_t *msg);

/* Empacota e transmite Brake Command / AEB Status (adiciona alive counter). */
esp_err_t can_driver_send_brake_command(const aeb_msg_brake_command_t *payload);
esp_err_t can_driver_send_aeb_status(const aeb_msg_aeb_status_t *payload);

#endif /* CAN_DRIVER_H */
