/*
 * can_driver.h
 *
 * Comunicação CAN da ECU 3 (Brake Controller). Usa o driver TWAI nativo (via
 * wrapper comum) e a interface centralizada. Não reimplementa o driver TWAI.
 */

#ifndef CAN_DRIVER_H
#define CAN_DRIVER_H

#include "esp_err.h"
#include "driver/twai.h"
#include "aeb_messages.h"

esp_err_t can_driver_init(void);
esp_err_t can_driver_receive(twai_message_t *msg);
esp_err_t can_driver_send_brake_status(const aeb_msg_brake_status_t *payload);
esp_err_t can_driver_send_brake_diag(const aeb_msg_brake_diag_t *payload);

#endif /* CAN_DRIVER_H */
