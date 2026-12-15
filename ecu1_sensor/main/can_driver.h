/*
 * can_driver.h
 *
 * Camada de comunicação CAN da ECU 1 (Vehicle/Sensor).
 *
 * Utiliza o driver TWAI nativo (via wrapper comum aeb_twai_*) e a interface
 * CAN centralizada (aeb_can_interface.h). NÃO reimplementa o driver TWAI nem
 * duplica a inicialização do barramento.
 */

#ifndef CAN_DRIVER_H
#define CAN_DRIVER_H

#include "esp_err.h"
#include "vehicle_sensor.h"

/* Inicializa o TWAI (install + start). Deve ser chamado UMA única vez. */
esp_err_t can_driver_init(void);

/* Empacota e transmite a mensagem Distance (distância, vel. relativa,
 * validade e alive counter) usando os parâmetros centralizados. */
esp_err_t can_driver_send_distance(const vehicle_sensor_state_t *state);

#endif /* CAN_DRIVER_H */
