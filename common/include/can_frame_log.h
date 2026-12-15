/*
 * can_frame_log.h
 *
 * Log de diagnóstico dos frames CAN: bytes crus + valores decodificados.
 * Só são logados os frames cujo alive counter é múltiplo de
 * CONFIG_AEB_CAN_LOG_STEP, para que o transmissor e o receptor loguem
 * exatamente os mesmos frames. Na recepção, saltos do alive são sempre
 * avisados (frame perdido).
 */
#ifndef CAN_FRAME_LOG_H
#define CAN_FRAME_LOG_H

#include "driver/twai.h"
#include "esp_err.h"

/* Frame transmitido; tx_result = retorno de aeb_twai_transmit(). */
void aeb_can_log_tx(const twai_message_t *msg, esp_err_t tx_result);

/* Frame recebido. */
void aeb_can_log_rx(const twai_message_t *msg);

#endif /* CAN_FRAME_LOG_H */
