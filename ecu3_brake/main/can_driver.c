/*
 * can_driver.c
 *
 * Comunicação CAN da ECU 3: inicializa o TWAI e empacota/transmite as
 * mensagens Brake Status e Brake Diagnostic. Alive counter local.
 */

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "can_driver.h"
#include "aeb_can_interface.h"
#include "twai_bus.h"

static uint8_t s_alive_status = 0;
static uint8_t s_alive_diag = 0;

esp_err_t can_driver_init(void)
{
    esp_err_t err = aeb_twai_init(CONFIG_AEB_CAN_TX_GPIO, CONFIG_AEB_CAN_RX_GPIO);
    if (err != ESP_OK) {
        return err;
    }
    return aeb_twai_start();
}

esp_err_t can_driver_receive(twai_message_t *msg)
{
    return aeb_twai_receive(msg, portMAX_DELAY);
}

esp_err_t can_driver_send_brake_status(const aeb_msg_brake_status_t *payload)
{
    aeb_msg_brake_status_t p = *payload;
    aeb_alive_set(&p.alive, s_alive_status);
    s_alive_status = aeb_alive_next(s_alive_status);

    twai_message_t msg;
    memset(&msg, 0, sizeof(msg));
    msg.identifier = AEB_CAN_ID_BRAKE_STATUS;
    msg.data_length_code = AEB_DLC_BRAKE_STATUS;
    memcpy(msg.data, &p, sizeof(p));

    return aeb_twai_transmit(&msg); /* falhas são logadas em twai_bus.c */
}

esp_err_t can_driver_send_brake_diag(const aeb_msg_brake_diag_t *payload)
{
    aeb_msg_brake_diag_t p = *payload;
    aeb_alive_set(&p.alive, s_alive_diag);
    s_alive_diag = aeb_alive_next(s_alive_diag);

    twai_message_t msg;
    memset(&msg, 0, sizeof(msg));
    msg.identifier = AEB_CAN_ID_BRAKE_DIAG;
    msg.data_length_code = AEB_DLC_BRAKE_DIAG;
    memcpy(msg.data, &p, sizeof(p));

    return aeb_twai_transmit(&msg); /* falhas são logadas em twai_bus.c */
}
