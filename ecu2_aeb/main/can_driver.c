/*
 * can_driver.c
 *
 * Comunicação CAN da ECU 2: inicializa o TWAI e empacota/transmite as
 * mensagens Brake Command e AEB Status. O alive counter é mantido localmente.
 */

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "can_driver.h"
#include "aeb_can_interface.h"
#include "twai_bus.h"
#include "can_frame_log.h"

static uint8_t s_alive_cmd = 0;
static uint8_t s_alive_status = 0;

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
    esp_err_t err = aeb_twai_receive(msg, portMAX_DELAY);
    if (err == ESP_OK) {
        aeb_can_log_rx(msg);
    }
    return err;
}

esp_err_t can_driver_send_brake_command(const aeb_msg_brake_command_t *payload)
{
    aeb_msg_brake_command_t p = *payload;
    aeb_alive_set(&p.alive, s_alive_cmd);
    s_alive_cmd = aeb_alive_next(s_alive_cmd);

    twai_message_t msg;
    memset(&msg, 0, sizeof(msg));
    msg.identifier = AEB_CAN_ID_BRAKE_COMMAND;
    msg.data_length_code = AEB_DLC_BRAKE_COMMAND;
    memcpy(msg.data, &p, sizeof(p));

    return aeb_twai_transmit(&msg); /* falhas são logadas em twai_bus.c */
}

esp_err_t can_driver_send_aeb_status(const aeb_msg_aeb_status_t *payload)
{
    aeb_msg_aeb_status_t p = *payload;
    aeb_alive_set(&p.alive, s_alive_status);
    s_alive_status = aeb_alive_next(s_alive_status);

    twai_message_t msg;
    memset(&msg, 0, sizeof(msg));
    msg.identifier = AEB_CAN_ID_AEB_STATUS;
    msg.data_length_code = AEB_DLC_AEB_STATUS;
    memcpy(msg.data, &p, sizeof(p));

    return aeb_twai_transmit(&msg); /* falhas são logadas em twai_bus.c */
}
