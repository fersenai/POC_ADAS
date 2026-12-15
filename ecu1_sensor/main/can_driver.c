/*
 * can_driver.c
 *
 * Comunicação CAN da ECU 1: empacota a mensagem Distance e transmite via
 * TWAI nativo (wrapper comum). O alive counter é mantido localmente.
 */

#include <string.h>
#include <stdint.h>
#include "can_driver.h"
#include "aeb_can_interface.h"
#include "twai_bus.h"
#include "can_frame_log.h"
#include "driver/twai.h"

static uint8_t s_alive = 0;

esp_err_t can_driver_init(void)
{
    esp_err_t err = aeb_twai_init(CONFIG_AEB_CAN_TX_GPIO, CONFIG_AEB_CAN_RX_GPIO);
    if (err != ESP_OK) {
        return err;
    }
    return aeb_twai_start();
}

esp_err_t can_driver_send_distance(const vehicle_sensor_state_t *state)
{
    aeb_msg_distance_t payload;
    memset(&payload, 0, sizeof(payload));

    /* Distância (LSB = 0,01 m), com saturação em UINT16_MAX. */
    float d = state->distance_m;
    if (d < 0.0f) {
        d = 0.0f;
    }
    int32_t d_raw = (int32_t)(d / AEB_DIST_SCALE_M + 0.5f);
    if (d_raw > UINT16_MAX) {
        d_raw = UINT16_MAX;
    }
    payload.distance_m_raw = (uint16_t)d_raw;

    /* Velocidade relativa (LSB = 0,01 m/s), com arredondamento simétrico. */
    float v = state->rel_vel_mps;
    int32_t v_raw = (int32_t)(v / AEB_REL_VEL_SCALE_MPS + (v >= 0.0f ? 0.5f : -0.5f));
    if (v_raw > INT16_MAX) {
        v_raw = INT16_MAX;
    }
    if (v_raw < INT16_MIN) {
        v_raw = INT16_MIN;
    }
    payload.rel_vel_raw = (int16_t)v_raw;

    /* Validade do sensor e alive counter. */
    payload.validity = state->validity;
    aeb_alive_set(&payload.alive, s_alive);
    s_alive = aeb_alive_next(s_alive);

    twai_message_t msg;
    memset(&msg, 0, sizeof(msg));
    msg.identifier = AEB_CAN_ID_DISTANCE;
    msg.data_length_code = AEB_DLC_DISTANCE;
    memcpy(msg.data, &payload, sizeof(payload));

    esp_err_t err = aeb_twai_transmit(&msg); /* falhas são logadas em twai_bus.c */
    aeb_can_log_tx(&msg, err);
    return err;
}
