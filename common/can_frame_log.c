/*
 * can_frame_log.c
 *
 * Log de diagnóstico dos frames CAN (ver can_frame_log.h).
 */

#include <stdio.h>
#include <string.h>
#include "can_frame_log.h"
#include "aeb_messages.h"
#include "sdkconfig.h"
#include "esp_log.h"

static const char *TAG = "can";

#ifndef CONFIG_AEB_CAN_LOG_STEP
#define CONFIG_AEB_CAN_LOG_STEP 0
#endif

/* Byte do alive counter de cada mensagem conhecida; -1 = desconhecida. */
static int alive_index(uint32_t id)
{
    switch (id) {
    case AEB_CAN_ID_VEHICLE_SPEED: return 2;
    case AEB_CAN_ID_DISTANCE:      return 4;
    case AEB_CAN_ID_AEB_STATUS:    return 1;
    case AEB_CAN_ID_BRAKE_COMMAND: return 4;
    case AEB_CAN_ID_BRAKE_STATUS:  return 5;
    case AEB_CAN_ID_BRAKE_DIAG:    return 4;
    default:                       return -1;
    }
}

/* Valores decodificados da mensagem, em texto. */
static void decode(const twai_message_t *msg, char *out, size_t len)
{
    out[0] = '\0';
    if (msg->identifier == AEB_CAN_ID_DISTANCE && msg->data_length_code == AEB_DLC_DISTANCE) {
        aeb_msg_distance_t p;
        memcpy(&p, msg->data, sizeof(p));
        snprintf(out, len, "dist=%.2f m v_rel=%+.2f m/s valid=0x%02X",
                 p.distance_m_raw * AEB_DIST_SCALE_M, p.rel_vel_raw * AEB_REL_VEL_SCALE_MPS,
                 p.validity);
    } else if (msg->identifier == AEB_CAN_ID_AEB_STATUS && msg->data_length_code == AEB_DLC_AEB_STATUS) {
        aeb_msg_aeb_status_t p;
        memcpy(&p, msg->data, sizeof(p));
        snprintf(out, len, "state=%u", p.state);
    } else if (msg->identifier == AEB_CAN_ID_BRAKE_COMMAND && msg->data_length_code == AEB_DLC_BRAKE_COMMAND) {
        aeb_msg_brake_command_t p;
        memcpy(&p, msg->data, sizeof(p));
        snprintf(out, len, "aeb_state=%u flags=0x%02X req_decel=%.2f m/s2 valid=0x%02X",
                 p.aeb_state, p.flags, p.req_decel_raw * AEB_DECEL_SCALE_MPS2, p.validity);
    } else if (msg->identifier == AEB_CAN_ID_BRAKE_STATUS && msg->data_length_code == AEB_DLC_BRAKE_STATUS) {
        aeb_msg_brake_status_t p;
        memcpy(&p, msg->data, sizeof(p));
        snprintf(out, len, "brake_state=%u eff_decel=%.2f m/s2 speed=%.1f km/h valid=0x%02X",
                 p.brake_state, p.eff_decel_raw * AEB_DECEL_SCALE_MPS2,
                 p.speed_raw * AEB_SPEED_SCALE_KPH, p.validity);
    }
}

static void log_frame(const char *dir, const twai_message_t *msg, int alive, const char *suffix)
{
    char hex[3 * 8 + 1] = "";
    for (int i = 0; i < msg->data_length_code && i < 8; i++) {
        snprintf(hex + 3 * i, sizeof(hex) - 3 * i, "%02X ", msg->data[i]);
    }
    char dec[96];
    decode(msg, dec, sizeof(dec));

    if (alive >= 0) {
        ESP_LOGI(TAG, "%s 0x%03lX [%u] %s| alive=%2d %s%s", dir, (unsigned long)msg->identifier,
                 msg->data_length_code, hex, alive, dec, suffix);
    } else {
        ESP_LOGI(TAG, "%s 0x%03lX [%u] %s| %s%s", dir, (unsigned long)msg->identifier,
                 msg->data_length_code, hex, dec, suffix);
    }
}

/* Alive do frame, ou -1 se a mensagem é desconhecida ou curta demais. */
static int frame_alive(const twai_message_t *msg)
{
    int idx = alive_index(msg->identifier);
    if (idx < 0 || idx >= msg->data_length_code) {
        return -1;
    }
    return aeb_alive_get(msg->data[idx]);
}

/* Decide se o frame entra na amostragem do log. */
static int sampled(int alive)
{
    if (CONFIG_AEB_CAN_LOG_STEP <= 0) {
        return 0;
    }
    return alive < 0 || (alive % CONFIG_AEB_CAN_LOG_STEP) == 0;
}

void aeb_can_log_tx(const twai_message_t *msg, esp_err_t tx_result)
{
    int alive = frame_alive(msg);
    if (!sampled(alive)) {
        return;
    }
    char suffix[48] = "";
    if (tx_result != ESP_OK) {
        snprintf(suffix, sizeof(suffix), " (NÃO ENVIADO: %s)", esp_err_to_name(tx_result));
    }
    log_frame("TX", msg, alive, suffix);
}

void aeb_can_log_rx(const twai_message_t *msg)
{
    /* Último alive recebido por ID (índice = ID & 0x0F dentro de cada faixa). */
    static int16_t s_last[3][16];
    static int s_init = 0;
    if (!s_init) {
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 16; j++) {
                s_last[i][j] = -1;
            }
        }
        s_init = 1;
    }

    int alive = frame_alive(msg);
    if (alive >= 0) {
        int band = (int)(msg->identifier >> 8) - 1; /* 0x1xx, 0x2xx, 0x3xx */
        int16_t *last = &s_last[band][msg->identifier & 0x0F];
        if (*last >= 0 && alive != aeb_alive_next((uint8_t)*last)) {
            int lost = (alive - *last - 1 + 16) % 16;
            ESP_LOGW(TAG, "RX 0x%03lX: alive pulou de %d para %d (%d frame(s) perdido(s) ou repetido)",
                     (unsigned long)msg->identifier, *last, alive, lost);
        }
        *last = (int16_t)alive;
    }

    if (sampled(alive)) {
        log_frame("RX", msg, alive, "");
    }
}
