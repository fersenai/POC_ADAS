/*
 * ECU 2 - AEB Controller (Projeto AEB)
 *
 * Firmware de decisão da Frenagem Automática de Emergência:
 *   - Recebe da ECU1 a mensagem Distance (distância, vel. relativa, validade);
 *   - Valida ID, DLC, alive counter, validade e limites;
 *   - Executa a máquina de estados (aeb_logic) e calcula o TTC;
 *   - Transmite para a ECU3 o Brake Command (estado AEB, solicitação de
 *     frenagem, desaceleração solicitada, validade);
 *   - Recebe da ECU3 o Brake Status (estado do freio, desaceleração efetiva,
 *     velocidade do modelo);
 *   - Transmite para a ECU1 o AEB Status (diagnóstico);
 *   - Trata falhas: timeout da ECU1/ECU3, alive travado, dados inválidos.
 *
 * Separação em camadas:
 *   aeb_logic      -> decisão (máquina de estados + TTC + risco) [puro]
 *   aeb_controller -> validação + timeouts + ponte CAN<->lógica     [puro]
 *   can_driver     -> comunicação CAN (empacotamento + TX/RX)
 */

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/twai.h"
#include "aeb_can_interface.h"
#include "aeb_controller.h"
#include "can_driver.h"

#define TAG "ecu2_aeb"

static aeb_controller_t s_ctrl;
static SemaphoreHandle_t s_mutex;

static const char *state_to_string(aeb_state_t s)
{
    switch (s) {
    case AEB_STATE_INACTIVE:   return "INACTIVE";
    case AEB_STATE_MONITORING: return "MONITORING";
    case AEB_STATE_WARNING:    return "WARNING";
    case AEB_STATE_BRAKING:    return "BRAKING";
    case AEB_STATE_FAULT:      return "FAULT";
    default:                   return "?";
    }
}

/* ---------------------------------------------------------------------------
 * Task de recepção: valida ID/DLC e alimenta o controlador.
 * ------------------------------------------------------------------------- */
static void rx_task(void *arg)
{
    twai_message_t msg;

    while (1) {
        if (can_driver_receive(&msg) != ESP_OK) {
            continue;
        }
        int64_t now_us = esp_timer_get_time();

        xSemaphoreTake(s_mutex, portMAX_DELAY);

        if (msg.identifier == AEB_CAN_ID_DISTANCE) {
            if (msg.data_length_code == AEB_DLC_DISTANCE) {
                aeb_controller_rx_distance(&s_ctrl, (aeb_msg_distance_t *)msg.data, now_us);
            } else {
                ESP_LOGW(TAG, "Distance com DLC inválido: %u", msg.data_length_code);
            }
        } else if (msg.identifier == AEB_CAN_ID_BRAKE_STATUS) {
            if (msg.data_length_code == AEB_DLC_BRAKE_STATUS) {
                aeb_controller_rx_brake_status(&s_ctrl, (aeb_msg_brake_status_t *)msg.data, now_us);
            } else {
                ESP_LOGW(TAG, "Brake Status com DLC inválido: %u", msg.data_length_code);
            }
        }

        xSemaphoreGive(s_mutex);
    }
}

/* ---------------------------------------------------------------------------
 * Task de controle: roda a lógica periodicamente e transmite os comandos.
 * ------------------------------------------------------------------------- */
static void ctrl_task(void *arg)
{
    aeb_state_t prev_state = AEB_STATE_INACTIVE;
    uint32_t prev_faults = 0;
    uint32_t log_counter = 0;
    TickType_t last_status = xTaskGetTickCount();

    while (1) {
        int64_t now_us = esp_timer_get_time();

        xSemaphoreTake(s_mutex, portMAX_DELAY);
        aeb_controller_run(&s_ctrl, now_us);
        aeb_msg_brake_command_t cmd;
        aeb_msg_aeb_status_t status;
        aeb_controller_get_brake_command(&s_ctrl, &cmd);
        aeb_controller_get_aeb_status(&s_ctrl, &status);
        aeb_state_t state = aeb_controller_get_state(&s_ctrl);
        const aeb_decision_t *decision = aeb_controller_get_decision(&s_ctrl);
        uint32_t faults = aeb_controller_get_faults(&s_ctrl);
        xSemaphoreGive(s_mutex);

        can_driver_send_brake_command(&cmd);

        if (state != prev_state) {
            ESP_LOGI(TAG, "estado: %s -> %s", state_to_string(prev_state), state_to_string(state));
            prev_state = state;
        }
        if (faults != prev_faults) {
            if (faults) {
                ESP_LOGW(TAG, "falhas detectadas: 0x%04X", (unsigned)faults);
            }
            prev_faults = faults;
        }

        /* Diagnóstico periódico (~1 s). */
        if ((++log_counter % 50) == 0) {
            if (decision->ttc_s >= AEB_TTC_NONE) {
                ESP_LOGI(TAG, "state=%s ttc=n/a brake=%d req_decel=%.2f m/s2",
                         state_to_string(state), decision->brake_request,
                         decision->req_decel_mps2);
            } else {
                ESP_LOGI(TAG, "state=%s ttc=%.2f s brake=%d req_decel=%.2f m/s2",
                         state_to_string(state), decision->ttc_s,
                         decision->brake_request, decision->req_decel_mps2);
            }
        }

        if ((xTaskGetTickCount() - last_status) >= pdMS_TO_TICKS(AEB_PERIOD_AEB_STATUS_MS)) {
            can_driver_send_aeb_status(&status);
            last_status = xTaskGetTickCount();
        }

        vTaskDelay(pdMS_TO_TICKS(AEB_PERIOD_BRAKE_COMMAND_MS));
    }
}

void app_main(void)
{
    ESP_ERROR_CHECK(can_driver_init());
    ESP_LOGI(TAG, "TWAI iniciado (TX=%d RX=%d)",
             CONFIG_AEB_CAN_TX_GPIO, CONFIG_AEB_CAN_RX_GPIO);

    aeb_controller_init(&s_ctrl);
    s_mutex = xSemaphoreCreateMutex();

    xTaskCreatePinnedToCore(rx_task, "aeb_rx", AEB_TASK_STACK, NULL,
                            AEB_RX_TASK_PRIO, NULL, tskNO_AFFINITY);
    xTaskCreatePinnedToCore(ctrl_task, "aeb_ctrl", AEB_TASK_STACK, NULL,
                            AEB_TX_TASK_PRIO, NULL, tskNO_AFFINITY);
}
