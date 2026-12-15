/*
 * ECU 1 - Vehicle/Sensor (Projeto AEB)
 *
 * Firmware da ECU de aquisição:
 *   - Inicializa o sensor VL53L0X (I2C) e o barramento CAN (TWAI);
 *   - Lê a distância periodicamente;
 *   - Estima a velocidade relativa (via vehicle_sensor);
 *   - Transmite pela rede CAN a mensagem Distance (distância, vel. relativa,
 *     validade e alive counter) para a ECU 2 (AEB Controller).
 *
 * Separação em camadas:
 *   vl53l0x_driver  -> aquisição (hardware)
 *   vehicle_sensor  -> processamento (filtragem + velocidade + validade)
 *   can_driver      -> comunicação (empacotamento + TX)
 *
 * Baseado no exemplo twai_network_example_master da Espressif, reutilizando a
 * API TWAI nativa (via wrapper comum). A lógica AEB NÃO é implementada aqui.
 */

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/twai.h"
#include "vl53l0x_driver.h"
#include "vehicle_sensor.h"
#include "can_driver.h"
#include "aeb_can_interface.h"
#include "twai_bus.h"

#define TAG "ecu1_sensor"

/* Período de amostragem do sensor (PROVISÓRIO). Deve ser >= timing budget. */
#define SENSOR_SAMPLE_PERIOD_MS   50
#define SENSOR_TASK_PRIO          7
#define SENSOR_TASK_STACK         4096

/* Estado compartilhado entre as tasks de aquisição e de transmissão. */
static vehicle_sensor_t       s_sensor;
static vehicle_sensor_state_t s_latest;
static SemaphoreHandle_t      s_state_mutex;

/* ---------------------------------------------------------------------------
 * Task de aquisição: lê o sensor, processa e publica o snapshot.
 * ------------------------------------------------------------------------- */
static void sensor_task(void *arg)
{
    uint16_t range_mm = 0;
    uint8_t  range_status = 0;
    uint32_t count = 0;

    while (1) {
        esp_err_t err = vl53l0x_read_range(&range_mm, &range_status);
        bool io_ok = (err == ESP_OK);
        int64_t now_us = esp_timer_get_time();

        vehicle_sensor_process(&s_sensor, range_mm, range_status, io_ok, now_us);

        /* Publica o snapshot (protegido por mutex). */
        vehicle_sensor_state_t snap;
        vehicle_sensor_get_state(&s_sensor, &snap);
        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
        s_latest = snap;
        xSemaphoreGive(s_state_mutex);

        /* Diagnóstico (a cada ~250 ms). */
        if ((++count % 5) == 0) {
            if (!io_ok) {
                ESP_LOGW(TAG, "leitura do sensor falhou: %s", esp_err_to_name(err));
            } else if (range_status != VL53L0X_STATUS_VALID) {
                ESP_LOGW(TAG, "status de ranging=%u (%s)",
                         range_status, vl53l0x_status_to_string(range_status));
            }
            ESP_LOGI(TAG, "dist=%.3f m | v_rel=%+.2f m/s | valid=0x%02X",
                     snap.distance_m, snap.rel_vel_mps, snap.validity);
        }

        vTaskDelay(pdMS_TO_TICKS(SENSOR_SAMPLE_PERIOD_MS));
    }
}

/* ---------------------------------------------------------------------------
 * Task de transmissão CAN: envia a mensagem Distance periodicamente.
 * ------------------------------------------------------------------------- */
static void can_tx_task(void *arg)
{
    while (1) {
        vehicle_sensor_state_t st;
        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
        st = s_latest;
        xSemaphoreGive(s_state_mutex);

        can_driver_send_distance(&st);

        vTaskDelay(pdMS_TO_TICKS(AEB_PERIOD_DISTANCE_MS));
    }
}

/* ---------------------------------------------------------------------------
 * Task de recepção CAN: monitora o status do AEB (diagnóstico).
 * ------------------------------------------------------------------------- */
static void can_rx_task(void *arg)
{
    twai_message_t rx;

    while (1) {
        if (aeb_twai_receive(&rx, portMAX_DELAY) == ESP_OK) {
            if (rx.identifier == AEB_CAN_ID_AEB_STATUS) {
                aeb_msg_aeb_status_t *st = (aeb_msg_aeb_status_t *)rx.data;
                ESP_LOGI(TAG, "AEB status: state=%u alive=%u",
                         st->state, aeb_alive_get(st->alive));
            }
        }
    }
}

void app_main(void)
{
    /* 1) Sensor (I2C + VL53L0X). */
    ESP_ERROR_CHECK(vl53l0x_init(CONFIG_AEB_I2C_SDA_GPIO, CONFIG_AEB_I2C_SCL_GPIO));
    ESP_LOGI(TAG, "VL53L0X OK (SDA=%d SCL=%d)",
             CONFIG_AEB_I2C_SDA_GPIO, CONFIG_AEB_I2C_SCL_GPIO);

    /* 2) Barramento CAN (TWAI), inicializado UMA única vez. */
    ESP_ERROR_CHECK(can_driver_init());
    ESP_LOGI(TAG, "TWAI OK (TX=%d RX=%d)",
             CONFIG_AEB_CAN_TX_GPIO, CONFIG_AEB_CAN_RX_GPIO);

    /* 3) Estado compartilhado. */
    s_state_mutex = xSemaphoreCreateMutex();
    vehicle_sensor_init(&s_sensor);
    memset(&s_latest, 0, sizeof(s_latest));

    /* 4) Tasks. */
    xTaskCreatePinnedToCore(sensor_task, "sensor", SENSOR_TASK_STACK, NULL,
                            SENSOR_TASK_PRIO, NULL, tskNO_AFFINITY);
    xTaskCreatePinnedToCore(can_tx_task, "can_tx", AEB_TASK_STACK, NULL,
                            AEB_TX_TASK_PRIO, NULL, tskNO_AFFINITY);
    xTaskCreatePinnedToCore(can_rx_task, "can_rx", AEB_TASK_STACK, NULL,
                            AEB_RX_TASK_PRIO, NULL, tskNO_AFFINITY);
}
