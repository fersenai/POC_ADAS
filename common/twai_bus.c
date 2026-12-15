/*
 * twai_bus.c
 *
 * Wrapper FINO sobre o driver TWAI nativo do ESP-IDF.
 * Reutiliza a API nativa e as macros de configuração do exemplo original.
 *
 * Recuperação de bus-off: o driver é desinstalado e reinstalado. Não se usa
 * twai_initiate_recovery() porque, com um frame pendente no buffer de TX, a
 * interrupção de TX que chega após a recuperação dispara o assert
 * "tx_msg_count >= 0" do driver (twai.c) e reinicia o chip.
 *
 * Todas as chamadas ao driver são serializadas por um mutex, para que a
 * reinstalação não ocorra com outra task dentro do driver. A recepção espera
 * em fatias curtas para não segurar o mutex por muito tempo.
 */

#include "twai_bus.h"
#include "aeb_can_interface.h"
#include "freertos/semphr.h"
#include "esp_log.h"

static const char *TAG = "twai_bus";

#define AEB_TWAI_TX_TIMEOUT_MS  10  /* PROVISÓRIO: não bloquear indefinidamente */
#define AEB_TWAI_RX_SLICE_MS    10  /* fatia de espera da recepção */

static SemaphoreHandle_t s_lock = NULL;
static uint8_t s_tx_gpio;
static uint8_t s_rx_gpio;

static esp_err_t driver_install(void)
{
    const twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(s_tx_gpio, s_rx_gpio, TWAI_MODE_NORMAL);
    const twai_timing_config_t  t_config = AEB_CAN_TIMING_CONFIG;
    const twai_filter_config_t  f_config = AEB_CAN_FILTER_CONFIG;

    return twai_driver_install(&g_config, &t_config, &f_config);
}

esp_err_t aeb_twai_init(uint8_t tx_gpio, uint8_t rx_gpio)
{
    s_tx_gpio = tx_gpio;
    s_rx_gpio = rx_gpio;
    if (s_lock == NULL) {
        s_lock = xSemaphoreCreateMutex();
        if (s_lock == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }
    return driver_install();
}

esp_err_t aeb_twai_start(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    esp_err_t err = twai_start();
    xSemaphoreGive(s_lock);
    return err;
}

esp_err_t aeb_twai_stop(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    esp_err_t err = twai_stop();
    xSemaphoreGive(s_lock);
    return err;
}

esp_err_t aeb_twai_deinit(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    esp_err_t err = twai_driver_uninstall();
    xSemaphoreGive(s_lock);
    return err;
}

/* Em bus-off, reinstala e reinicia o driver. Chamar com s_lock tomado. */
static void restart_if_bus_off(void)
{
    twai_status_info_t st;
    if (twai_get_status_info(&st) != ESP_OK || st.state != TWAI_STATE_BUS_OFF) {
        return;
    }

    ESP_LOGW(TAG, "bus-off (tec=%lu rec=%lu erros_bus=%lu): reiniciando o driver TWAI",
             (unsigned long)st.tx_error_counter, (unsigned long)st.rx_error_counter,
             (unsigned long)st.bus_error_count);

    esp_err_t err = twai_driver_uninstall();
    if (err == ESP_OK) {
        err = driver_install();
    }
    if (err == ESP_OK) {
        err = twai_start();
    }

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "recuperado do bus-off: driver TWAI reinstalado");
    } else {
        ESP_LOGE(TAG, "falha ao reinstalar o driver TWAI: %s", esp_err_to_name(err));
    }
}

esp_err_t aeb_twai_transmit(const twai_message_t *msg)
{
    static esp_err_t s_last_err = ESP_OK;
    static uint32_t  s_fail_count = 0;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    esp_err_t err = twai_transmit(msg, pdMS_TO_TICKS(AEB_TWAI_TX_TIMEOUT_MS));
    if (err == ESP_ERR_INVALID_STATE) {
        restart_if_bus_off();
    }
    xSemaphoreGive(s_lock);

    /* Log limitado: primeira falha, mudança de erro e a cada 100 falhas. */
    if (err != ESP_OK) {
        s_fail_count++;
        if (err != s_last_err || (s_fail_count % 100) == 1) {
            ESP_LOGE(TAG, "twai_transmit falhou: %s (%lu falhas seguidas)",
                     esp_err_to_name(err), (unsigned long)s_fail_count);
        }
    } else if (s_last_err != ESP_OK) {
        ESP_LOGI(TAG, "transmissão normalizada após %lu falhas", (unsigned long)s_fail_count);
        s_fail_count = 0;
    }
    s_last_err = err;
    return err;
}

esp_err_t aeb_twai_receive(twai_message_t *msg, TickType_t timeout)
{
    const TickType_t slice = pdMS_TO_TICKS(AEB_TWAI_RX_SLICE_MS);
    const TickType_t start = xTaskGetTickCount();

    while (1) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        esp_err_t err = twai_receive(msg, slice);
        xSemaphoreGive(s_lock);

        if (err == ESP_OK) {
            return ESP_OK;
        }
        if (err != ESP_ERR_TIMEOUT) {
            ESP_LOGE(TAG, "twai_receive falhou: %s", esp_err_to_name(err));
            vTaskDelay(slice); /* evita laço apertado se o driver estiver indisponível */
        }
        if (timeout != portMAX_DELAY && (xTaskGetTickCount() - start) >= timeout) {
            return ESP_ERR_TIMEOUT;
        }
    }
}
