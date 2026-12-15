/*
 * twai_bus.h
 *
 * Wrapper FINO sobre o driver TWAI nativo do ESP-IDF.
 *
 * NÃO reescreve o driver: apenas encapsula install/start/stop/uninstall e
 * transmit/receive, reutilizando as chamadas e padrões de configuração do
 * exemplo twai_network_example_master.
 */

#ifndef AEB_TWAI_BUS_H
#define AEB_TWAI_BUS_H

#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "esp_err.h"
#include "driver/twai.h"

esp_err_t aeb_twai_init(uint8_t tx_gpio, uint8_t rx_gpio);
esp_err_t aeb_twai_start(void);
esp_err_t aeb_twai_stop(void);
esp_err_t aeb_twai_deinit(void);
esp_err_t aeb_twai_transmit(const twai_message_t *msg);
esp_err_t aeb_twai_receive(twai_message_t *msg, TickType_t timeout);

#endif /* AEB_TWAI_BUS_H */
