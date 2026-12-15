/*
 * vl53l0x_driver.h
 *
 * Driver VL53L0X (sensor de distância Time-of-Flight) para ESP-IDF.
 *
 * Implementação AUTOCONTIDA baseada na sequência de inicialização da API ST
 * (STSW-IMG005), via a implementação de referência BSD da Pololu
 * (pololu/vl53l0x-arduino). Utiliza apenas o driver I2C nativo do ESP-IDF.
 *
 * O driver reporta a distância bruta (mm) e o status de ranging. A validação
 * (fora de alcance, sinal fraco etc.) é responsabilidade da camada de
 * processamento (vehicle_sensor.c).
 */

#ifndef VL53L0X_DRIVER_H
#define VL53L0X_DRIVER_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "vl53l0x_status.h"

/* Endereço I2C padrão do VL53L0X (7 bits). */
#define VL53L0X_I2C_ADDR_DEFAULT  0x29

/*
 * Inicializa o barramento I2C e o sensor VL53L0X.
 * sda_gpio / scl_gpio: pinos do I2C (ex.: 21 / 22).
 */
esp_err_t vl53l0x_init(int sda_gpio, int scl_gpio);

/*
 * Realiza uma medição single-shot (bloqueante).
 *
 * Saídas:
 *   - range_mm: distância medida em milímetros.
 *   - status:   código de status de ranging já decodificado
 *               (vl53l0x_range_status_t, 0 = válido).
 *
 * Retorno:
 *   - ESP_OK: medição concluída (verifique *status).
 *   - ESP_ERR_TIMEOUT: sensor não concluiu no prazo.
 *   - outro: falha de I2C / driver. As saídas não são escritas.
 */
esp_err_t vl53l0x_read_range(uint16_t *range_mm, uint8_t *status);

/* Retorna uma string legível para um status de ranging (para logs). */
const char *vl53l0x_status_to_string(uint8_t status);

#endif /* VL53L0X_DRIVER_H */
