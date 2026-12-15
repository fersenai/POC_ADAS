/*
 * vehicle_sensor.h
 *
 * Camada de processamento da ECU 1 (Vehicle/Sensor).
 *
 * Recebe a distância bruta do VL53L0X (via vl53l0x_driver) e produz:
 *   - distância filtrada (metros);
 *   - velocidade relativa estimada (m/s), via diferença entre medições;
 *   - flags de validade do sensor.
 *
 * Este módulo é PURO (sem dependências de ESP-IDF/FreeRTOS), de modo que pode
 * ser testado em host. O tempo é injetado por parâmetro (monotônico, em us).
 *
 * Convenção da velocidade relativa (v_rel):
 *   > 0 : aproximação (distância diminuindo)
 *   < 0 : afastamento (distância aumentando)
 *   = 0 : distância constante
 */

#ifndef VEHICLE_SENSOR_H
#define VEHICLE_SENSOR_H

#include <stdint.h>
#include <stdbool.h>

/* Flags de validade do sensor (bits espelhados em aeb_can_interface.h /
 * AEB_VALIDITY_*). */
#define VS_VALID_OK            0x00U
#define VS_VALID_OUT_OF_RANGE  (1U << 0)
#define VS_VALID_INVALID       (1U << 1)
#define VS_VALID_SENSOR_ERROR  (1U << 2)

/* Tamanho da janela do filtro de mediana. */
#define VS_MEDIAN_WINDOW 5

/* Distância máxima considerada útil (mm). Acima disso = fora de alcance. */
#define VS_MAX_RANGE_MM 2000

typedef struct {
    float   distance_m;     /* distância filtrada (m)           */
    float   rel_vel_mps;    /* velocidade relativa filtrada (m/s) */
    uint8_t validity;       /* flags VS_VALID_*                 */
} vehicle_sensor_state_t;

typedef struct {
    /* filtro de mediana (janela deslizante) */
    uint16_t buf[VS_MEDIAN_WINDOW];
    uint8_t  buf_count;
    uint8_t  buf_idx;

    /* estimativa de velocidade */
    bool    has_prev;
    bool    vel_initialized;
    float   prev_distance_m;
    int64_t prev_time_us;
    float   vel_filtered;

    /* estado público (snapshot) */
    vehicle_sensor_state_t state;

    /* leituras inválidas consecutivas */
    uint8_t consecutive_invalid;
} vehicle_sensor_t;

void vehicle_sensor_init(vehicle_sensor_t *s);

/*
 * Processa uma nova amostra.
 *   range_mm:    distância bruta (mm) reportada pelo sensor.
 *   range_status: status de ranging (0 = válido; ver vl53l0x_range_status_t).
 *   io_ok:       false se houve falha de I2C/timeout na leitura.
 *   now_us:      tempo monotônico atual (us).
 */
void vehicle_sensor_process(vehicle_sensor_t *s,
                            uint16_t range_mm,
                            uint8_t range_status,
                            bool io_ok,
                            int64_t now_us);

void vehicle_sensor_get_state(const vehicle_sensor_t *s, vehicle_sensor_state_t *out);

#endif /* VEHICLE_SENSOR_H */
