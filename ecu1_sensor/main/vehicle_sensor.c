/*
 * vehicle_sensor.c
 *
 * Processamento da ECU 1: filtragem da distância, estimativa da velocidade
 * relativa e validação das medições.
 *
 * Módulo PURO (portável para host). Sem dependências de ESP-IDF.
 */

#include <string.h>
#include "vehicle_sensor.h"

/* Status de ranging (VL53L0X). 0 = válido; 7 = alvo fora do alcance. */
#define VS_STATUS_OK           0
#define VS_STATUS_WRAP_TARGET  7

/* Configurações de filtragem (PROVISÓRIAS). */
#define VS_MIN_DT_US       1000      /* dt mínimo p/ estimar velocidade (1 ms)  */
#define VS_MAX_DT_US       (500 * 1000) /* dt máximo (500 ms): acima, descarta */
#define VS_VEL_EMA_ALPHA   0.30f     /* EMA da velocidade */
#define VS_DIST_EMA_ALPHA  0.40f     /* EMA da distância (pós-mediana) */
#define VS_MAX_INVALID_SEQ 5         /* inválidas consecutivas => erro de sensor */

static void push_sample(vehicle_sensor_t *s, uint16_t v)
{
    s->buf[s->buf_idx] = v;
    s->buf_idx = (uint8_t)((s->buf_idx + 1) % VS_MEDIAN_WINDOW);
    if (s->buf_count < VS_MEDIAN_WINDOW) {
        s->buf_count++;
    }
}

static uint16_t compute_median(vehicle_sensor_t *s)
{
    uint16_t tmp[VS_MEDIAN_WINDOW];
    uint8_t i, j;

    /* Coleta as últimas buf_count amostras na ordem de inserção. */
    for (i = 0; i < s->buf_count; i++) {
        int idx = (s->buf_idx - s->buf_count + i + VS_MEDIAN_WINDOW) % VS_MEDIAN_WINDOW;
        tmp[i] = s->buf[idx];
    }

    /* Insertion sort. */
    for (i = 1; i < s->buf_count; i++) {
        uint16_t key = tmp[i];
        for (j = i; j > 0 && tmp[j - 1] > key; j--) {
            tmp[j] = tmp[j - 1];
        }
        tmp[j] = key;
    }
    return tmp[s->buf_count / 2];
}

void vehicle_sensor_init(vehicle_sensor_t *s)
{
    memset(s, 0, sizeof(*s));
    s->state.validity = VS_VALID_SENSOR_ERROR; /* ainda sem medição */
    s->has_prev = false;
    s->vel_initialized = false;
}

void vehicle_sensor_process(vehicle_sensor_t *s,
                            uint16_t range_mm,
                            uint8_t range_status,
                            bool io_ok,
                            int64_t now_us)
{
    uint8_t validity;

    /* Classifica a validade da medição. */
    if (!io_ok) {
        validity = VS_VALID_SENSOR_ERROR;
    } else if (range_status == VS_STATUS_WRAP_TARGET || range_mm > VS_MAX_RANGE_MM) {
        validity = VS_VALID_OUT_OF_RANGE;
    } else if (range_status != VS_STATUS_OK) {
        validity = VS_VALID_INVALID;
    } else {
        validity = VS_VALID_OK;
    }

    if (validity == VS_VALID_OK) {
        s->consecutive_invalid = 0;

        push_sample(s, range_mm);
        uint16_t med_mm = compute_median(s);
        float dist_m = med_mm / 1000.0f;

        /* EMA da distância (pós-mediana). */
        float dist_smooth;
        if (s->buf_count < VS_MEDIAN_WINDOW) {
            dist_smooth = dist_m; /* janela ainda incompleta: valor direto */
        } else {
            dist_smooth = VS_DIST_EMA_ALPHA * dist_m +
                          (1.0f - VS_DIST_EMA_ALPHA) * s->state.distance_m;
        }
        s->state.distance_m = dist_smooth;

        /* Estimativa da velocidade relativa: v = -(d_now - d_prev) / dt. */
        if (s->has_prev) {
            int64_t dt_us = now_us - s->prev_time_us;
            if (dt_us >= VS_MIN_DT_US && dt_us <= VS_MAX_DT_US) {
                float dt_s = (float)dt_us / 1e6f;
                float v_inst = -(dist_smooth - s->prev_distance_m) / dt_s;

                if (s->vel_initialized) {
                    s->vel_filtered = VS_VEL_EMA_ALPHA * v_inst +
                                      (1.0f - VS_VEL_EMA_ALPHA) * s->vel_filtered;
                } else {
                    s->vel_filtered = v_inst;
                    s->vel_initialized = true;
                }
                s->state.rel_vel_mps = s->vel_filtered;
            }
            /* dt fora da faixa: mantém a última velocidade. */
        }

        s->has_prev = true;
        s->prev_distance_m = dist_smooth;
        s->prev_time_us = now_us;
    } else {
        s->consecutive_invalid++;
        if (s->consecutive_invalid >= VS_MAX_INVALID_SEQ) {
            /* Sem baseline confiável: zera a velocidade e descarta o histórico. */
            s->has_prev = false;
            s->vel_initialized = false;
            s->state.rel_vel_mps = 0.0f;
        }
        /* Nota (PROVISÓRIO): mantém a última distância conhecida; a ECU 2 deve
         * considerar o byte "validity" antes de usar o valor. */
    }

    s->state.validity = validity;
}

void vehicle_sensor_get_state(const vehicle_sensor_t *s, vehicle_sensor_state_t *out)
{
    *out = s->state;
}
