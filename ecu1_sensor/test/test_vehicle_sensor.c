/*
 * test_vehicle_sensor.c
 *
 * Testes de unidade (HOST) da camada de processamento vehicle_sensor.
 *
 * Como compilar e rodar (fora do ESP-IDF, com gcc):
 *
 *   gcc -std=c99 -Wall -I../main test_vehicle_sensor.c ../main/vehicle_sensor.c -o test_vs
 *   ./test_vs
 *
 * Cobre (lógica pura, sem hardware):
 *   - objeto se aproximando  -> velocidade relativa positiva;
 *   - objeto se afastando    -> velocidade relativa negativa;
 *   - distância constante    -> velocidade ~ 0;
 *   - medição inválida       -> flag INVALID;
 *   - fora de alcance        -> flag OUT_OF_RANGE;
 *   - erro de sensor/I2C     -> flag SENSOR_ERROR.
 *
 * Os testes de hardware (sensor inicializado, leitura real de distância e
 * transmissão CAN) são validados no alvo, via logs/diagnóstico do firmware.
 */

#include <stdio.h>
#include "vehicle_sensor.h"
#include "vl53l0x_status.h"

static int failures = 0;

#define CHECK(cond, msg) do { \
    if (!(cond)) { printf("  FALHA: %s\n", msg); failures++; } \
} while (0)

#define CHECK_NEAR(a, b, tol, msg) do { \
    float _a = (a), _b = (b); \
    if ((_a - _b) > (tol) || (_b - _a) > (tol)) { \
        printf("  FALHA: %s (%.3f vs %.3f)\n", msg, _a, _b); failures++; \
    } \
} while (0)

static void warmup(vehicle_sensor_t *s, uint16_t range_mm, int64_t *t)
{
    for (int i = 0; i < VS_MEDIAN_WINDOW; i++) {
        vehicle_sensor_process(s, range_mm, 0, true, *t);
        *t += 50000; /* 50 ms */
    }
}

int main(void)
{
    vehicle_sensor_t s;
    vehicle_sensor_state_t st;
    int64_t t;

    printf("== 1. Objeto se aproximando (v_rel > 0) ==\n");
    vehicle_sensor_init(&s);
    t = 1000000;
    warmup(&s, 2000, &t);
    for (int i = 0; i < 5; i++) {
        vehicle_sensor_process(&s, (uint16_t)(1800 - i * 100), 0, true, t);
        t += 50000;
    }
    vehicle_sensor_get_state(&s, &st);
    CHECK(st.validity == VS_VALID_OK, "aproximação deve ser válida");
    CHECK(st.rel_vel_mps > 0.0f, "aproximação => v_rel positiva");
    printf("   v_rel = %+.3f m/s\n", st.rel_vel_mps);

    printf("== 2. Objeto se afastando (v_rel < 0) ==\n");
    vehicle_sensor_init(&s);
    t = 1000000;
    warmup(&s, 1000, &t);
    for (int i = 0; i < 5; i++) {
        vehicle_sensor_process(&s, (uint16_t)(1200 + i * 100), 0, true, t);
        t += 50000;
    }
    vehicle_sensor_get_state(&s, &st);
    CHECK(st.rel_vel_mps < 0.0f, "afastamento => v_rel negativa");
    printf("   v_rel = %+.3f m/s\n", st.rel_vel_mps);

    printf("== 3. Distância constante (v_rel ~ 0) ==\n");
    vehicle_sensor_init(&s);
    t = 1000000;
    for (int i = 0; i < VS_MEDIAN_WINDOW + 5; i++) {
        vehicle_sensor_process(&s, 1500, 0, true, t);
        t += 50000;
    }
    vehicle_sensor_get_state(&s, &st);
    CHECK_NEAR(st.rel_vel_mps, 0.0f, 0.1f, "distância constante => v_rel ~ 0");
    CHECK_NEAR(st.distance_m, 1.5f, 0.02f, "distância filtrada ~ 1,5 m");
    printf("   dist=%.3f m, v_rel=%+.3f m/s\n", st.distance_m, st.rel_vel_mps);

    printf("== 4. Medição inválida (status != 0) ==\n");
    vehicle_sensor_init(&s);
    t = 1000000;
    warmup(&s, 1500, &t);
    vehicle_sensor_process(&s, 0, 2 /* signal_fail */, true, t);
    vehicle_sensor_get_state(&s, &st);
    CHECK(st.validity & VS_VALID_INVALID, "status!=0 => INVALID");
    printf("   valid=0x%02X\n", st.validity);

    printf("== 5. Fora de alcance ==\n");
    vehicle_sensor_init(&s);
    t = 1000000;
    vehicle_sensor_process(&s, VS_MAX_RANGE_MM + 1000, 0, true, t);
    vehicle_sensor_get_state(&s, &st);
    CHECK(st.validity & VS_VALID_OUT_OF_RANGE, "range > max => OUT_OF_RANGE");
    printf("   valid=0x%02X\n", st.validity);

    printf("== 6. Erro de sensor/I2C ==\n");
    vehicle_sensor_init(&s);
    t = 1000000;
    vehicle_sensor_process(&s, 0, 0, false, t);
    vehicle_sensor_get_state(&s, &st);
    CHECK(st.validity & VS_VALID_SENSOR_ERROR, "io_ok=false => SENSOR_ERROR");
    printf("   valid=0x%02X\n", st.validity);

    printf("== 7. Decodificação do registrador RESULT_RANGE_STATUS ==\n");
    /* O status fica nos bits 6..3: 11 = válido (ex.: 0x58 e 0x5E lidos do sensor). */
    CHECK(vl53l0x_decode_range_status(0x58) == VL53L0X_STATUS_VALID, "0x58 => válido");
    CHECK(vl53l0x_decode_range_status(0x5E) == VL53L0X_STATUS_VALID, "0x5E => válido");
    CHECK(vl53l0x_decode_range_status(4 << 3) == VL53L0X_STATUS_SIGNAL_FAIL, "4 => signal fail");
    CHECK(vl53l0x_decode_range_status(6 << 3) == VL53L0X_STATUS_PHASE_FAIL, "6 => phase fail");
    CHECK(vl53l0x_decode_range_status(8 << 3) == VL53L0X_STATUS_MIN_RANGE_FAIL, "8 => min range fail");
    CHECK(vl53l0x_decode_range_status(1 << 3) == VL53L0X_STATUS_HARDWARE_FAIL, "1 => hardware fail");
    CHECK(vl53l0x_decode_range_status(0x00) == VL53L0X_STATUS_NONE, "0 => sem atualização");

    printf("== 8. Medição real decodificada é aceita como válida ==\n");
    vehicle_sensor_init(&s);
    t = 1000000;
    vehicle_sensor_process(&s, 800, vl53l0x_decode_range_status(0x5E), true, t);
    vehicle_sensor_get_state(&s, &st);
    CHECK(st.validity == VS_VALID_OK, "status cru 0x5E => VS_VALID_OK");

    if (failures == 0) {
        printf("\nTODOS OS TESTES PASSARAM.\n");
        return 0;
    }
    printf("\n%d TESTE(S) FALHARAM.\n", failures);
    return 1;
}
