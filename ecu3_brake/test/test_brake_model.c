/*
 * test_brake_model.c
 *
 * Testes de unidade (HOST) do modelo de velocidade da ECU 3 (brake_model).
 *
 * Compilar/rodar:
 *
 *   gcc -std=c99 -Wall -I../main test_brake_model.c ../main/brake_model.c -o test_bm
 *   ./test_bm
 *
 * Cobre: aceleração, desaceleração progressiva, convergência e não-negatividade
 * da velocidade estimada.
 */

#include <stdio.h>
#include "brake_model.h"

static int failures = 0;

#define CHECK(cond, msg) do { \
    if (!(cond)) { printf("  FALHA: %s\n", msg); failures++; } \
} while (0)

#define CHECK_NEAR(a, b, tol, msg) do { \
    float _a = (a), _b = (b); \
    if ((_a - _b) > (tol) || (_b - _a) > (tol)) { \
        printf("  FALHA: %s (%.4f vs %.4f)\n", msg, _a, _b); failures++; \
    } \
} while (0)

int main(void)
{
    brake_model_t m;
    brake_model_init(&m);
    m.cfg.pwm_to_speed_k = 0.01f; /* 100% PWM = 1 m/s */
    m.cfg.tau_s = 0.2f;

    printf("== BM1. Velocidade inicial zero ==\n");
    CHECK_NEAR(brake_model_get_speed_mps(&m), 0.0f, 0.0001f, "velocidade inicial 0");

    printf("== BM2. Aceleração (60%% PWM -> 0,6 m/s) ==\n");
    float prev = 0.0f;
    bool monotonic = true;
    for (int i = 0; i < 200; i++) {
        brake_model_update(&m, 60.0f, 0.01f);
        if (brake_model_get_speed_mps(&m) < prev - 1e-6f) {
            monotonic = false;
        }
        prev = brake_model_get_speed_mps(&m);
    }
    CHECK(monotonic, "velocidade cresce monotonamente");
    CHECK_NEAR(brake_model_get_speed_mps(&m), 0.6f, 0.05f, "converge para 0,6 m/s");
    printf("   vel = %.4f m/s\n", brake_model_get_speed_mps(&m));

    printf("== BM3. Desaceleração (0%% PWM -> ~0) ==\n");
    float decel_positive = false;
    for (int i = 0; i < 200; i++) {
        brake_model_update(&m, 0.0f, 0.01f);
        if (brake_model_get_eff_decel_mps2(&m) > 0.0f) {
            decel_positive = true;
        }
    }
    CHECK(decel_positive, "desaceleração efetiva positiva durante a frenagem");
    CHECK(brake_model_get_speed_mps(&m) < 0.02f, "velocidade próxima de 0 após frenagem");
    CHECK(brake_model_get_speed_mps(&m) >= 0.0f, "velocidade nunca negativa");
    printf("   vel = %.4f m/s\n", brake_model_get_speed_mps(&m));

    if (failures == 0) {
        printf("\nTODOS OS TESTES PASSARAM.\n");
        return 0;
    }
    printf("\n%d TESTE(S) FALHARAM.\n", failures);
    return 1;
}
