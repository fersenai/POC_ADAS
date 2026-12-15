/*
 * test_aeb.c
 *
 * Testes de unidade (HOST) da ECU 2: lógica de decisão (aeb_logic) e
 * controlador (aeb_controller).
 *
 * Compilar/rodar (fora do ESP-IDF):
 *
 *   gcc -std=c99 -Wall -I../main -I../../common/include \
 *       test_aeb.c ../main/aeb_logic.c ../main/aeb_controller.c -o test_aeb
 *   ./test_aeb
 *
 * Cobre: TTC, detecção de risco, WARNING, BRAKING, receding, perda de
 * comunicação (timeout), dados inválidos, recuperação de FAULT, tratamento de
 * "out of range" e timeout da ECU 3 durante BRAKING.
 */

#include <stdio.h>
#include <string.h>
#include "aeb_logic.h"
#include "aeb_controller.h"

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

/* ------------------------------------------------------------------------- */
/* aeb_logic                                                                */
/* ------------------------------------------------------------------------- */

static void test_logic_ttc(void)
{
    printf("== L1. Cálculo do TTC ==\n");
    aeb_logic_t l;
    aeb_logic_init(&l);
    aeb_logic_update(&l, 3.0f, 2.0f, true); /* ttc = 1.5 s */
    const aeb_decision_t *d = aeb_logic_get_decision(&l);
    CHECK_NEAR(d->ttc_s, 1.5f, 0.001f, "ttc = 1,5 s");
}

static void test_logic_warning(void)
{
    printf("== L2. Entrada em WARNING ==\n");
    aeb_logic_t l;
    aeb_logic_init(&l);
    aeb_logic_update(&l, 3.0f, 2.0f, true); /* ttc 1,5 s (entre 1 e 2) */
    CHECK(aeb_logic_get_state(&l) == AEB_STATE_WARNING, "deve entrar em WARNING");
    CHECK(aeb_logic_get_decision(&l)->brake_request == false, "WARNING não freia");
}

static void test_logic_braking(void)
{
    printf("== L3. Entrada em BRAKING ==\n");
    aeb_logic_t l;
    aeb_logic_init(&l);
    aeb_logic_update(&l, 1.5f, 2.0f, true); /* ttc = 0,75 s */
    CHECK(aeb_logic_get_state(&l) == AEB_STATE_BRAKING, "deve entrar em BRAKING");
    const aeb_decision_t *d = aeb_logic_get_decision(&l);
    CHECK(d->brake_request == true, "BRAKING solicita frenagem");
    CHECK_NEAR(d->req_decel_mps2, AEB_REQ_DECEL_MPS2, 0.001f, "desaceleração solicitada");
}

static void test_logic_receding(void)
{
    printf("== L4. Afastamento (sem risco) ==\n");
    aeb_logic_t l;
    aeb_logic_init(&l);
    aeb_logic_update(&l, 5.0f, -1.0f, true); /* afastando */
    CHECK(aeb_logic_get_state(&l) == AEB_STATE_MONITORING, "deve permanecer MONITORING");
    CHECK(aeb_logic_get_decision(&l)->brake_request == false, "não freia");
    CHECK(aeb_logic_get_decision(&l)->ttc_s == AEB_TTC_NONE, "ttc não aplicável");
}

static void test_logic_data_loss(void)
{
    printf("== L5. Perda de dados -> FAULT ==\n");
    aeb_logic_t l;
    aeb_logic_init(&l);
    aeb_logic_update(&l, 5.0f, 1.0f, true);
    CHECK(aeb_logic_get_state(&l) == AEB_STATE_MONITORING, "preparação");
    aeb_logic_update(&l, 0.0f, 0.0f, false); /* perda de dados */
    CHECK(aeb_logic_get_state(&l) == AEB_STATE_FAULT, "deve entrar em FAULT");
    CHECK(aeb_logic_get_decision(&l)->brake_request == false, "FAULT não freia");
}

static void test_logic_recovery(void)
{
    printf("== L6. Recuperação de FAULT ==\n");
    aeb_logic_t l;
    aeb_logic_init(&l);
    aeb_logic_update(&l, 5.0f, 1.0f, true);
    aeb_logic_update(&l, 0.0f, 0.0f, false);
    CHECK(aeb_logic_get_state(&l) == AEB_STATE_FAULT, "preparação");

    for (int i = 0; i < AEB_FAULT_RECOVER_SAMPLES - 1; i++) {
        aeb_logic_update(&l, 5.0f, 1.0f, true);
    }
    CHECK(aeb_logic_get_state(&l) == AEB_STATE_FAULT, "ainda recuperando");
    aeb_logic_update(&l, 5.0f, 1.0f, true);
    CHECK(aeb_logic_get_state(&l) == AEB_STATE_MONITORING, "recuperou para MONITORING");
}

static void test_logic_braking_hold(void)
{
    printf("== L7. BRAKING mantido perto do obstáculo com v_rel baixa ==\n");
    aeb_logic_t l;
    aeb_logic_init(&l);
    aeb_logic_update(&l, 0.5f, 1.0f, true);
    CHECK(aeb_logic_get_state(&l) == AEB_STATE_BRAKING, "preparação (BRAKING)");

    aeb_logic_update(&l, 0.3f, 0.4f, true); /* desacelerando abaixo do mínimo */
    CHECK(aeb_logic_get_state(&l) == AEB_STATE_BRAKING, "v_rel < mínimo não libera o freio");
    aeb_logic_update(&l, 0.3f, 0.0f, true); /* parado em frente ao obstáculo */
    CHECK(aeb_logic_get_state(&l) == AEB_STATE_BRAKING, "parado perto do obstáculo mantém o freio");
    CHECK(aeb_logic_get_decision(&l)->brake_request == true, "solicitação de frenagem mantida");
}

static void test_logic_braking_release(void)
{
    printf("== L8. BRAKING liberado quando o obstáculo sai da zona ==\n");
    aeb_logic_t l;
    aeb_logic_init(&l);
    aeb_logic_update(&l, 0.5f, 1.0f, true);
    CHECK(aeb_logic_get_state(&l) == AEB_STATE_BRAKING, "preparação (BRAKING)");

    aeb_logic_update(&l, AEB_NO_OBSTACLE_DISTANCE_M, 0.0f, true); /* out of range */
    CHECK(aeb_logic_get_state(&l) == AEB_STATE_MONITORING, "sem obstáculo -> MONITORING");
    CHECK(aeb_logic_get_decision(&l)->brake_request == false, "freio liberado");
}

/* ------------------------------------------------------------------------- */
/* aeb_controller                                                           */
/* ------------------------------------------------------------------------- */

static void feed_valid(aeb_controller_t *c, int64_t t, uint16_t dist_raw, int16_t rel_raw,
                       uint8_t validity, uint8_t alive)
{
    aeb_msg_distance_t m;
    memset(&m, 0, sizeof(m));
    m.distance_m_raw = dist_raw;
    m.rel_vel_raw = rel_raw;
    m.validity = validity;
    aeb_alive_set(&m.alive, alive);
    aeb_controller_rx_distance(c, &m, t);
}

static void test_ctrl_reception(void)
{
    printf("== C1. Recepção válida -> MONITORING ==\n");
    aeb_controller_t c;
    aeb_controller_init(&c);
    int64_t t = 1000000;
    feed_valid(&c, t, 500, 100, 0x00, 0); /* 5 m, 1 m/s */
    aeb_controller_run(&c, t);
    CHECK(aeb_controller_get_state(&c) == AEB_STATE_MONITORING, "deve monitorar");
}

static void test_ctrl_invalid_data(void)
{
    printf("== C2. Dados inválidos são ignorados ==\n");
    aeb_controller_t c;
    aeb_controller_init(&c);
    int64_t t = 1000000;
    feed_valid(&c, t, 500, 100, AEB_VALIDITY_SENSOR_ERROR, 0); /* inválido */
    aeb_controller_run(&c, t);
    CHECK(aeb_controller_get_state(&c) == AEB_STATE_INACTIVE, "sem dados utilizáveis");
}

static void test_ctrl_timeout(void)
{
    printf("== C3. Timeout da ECU1 -> FAULT ==\n");
    aeb_controller_t c;
    aeb_controller_init(&c);
    int64_t t = 1000000;
    feed_valid(&c, t, 500, 100, 0x00, 0);
    aeb_controller_run(&c, t);
    CHECK(aeb_controller_get_state(&c) == AEB_STATE_MONITORING, "preparação");

    aeb_controller_run(&c, t + AEB_ECU1_TIMEOUT_US + 1);
    CHECK(aeb_controller_get_state(&c) == AEB_STATE_FAULT, "timeout -> FAULT");
    CHECK(aeb_controller_get_faults(&c) & AEB_FAULT_ECU1_TIMEOUT, "flag de timeout ECU1");
}

static void test_ctrl_out_of_range(void)
{
    printf("== C4. Out of range = sem obstáculo (seguro) ==\n");
    aeb_controller_t c;
    aeb_controller_init(&c);
    int64_t t = 1000000;
    feed_valid(&c, t, 0, 0, AEB_VALIDITY_OUT_OF_RANGE, 0);
    aeb_controller_run(&c, t);
    CHECK(aeb_controller_get_state(&c) == AEB_STATE_MONITORING, "sem risco");
    CHECK(aeb_controller_get_faults(&c) == AEB_FAULT_NONE, "sem falha");
}

static void test_ctrl_brake_command(void)
{
    printf("== C5. Comando de freio (BRAKING) ==\n");
    aeb_controller_t c;
    aeb_controller_init(&c);
    int64_t t = 1000000;
    feed_valid(&c, t, 100, 200, 0x00, 0); /* 1 m, 2 m/s -> ttc 0,5 s */
    aeb_controller_run(&c, t);
    CHECK(aeb_controller_get_state(&c) == AEB_STATE_BRAKING, "deve frear");

    aeb_msg_brake_command_t cmd;
    aeb_controller_get_brake_command(&c, &cmd);
    CHECK(cmd.aeb_state == AEB_STATE_BRAKING, "estado AEB no comando");
    CHECK(cmd.flags & AEB_BRAKE_FLAG_REQUEST, "flag de solicitação");
    CHECK_NEAR(cmd.req_decel_raw * AEB_DECEL_SCALE_MPS2, AEB_REQ_DECEL_MPS2, 0.01f,
               "desaceleração solicitada");
    CHECK(cmd.validity == AEB_CMD_VALIDITY_OK, "comando válido");
}

static void test_ctrl_ecu3_timeout(void)
{
    printf("== C6. Timeout da ECU3 durante BRAKING -> FAULT ==\n");
    aeb_controller_t c;
    aeb_controller_init(&c);
    int64_t t = 1000000;

    aeb_msg_brake_status_t bs;
    memset(&bs, 0, sizeof(bs));
    aeb_alive_set(&bs.alive, 0);
    aeb_controller_rx_brake_status(&c, &bs, t);

    /* Leva para BRAKING, mantendo a ECU1 fresca. */
    for (int i = 0; i < 3; i++) {
        feed_valid(&c, t + i * 10000, 100, 200, 0x00, (uint8_t)i);
        aeb_controller_run(&c, t + i * 10000);
    }
    CHECK(aeb_controller_get_state(&c) == AEB_STATE_BRAKING, "preparação (BRAKING)");

    /* Avança além do timeout da ECU3, mas mantém a ECU1 fresca. */
    int64_t t2 = t + AEB_ECU3_TIMEOUT_US + 1000;
    feed_valid(&c, t2, 100, 200, 0x00, 10);
    aeb_controller_run(&c, t2);
    CHECK(aeb_controller_get_state(&c) == AEB_STATE_FAULT, "timeout ECU3 -> FAULT");
    CHECK(aeb_controller_get_faults(&c) & AEB_FAULT_ECU3_TIMEOUT, "flag de timeout ECU3");
}

static void test_ctrl_alive_stuck_saturates(void)
{
    printf("== C7. Alive travado não é destravado por estouro do contador ==\n");
    aeb_controller_t c;
    aeb_controller_init(&c);
    int64_t t = 1000000;
    for (int i = 0; i < 10; i++) {
        feed_valid(&c, t, 500, 0, 0x00, (uint8_t)i);
        aeb_controller_run(&c, t);
        t += 20000;
    }

    bool accepted = false;
    for (int i = 0; i < 600; i++) {
        int64_t before = c.ecu1_last_us;
        feed_valid(&c, t, 500, 0, 0x00, 7); /* transmissor congelado */
        aeb_controller_run(&c, t);
        if (i >= AEB_ALIVE_STUCK_LIMIT && c.ecu1_last_us != before) {
            accepted = true;
        }
        t += 20000;
    }
    CHECK(!accepted, "nenhuma amostra congelada aceita após travar");
    CHECK(c.ecu1_stale, "continua marcado como stale");
    CHECK(aeb_controller_get_state(&c) == AEB_STATE_FAULT, "permanece em FAULT");
}

int main(void)
{
    test_logic_ttc();
    test_logic_warning();
    test_logic_braking();
    test_logic_receding();
    test_logic_data_loss();
    test_logic_recovery();
    test_logic_braking_hold();
    test_logic_braking_release();

    test_ctrl_reception();
    test_ctrl_invalid_data();
    test_ctrl_timeout();
    test_ctrl_out_of_range();
    test_ctrl_brake_command();
    test_ctrl_ecu3_timeout();
    test_ctrl_alive_stuck_saturates();

    if (failures == 0) {
        printf("\nTODOS OS TESTES PASSARAM.\n");
        return 0;
    }
    printf("\n%d TESTE(S) FALHARAM.\n", failures);
    return 1;
}
