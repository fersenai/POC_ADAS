/*
 * aeb_logic.h
 *
 * Máquina de estados e lógica de decisão do AEB (ECU 2). Módulo PURO
 * (testável em host), sem dependência de ESP-IDF.
 *
 * Estados: INACTIVE, MONITORING, WARNING, BRAKING, FAULT.
 *
 * Convenção: v_rel > 0 = aproximação; v_rel < 0 = afastamento.
 * O TTC é calculado SOMENTE em aproximação com velocidade relativa
 * suficientemente diferente de zero.
 */

#ifndef AEB_LOGIC_H
#define AEB_LOGIC_H

#include <stdint.h>
#include <stdbool.h>
#include "aeb_types.h"

/* ============================================================================
 * PARÂMETROS AEB (PROVISÓRIOS) — centralizados para posterior validação.
 * ========================================================================== */
#define AEB_TTC_WARNING_S          2.0f   /* TTC abaixo => WARNING            */
#define AEB_TTC_BRAKING_S          1.0f   /* TTC abaixo => BRAKING            */
#define AEB_DIST_WARNING_M         5.0f   /* distância abaixo => WARNING      */
#define AEB_DIST_BRAKING_M         2.0f   /* distância abaixo => BRAKING      */
#define AEB_MIN_REL_VEL_TTC_MPS    0.5f   /* abaixo disso não há aproximação  */
#define AEB_REQ_DECEL_MPS2         6.0f   /* desaceleração solicitada em BRAKING */
#define AEB_HYSTERESIS_FACTOR      1.5f   /* histerese p/ limpar o risco      */
#define AEB_FAULT_RECOVER_SAMPLES  5      /* ticks válidos p/ sair de FAULT   */

/* Valor de TTC usado quando não é aplicável (sem risco de colisão). */
#define AEB_TTC_NONE 1000.0f

typedef struct {
    float ttc_s;             /* TTC (s); AEB_TTC_NONE se não aplicável */
    bool  brake_request;     /* true se BRAKING */
    float req_decel_mps2;    /* desaceleração solicitada (0 fora de BRAKING) */
} aeb_decision_t;

typedef struct {
    aeb_state_t    state;
    aeb_decision_t decision;
    float last_distance_m;
    float last_rel_vel_mps;
    uint8_t good_streak;     /* amostras válidas consecutivas */
    uint8_t bad_streak;      /* amostras inválidas consecutivas */
} aeb_logic_t;

void aeb_logic_init(aeb_logic_t *l);

/*
 * Atualiza a máquina de estados com uma nova amostra.
 *   distance_m / rel_vel_mps: valores convertidos (m e m/s).
 *   input_valid: false indica ausência de dados confiáveis (timeout, dados
 *                inválidos, falha de sensor). NÃO é interpretado como
 *                "ausência de risco" — leva a FAULT.
 */
void aeb_logic_update(aeb_logic_t *l, float distance_m, float rel_vel_mps, bool input_valid);

aeb_state_t aeb_logic_get_state(const aeb_logic_t *l);
const aeb_decision_t *aeb_logic_get_decision(const aeb_logic_t *l);

#endif /* AEB_LOGIC_H */
