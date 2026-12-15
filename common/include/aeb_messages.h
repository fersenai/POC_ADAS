/*
 * aeb_messages.h
 *
 * Definições das MENSAGENS CAN do projeto AEB (PURO, sem dependência de
 * ESP-IDF). Inclui IDs, DLCs, escalas, flags de validade e os payloads.
 *
 * IMPORTANTE: TODOS os valores (IDs, DLCs, períodos, escalas) são PROVISÓRIOS.
 * Regra do projeto: NÃO espalhe números mágicos; centralize AQUI.
 */

#ifndef AEB_MESSAGES_H
#define AEB_MESSAGES_H

#include <stdint.h>
#include "aeb_types.h"

/* ============================================================================
 * IDs CAN (PROVISÓRIOS)
 * ========================================================================== */

#define AEB_CAN_ID_VEHICLE_SPEED   (0x100U)  /* ECU1 -> ECU2 */
#define AEB_CAN_ID_DISTANCE        (0x101U)  /* ECU1 -> ECU2 */
#define AEB_CAN_ID_AEB_STATUS      (0x200U)  /* ECU2 -> ECU1 */
#define AEB_CAN_ID_BRAKE_COMMAND   (0x300U)  /* ECU2 -> ECU3 */
#define AEB_CAN_ID_BRAKE_STATUS    (0x301U)  /* ECU3 -> ECU2 */
#define AEB_CAN_ID_BRAKE_DIAG      (0x302U)  /* ECU3 -> ECU2 (diagnóstico) */

/* ============================================================================
 * DLC (PROVISÓRIOS)
 * ========================================================================== */

#define AEB_DLC_VEHICLE_SPEED   8
#define AEB_DLC_DISTANCE        8
#define AEB_DLC_AEB_STATUS      8
#define AEB_DLC_BRAKE_COMMAND   8
#define AEB_DLC_BRAKE_STATUS    8
#define AEB_DLC_BRAKE_DIAG      8

/* ============================================================================
 * PERÍODOS DE TRANSMISSÃO (PROVISÓRIOS, em ms)
 * ========================================================================== */

#define AEB_PERIOD_VEHICLE_SPEED_MS   20
#define AEB_PERIOD_DISTANCE_MS        20
#define AEB_PERIOD_AEB_STATUS_MS      50
#define AEB_PERIOD_BRAKE_COMMAND_MS   20
#define AEB_PERIOD_BRAKE_STATUS_MS    20
#define AEB_PERIOD_BRAKE_DIAG_MS      50

/* ============================================================================
 * ESCALAS E OFFSETS (PROVISÓRIOS)
 * ========================================================================== */

#define AEB_SPEED_SCALE_KPH   0.1f   /* LSB = 0,1 km/h                    */
#define AEB_SPEED_OFFSET_KPH  0.0f

#define AEB_DIST_SCALE_M      0.01f  /* LSB = 0,01 m                      */
#define AEB_DIST_OFFSET_M     0.0f

#define AEB_REL_VEL_SCALE_MPS 0.01f  /* LSB = 0,01 m/s (com sinal)        */

#define AEB_DECEL_SCALE_MPS2  0.01f  /* LSB = 0,01 m/s² (com sinal)       */

/* PWM dos motores (0..100 %). LSB = 1 %. */
#define AEB_PWM_SCALE_PCT     1.0f

/* ============================================================================
 * ALIVE COUNTER (PROVISÓRIO)
 *
 * O contador ocupa o nibble ALTO do byte "alive" de cada payload.
 * ========================================================================== */

#define AEB_ALIVE_MASK   0xF0U
#define AEB_ALIVE_SHIFT  4

/* ============================================================================
 * VALIDADE DO SENSOR (byte "validity" da mensagem Distance, PROVISÓRIO)
 *
 * Bit 0 (0x01): fora do alcance (out of range)
 * Bit 1 (0x02): medição inválida (sinal/sigma/fase baixos)
 * Bit 2 (0x04): erro de sensor/I2C
 * (valores espelhados em vehicle_sensor.h: VS_VALID_*)
 * ========================================================================== */
#define AEB_VALIDITY_OUT_OF_RANGE  (1U << 0)
#define AEB_VALIDITY_INVALID       (1U << 1)
#define AEB_VALIDITY_SENSOR_ERROR  (1U << 2)

/* ============================================================================
 * COMANDO DE FREIO (PROVISÓRIO)
 * ========================================================================== */

/* Flag do byte "flags" da mensagem Brake Command. */
#define AEB_BRAKE_FLAG_REQUEST  (1U << 0)  /* solicitação de frenagem */

/* Indicador de validade do comando (byte "validity"). */
#define AEB_CMD_VALIDITY_OK      0x00U
#define AEB_CMD_VALIDITY_FAULT   0x01U

/* ============================================================================
 * PAYLOADS (PROVISÓRIOS)
 *
 * Convenção de byte-order: little-endian (mesma convenção do exemplo original).
 * ========================================================================== */

typedef struct {
    uint16_t speed_kph_raw;   /* bytes 0-1: velocidade (LSB = 0,1 km/h) */
    uint8_t  alive;           /* byte 2: nibble alto = alive counter    */
    uint8_t  reserved[5];     /* bytes 3-7: reservado (= 0)             */
} __attribute__((packed)) aeb_msg_vehicle_speed_t;

typedef struct {
    uint16_t distance_m_raw;  /* bytes 0-1: distância (LSB = 0,01 m)       */
    int16_t  rel_vel_raw;     /* bytes 2-3: vel. relativa (LSB = 0,01 m/s) */
    uint8_t  alive;           /* byte 4: nibble alto = alive counter       */
    uint8_t  validity;        /* byte 5: flags AEB_VALIDITY_*              */
    uint8_t  reserved[2];     /* bytes 6-7: reservado (= 0)                */
} __attribute__((packed)) aeb_msg_distance_t;

typedef struct {
    uint8_t  state;           /* byte 0: aeb_state_t                     */
    uint8_t  alive;           /* byte 1: nibble alto = alive counter     */
    uint8_t  reserved[6];     /* bytes 2-7: reservado (= 0)              */
} __attribute__((packed)) aeb_msg_aeb_status_t;

typedef struct {
    uint8_t  aeb_state;       /* byte 0: aeb_state_t                        */
    uint8_t  flags;           /* byte 1: AEB_BRAKE_FLAG_*                   */
    int16_t  req_decel_raw;   /* bytes 2-3: desaceleração solicitada (LSB = 0,01 m/s²) */
    uint8_t  alive;           /* byte 4: nibble alto = alive counter        */
    uint8_t  validity;        /* byte 5: AEB_CMD_VALIDITY_*                 */
    uint8_t  reserved[2];     /* bytes 6-7: reservado (= 0)                 */
} __attribute__((packed)) aeb_msg_brake_command_t;

typedef struct {
    uint8_t  brake_state;     /* byte 0: brake_state_t                       */
    int16_t  eff_decel_raw;   /* bytes 1-2: desaceleração efetiva (LSB = 0,01 m/s²) */
    int16_t  speed_raw;       /* bytes 3-4: velocidade do modelo (LSB = 0,1 km/h)  */
    uint8_t  alive;           /* byte 5: nibble alto = alive counter         */
    uint8_t  validity;        /* byte 6: AEB_CMD_VALIDITY_*                  */
    uint8_t  reserved[1];     /* byte 7: reservado (= 0)                     */
} __attribute__((packed)) aeb_msg_brake_status_t;

typedef struct {
    uint8_t  pwm_left;        /* byte 0: PWM motor esquerdo (0..100 %)       */
    uint8_t  pwm_right;       /* byte 1: PWM motor direito (0..100 %)        */
    uint8_t  motor_state_left;  /* byte 2: motor_state_t                     */
    uint8_t  motor_state_right; /* byte 3: motor_state_t                     */
    uint8_t  alive;           /* byte 4: nibble alto = alive counter         */
    uint8_t  validity;        /* byte 5: AEB_CMD_VALIDITY_*                  */
    uint8_t  reserved[2];     /* bytes 6-7: reservado (= 0)                  */
} __attribute__((packed)) aeb_msg_brake_diag_t;

/* ============================================================================
 * HELPERS DE ALIVE COUNTER
 * ========================================================================== */

static inline uint8_t aeb_alive_next(uint8_t counter)
{
    return (uint8_t)((counter + 1) & 0x0F);
}

static inline void aeb_alive_set(uint8_t *alive_byte, uint8_t counter)
{
    *alive_byte = (uint8_t)((*alive_byte & ~AEB_ALIVE_MASK) |
                            ((counter << AEB_ALIVE_SHIFT) & AEB_ALIVE_MASK));
}

static inline uint8_t aeb_alive_get(uint8_t alive_byte)
{
    return (uint8_t)((alive_byte & AEB_ALIVE_MASK) >> AEB_ALIVE_SHIFT);
}

#endif /* AEB_MESSAGES_H */
