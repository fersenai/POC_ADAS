/*
 * vl53l0x_status.h
 *
 * Códigos de status de ranging do VL53L0X e decodificação do registrador
 * RESULT_RANGE_STATUS (0x14). Módulo PURO (testável em host).
 */

#ifndef VL53L0X_STATUS_H
#define VL53L0X_STATUS_H

#include <stdint.h>

/* Códigos de status de ranging (convenção da API ST, VL53L0X_GetRangingMeasurementData). */
typedef enum {
    VL53L0X_STATUS_VALID             = 0,
    VL53L0X_STATUS_SIGMA_FAIL        = 1,
    VL53L0X_STATUS_SIGNAL_FAIL       = 2,
    VL53L0X_STATUS_MIN_RANGE_FAIL    = 3,
    VL53L0X_STATUS_PHASE_FAIL        = 4,
    VL53L0X_STATUS_HARDWARE_FAIL     = 5,
    VL53L0X_STATUS_WRAP_TARGET_FAIL  = 7,   /* alvo fora do alcance */
    VL53L0X_STATUS_XTALK_SIGNAL_FAIL = 8,
    VL53L0X_STATUS_NONE              = 255, /* sem atualização / código desconhecido */
} vl53l0x_range_status_t;

/* Converte o byte cru de RESULT_RANGE_STATUS no código vl53l0x_range_status_t. */
static inline uint8_t vl53l0x_decode_range_status(uint8_t raw)
{
    switch ((raw & 0x78U) >> 3) {
    case 11:
        return VL53L0X_STATUS_VALID;
    case 1:
    case 2:
    case 3:
        return VL53L0X_STATUS_HARDWARE_FAIL;
    case 6:
    case 9:
        return VL53L0X_STATUS_PHASE_FAIL;
    case 8:
    case 10:
        return VL53L0X_STATUS_MIN_RANGE_FAIL;
    case 4:
        return VL53L0X_STATUS_SIGNAL_FAIL;
    default:
        return VL53L0X_STATUS_NONE;
    }
}

#endif /* VL53L0X_STATUS_H */
