/*
 * aeb_types.h
 *
 * Tipos/estados funcionais compartilhados do projeto AEB (PURO, sem
 * dependência de ESP-IDF). Incluído tanto pela interface CAN quanto pelas
 * lógicas de decisão (testáveis em host).
 */

#ifndef AEB_TYPES_H
#define AEB_TYPES_H

/* Estado da ECU 2 (AEB Controller). */
typedef enum {
    AEB_STATE_INACTIVE = 0,
    AEB_STATE_MONITORING,
    AEB_STATE_WARNING,
    AEB_STATE_BRAKING,
    AEB_STATE_FAULT,
} aeb_state_t;

/* Estado do freio reportado pela ECU 3 (mensagem Brake Status). */
typedef enum {
    BRAKE_STATE_IDLE = 0,
    BRAKE_STATE_APPLYING,
    BRAKE_STATE_HOLDING,
    BRAKE_STATE_FAULT,
} brake_state_t;

/* Máquina de estados interna da ECU 3 (controle dos motores). */
typedef enum {
    DRIVE_STATE_IDLE = 0,
    DRIVE_STATE_ACCELERATING,
    DRIVE_STATE_RUNNING,
    DRIVE_STATE_BRAKING,
    DRIVE_STATE_STOPPED,
    DRIVE_STATE_RELEASE,
    DRIVE_STATE_FAULT,
} drive_state_t;

/* Estado individual de um motor (reportado na mensagem Brake Diagnostic). */
typedef enum {
    MOTOR_STATE_OFF = 0,
    MOTOR_STATE_RUNNING,
    MOTOR_STATE_FAULT,
} motor_state_t;

#endif /* AEB_TYPES_H */
