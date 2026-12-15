/*
 * motor_driver.c
 *
 * Controle dos dois motores DC via L293D. Aplica comando de velocidade com
 * rampa progressiva (slew rate) para suavizar aceleração/desaceleração.
 */

#include "motor_driver.h"
#include "l293d_driver.h"

typedef struct {
    int8_t target_pct;    /* -100..100 */
    int8_t current_pct;   /* -100..100 */
} motor_channel_t;

static motor_channel_t s_motors[MOTOR_COUNT];
static bool s_fault = false;

esp_err_t motor_driver_init(void)
{
    for (int i = 0; i < MOTOR_COUNT; i++) {
        s_motors[i].target_pct = 0;
        s_motors[i].current_pct = 0;
    }
    s_fault = false;
    return l293d_init();
}

void motor_driver_set_target(int8_t left_pct, int8_t right_pct)
{
    s_motors[MOTOR_LEFT].target_pct = left_pct;
    s_motors[MOTOR_RIGHT].target_pct = right_pct;
}

static void ramp_one(motor_t m)
{
    motor_channel_t *c = &s_motors[m];
    int diff = (int)c->target_pct - (int)c->current_pct;
    if (diff == 0) {
        return;
    }
    int slew = (diff > 0) ? MOTOR_SLEW_ACCEL_PCT : MOTOR_SLEW_DECEL_PCT;
    if (diff > slew) {
        c->current_pct = (int8_t)(c->current_pct + slew);
    } else if (diff < -slew) {
        c->current_pct = (int8_t)(c->current_pct - slew);
    } else {
        c->current_pct = c->target_pct;
    }
}

static void apply_one(motor_t m)
{
    motor_channel_t *c = &s_motors[m];
    int8_t pct = c->current_pct;

    uint32_t duty;
    l293d_dir_t dir;

    if (pct > 0) {
        dir = L293D_DIR_FORWARD;
        duty = (uint32_t)(((uint32_t)pct * L293D_DUTY_MAX) / 100);
    } else if (pct < 0) {
        dir = L293D_DIR_REVERSE;
        duty = (uint32_t)(((uint32_t)(-pct) * L293D_DUTY_MAX) / 100);
    } else {
        dir = L293D_DIR_COAST;
        duty = 0;
    }

    l293d_motor_set((l293d_motor_t)m, dir, duty);
}

void motor_driver_update(void)
{
    if (s_fault) {
        return; /* motores desabilitados em FAULT */
    }
    /* Sincroniza a rampa: mesmo passo para os dois motores. */
    ramp_one(MOTOR_LEFT);
    ramp_one(MOTOR_RIGHT);
    apply_one(MOTOR_LEFT);
    apply_one(MOTOR_RIGHT);
}

void motor_driver_stop(void)
{
    for (int i = 0; i < MOTOR_COUNT; i++) {
        s_motors[i].target_pct = 0;
        s_motors[i].current_pct = 0;
        l293d_motor_stop((l293d_motor_t)i);
    }
}

void motor_driver_emergency_stop(void)
{
    s_fault = true;
    motor_driver_stop();
    l293d_disable();
}

void motor_driver_clear_fault(void)
{
    s_fault = false;
    for (int i = 0; i < MOTOR_COUNT; i++) {
        s_motors[i].target_pct = 0;
        s_motors[i].current_pct = 0;
    }
}

int8_t motor_driver_get_pwm(motor_t motor)
{
    if (motor >= MOTOR_COUNT) {
        return 0;
    }
    return s_motors[motor].current_pct;
}

motor_state_t motor_driver_get_state(motor_t motor)
{
    if (s_fault) {
        return MOTOR_STATE_FAULT;
    }
    if (motor >= MOTOR_COUNT) {
        return MOTOR_STATE_OFF;
    }
    return (s_motors[motor].current_pct != 0) ? MOTOR_STATE_RUNNING : MOTOR_STATE_OFF;
}
