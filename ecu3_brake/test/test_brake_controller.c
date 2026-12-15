/*
 * test_brake_controller.c
 *
 * Testes de unidade (HOST) do brake_controller da ECU 3, com stubs do
 * motor_driver e do ESP-IDF (pasta stubs/).
 *
 * Compilar/rodar:
 *
 *   gcc -std=c99 -Wall -Istubs -I../main -I../../common/include \
 *       test_brake_controller.c ../main/brake_controller.c ../main/brake_model.c \
 *       -o test_bc
 *   ./test_bc
 *
 * Cobre: E-STOP mantido pressionado bloqueia a recuperação de FAULT e alive
 * counter travado não é destravado por estouro do contador.
 */

#include <stdio.h>
#include <string.h>
#include "brake_controller.h"
#include "motor_driver.h"

static int failures = 0;

#define CHECK(cond, msg) do { \
    if (!(cond)) { printf("  FALHA: %s\n", msg); failures++; } \
} while (0)

/* ---- Stubs do motor_driver ---- */
static bool s_motor_fault = false;
esp_err_t motor_driver_init(void) { return ESP_OK; }
void motor_driver_set_target(int8_t l, int8_t r) { (void)l; (void)r; }
void motor_driver_update(void) {}
void motor_driver_stop(void) {}
void motor_driver_emergency_stop(void) { s_motor_fault = true; }
void motor_driver_clear_fault(void) { s_motor_fault = false; }
int8_t motor_driver_get_pwm(motor_t m) { (void)m; return 0; }
motor_state_t motor_driver_get_state(motor_t m) { (void)m; return MOTOR_STATE_OFF; }

static void send_cmd(brake_controller_t *c, int64_t t, uint8_t alive)
{
    aeb_msg_brake_command_t m;
    memset(&m, 0, sizeof(m));
    m.validity = AEB_CMD_VALIDITY_OK;
    aeb_alive_set(&m.alive, alive);
    brake_controller_rx_command(c, &m, t);
}

static void test_estop_held_blocks_recovery(void)
{
    printf("== BC1. E-STOP pressionado bloqueia a recuperação ==\n");
    brake_controller_t c;
    brake_controller_init(&c);
    int64_t t = 1000000;
    uint8_t alive = 0;

    send_cmd(&c, t, alive++);
    brake_controller_tick(&c, t);

    brake_controller_set_estop_held(&c, true);
    brake_controller_signal_estop(&c);
    t += 10000;
    send_cmd(&c, t, alive++ & 0x0F);
    brake_controller_tick(&c, t);
    CHECK(brake_controller_get_state(&c) == DRIVE_STATE_FAULT, "E-STOP -> FAULT");

    for (int i = 0; i < 2; i++) { /* dois toques em START com E-STOP mantido */
        t += 10000;
        send_cmd(&c, t, alive++ & 0x0F);
        brake_controller_signal_start(&c);
        brake_controller_tick(&c, t);
    }
    CHECK(brake_controller_get_state(&c) == DRIVE_STATE_FAULT, "START não recupera com E-STOP mantido");
    CHECK(!c.drive_enabled, "acionamento continua desabilitado");
    CHECK(s_motor_fault, "motores continuam desabilitados");

    brake_controller_set_estop_held(&c, false);
    t += 10000;
    send_cmd(&c, t, alive++ & 0x0F);
    brake_controller_signal_start(&c);
    brake_controller_tick(&c, t);
    CHECK(brake_controller_get_state(&c) == DRIVE_STATE_IDLE, "E-STOP solto + START -> IDLE");
}

static void test_estop_held_at_tick_forces_fault(void)
{
    printf("== BC2. E-STOP mantido força FAULT mesmo sem borda ==\n");
    brake_controller_t c;
    brake_controller_init(&c);
    int64_t t = 1000000;
    send_cmd(&c, t, 0);
    brake_controller_set_estop_held(&c, true);
    brake_controller_tick(&c, t);
    CHECK(brake_controller_get_state(&c) == DRIVE_STATE_FAULT, "nível pressionado -> FAULT");
}

static void test_alive_stuck_saturates(void)
{
    printf("== BC3. Alive travado não é destravado por estouro ==\n");
    brake_controller_t c;
    brake_controller_init(&c);
    int64_t t = 1000000;
    bool accepted = false;
    for (int i = 0; i < 600; i++) {
        int64_t before = c.cmd_last_us;
        send_cmd(&c, t, 3); /* ECU2 congelada */
        if (i > AEB_ALIVE_STUCK_LIMIT && c.cmd_last_us != before) {
            accepted = true;
        }
        t += 20000;
    }
    CHECK(!accepted, "nenhum comando congelado aceito após travar");
    CHECK(c.cmd_alive_same >= AEB_ALIVE_STUCK_LIMIT, "contador continua acima do limite");
}

int main(void)
{
    test_estop_held_blocks_recovery();
    test_estop_held_at_tick_forces_fault();
    test_alive_stuck_saturates();

    if (failures == 0) {
        printf("\nTODOS OS TESTES PASSARAM.\n");
        return 0;
    }
    printf("\n%d TESTE(S) FALHARAM.\n", failures);
    return 1;
}
