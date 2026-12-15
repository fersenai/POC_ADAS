/*
 * ECU 3 - Brake Controller (Projeto AEB)
 *
 * Firmware de acionamento dos dois motores DC (ponte H L293D) e execução da
 * frenagem automática comandada pela ECU 2.
 *
 *   - Recebe da ECU2 o Brake Command (estado AEB, solicitação de frenagem,
 *     desaceleração solicitada, validade);
 *   - Executa a máquina de estados (IDLE/ACCELERATING/RUNNING/BRAKING/STOPPED/
 *     RELEASE/FAULT);
 *   - Controla os dois motores via L293D (PWM LEDC) com rampa progressiva;
 *   - Estima a velocidade por modelo matemático (malha aberta);
 *   - Transmite para a ECU2 o Brake Status e o Brake Diagnostic;
 *   - Trata falhas (timeout/alive/comando inválido) com parada segura.
 *
 * Segurança:
 *   - O acionamento só é permitido com a ECU2 presente (comando CAN válido).
 *   - Botão START (opcional) liga/desliga o acionamento.
 *   - Botão E-STOP (opcional) desabilita os motores imediatamente.
 *   - Perda de comunicação NÃO é interpretada como solicitação de frenagem.
 */

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "driver/twai.h"
#include "aeb_can_interface.h"
#include "brake_controller.h"
#include "motor_driver.h"
#include "can_driver.h"

#define TAG "ecu3_brake"

/* Período do laço de controle (PROVISÓRIO). */
#define CTRL_PERIOD_MS 10

static brake_controller_t s_ctrl;
static SemaphoreHandle_t s_mutex;

typedef struct {
    gpio_num_t gpio;
    bool debounced;   /* pressionado (debounced) */
    uint8_t cnt;      /* amostras consecutivas iguais */
    bool last_raw;
} btn_t;

static btn_t s_start_btn;
static btn_t s_estop_btn;

static const char *drive_state_str(drive_state_t s)
{
    switch (s) {
    case DRIVE_STATE_IDLE:        return "IDLE";
    case DRIVE_STATE_ACCELERATING: return "ACCELERATING";
    case DRIVE_STATE_RUNNING:     return "RUNNING";
    case DRIVE_STATE_BRAKING:     return "BRAKING";
    case DRIVE_STATE_STOPPED:     return "STOPPED";
    case DRIVE_STATE_RELEASE:     return "RELEASE";
    case DRIVE_STATE_FAULT:       return "FAULT";
    default:                      return "?";
    }
}

static void btn_init(btn_t *b, gpio_num_t gpio)
{
    memset(b, 0, sizeof(*b));
    if (gpio == 0) {
        return;
    }
    b->gpio = gpio;
    gpio_config_t io = {
        .pin_bit_mask = BIT64(gpio),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,   /* botão ativo em nível baixo */
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
    b->last_raw = (gpio_get_level(gpio) == 0);
    b->debounced = b->last_raw;
}

static void btn_update(btn_t *b)
{
    if (b->gpio == 0) {
        return;
    }
    bool raw = (gpio_get_level(b->gpio) == 0);
    if (raw == b->last_raw) {
        if (b->cnt < 255) {
            b->cnt++;
        }
    } else {
        b->last_raw = raw;
        b->cnt = 0;
    }
    if (b->cnt >= 3) {
        b->debounced = raw;
    }
}

/* ---------------------------------------------------------------------------
 * Task de recepção CAN.
 * ------------------------------------------------------------------------- */
static void rx_task(void *arg)
{
    twai_message_t msg;

    while (1) {
        if (can_driver_receive(&msg) != ESP_OK) {
            continue;
        }
        if (msg.identifier != AEB_CAN_ID_BRAKE_COMMAND) {
            continue;
        }
        if (msg.data_length_code != AEB_DLC_BRAKE_COMMAND) {
            ESP_LOGW(TAG, "Brake Command com DLC inválido: %u", msg.data_length_code);
            continue;
        }

        int64_t now_us = esp_timer_get_time();
        xSemaphoreTake(s_mutex, portMAX_DELAY);
        brake_controller_rx_command(&s_ctrl, (aeb_msg_brake_command_t *)msg.data, now_us);
        xSemaphoreGive(s_mutex);

        aeb_msg_brake_command_t *cmd = (aeb_msg_brake_command_t *)msg.data;
        ESP_LOGI(TAG, "cmd AEB: state=%u req=%u decel=%.2f m/s2 valid=%u",
                 cmd->aeb_state,
                 (cmd->flags & AEB_BRAKE_FLAG_REQUEST) ? 1 : 0,
                 cmd->req_decel_raw * AEB_DECEL_SCALE_MPS2,
                 cmd->validity);
    }
}

/* ---------------------------------------------------------------------------
 * Task de controle: máquina de estados + motores + transmissão.
 * ------------------------------------------------------------------------- */
static void ctrl_task(void *arg)
{
    drive_state_t prev_state = DRIVE_STATE_IDLE;
    bool start_was = false;
    bool estop_was = false;
    uint32_t log_counter = 0;
    TickType_t last_status = xTaskGetTickCount();
    TickType_t last_diag = xTaskGetTickCount();

    while (1) {
        int64_t now_us = esp_timer_get_time();

        /* Botões (debounce). */
        btn_update(&s_start_btn);
        btn_update(&s_estop_btn);

        xSemaphoreTake(s_mutex, portMAX_DELAY);

        if (s_start_btn.debounced && !start_was) {
            brake_controller_signal_start(&s_ctrl);
        }
        start_was = s_start_btn.debounced;

        if (s_estop_btn.debounced && !estop_was) {
            brake_controller_signal_estop(&s_ctrl);
        }
        estop_was = s_estop_btn.debounced;
        brake_controller_set_estop_held(&s_ctrl, s_estop_btn.debounced);

        brake_controller_tick(&s_ctrl, now_us);

        aeb_msg_brake_status_t status;
        aeb_msg_brake_diag_t diag;
        brake_controller_get_brake_status(&s_ctrl, &status);
        brake_controller_get_brake_diag(&s_ctrl, &diag);
        drive_state_t state = brake_controller_get_state(&s_ctrl);

        xSemaphoreGive(s_mutex);

        /* Transmissões periódicas. */
        if ((xTaskGetTickCount() - last_status) >= pdMS_TO_TICKS(AEB_PERIOD_BRAKE_STATUS_MS)) {
            can_driver_send_brake_status(&status);
            last_status = xTaskGetTickCount();
        }
        if ((xTaskGetTickCount() - last_diag) >= pdMS_TO_TICKS(AEB_PERIOD_BRAKE_DIAG_MS)) {
            can_driver_send_brake_diag(&diag);
            last_diag = xTaskGetTickCount();
        }

        /* Logs de diagnóstico. */
        if (state != prev_state) {
            ESP_LOGI(TAG, "estado: %s -> %s", drive_state_str(prev_state), drive_state_str(state));
            prev_state = state;
        }
        if ((++log_counter % 50) == 0) {
            ESP_LOGI(TAG, "pwm L/R=%d/%d%% vel=%.2f m/s decel=%.2f m/s2",
                     diag.pwm_left, diag.pwm_right,
                     status.speed_raw * AEB_SPEED_SCALE_KPH / 3.6f,
                     status.eff_decel_raw * AEB_DECEL_SCALE_MPS2);
        }

        vTaskDelay(pdMS_TO_TICKS(CTRL_PERIOD_MS));
    }
}

void app_main(void)
{
    /* 1) Barramento CAN. */
    ESP_ERROR_CHECK(can_driver_init());
    ESP_LOGI(TAG, "TWAI iniciado (TX=%d RX=%d)",
             CONFIG_AEB_CAN_TX_GPIO, CONFIG_AEB_CAN_RX_GPIO);

    /* 2) Motores (L293D + LEDC). */
    ESP_ERROR_CHECK(motor_driver_init());
    ESP_LOGI(TAG, "motores iniciados (IN1=%d IN2=%d EN12=%d IN3=%d IN4=%d EN34=%d)",
             CONFIG_AEB_L293D_IN1_GPIO, CONFIG_AEB_L293D_IN2_GPIO, CONFIG_AEB_L293D_EN12_GPIO,
             CONFIG_AEB_L293D_IN3_GPIO, CONFIG_AEB_L293D_IN4_GPIO, CONFIG_AEB_L293D_EN34_GPIO);

    /* 3) Botões (opcionais). */
    btn_init(&s_start_btn, CONFIG_AEB_START_BTN_GPIO);
    btn_init(&s_estop_btn, CONFIG_AEB_ESTOP_BTN_GPIO);

    /* 4) Controlador. */
    brake_controller_init(&s_ctrl);
    s_mutex = xSemaphoreCreateMutex();

    xTaskCreatePinnedToCore(rx_task, "ecu3_rx", AEB_TASK_STACK, NULL,
                            AEB_RX_TASK_PRIO, NULL, tskNO_AFFINITY);
    xTaskCreatePinnedToCore(ctrl_task, "ecu3_ctrl", AEB_TASK_STACK, NULL,
                            AEB_TX_TASK_PRIO, NULL, tskNO_AFFINITY);
}
