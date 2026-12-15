/*
 * l293d_driver.c
 *
 * Driver da ponte H L293D usando GPIO (direção) e LEDC (PWM de habilitação).
 *
 * Convenção de direção (PROVISÓRIA, pode ser invertida por fiação):
 *   FORWARD: IN1=1, IN2=0
 *   REVERSE: IN1=0, IN2=1
 *
 * Parada:
 *   COAST (roda livre): IN1=0, IN2=0  +  duty 0.
 *   BRAKE (dinâmica): IN1=1, IN2=1 (ambos os terminais do motor em nível baixo).
 * A estratégia padrão de parada é COAST (documentada). A frenagem dinâmica do
 * L293D deve ser validada experimentalmente antes de uso.
 */

#include <string.h>
#include "l293d_driver.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"

static const char *TAG = "l293d";

typedef struct {
    gpio_num_t      in1;
    gpio_num_t      in2;
    gpio_num_t      en;
    ledc_channel_t  ledc_ch;
} channel_cfg_t;

static const channel_cfg_t s_cfg[L293D_MOTOR_COUNT] = {
    { CONFIG_AEB_L293D_IN1_GPIO, CONFIG_AEB_L293D_IN2_GPIO, CONFIG_AEB_L293D_EN12_GPIO, LEDC_CHANNEL_0 },
    { CONFIG_AEB_L293D_IN3_GPIO, CONFIG_AEB_L293D_IN4_GPIO, CONFIG_AEB_L293D_EN34_GPIO, LEDC_CHANNEL_1 },
};

esp_err_t l293d_init(void)
{
    /* Timer LEDC (compartilhado pelos dois canais de PWM). */
    ledc_timer_config_t tcfg = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num       = LEDC_TIMER_0,
        .freq_hz         = CONFIG_AEB_PWM_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    esp_err_t err = ledc_timer_config(&tcfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ledc_timer_config: %s", esp_err_to_name(err));
        return err;
    }

    for (int i = 0; i < L293D_MOTOR_COUNT; i++) {
        /* GPIOs de direção. */
        gpio_config_t io = {
            .pin_bit_mask = (BIT64(s_cfg[i].in1) | BIT64(s_cfg[i].in2)),
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        err = gpio_config(&io);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "gpio_config (direção): %s", esp_err_to_name(err));
            return err;
        }
        gpio_set_level(s_cfg[i].in1, 0);
        gpio_set_level(s_cfg[i].in2, 0);

        /* Canal LEDC do pino de habilitação. */
        ledc_channel_config_t ccfg = {
            .gpio_num   = s_cfg[i].en,
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel    = s_cfg[i].ledc_ch,
            .intr_type  = LEDC_INTR_DISABLE,
            .timer_sel  = LEDC_TIMER_0,
            .duty       = 0,
            .hpoint     = 0,
        };
        err = ledc_channel_config(&ccfg);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "ledc_channel_config: %s", esp_err_to_name(err));
            return err;
        }
    }

    ESP_LOGI(TAG, "L293D inicializado (freq=%u Hz)", (unsigned)CONFIG_AEB_PWM_FREQ_HZ);
    return ESP_OK;
}

esp_err_t l293d_motor_set(l293d_motor_t motor, l293d_dir_t dir, uint32_t duty)
{
    if (motor >= L293D_MOTOR_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }
    if (duty > L293D_DUTY_MAX) {
        duty = L293D_DUTY_MAX;
    }

    const channel_cfg_t *c = &s_cfg[motor];

    switch (dir) {
    case L293D_DIR_FORWARD:
        gpio_set_level(c->in1, 1);
        gpio_set_level(c->in2, 0);
        break;
    case L293D_DIR_REVERSE:
        gpio_set_level(c->in1, 0);
        gpio_set_level(c->in2, 1);
        break;
    case L293D_DIR_BRAKE:
        gpio_set_level(c->in1, 1);
        gpio_set_level(c->in2, 1);
        break;
    case L293D_DIR_COAST:
    default:
        gpio_set_level(c->in1, 0);
        gpio_set_level(c->in2, 0);
        break;
    }

    esp_err_t err = ledc_set_duty(LEDC_LOW_SPEED_MODE, c->ledc_ch, duty);
    if (err == ESP_OK) {
        err = ledc_update_duty(LEDC_LOW_SPEED_MODE, c->ledc_ch);
    }
    return err;
}

esp_err_t l293d_motor_stop(l293d_motor_t motor)
{
    return l293d_motor_set(motor, L293D_DIR_COAST, 0);
}

void l293d_disable(void)
{
    for (int i = 0; i < L293D_MOTOR_COUNT; i++) {
        l293d_motor_set((l293d_motor_t)i, L293D_DIR_COAST, 0);
    }
}
