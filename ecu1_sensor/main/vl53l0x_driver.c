/*
 * vl53l0x_driver.c
 *
 * Driver VL53L0X (Time-of-Flight) para ESP-IDF (I2C nativo).
 *
 * Sequência de inicialização portada da implementação de referência da Pololu
 * (BSD-3-Clause) / ST API (STSW-IMG005). Apenas o barramento I2C é nativo do
 * ESP-IDF (esp_driver_i2c, exposto pelo componente "driver").
 */

#include <string.h>
#include "vl53l0x_driver.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "vl53l0x";

/* Timeouts (PROVISÓRIOS). */
#define VL53L0X_I2C_TIMEOUT_MS  100          /* transações I2C */
#define VL53L0X_IO_TIMEOUT_US   (500 * 1000) /* espera de ranging/calibração */

/* ----------------------- Registradores (ST API) --------------------------- */
#define REG_SYSRANGE_START                             0x00
#define REG_SYSTEM_SEQUENCE_CONFIG                     0x01
#define REG_SYSTEM_RANGE_CONFIG                        0x09
#define REG_SYSTEM_INTERRUPT_CONFIG_GPIO               0x0A
#define REG_SYSTEM_INTERRUPT_CLEAR                     0x0B
#define REG_RESULT_INTERRUPT_STATUS                    0x13
#define REG_RESULT_RANGE_STATUS                        0x14
#define REG_MSRC_CONFIG_CONTROL                        0x60
#define REG_MSRC_CONFIG_TIMEOUT_MACROP                 0x46
#define REG_PRE_RANGE_CONFIG_VCSEL_PERIOD              0x50
#define REG_PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI         0x51
#define REG_FINAL_RANGE_CONFIG_VCSEL_PERIOD            0x70
#define REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI       0x71
#define REG_FINAL_RANGE_CONFIG_MIN_COUNT_RATE_RTN_LIMIT 0x44
#define REG_OSC_CALIBRATE_VAL                          0xF8
#define REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0           0xB0
#define REG_GLOBAL_CONFIG_REF_EN_START_SELECT          0xB6
#define REG_DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD        0x4E
#define REG_DYNAMIC_SPAD_REF_EN_START_OFFSET           0x4F
#define REG_POWER_MANAGEMENT_GO1_POWER_FORCE           0x80
#define REG_VHV_CONFIG_PAD_SCL_SDA__EXTSUP_HV          0x89
#define REG_GPIO_HV_MUX_ACTIVE_HIGH                    0x84
#define REG_IDENTIFICATION_MODEL_ID                    0xC0

typedef enum {
    VCSEL_PERIOD_PRE_RANGE,
    VCSEL_PERIOD_FINAL_RANGE,
} vcsel_period_type_t;

typedef struct {
    bool tcc, msrc, dss, pre_range, final_range;
} seq_step_enables_t;

typedef struct {
    uint16_t pre_range_vcsel_period_pclks;
    uint16_t final_range_vcsel_period_pclks;
    uint16_t msrc_dss_tcc_mclks;
    uint16_t pre_range_mclks;
    uint16_t final_range_mclks;
    uint32_t msrc_dss_tcc_us;
    uint32_t pre_range_us;
    uint32_t final_range_us;
} seq_step_timeouts_t;

/* Estado do driver (instância única: um sensor por barramento). */
static i2c_master_bus_handle_t s_bus = NULL;
static i2c_master_dev_handle_t  s_dev = NULL;
static uint8_t  s_stop_variable = 0;
static uint32_t s_timing_budget_us = 0;

/* ------------------------------ I2C low-level ----------------------------- */

static esp_err_t write_reg(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(s_dev, buf, sizeof(buf), VL53L0X_I2C_TIMEOUT_MS);
}

static esp_err_t read_reg(uint8_t reg, uint8_t *val)
{
    return i2c_master_transmit_receive(s_dev, &reg, 1, val, 1, VL53L0X_I2C_TIMEOUT_MS);
}

static esp_err_t write_reg16(uint8_t reg, uint16_t val)
{
    uint8_t buf[3] = { reg, (uint8_t)(val >> 8), (uint8_t)(val & 0xFF) };
    return i2c_master_transmit(s_dev, buf, sizeof(buf), VL53L0X_I2C_TIMEOUT_MS);
}

static esp_err_t read_reg16(uint8_t reg, uint16_t *val)
{
    uint8_t buf[2];
    esp_err_t err = i2c_master_transmit_receive(s_dev, &reg, 1, buf, 2, VL53L0X_I2C_TIMEOUT_MS);
    if (err == ESP_OK) {
        *val = (uint16_t)((buf[0] << 8) | buf[1]);
    }
    return err;
}

static esp_err_t write_multi(uint8_t reg, const uint8_t *src, uint8_t n)
{
    uint8_t buf[8];
    if (n > (sizeof(buf) - 1)) {
        return ESP_ERR_INVALID_ARG;
    }
    buf[0] = reg;
    memcpy(&buf[1], src, n);
    return i2c_master_transmit(s_dev, buf, n + 1, VL53L0X_I2C_TIMEOUT_MS);
}

static esp_err_t read_multi(uint8_t reg, uint8_t *dst, uint8_t n)
{
    return i2c_master_transmit_receive(s_dev, &reg, 1, dst, n, VL53L0X_I2C_TIMEOUT_MS);
}

static bool timed_out(int64_t start_us, int64_t timeout_us)
{
    return (timeout_us > 0) && ((esp_timer_get_time() - start_us) > timeout_us);
}

/* ------------------------------ Helpers (ST) ------------------------------ */

static uint32_t calc_macro_period(uint8_t vcsel_period_pclks)
{
    return (((uint32_t)2304 * vcsel_period_pclks * 1655) + 500) / 1000;
}

static uint16_t decode_timeout(uint16_t reg_val)
{
    return (uint16_t)((reg_val & 0x00FF) << ((reg_val & 0xFF00) >> 8)) + 1;
}

static uint16_t encode_timeout(uint32_t timeout_mclks)
{
    uint32_t ls_byte = 0;
    uint16_t ms_byte = 0;

    if (timeout_mclks > 0) {
        ls_byte = timeout_mclks - 1;
        while ((ls_byte & 0xFFFFFF00) > 0) {
            ls_byte >>= 1;
            ms_byte++;
        }
        return (uint16_t)((ms_byte << 8) | (ls_byte & 0xFF));
    }
    return 0;
}

static uint32_t timeout_mclks_to_us(uint16_t mclks, uint8_t vcsel_period_pclks)
{
    uint32_t macro_period_ns = calc_macro_period(vcsel_period_pclks);
    return ((mclks * macro_period_ns) + 500) / 1000;
}

static uint32_t timeout_us_to_mclks(uint32_t us, uint8_t vcsel_period_pclks)
{
    uint32_t macro_period_ns = calc_macro_period(vcsel_period_pclks);
    return ((us * 1000) + (macro_period_ns / 2)) / macro_period_ns;
}

static uint8_t get_vcsel_period(vcsel_period_type_t type)
{
    uint8_t v = 0;
    uint8_t reg = (type == VCSEL_PERIOD_PRE_RANGE) ? REG_PRE_RANGE_CONFIG_VCSEL_PERIOD
                                                   : REG_FINAL_RANGE_CONFIG_VCSEL_PERIOD;
    read_reg(reg, &v);
    return (uint8_t)((v + 1) << 1);
}

static void get_seq_step_enables(seq_step_enables_t *e)
{
    uint8_t sc = 0;
    read_reg(REG_SYSTEM_SEQUENCE_CONFIG, &sc);
    e->tcc         = (sc >> 4) & 0x1;
    e->dss         = (sc >> 3) & 0x1;
    e->msrc        = (sc >> 2) & 0x1;
    e->pre_range   = (sc >> 6) & 0x1;
    e->final_range = (sc >> 7) & 0x1;
}

static void get_seq_step_timeouts(const seq_step_enables_t *e, seq_step_timeouts_t *t)
{
    uint8_t msrc = 0;
    uint16_t v = 0;

    t->pre_range_vcsel_period_pclks = get_vcsel_period(VCSEL_PERIOD_PRE_RANGE);

    read_reg(REG_MSRC_CONFIG_TIMEOUT_MACROP, &msrc);
    t->msrc_dss_tcc_mclks = (uint16_t)(msrc + 1);
    t->msrc_dss_tcc_us = timeout_mclks_to_us(t->msrc_dss_tcc_mclks, t->pre_range_vcsel_period_pclks);

    read_reg16(REG_PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI, &v);
    t->pre_range_mclks = decode_timeout(v);
    t->pre_range_us = timeout_mclks_to_us(t->pre_range_mclks, t->pre_range_vcsel_period_pclks);

    t->final_range_vcsel_period_pclks = get_vcsel_period(VCSEL_PERIOD_FINAL_RANGE);
    read_reg16(REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI, &v);
    t->final_range_mclks = decode_timeout(v);
    if (e->pre_range) {
        t->final_range_mclks -= t->pre_range_mclks;
    }
    t->final_range_us = timeout_mclks_to_us(t->final_range_mclks, t->final_range_vcsel_period_pclks);
}

static void set_signal_rate_limit(float limit_mcps)
{
    if (limit_mcps < 0 || limit_mcps > 511.99f) {
        return;
    }
    write_reg16(REG_FINAL_RANGE_CONFIG_MIN_COUNT_RATE_RTN_LIMIT, (uint16_t)(limit_mcps * (1 << 7)));
}

static uint32_t get_measurement_timing_budget(void)
{
    seq_step_enables_t enables;
    seq_step_timeouts_t timeouts;

    const uint16_t StartOverhead      = 1910;
    const uint16_t EndOverhead        = 960;
    const uint16_t MsrcOverhead       = 660;
    const uint16_t TccOverhead        = 590;
    const uint16_t DssOverhead        = 690;
    const uint16_t PreRangeOverhead   = 660;
    const uint16_t FinalRangeOverhead = 550;

    uint32_t budget_us = StartOverhead + EndOverhead;

    get_seq_step_enables(&enables);
    get_seq_step_timeouts(&enables, &timeouts);

    if (enables.tcc) {
        budget_us += (timeouts.msrc_dss_tcc_us + TccOverhead);
    }
    if (enables.dss) {
        budget_us += 2 * (timeouts.msrc_dss_tcc_us + DssOverhead);
    } else if (enables.msrc) {
        budget_us += (timeouts.msrc_dss_tcc_us + MsrcOverhead);
    }
    if (enables.pre_range) {
        budget_us += (timeouts.pre_range_us + PreRangeOverhead);
    }
    if (enables.final_range) {
        budget_us += (timeouts.final_range_us + FinalRangeOverhead);
    }

    s_timing_budget_us = budget_us;
    return budget_us;
}

static esp_err_t set_measurement_timing_budget(uint32_t budget_us)
{
    seq_step_enables_t enables;
    seq_step_timeouts_t timeouts;

    const uint16_t StartOverhead      = 1910;
    const uint16_t EndOverhead        = 960;
    const uint16_t MsrcOverhead       = 660;
    const uint16_t TccOverhead        = 590;
    const uint16_t DssOverhead        = 690;
    const uint16_t PreRangeOverhead   = 660;
    const uint16_t FinalRangeOverhead = 550;

    uint32_t used_budget_us = StartOverhead + EndOverhead;

    get_seq_step_enables(&enables);
    get_seq_step_timeouts(&enables, &timeouts);

    if (enables.tcc) {
        used_budget_us += (timeouts.msrc_dss_tcc_us + TccOverhead);
    }
    if (enables.dss) {
        used_budget_us += 2 * (timeouts.msrc_dss_tcc_us + DssOverhead);
    } else if (enables.msrc) {
        used_budget_us += (timeouts.msrc_dss_tcc_us + MsrcOverhead);
    }
    if (enables.pre_range) {
        used_budget_us += (timeouts.pre_range_us + PreRangeOverhead);
    }
    if (enables.final_range) {
        used_budget_us += FinalRangeOverhead;
        if (used_budget_us > budget_us) {
            return ESP_ERR_INVALID_ARG;
        }
        uint32_t final_range_timeout_us = budget_us - used_budget_us;
        uint32_t final_range_timeout_mclks =
            timeout_us_to_mclks(final_range_timeout_us, timeouts.final_range_vcsel_period_pclks);
        if (enables.pre_range) {
            final_range_timeout_mclks += timeouts.pre_range_mclks;
        }
        write_reg16(REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI, encode_timeout(final_range_timeout_mclks));
        s_timing_budget_us = budget_us;
    }
    return ESP_OK;
}

/* ------------------------- Calibração / SPAD ------------------------------ */

static bool get_spad_info(uint8_t *count, bool *type_is_aperture)
{
    uint8_t tmp = 0;

    write_reg(0x80, 0x01);
    write_reg(0xFF, 0x01);
    write_reg(0x00, 0x00);
    write_reg(0xFF, 0x06);
    read_reg(0x83, &tmp);
    write_reg(0x83, tmp | 0x04);
    write_reg(0xFF, 0x07);
    write_reg(0x81, 0x01);
    write_reg(0x80, 0x01);
    write_reg(0x94, 0x6b);
    write_reg(0x83, 0x00);

    int64_t start = esp_timer_get_time();
    while (1) {
        read_reg(0x83, &tmp);
        if (tmp != 0x00) {
            break;
        }
        if (timed_out(start, VL53L0X_IO_TIMEOUT_US)) {
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    write_reg(0x83, 0x01);
    read_reg(0x92, &tmp);

    *count = tmp & 0x7f;
    *type_is_aperture = (tmp >> 7) & 0x01;

    write_reg(0x81, 0x00);
    write_reg(0xFF, 0x06);
    read_reg(0x83, &tmp);
    write_reg(0x83, tmp & ~0x04);
    write_reg(0xFF, 0x01);
    write_reg(0x00, 0x01);
    write_reg(0xFF, 0x00);
    write_reg(0x80, 0x00);

    return true;
}

static bool perform_single_ref_calibration(uint8_t vhv_init_byte)
{
    uint8_t status = 0;
    int64_t start;

    write_reg(REG_SYSRANGE_START, 0x01 | vhv_init_byte);

    start = esp_timer_get_time();
    while (1) {
        read_reg(REG_RESULT_INTERRUPT_STATUS, &status);
        if (status & 0x07) {
            break;
        }
        if (timed_out(start, VL53L0X_IO_TIMEOUT_US)) {
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    write_reg(REG_SYSTEM_INTERRUPT_CLEAR, 0x01);
    write_reg(REG_SYSRANGE_START, 0x00);
    return true;
}

/* ---------------------------- Diagnóstico --------------------------------- */

/* Loga os endereços que respondem no barramento e o Model ID no formato do
 * VL53L1X (registrador de 16 bits 0x010F = 0xEA), para identificar módulo
 * errado ou barramento com SDA preso em nível baixo. */
static void log_bus_diagnostics(void)
{
    int found = 0;
    for (uint16_t addr = 0x08; addr < 0x78; addr++) {
        if (i2c_master_probe(s_bus, addr, 20) == ESP_OK) {
            ESP_LOGW(TAG, "diag: dispositivo respondeu em 0x%02X", addr);
            found++;
        }
    }
    ESP_LOGW(TAG, "diag: %d endereço(s) responderam%s", found,
             found > 10 ? " -> provável SDA preso em nível baixo / sem pull-up" : "");

    uint8_t reg16[2] = { 0x01, 0x0F };
    uint8_t id[2] = { 0 };
    if (i2c_master_transmit_receive(s_dev, reg16, 2, id, 2, VL53L0X_I2C_TIMEOUT_MS) == ESP_OK) {
        ESP_LOGW(TAG, "diag: id 16 bits (0x010F) = 0x%02X%02X%s", id[0], id[1],
                 id[0] == 0xEA ? " -> sensor é VL53L1X/VL53L4CD, não VL53L0X" : "");
    }
}

/* ------------------------------- Init ------------------------------------- */

esp_err_t vl53l0x_init(int sda_gpio, int scl_gpio)
{
    esp_err_t err;
    uint8_t tmp = 0;

    /* Barramento I2C */
    i2c_master_bus_config_t bus_cfg = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_NUM_0,
        .sda_io_num = sda_gpio,
        .scl_io_num = scl_gpio,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    err = i2c_new_master_bus(&bus_cfg, &s_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2c_new_master_bus: %s", esp_err_to_name(err));
        return err;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = VL53L0X_I2C_ADDR_DEFAULT,
        .scl_speed_hz = 400000,
    };
    err = i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2c_master_bus_add_device: %s", esp_err_to_name(err));
        return err;
    }

    /* Verifica Model ID (0xEE conforme datasheet). */
    err = read_reg(REG_IDENTIFICATION_MODEL_ID, &tmp);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "leitura model id: %s", esp_err_to_name(err));
        return err;
    }
    if (tmp != 0xEE) {
        ESP_LOGE(TAG, "model id inesperado: 0x%02X (esperado 0xEE)", tmp);
        log_bus_diagnostics();
        return ESP_ERR_NOT_FOUND;
    }

    /* DataInit (2V8) */
    read_reg(REG_VHV_CONFIG_PAD_SCL_SDA__EXTSUP_HV, &tmp);
    write_reg(REG_VHV_CONFIG_PAD_SCL_SDA__EXTSUP_HV, tmp | 0x01);

    write_reg(0x88, 0x00);
    write_reg(0x80, 0x01);
    write_reg(0xFF, 0x01);
    write_reg(0x00, 0x00);
    read_reg(0x91, &s_stop_variable);
    write_reg(0x00, 0x01);
    write_reg(0xFF, 0x00);
    write_reg(0x80, 0x00);

    read_reg(REG_MSRC_CONFIG_CONTROL, &tmp);
    write_reg(REG_MSRC_CONFIG_CONTROL, tmp | 0x12);

    set_signal_rate_limit(0.25f);
    write_reg(REG_SYSTEM_SEQUENCE_CONFIG, 0xFF);

    /* StaticInit */
    uint8_t spad_count = 0;
    bool spad_type_is_aperture = false;
    if (!get_spad_info(&spad_count, &spad_type_is_aperture)) {
        ESP_LOGE(TAG, "get_spad_info timeout");
        return ESP_ERR_TIMEOUT;
    }

    uint8_t ref_spad_map[6];
    read_multi(REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0, ref_spad_map, 6);

    write_reg(0xFF, 0x01);
    write_reg(REG_DYNAMIC_SPAD_REF_EN_START_OFFSET, 0x00);
    write_reg(REG_DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD, 0x2C);
    write_reg(0xFF, 0x00);
    write_reg(REG_GLOBAL_CONFIG_REF_EN_START_SELECT, 0xB4);

    uint8_t first_spad_to_enable = spad_type_is_aperture ? 12 : 0;
    uint8_t spads_enabled = 0;
    for (uint8_t i = 0; i < 48; i++) {
        if (i < first_spad_to_enable || spads_enabled == spad_count) {
            ref_spad_map[i / 8] &= (uint8_t)~(1 << (i % 8));
        } else if ((ref_spad_map[i / 8] >> (i % 8)) & 0x1) {
            spads_enabled++;
        }
    }
    write_multi(REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0, ref_spad_map, 6);

    /* DefaultTuningSettings (vl53l0x_tuning.h) */
    write_reg(0xFF, 0x01);
    write_reg(0x00, 0x00);
    write_reg(0xFF, 0x00);
    write_reg(0x09, 0x00);
    write_reg(0x10, 0x00);
    write_reg(0x11, 0x00);
    write_reg(0x24, 0x01);
    write_reg(0x25, 0xFF);
    write_reg(0x75, 0x00);
    write_reg(0xFF, 0x01);
    write_reg(0x4E, 0x2C);
    write_reg(0x48, 0x00);
    write_reg(0x30, 0x20);
    write_reg(0xFF, 0x00);
    write_reg(0x30, 0x09);
    write_reg(0x54, 0x00);
    write_reg(0x31, 0x04);
    write_reg(0x32, 0x03);
    write_reg(0x40, 0x83);
    write_reg(0x46, 0x25);
    write_reg(0x60, 0x00);
    write_reg(0x27, 0x00);
    write_reg(0x50, 0x06);
    write_reg(0x51, 0x00);
    write_reg(0x52, 0x96);
    write_reg(0x56, 0x08);
    write_reg(0x57, 0x30);
    write_reg(0x61, 0x00);
    write_reg(0x62, 0x00);
    write_reg(0x64, 0x00);
    write_reg(0x65, 0x00);
    write_reg(0x66, 0xA0);
    write_reg(0xFF, 0x01);
    write_reg(0x22, 0x32);
    write_reg(0x47, 0x14);
    write_reg(0x49, 0xFF);
    write_reg(0x4A, 0x00);
    write_reg(0xFF, 0x00);
    write_reg(0x7A, 0x0A);
    write_reg(0x7B, 0x00);
    write_reg(0x78, 0x21);
    write_reg(0xFF, 0x01);
    write_reg(0x23, 0x34);
    write_reg(0x42, 0x00);
    write_reg(0x44, 0xFF);
    write_reg(0x45, 0x26);
    write_reg(0x46, 0x05);
    write_reg(0x40, 0x40);
    write_reg(0x0E, 0x06);
    write_reg(0x20, 0x1A);
    write_reg(0x43, 0x40);
    write_reg(0xFF, 0x00);
    write_reg(0x34, 0x03);
    write_reg(0x35, 0x44);
    write_reg(0xFF, 0x01);
    write_reg(0x31, 0x04);
    write_reg(0x4B, 0x09);
    write_reg(0x4C, 0x05);
    write_reg(0x4D, 0x04);
    write_reg(0xFF, 0x00);
    write_reg(0x44, 0x00);
    write_reg(0x45, 0x20);
    write_reg(0x47, 0x08);
    write_reg(0x48, 0x28);
    write_reg(0x67, 0x00);
    write_reg(0x70, 0x04);
    write_reg(0x71, 0x01);
    write_reg(0x72, 0xFE);
    write_reg(0x76, 0x00);
    write_reg(0x77, 0x00);
    write_reg(0xFF, 0x01);
    write_reg(0x0D, 0x01);
    write_reg(0xFF, 0x00);
    write_reg(0x80, 0x01);
    write_reg(0x01, 0xF8);
    write_reg(0xFF, 0x01);
    write_reg(0x8E, 0x01);
    write_reg(0x00, 0x01);
    write_reg(0xFF, 0x00);
    write_reg(0x80, 0x00);

    /* SetGpioConfig: interrupção de "nova amostra" */
    write_reg(REG_SYSTEM_INTERRUPT_CONFIG_GPIO, 0x04);
    read_reg(REG_GPIO_HV_MUX_ACTIVE_HIGH, &tmp);
    write_reg(REG_GPIO_HV_MUX_ACTIVE_HIGH, tmp & ~0x10);
    write_reg(REG_SYSTEM_INTERRUPT_CLEAR, 0x01);

    s_timing_budget_us = get_measurement_timing_budget();

    /* Desabilita MSRC/TCC por padrão e recalcula o timing budget. */
    write_reg(REG_SYSTEM_SEQUENCE_CONFIG, 0xE8);
    set_measurement_timing_budget(s_timing_budget_us);

    /* PerformRefCalibration (VHV + fase) */
    write_reg(REG_SYSTEM_SEQUENCE_CONFIG, 0x01);
    if (!perform_single_ref_calibration(0x40)) {
        ESP_LOGE(TAG, "calibração VHV timeout");
        return ESP_ERR_TIMEOUT;
    }
    write_reg(REG_SYSTEM_SEQUENCE_CONFIG, 0x02);
    if (!perform_single_ref_calibration(0x00)) {
        ESP_LOGE(TAG, "calibração de fase timeout");
        return ESP_ERR_TIMEOUT;
    }
    write_reg(REG_SYSTEM_SEQUENCE_CONFIG, 0xE8);

    ESP_LOGI(TAG, "VL53L0X inicializado (timing budget ~%lu us)", (unsigned long)s_timing_budget_us);
    return ESP_OK;
}

/* ------------------------------ Ranging ----------------------------------- */

/* Retorna da função chamadora se a transação I2C falhar. */
#define VL53L0X_TRY(expr)              \
    do {                               \
        esp_err_t _err = (expr);       \
        if (_err != ESP_OK) {          \
            return _err;               \
        }                              \
    } while (0)

esp_err_t vl53l0x_read_range(uint16_t *range_mm, uint8_t *status)
{
    uint8_t v = 0;
    int64_t start;

    /* Preâmbulo de medição single-shot. */
    VL53L0X_TRY(write_reg(0x80, 0x01));
    VL53L0X_TRY(write_reg(0xFF, 0x01));
    VL53L0X_TRY(write_reg(0x00, 0x00));
    VL53L0X_TRY(write_reg(0x91, s_stop_variable));
    VL53L0X_TRY(write_reg(0x00, 0x01));
    VL53L0X_TRY(write_reg(0xFF, 0x00));
    VL53L0X_TRY(write_reg(0x80, 0x00));

    VL53L0X_TRY(write_reg(REG_SYSRANGE_START, 0x01));

    /* Aguarda o bit de start ser limpo. */
    start = esp_timer_get_time();
    while (1) {
        VL53L0X_TRY(read_reg(REG_SYSRANGE_START, &v));
        if (!(v & 0x01)) {
            break;
        }
        if (timed_out(start, VL53L0X_IO_TIMEOUT_US)) {
            return ESP_ERR_TIMEOUT;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    /* Aguarda a medição concluir (interrupt status). */
    start = esp_timer_get_time();
    while (1) {
        VL53L0X_TRY(read_reg(REG_RESULT_INTERRUPT_STATUS, &v));
        if (v & 0x07) {
            break;
        }
        if (timed_out(start, VL53L0X_IO_TIMEOUT_US)) {
            return ESP_ERR_TIMEOUT;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    uint8_t rs = 0;
    uint16_t range = 0;
    VL53L0X_TRY(read_reg(REG_RESULT_RANGE_STATUS, &rs));
    VL53L0X_TRY(read_reg16(REG_RESULT_RANGE_STATUS + 10, &range));

    VL53L0X_TRY(write_reg(REG_SYSTEM_INTERRUPT_CLEAR, 0x01));

    if (range_mm) {
        *range_mm = range;
    }
    if (status) {
        *status = vl53l0x_decode_range_status(rs);
    }
    return ESP_OK;
}

const char *vl53l0x_status_to_string(uint8_t status)
{
    switch (status) {
    case VL53L0X_STATUS_VALID:             return "ok";
    case VL53L0X_STATUS_SIGMA_FAIL:        return "sigma_fail";
    case VL53L0X_STATUS_SIGNAL_FAIL:       return "signal_fail";
    case VL53L0X_STATUS_MIN_RANGE_FAIL:    return "min_range_fail";
    case VL53L0X_STATUS_PHASE_FAIL:        return "phase_fail";
    case VL53L0X_STATUS_HARDWARE_FAIL:     return "hardware_fail";
    case VL53L0X_STATUS_WRAP_TARGET_FAIL:  return "out_of_range";
    case VL53L0X_STATUS_XTALK_SIGNAL_FAIL: return "xtalk_signal_fail";
    case VL53L0X_STATUS_NONE:              return "none";
    default:                               return "unknown";
    }
}
