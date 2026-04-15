#include <stdio.h>
#include <inttypes.h>

#include "driver/gpio.h"
#include "driver/i2c.h"
#include "esp_check.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace
{
constexpr char TAG[] = "INA219_DAQ";

constexpr i2c_port_t I2C_PORT = I2C_NUM_0;
constexpr gpio_num_t I2C_SDA = GPIO_NUM_21;
constexpr gpio_num_t I2C_SCL = GPIO_NUM_22;
constexpr uint32_t I2C_FREQ_HZ = 400000;

constexpr gpio_num_t SYNC_FEATURE_GPIO = GPIO_NUM_4;
constexpr gpio_num_t SYNC_INFER_GPIO = GPIO_NUM_5;
constexpr uint8_t INA219_ADDR = 0x40;

constexpr uint8_t INA219_REG_CONFIG = 0x00;
constexpr uint8_t INA219_REG_BUS_VOLTAGE = 0x02;
constexpr uint8_t INA219_REG_POWER = 0x03;
constexpr uint8_t INA219_REG_CURRENT = 0x04;
constexpr uint8_t INA219_REG_CALIBRATION = 0x05;

constexpr uint16_t INA219_CONFIG_FAST_CONTINUOUS = 0x399F;
constexpr uint16_t INA219_CALIB_32V_2A = 4096;
constexpr int64_t SAMPLE_PERIOD_US = 1000;
}

static esp_err_t i2c_init()
{
    i2c_config_t cfg = {};
    cfg.mode = I2C_MODE_MASTER;
    cfg.sda_io_num = I2C_SDA;
    cfg.scl_io_num = I2C_SCL;
    cfg.sda_pullup_en = GPIO_PULLUP_ENABLE;
    cfg.scl_pullup_en = GPIO_PULLUP_ENABLE;
    cfg.master.clk_speed = I2C_FREQ_HZ;
    ESP_RETURN_ON_ERROR(i2c_param_config(I2C_PORT, &cfg), TAG, "i2c_param_config failed");
    return i2c_driver_install(I2C_PORT, cfg.mode, 0, 0, 0);
}

static esp_err_t ina219_write_reg16(uint8_t reg, uint16_t value)
{
    uint8_t buf[3] = {
        reg,
        static_cast<uint8_t>((value >> 8) & 0xFF),
        static_cast<uint8_t>(value & 0xFF),
    };
    return i2c_master_write_to_device(I2C_PORT, INA219_ADDR, buf, sizeof(buf), pdMS_TO_TICKS(20));
}

static esp_err_t ina219_read_reg16(uint8_t reg, uint16_t *value)
{
    uint8_t raw[2] = {0, 0};
    ESP_RETURN_ON_FALSE(value != nullptr, ESP_ERR_INVALID_ARG, TAG, "null value pointer");
    ESP_RETURN_ON_ERROR(
        i2c_master_write_read_device(I2C_PORT, INA219_ADDR, &reg, 1, raw, sizeof(raw), pdMS_TO_TICKS(20)),
        TAG,
        "i2c read failed");
    *value = static_cast<uint16_t>((raw[0] << 8) | raw[1]);
    return ESP_OK;
}

static esp_err_t ina219_init()
{
    ESP_RETURN_ON_ERROR(ina219_write_reg16(INA219_REG_CONFIG, INA219_CONFIG_FAST_CONTINUOUS), TAG, "config failed");
    ESP_RETURN_ON_ERROR(ina219_write_reg16(INA219_REG_CALIBRATION, INA219_CALIB_32V_2A), TAG, "calibration failed");
    return ESP_OK;
}

static esp_err_t ina219_read_power(float *bus_v, float *current_ma, float *power_mw)
{
    uint16_t bus_raw = 0;
    uint16_t current_raw = 0;
    uint16_t power_raw = 0;

    ESP_RETURN_ON_FALSE(bus_v != nullptr && current_ma != nullptr && power_mw != nullptr,
                        ESP_ERR_INVALID_ARG,
                        TAG,
                        "null output pointer");

    ESP_RETURN_ON_ERROR(ina219_read_reg16(INA219_REG_BUS_VOLTAGE, &bus_raw), TAG, "read bus voltage failed");
    ESP_RETURN_ON_ERROR(ina219_read_reg16(INA219_REG_CURRENT, &current_raw), TAG, "read current failed");
    ESP_RETURN_ON_ERROR(ina219_read_reg16(INA219_REG_POWER, &power_raw), TAG, "read power failed");

    *bus_v = static_cast<float>((bus_raw >> 3) * 4) / 1000.0f;
    *current_ma = static_cast<float>(static_cast<int16_t>(current_raw)) * 0.1f;
    *power_mw = static_cast<float>(power_raw) * 2.0f;
    return ESP_OK;
}

static void daq_task(void *arg)
{
    (void)arg;
    int64_t next_sample_us = esp_timer_get_time();

    while (true)
    {
        const int64_t now_us = esp_timer_get_time();
        if (now_us < next_sample_us)
        {
            esp_rom_delay_us(static_cast<uint32_t>(next_sample_us - now_us));
        }

        const int64_t timestamp_us = esp_timer_get_time();
        float bus_v = 0.0f;
        float current_ma = 0.0f;
        float power_mw = 0.0f;
        const int feature_state = gpio_get_level(SYNC_FEATURE_GPIO);
        const int infer_state = gpio_get_level(SYNC_INFER_GPIO);

        if (ina219_read_power(&bus_v, &current_ma, &power_mw) == ESP_OK)
        {
            printf("%lld,%.4f,%.4f,%.4f,%d,%d\n",
                   static_cast<long long>(timestamp_us),
                   bus_v,
                   current_ma,
                   power_mw,
                   feature_state,
                   infer_state);
        }
        else
        {
            printf("%lld,nan,nan,nan,%d,%d\n",
                   static_cast<long long>(timestamp_us),
                   feature_state,
                   infer_state);
        }

        next_sample_us += SAMPLE_PERIOD_US;
        if (next_sample_us < timestamp_us)
        {
            next_sample_us = timestamp_us + SAMPLE_PERIOD_US;
        }
    }
}

extern "C" void app_main(void)
{
    setvbuf(stdout, nullptr, _IONBF, 0);

    gpio_config_t sync_cfg = {};
    sync_cfg.pin_bit_mask = (1ULL << SYNC_FEATURE_GPIO) | (1ULL << SYNC_INFER_GPIO);
    sync_cfg.mode = GPIO_MODE_INPUT;
    sync_cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    sync_cfg.pull_down_en = GPIO_PULLDOWN_ENABLE;
    sync_cfg.intr_type = GPIO_INTR_DISABLE;
    ESP_ERROR_CHECK(gpio_config(&sync_cfg));

    ESP_ERROR_CHECK(i2c_init());
    ESP_ERROR_CHECK(ina219_init());

    printf("timestamp_us,bus_v,current_ma,power_mw,feature_pin_state,infer_pin_state\n");

    xTaskCreatePinnedToCore(daq_task, "daq_task", 4096, nullptr, 5, nullptr, 1);
}
