#include "LTR390.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_check.h"
#include "esp_log.h"

namespace {
constexpr char kTag[] = "LTR390";

constexpr uint8_t kMainControl = 0x00;
constexpr uint8_t kMeasureRate = 0x04;
constexpr uint8_t kGain = 0x05;
constexpr uint8_t kPartId = 0x06;
constexpr uint8_t kMainStatus = 0x07;
constexpr uint8_t kUvDataLow = 0x10;

constexpr uint8_t kExpectedPartId = 0xB2;
constexpr uint8_t kMainControlEnable = 0x02;
constexpr uint8_t kMainControlUvMode = 0x08;
constexpr uint8_t kMainControlReset = 0x10;
constexpr uint8_t kMainStatusDataReady = 0x08;

// 20-bit resolution, 500 ms measurement rate. The 20-bit conversion takes
// 400 ms, allowing a single fresh value for each 500 ms measurement window.
constexpr uint8_t kMeasureRate20Bit500Ms = 0x04;
constexpr uint8_t kGain18x = 0x04;
constexpr float kUvCountsPerUvi = 2300.0f;
}

LTR390::LTR390(i2c_port_t port) : port_(port) {}

esp_err_t LTR390::begin(int sdaPin, int sclPin, uint32_t frequencyHz) {
    i2c_config_t config = {};
    config.mode = I2C_MODE_MASTER;
    config.sda_io_num = static_cast<gpio_num_t>(sdaPin);
    config.scl_io_num = static_cast<gpio_num_t>(sclPin);
    config.sda_pullup_en = GPIO_PULLUP_ENABLE;
    config.scl_pullup_en = GPIO_PULLUP_ENABLE;
    config.master.clk_speed = frequencyHz;

    esp_err_t error = i2c_param_config(port_, &config);
    if (error != ESP_OK) {
        return error;
    }

    error = i2c_driver_install(port_, config.mode, 0, 0, 0);
    if (error != ESP_OK && error != ESP_ERR_INVALID_STATE) {
        return error;
    }

    uint8_t control = kMainControlReset;
    error = writeRegister(kMainControl, control);
    if (error != ESP_OK) {
        return error;
    }
    vTaskDelay(pdMS_TO_TICKS(20));

    uint8_t partId = 0;
    ESP_RETURN_ON_ERROR(readRegister(kPartId, &partId), kTag, "failed to read PART_ID");
    if (partId != kExpectedPartId) {
        ESP_LOGE(kTag, "unexpected PART_ID 0x%02X (expected 0x%02X)", partId, kExpectedPartId);
        return ESP_ERR_NOT_FOUND;
    }

    ESP_RETURN_ON_ERROR(writeRegister(kMeasureRate, kMeasureRate20Bit500Ms), kTag,
                        "failed to set resolution");
    ESP_RETURN_ON_ERROR(writeRegister(kGain, kGain18x), kTag, "failed to set gain");
    ESP_RETURN_ON_ERROR(writeRegister(kMainControl, kMainControlUvMode | kMainControlEnable), kTag,
                        "failed to start UV measurement");

    ESP_LOGI(kTag, "LTR390 initialized: 20-bit UV mode, 18x gain, 500 ms rate");
    return ESP_OK;
}

esp_err_t LTR390::readUvIndex(float *uvIndex, uint32_t *raw) {
    if (uvIndex == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t error = waitForConversion(600);
    if (error != ESP_OK) {
        return error;
    }

    const uint8_t dataRegister = kUvDataLow;
    uint8_t data[3] = {};
    error = i2c_master_write_read_device(
        port_,
        kDefaultAddress,
        &dataRegister,
        1,
        data,
        sizeof(data),
        pdMS_TO_TICKS(100));
    if (error != ESP_OK) {
        return error;
    }

    const uint32_t uvCounts =
        static_cast<uint32_t>(data[0]) |
        (static_cast<uint32_t>(data[1]) << 8) |
        ((static_cast<uint32_t>(data[2]) & 0x0F) << 16);

    if (raw != nullptr) {
        *raw = uvCounts;
    }
    *uvIndex = static_cast<float>(uvCounts) / kUvCountsPerUvi;
    return ESP_OK;
}

esp_err_t LTR390::waitForConversion(uint32_t timeoutMs) {
    const TickType_t startedAt = xTaskGetTickCount();
    const TickType_t timeoutTicks = pdMS_TO_TICKS(timeoutMs);

    while ((xTaskGetTickCount() - startedAt) <= timeoutTicks) {
        uint8_t status = 0;
        ESP_RETURN_ON_ERROR(readRegister(kMainStatus, &status), kTag, "failed to read status");
        if ((status & kMainStatusDataReady) != 0) {
            return ESP_OK;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    return ESP_ERR_TIMEOUT;
}

esp_err_t LTR390::readRegister(uint8_t reg, uint8_t *value) {
    if (value == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    return i2c_master_write_read_device(
        port_,
        kDefaultAddress,
        &reg,
        1,
        value,
        1,
        pdMS_TO_TICKS(100));
}

esp_err_t LTR390::writeRegister(uint8_t reg, uint8_t value) {
    const uint8_t payload[] = {reg, value};
    return i2c_master_write_to_device(
        port_,
        kDefaultAddress,
        payload,
        sizeof(payload),
        pdMS_TO_TICKS(100));
}
