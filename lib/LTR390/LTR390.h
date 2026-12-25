#ifndef SenzIMU_LTR390_H
#define SenzIMU_LTR390_H

#include <stdint.h>

#include "driver/i2c.h"
#include "esp_err.h"

class LTR390 {
public:
    static constexpr uint8_t kDefaultAddress = 0x53;

    explicit LTR390(i2c_port_t port = I2C_NUM_0);

    esp_err_t begin(int sdaPin, int sclPin, uint32_t frequencyHz = 100000);
    esp_err_t readUvIndex(float *uvIndex, uint32_t *raw = nullptr);

private:
    esp_err_t readRegister(uint8_t reg, uint8_t *value);
    esp_err_t writeRegister(uint8_t reg, uint8_t value);
    esp_err_t waitForConversion(uint32_t timeoutMs);

    i2c_port_t port_;
};

#endif
