#include "ED_OPT3001.h"

namespace ED_OPT3001{

static const char* TAG = "ED_OPT3001";

OPT3001::OPT3001(i2c_master_dev_handle_t dev, gpio_num_t intPin)
    : dev_(dev), int_gpio_(intPin) {}

// In ED_OPT3001.cpp
// void IRAM_ATTR OPT3001::internal_isr(void* arg) {
//     auto* self = static_cast<OPT3001*>(arg);
//     // Signal app somehow (event group, queue, etc.)
//     // if (self->first_int_mode_) {
//         gpio_set_intr_type(self->int_gpio_, GPIO_INTR_NEGEDGE);
//     //     self->first_int_mode_ = false;
//     // }
// }

esp_err_t OPT3001::addDevice(i2c_master_bus_handle_t bus,
                             uint8_t address7bit,
                             uint32_t scl_speed_hz,
                             i2c_master_dev_handle_t& outHandle)
{
    i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = address7bit,
        .scl_speed_hz    = scl_speed_hz,
        .flags           = 0
    };
    return i2c_master_bus_add_device(bus, &cfg, &outHandle);
}

esp_err_t OPT3001::writeRegister(uint8_t reg, uint16_t value) const {
    uint8_t wr[3] = { reg, (uint8_t)(value >> 8), (uint8_t)(value & 0xFF) };
    return i2c_master_transmit(dev_, wr, sizeof(wr), TIMEOUT_PERIOD);
}

esp_err_t OPT3001::readRegister(uint8_t reg, uint16_t& value) const {
    uint8_t rx[2] = {0};
    esp_err_t err = i2c_master_transmit_receive(dev_, &reg, 1, rx, 2, TIMEOUT_PERIOD);
    if (err == ESP_OK) {
        value = ((uint16_t)rx[0] << 8) | rx[1];
    }
    return err;
}

uint8_t OPT3001::lsbFromLux(float lux) {
    uint8_t exp = 0;
    while (lux > (40.95f * (1 << exp)) && exp < 0x0B) exp++;
    return exp;
}

uint16_t OPT3001::floatToRegister(float lux) {
    if (lux < 0.01f) lux = 0.01f;
    if (lux > 83865.60f) lux = 83865.60f;
    uint8_t expVal = lsbFromLux(lux);
    float lsb = 0.01f * powf(2.0f, (float)expVal);
    uint16_t mant = (uint16_t)(lux / lsb);
    return ((uint16_t)expVal << 12) | (mant & 0x0FFF);
}

float OPT3001::registerToFloat(uint16_t reg) {
    uint8_t exp   = (reg >> 12) & 0x0F;
    uint16_t mant = reg & 0x0FFF;
    float lsb = 0.01f * powf(2.0f, (float)exp);
    return lsb * mant;
}

esp_err_t OPT3001::configure(const ConfigReg& cfg) const {
    return writeRegister(CONFIG_REG, cfg.config_register);
}

esp_err_t OPT3001::setLimits(float lowLux, float highLux, bool enableEOC) const {
    if (highLux > 83865.60f) highLux = 83865.60f;
    if (lowLux  < 0.01f)     lowLux  = 0.01f;
    if (!enableEOC && highLux <= lowLux) {
        ESP_LOGE(TAG, "High(%.2f) <= Low(%.2f) not allowed", highLux, lowLux);
        return ESP_FAIL;
    }
    uint16_t highReg = floatToRegister(highLux);
    ESP_ERROR_CHECK_WITHOUT_ABORT(writeRegister(HIGH_LIMIT_REG, highReg));

    uint16_t lowReg = floatToRegister(lowLux);
    if (enableEOC) {
        uint8_t hi = (lowReg >> 8);
        hi = (hi & 0x3F) | 0xC0;
        lowReg = ((uint16_t)hi << 8) | (lowReg & 0xFF);
    }
    return writeRegister(LOW_LIMIT_REG, lowReg);
}

esp_err_t OPT3001::getConfig(ConfigReg& cfg) const {
    uint16_t raw;
    esp_err_t err = readRegister(CONFIG_REG, raw);
    if (err == ESP_OK) cfg.config_register = raw;
    return err;
}

esp_err_t OPT3001::getLimits(float& lowLux, float& highLux) const {
    uint16_t raw;
    ESP_ERROR_CHECK_WITHOUT_ABORT(readRegister(HIGH_LIMIT_REG, raw));
    highLux = registerToFloat(raw);
    ESP_ERROR_CHECK_WITHOUT_ABORT(readRegister(LOW_LIMIT_REG, raw));
    lowLux = registerToFloat(raw);
    return ESP_OK;
}

float OPT3001::readLux() const {
    uint16_t raw = 0;
    esp_err_t err = readRegister(RESULT_REG, raw);
    if (err != ESP_OK) {
        if (err == ESP_ERR_TIMEOUT) return ERR_TIMEOUT_READING_LUX;
        return ERR_I2C_READING_LUX;
    }
    return registerToFloat(raw);
}

esp_err_t OPT3001::setMode(uint8_t conversion_mode) const {
    ConfigReg cfg{};
    esp_err_t err = getConfig(cfg);
    if (err != ESP_OK) return err;
    cfg.mode_of_conversion = conversion_mode & 0x03;
    return configure(cfg);
}

esp_err_t OPT3001::setConversionTime(uint8_t conv_time) const {
    ConfigReg cfg{};
    esp_err_t err = getConfig(cfg);
    if (err != ESP_OK) return err;
    cfg.conversion_time = conv_time & 0x01;
    return configure(cfg);
}

esp_err_t OPT3001::setPolarity(uint8_t polarity) const {
    ConfigReg cfg{};
    esp_err_t err = getConfig(cfg);
    if (err != ESP_OK) return err;
    cfg.polarity_field = polarity & 0x01;
    return configure(cfg);
}

esp_err_t OPT3001::setLatch(uint8_t latch) const {
    ConfigReg cfg{};
    esp_err_t err = getConfig(cfg);
    if (err != ESP_OK) return err;
    cfg.latch_field = latch & 0x01;
    return configure(cfg);
}

esp_err_t OPT3001::enableEOC() const {
    uint16_t lowReg = 0;
    esp_err_t err = readRegister(LOW_LIMIT_REG, lowReg);
    if (err != ESP_OK) return err;

    uint8_t hi = (uint8_t)(lowReg >> 8);
    hi = (hi & 0x3F) | 0xC0; // set LE[3:2] = 11b
    lowReg = ((uint16_t)hi << 8) | (lowReg & 0xFF);

    return writeRegister(LOW_LIMIT_REG, lowReg);
}

esp_err_t OPT3001::disableEOC(float lowLuxRestore) const {
    // Recompute the low limit from float; this clears LE[3:2]
    uint16_t lowReg = floatToRegister(lowLuxRestore);
    return writeRegister(LOW_LIMIT_REG, lowReg);
}

esp_err_t OPT3001::readRaw(uint8_t reg, uint16_t& out) const {
    return readRegister(reg, out);
}

esp_err_t OPT3001::primeAndEnableInterrupt(EventGroupHandle_t evtGroup, EventBits_t bitMask) {
    ConfigReg cfg{};
    getConfig(cfg); // clear any latched INT
    return enableInterrupt(evtGroup, bitMask);
}

// void OPT3001::switchToFallingEdgeFromISR()  {
//     if (first_int_mode_) {
//         gpio_set_intr_type(int_gpio_, GPIO_INTR_NEGEDGE);
//         first_int_mode_ = false;
//     }
// }

esp_err_t OPT3001::enableInterrupt(EventGroupHandle_t evtGroup, EventBits_t bitMask) {
    evt_group_ = evtGroup;
    evt_bit_   = bitMask;

    gpio_config_t io_conf = {
        .pin_bit_mask = 1ULL << int_gpio_,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE   // arm directly on falling edge
    };
    ESP_ERROR_CHECK(gpio_config(&io_conf));

    static bool isr_service_installed = false;
    if (!isr_service_installed) {
        ESP_ERROR_CHECK(gpio_install_isr_service(ESP_INTR_FLAG_IRAM));
        isr_service_installed = true;
    }

    ESP_ERROR_CHECK(gpio_isr_handler_add(int_gpio_, &OPT3001::isr_trampoline, this));
    gpio_intr_enable(int_gpio_);
    return ESP_OK;
}

void IRAM_ATTR OPT3001::isr_trampoline(void* arg) {
    auto* self = static_cast<OPT3001*>(arg);

    BaseType_t hpw = pdFALSE;
    if (self->evt_group_) {
        xEventGroupSetBitsFromISR(self->evt_group_, self->evt_bit_, &hpw);
    }
    if (hpw) portYIELD_FROM_ISR();
}

// // Called from task AFTER readLux() cleared the latch (pin high again)
// esp_err_t OPT3001::finalizeFirstInterruptToEdge() {
//     if (!edge_armed_) {
//         // Switch to falling edge and re-enable now that INT is high again
//         ESP_ERROR_CHECK(gpio_set_intr_type(int_gpio_, GPIO_INTR_NEGEDGE));
//         edge_armed_ = true;
//     }
//     gpio_intr_enable(int_gpio_);
//     first_pending_ = false;
//     return ESP_OK;
// }



} //namespace