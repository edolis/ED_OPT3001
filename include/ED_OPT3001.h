// #region StdManifest
/**
 * @file ED_OPT3001.h
 * @brief library for the TI OPT3001 luminosity sensor
 *
 * @author Emanuele Dolis (edoliscom@gmail.com)
 * @version 0.1
 * @date 2025-09-16
 */
// #endregion
#pragma once
#include <cstdint>
#include <cmath>
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include <driver/gpio.h>


// Namespace to avoid collisions
namespace ED_OPT3001 {

    static  volatile uint32_t isr_count = 0;


class OPT3001 {
public:
esp_err_t readRaw(uint8_t reg, uint16_t& out) const;
/// @brief Enables the interrupt after cleaning the stale state from boot so that the
/// interrupt cycle starts working.
/// Direct enabling of the interrupt does not starts polling as there the default low
/// signal not being cleaRED UP BY read of the registers
/// @param evtGroup
/// @param bitMask
/// @return
esp_err_t primeAndEnableInterrupt(EventGroupHandle_t evtGroup, EventBits_t bitMask);
/**
 * @brief Construct a new OPT3001 object
 *
 * @param dev device handle - obtained using the static method addDevice
 * @param intPin the GPIO number listening for interrupt to detect a reading ready event
 */
OPT3001(i2c_master_dev_handle_t dev, gpio_num_t intPin);
esp_err_t enableInterrupt(EventGroupHandle_t evtGroup, EventBits_t bitMask);
static constexpr TickType_t TIMEOUT_PERIOD = (200 / portTICK_PERIOD_MS);
// Call from task AFTER first readLux() clears the latch
    esp_err_t finalizeFirstInterruptToEdge();

// Register addresses
static constexpr uint8_t RESULT_REG = 0x00;
static constexpr uint8_t CONFIG_REG = 0x01;
static constexpr uint8_t LOW_LIMIT_REG = 0x02;
static constexpr uint8_t HIGH_LIMIT_REG = 0x03;
static constexpr uint8_t MANUFACTURER_ID_REG = 0x7E;
static constexpr uint8_t DEVICE_ID_REG = 0x7F;

// Device IDs
static constexpr uint16_t MANUFACTURER_ID = 0x5449;
static constexpr uint16_t DEVICE_ID = 0x3001;
//ranging mode
static constexpr uint16_t RN_AUTO = 0x0C;

// Conversion modes
enum ConversionMode : uint8_t
{
    LOWPOWER = 0x00,
    SINGLE_SHOT = 0x01,
    CONTINUOUS_A = 0x02,
    CONTINUOUS_B = 0x03
};
/*
CONTINUOUS_A and CONTINUOUS_B are there so you can switch between two continuous measurement
streams without having to go through shutdown. In practice, A and B are
identical except that they are treated as two separate continuous states
by the device’s internal state machine.*/

// Conversion times
enum ConversionTime : uint8_t
{
    TIME_100MS = 0x00,
    TIME_800MS = 0x01
};

// Interrupt polarity
enum Polarity : uint8_t
{
    INT_ACTIVE_LOW = 0x00,
    INT_ACTIVE_HIGH = 0x01
};

// Latch styles
enum Latch : uint8_t
{
    LATCH_TRANSPARENT = 0x00, // the alert condition “unlatches” automatically as soon as the light level returns within limits — no explicit read is needed.
    LATCH_WINDOW = 0x01  //Once FH or FL is set and INT is asserted, they stay set until you perform a user‑controlled clearing event — typically reading the configuration register or the result register.
}; // in EOC + transparent mode, the INT line will automatically release (go inactive) without you having to read anything, but the exact moment it does so is tied to the start of the next conversion.

// Error codes
static constexpr float ERR_I2C_READING_LUX = -1.2f;
static constexpr float ERR_TIMEOUT_READING_LUX = -1.1f;
static constexpr uint8_t ERR = 0xFF;

// ===== Config register bitfield =====
union ConfigReg
{
    uint16_t config_register;
    struct
    {
        unsigned fault_count_field : 2;
        unsigned mask_exponent_field : 1;
        unsigned polarity_field : 1;
        unsigned latch_field : 1;
        unsigned low_field_flag : 1;
        unsigned high_field_flag : 1;
        unsigned conversion_ready : 1;
        unsigned overflow_flag : 1;
        unsigned mode_of_conversion : 2;
        unsigned conversion_time : 1;
        unsigned range_number_field : 4;
    };
    };

    // ===== API =====
    explicit OPT3001(i2c_master_dev_handle_t devHandle);


    static esp_err_t addDevice(i2c_master_bus_handle_t bus,
                               uint8_t address7bit,
                               uint32_t scl_speed_hz,
                               i2c_master_dev_handle_t &outHandle);

    esp_err_t configure(const ConfigReg& cfg) const;
    esp_err_t setLimits(float lowLux, float highLux, bool enableEOC) const;
    esp_err_t getConfig(ConfigReg& cfg) const;
    esp_err_t getLimits(float& lowLux, float& highLux) const;
    float     readLux() const;

    // Convenience setters
    esp_err_t setMode(uint8_t conversion_mode) const;
    esp_err_t setConversionTime(uint8_t conv_time) const;
    esp_err_t setPolarity(uint8_t polarity) const;
    esp_err_t setLatch(uint8_t latch) const;
    esp_err_t enableEOC() const;
    esp_err_t disableEOC(float lowLuxRestore) const;

private:
    // static void IRAM_ATTR internal_isr(void *arg);

i2c_master_dev_handle_t dev_;
mutable gpio_num_t int_gpio_ = GPIO_NUM_NC;
    volatile  bool first_int_mode_ = true;
        // ISR context (owned by the driver)
    EventGroupHandle_t evt_group_ = nullptr;
    EventBits_t evt_bit_ = 0;

    volatile bool first_pending_ = false;   // first interrupt captured, pending finalize
    volatile bool edge_armed_    = false;   // we are in falling-edge mode

    // Low-level register access
    esp_err_t writeRegister(uint8_t reg, uint16_t value) const;
    esp_err_t readRegister(uint8_t reg, uint16_t& value) const;
    // Internal static ISR (C-style function pointer compatible)
    static void IRAM_ATTR isr_trampoline(void* arg);

    // Helpers for threshold packing/unpacking
    static uint8_t  lsbFromLux(float lux);
    static uint16_t floatToRegister(float lux);
    static float    registerToFloat(uint16_t reg);
    // void switchToFallingEdgeFromISR() ;
};

} // namespace ED_OPT3001
