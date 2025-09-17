// #region StdManifest
/**
 * @file main_Dispatcher.cpp
 * @brief shown the use of
 * - Dispatcher,
 * - MQTT dispatched commands
 * - OTA leveraging MQTT sent  command to trigger and confirm partition as valid
 * - use of OPT3001 sensore library
 * Working with TSL (MQTT) and SSH (file transfer and directory queries)
 *
 * @author Emanuele Dolis (edoliscom@gmail.com)
 * @version GIT_VERSION: v1.0.0-0-dirty
 * @tagged as: SNTP-core
 * @commit hash: g5d100c9 [5d100c9e7fbf8030cd9e50ec7db3b7b6333dbee1]
 * @build ID: P20250916-195557-5d100c9
 *  @compiledSizeInfo begin

    .iram0.text      91 736    .dram0.data  12 924
    .flash.text     911 418    .dram0.bss   21 192
    .flash.appdesc      256    ―――――――――――――――――――
    .flash.rodata   162 396    total        34 116
    ―――――――――――――――――――――――
    subtotal        1 165 806

    @compiledSizeInfo end
 * @date 2025-08-28
 */

static const char *TAG = "ESP_main_loop";

// #region BuildInfo
namespace ED_SYSINFO {
// compile time GIT status
struct GIT_fwInfo {
  static constexpr const char *GIT_VERSION = "v1.0.0.0-0-dirty";
  static constexpr const char *GIT_TAG = "SNTP-core";
  static constexpr const char *GIT_HASH = "g5d100c9";
  static constexpr const char *FULL_HASH =
      "5d100c9e7fbf8030cd9e50ec7db3b7b6333dbee1";
  static constexpr const char *BUILD_ID = "P20250828-122422-5d100c9";
};
} // namespace ED_SYSINFO
// #endregion
// #endregion

#include "ED_MCP4725.h"
#include "ED_adc.h"

#include "ED_JSON.h"
#include "ED_MQTT_dispatcher.h"
#include "ED_OPT3001.h" // NEW self-contained C++ driver
#include "ED_OTA.h"
#include "ED_mqtt.h"
#include "ED_sysInfo.h"
#include "ED_sysstd.h"
#include "ED_wifi.h"
#include <string.h>

#ifdef DEBUG_BUILD
#endif
#include <driver/gpio.h>
#include <esp_log.h>
#include <esp_ota_ops.h>
#include <map>

#define I2C_MASTER_SCL_IO GPIO_NUM_8
#define I2C_MASTER_SDA_IO GPIO_NUM_9

#define OPT3001_INT_PIN GPIO_NUM_21
#define OPT3001_INT_PIN_SEL (1ULL << OPT3001_INT_PIN)

#define MONIT_EVENT_STACK_SZ (2048)
#define MONIT_EVENT_PRIORITY (15)

#define BIT_INT_TRIGGER BIT0
#define BIT_DATA_READY BIT1
#define BIT_HIGH_THRESH BIT2
#define BIT_LOW_THRESH BIT3
#define BIT_FLAGS_TO_WAIT_FOR                                                  \
  (BIT_INT_TRIGGER | BIT_DATA_READY | BIT_HIGH_THRESH | BIT_LOW_THRESH)

#define I2C_MASTER_FREQ_HZ 400000
#define MCP4725_SLAVE_ADDRESS 0x60

#define SAMPLE_COUNT 200
#define SAMPLE_DELAY_MS 10

using namespace ED_JSON;
using namespace ED_SYSINFO;
using namespace ED_MCP4725;
using namespace ED_ADC;
using namespace ED_OPT3001;

EventGroupHandle_t flags_h;
TaskHandle_t monit_th;

// New: store sensor object + config
static OPT3001 *lightSensor = nullptr;

// static void poll_lux_task(void *arg);
// static void dump_opt3001_eoc_bits(OPT3001 *ls);

static void monit_evt_th(void *pvParameters);
static void print_config_value(const OPT3001::ConfigReg &opt_cfg);
void opt3001_int_isr(void *arg);

class TestCmdReceiver : public ED_MQTT_dispatcher::CommandWithRegistry {
public:
  static void EXECCommand(ED_MQTT_dispatcher::ctrlCommand *ctrcomd) {
    ESP_LOGI("TestCmdReceive>GrabCommandr", "executing cmd [%s] cmd Help [%s]",
             ctrcomd->cmdID.c_str(),
             ED_MQTT_dispatcher::ctrlCommand::toHelpString(*ctrcomd).c_str());
  };
  void init() {
    ED_MQTT_dispatcher::ctrlCommand sdpiCmd(
        "SDPI", "Set data polling interval",
        ED_MQTT_dispatcher::ctrlCommand::cmdScope::GLOBAL, {});
    sdpiCmd.funcPointer =
        static_cast<void (*)(ED_MQTT_dispatcher::ctrlCommand *)>(
            &TestCmdReceiver::EXECCommand);
    ESP_LOGI(TAG, "Step_ funcpointer is null? %d",
             sdpiCmd.funcPointer == nullptr);
    registerCommand(sdpiCmd);
  };
};

extern "C" void app_main(void) {
  vTaskDelay(300);
  ESP_LOGI(TAG, "PRE INIT");

  // I2C Setup
  i2c_master_bus_config_t bus_config = {
      .i2c_port = I2C_NUM_0,
      .sda_io_num = I2C_MASTER_SDA_IO,
      .scl_io_num = I2C_MASTER_SCL_IO,
      .clk_source = I2C_CLK_SRC_DEFAULT,
      .glitch_ignore_cnt = 7,
      .flags = {.enable_internal_pullup = false},
  };

  esp_err_t err = I2Cinterface::init(bus_config);
  ESP_LOGI(TAG, "Step_INIT returns %s", esp_err_to_name(err));
  if (err == ESP_OK) {
    ESP_LOGI(TAG, "Step_in INIT");

    // Add OPT3001 device
    i2c_master_dev_handle_t opt3001_handle;
    ESP_ERROR_CHECK(OPT3001::addDevice(I2Cinterface::get_bus_handle(), 0x44,
                                       400000, opt3001_handle));
    ESP_LOGI(TAG, "Creating sensor object");
    static OPT3001 sensor(opt3001_handle, OPT3001_INT_PIN);

    lightSensor = &sensor;
    // config with autolow and continuous polling
    OPT3001::ConfigReg cfg{};
    cfg.mode_of_conversion = OPT3001::CONTINUOUS_B; // Continuous mode
    cfg.conversion_time = OPT3001::TIME_800MS;      // Long integration
    cfg.range_number_field = OPT3001::RN_AUTO;      // Optional: auto-ranging
    cfg.polarity_field = OPT3001::INT_ACTIVE_LOW;   // Match your INT logic
    cfg.latch_field = OPT3001::LATCH_WINDOW;        // Required for INT behavior

    ESP_ERROR_CHECK(lightSensor->configure(cfg));
    // enables EOCC triggering
    lightSensor->enableEOC();

    flags_h = xEventGroupCreate();
    xTaskCreate(monit_evt_th, "MONIT_THREAD", MONIT_EVENT_STACK_SZ, nullptr,
                MONIT_EVENT_PRIORITY, &monit_th);
    ESP_ERROR_CHECK(
        lightSensor->primeAndEnableInterrupt(flags_h, BIT_INT_TRIGGER));
  }
  ESP_LOGI(TAG, "I2C initialized");

  // MCP4725 Setup
  i2c_device_config_t dev_cfg = {.dev_addr_length = I2C_ADDR_BIT_LEN_7,
                                 .device_address = MCP4725_SLAVE_ADDRESS,
                                 .scl_speed_hz = 400000,
                                 .flags = 0};
  MCP4725 *MCP = MCP4725::create(dev_cfg);

  // ADC Setup
  ADCUnit *ADC = ADCUnit::create();
  ADCChannel *ADC0 = ADCChannel::create(ADC, ADC_CHANNEL_0, ADC_ATTEN_DB_6);

  ADCReadResult reading = {};
  ADC0->read(SAMPLE_COUNT, SAMPLE_DELAY_MS, reading);

  ED_JSON::JsonEncoder encoder;
  ED_JSON::JsonEncoder encoderMAC;

  ED_OTA::OTAmanager otaUpdater;
  ED_wifi::WiFiService::subscribeToIPReady([&]() {
    ED_MQTT_dispatcher::MQTTdispatcher::initialize();
    ED_MQTT_dispatcher::MQTTdispatcher::subscribe(&otaUpdater);
  });
  ED_wifi::WiFiService::launch();

  ESP_LOGI(TAG, "***App name: %s\n", ED_sysstd::ESP_std::fwPrjName());
  ESP_LOGI(TAG, "***Version: %s\n", ED_sysstd::ESP_std::fwVer());
  while (true) {
    for (float perc = 0.0; perc <= 40.0; perc += 1.0) {
      esp_err_t err = MCP->setPercentage(perc);
      if (err != ESP_OK)
        ESP_LOGE(TAG, "could not set percentage");
      vTaskDelay(pdMS_TO_TICKS(200));

      ADC0->read(SAMPLE_COUNT, SAMPLE_DELAY_MS, reading);
      float avg_f = static_cast<float>(reading.average_mv);
      float delta = avg_f - (MCP->getVoltage() * 1000.0f);

      ESP_LOGI(TAG,
               "VSet %4.0f AVGDelta:[%3.1f]\t%-3.1f%% err;\t%d samples: "
               "MiAvMa: %d|%d|%d 60Percwidth: %d",
               MCP->getVoltage() * 1000.0, delta,
               delta / reading.max_mv * 100.0f, SAMPLE_COUNT, reading.min_mv,
               reading.average_mv, reading.max_mv, reading.p60_width_mv);

      vTaskDelay(3000 / portTICK_PERIOD_MS);
    };
    ESP_LOGI(TAG, "ping");
    vTaskDelay(3000);
  }
}

static void monit_evt_th(void *pvParameters) {
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    // Heartbeat every 1s
    if (xTaskGetTickCount() - last > pdMS_TO_TICKS(1000)) {
      last = xTaskGetTickCount();
    }

    EventBits_t bits = xEventGroupWaitBits(flags_h, BIT_INT_TRIGGER, pdTRUE,
                                           pdFALSE, pdMS_TO_TICKS(100));
    if ((bits & BIT_INT_TRIGGER) && lightSensor) {
      OPT3001::ConfigReg cfg{};
      for (int i = 0; i < 5; ++i) { // note. required not just at startup.
        lightSensor->getConfig(cfg);
        if (cfg.conversion_ready)
          break;
        vTaskDelay(pdMS_TO_TICKS(5));
      }
      float lux_value = lightSensor->readLux();
      ESP_LOGI("MONIT", "LUX IS: %.2f", lux_value);
    }
  }
}
