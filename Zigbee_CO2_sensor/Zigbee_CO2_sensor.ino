#ifndef ZIGBEE_MODE_ED
#error "Zigbee End Device mode is not selected (Tools -> Zigbee mode -> End Device)."
#endif

#include <Wire.h>
#include <Zigbee.h>
#include <math.h>

#include <Adafruit_NeoPixel.h>
#include <SensirionI2cScd4x.h>
#include <SensirionCore.h>   // for errorToString()

// ---------- Pins ----------
// #define I2C_SDA 2 // esp32-c5 dev board
// #define I2C_SCL 3 // esp32-c5 dev board
#define I2C_SDA 10 // esp32-h2 Super Mini
#define I2C_SCL 11 // esp32-h2 Super Mini

// #define WS2812_GPIO 27 // esp32-c5 dev board
#define WS2812_GPIO 8 // esp32-h2 Super Mini
#define WS2812_LEDS 1

// ---------- SCD4x ----------
static constexpr uint8_t SCD4X_I2C_ADDR = 0x62;

// ---------- Zigbee endpoints ----------
#define EP_TEMP_HUM 10
#define EP_CO2      11
#define EP_LED_DIM  12
#define EP_ALARM    13

// ---------- Timing ----------
static constexpr uint32_t SENSOR_POLL_MS = 1000;
static constexpr uint32_t ZB_REPORT_MS   = 30000;

// ---------- CO2 levels (ppm) ----------
static constexpr uint16_t green_ppm  = 800;
static constexpr uint16_t yellow_ppm = 1200;
static constexpr uint16_t orange_ppm = 1800;
static constexpr uint16_t red_ppm    = 1999;  // SCD40 upper range -> red + alarm

// ---------- Objects ----------
Adafruit_NeoPixel pixels(WS2812_LEDS, WS2812_GPIO, NEO_GRB + NEO_KHZ800);

SensirionI2cScd4x scd4x;

ZigbeeTempSensor zbTempHum(EP_TEMP_HUM);
ZigbeeCarbonDioxideSensor zbCO2(EP_CO2);
ZigbeeDimmableLight zbLedDim(EP_LED_DIM);
ZigbeeBinary zbAlarm(EP_ALARM);

// ---------- State ----------
static bool g_ledEnabled = true;
static uint8_t g_ledLevel100 = 40;  // max brightness in %, 0..100

static uint16_t g_lastCO2 = 0;
static bool g_hasCO2 = false;
static bool g_alarm = false;

static uint32_t lastPoll = 0;
static uint32_t lastReport = 0;

static const uint8_t button = BOOT_PIN;

// ---------- LED ----------
static void setLedRGB(uint8_t r, uint8_t g, uint8_t b) {
  pixels.setPixelColor(0, pixels.Color(r, g, b));
  pixels.show();
}

// Called from the Zigbee stack task, so only store the requested state here.
// The NeoPixel driver is not thread-safe and is driven by loop() only.
static void onLedChange(bool state, uint8_t level) {
  g_ledEnabled = state;
  g_ledLevel100 = (level > 100) ? 100 : level;
}

static void updateLedByCO2(uint16_t ppm) {
  static uint16_t lastPpm = 0xFFFF;
  static uint8_t  lastBr  = 255;
  static bool     lastOn  = true;

  if (!g_ledEnabled) {
    if (lastPpm != 0xFFFF) {
      pixels.clear();
      pixels.show();
      lastPpm = 0xFFFF;
    }
    return;
  }

  // Maximum brightness requested from Home Assistant (0..100 % -> 0..255)
  const uint8_t maxBr = (uint8_t)((uint32_t)g_ledLevel100 * 255 / 100);

  // Exponential brightness scale based on CO2:
  //  - near 400 ppm: almost dark
  //  - around 1500 ppm: sharp increase
  //  - >= red_ppm: near maximum
  const float CO2_MIN = 400.0f;
  const float CO2_MAX = (float)red_ppm;

  float x;
  if (ppm <= CO2_MIN) {
    x = 0.0f;
  } else if (ppm >= CO2_MAX) {
    x = 1.0f;
  } else {
    x = (float)(ppm - CO2_MIN) / (CO2_MAX - CO2_MIN);  // 0..1
  }

  const float gamma = 3.0f;  // 2.0 softer, 3.0 sharp, 4.0 very sharp
  float k = powf(x, gamma);
  const float k_min = 0.08f;  // keep the LED faintly lit so status is visible
  k = k_min + (1.0f - k_min) * k;
  const uint8_t br = (uint8_t)(maxBr * k);

  // Blink at/above red_ppm (1 Hz).
  const bool blink = (ppm >= red_ppm);
  const bool on = !blink || ((millis() / 500) % 2 == 0);

  // Color steps.
  uint8_t r = 0, g = 0, b = 0;
  if (ppm < green_ppm)        { g = 120; }           // green
  else if (ppm < yellow_ppm)  { r = 120; g = 120; }  // yellow
  else if (ppm < orange_ppm)  { r = 160; g = 60; }   // orange
  else                        { r = 160; }           // red

  // Only touch the LED strip when something actually changed (blink toggles
  // count). This avoids re-rendering the strip on every loop iteration.
  if (ppm == lastPpm && br == lastBr && on == lastOn) return;
  lastPpm = ppm;
  lastBr = br;
  lastOn = on;

  pixels.setBrightness(br);
  pixels.setPixelColor(0, on ? pixels.Color(r, g, b) : pixels.Color(0, 0, 0));
  pixels.show();
}

// ---------- Attribute reports ----------
// The Zigbee library's report() functions use address mode
// ESP_ZB_APS_ADDR_MODE_DST_ADDR_ENDP_NOT_PRESENT, i.e. they look up the
// destination in the local binding table. If that binding is missing (for
// example after re-interviewing or changing the coordinator) the report is
// dropped and the value silently stops updating in Home Assistant, while a
// manual Z2M "refresh" (a read request) still works.
//
// Send the report explicitly to the coordinator instead: short address 0x0000,
// ZCL endpoint 1. This does not depend on the binding table.
static bool reportAttribute(uint8_t srcEndpoint, uint16_t clusterId, uint16_t attrId) {
  esp_zb_zcl_report_attr_cmd_t cmd = {};
  cmd.zcl_basic_cmd.dst_addr_u.addr_short = 0x0000;  // coordinator
  cmd.zcl_basic_cmd.dst_endpoint = 1;                // coordinator ZCL endpoint
  cmd.zcl_basic_cmd.src_endpoint = srcEndpoint;
  cmd.address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
  cmd.clusterID = clusterId;
  cmd.attributeID = attrId;
  cmd.direction = ESP_ZB_ZCL_CMD_DIRECTION_TO_CLI;
  cmd.manuf_code = ESP_ZB_ZCL_ATTR_NON_MANUFACTURER_SPECIFIC;

  esp_zb_lock_acquire(portMAX_DELAY);
  const esp_err_t ret = esp_zb_zcl_report_attr_cmd_req(&cmd);
  esp_zb_lock_release();

  if (ret != ESP_OK) {
    Serial.printf("Report ep%d cluster 0x%04x failed: 0x%x (%s)\n",
                  srcEndpoint, clusterId, (unsigned)ret, esp_err_to_name(ret));
    return false;
  }
  return true;
}

static bool reportMeasurements() {
  const bool co2 = reportAttribute(
    EP_CO2,
    ESP_ZB_ZCL_CLUSTER_ID_CARBON_DIOXIDE_MEASUREMENT,
    ESP_ZB_ZCL_ATTR_CARBON_DIOXIDE_MEASUREMENT_MEASURED_VALUE_ID);
  const bool temp = reportAttribute(
    EP_TEMP_HUM,
    ESP_ZB_ZCL_CLUSTER_ID_TEMP_MEASUREMENT,
    ESP_ZB_ZCL_ATTR_TEMP_MEASUREMENT_VALUE_ID);
  const bool hum = reportAttribute(
    EP_TEMP_HUM,
    ESP_ZB_ZCL_CLUSTER_ID_REL_HUMIDITY_MEASUREMENT,
    ESP_ZB_ZCL_ATTR_REL_HUMIDITY_MEASUREMENT_VALUE_ID);
  return co2 && temp && hum;
}

// ----------- Alarm --------------
static void updateCo2Alarm(uint16_t ppm) {
  const bool newAlarm = (ppm >= red_ppm);
  if (newAlarm == g_alarm) return;

  g_alarm = newAlarm;
  if (Zigbee.connected()) {
    zbAlarm.setBinaryInput(g_alarm);
    // setBinaryInput() only updates the attribute locally; an explicit report
    // is required for the coordinator (Home Assistant) to see the change.
    reportAttribute(
      EP_ALARM,
      ESP_ZB_ZCL_CLUSTER_ID_BINARY_INPUT,
      ESP_ZB_ZCL_ATTR_BINARY_INPUT_PRESENT_VALUE_ID);
  }
}

// ---------- SCD4x init ----------
static bool initScd4x() {
  Wire.begin(I2C_SDA, I2C_SCL);

  scd4x.begin(Wire, SCD4X_I2C_ADDR);

  int16_t err = 0;
  char errMsg[64];

  // Leaving periodic mode is required before changing the configuration.
  // The library's stopPeriodicMeasurement() already waits ~500 ms.
  err = scd4x.stopPeriodicMeasurement();
  if (err) {
    errorToString((uint16_t)err, errMsg, sizeof(errMsg));
    Serial.printf("SCD4x stopPeriodicMeasurement failed: %s\n", errMsg);
  }

  // ---- ASC target (fresh air reference) ----
  // Outdoor air is normally assumed to be 400 ppm.
  err = scd4x.setAutomaticSelfCalibrationEnabled(1);
  if (err) {
    errorToString((uint16_t)err, errMsg, sizeof(errMsg));
    Serial.printf("SCD4x setASC enabled failed: %s\n", errMsg);
  }

  err = scd4x.setAutomaticSelfCalibrationTarget(400);
  if (err) {
    errorToString((uint16_t)err, errMsg, sizeof(errMsg));
    Serial.printf("SCD4x setASC target failed: %s\n", errMsg);
  }

  err = scd4x.startPeriodicMeasurement();
  if (err) {
    errorToString((uint16_t)err, errMsg, sizeof(errMsg));
    Serial.printf("SCD4x startPeriodicMeasurement failed: %s\n", errMsg);
    return false;
  }

  return true;
}

// ---------- SCD4x read ----------
static bool readScd4x(uint16_t &co2ppm, float &tempC, float &rh) {
  int16_t err = 0;
  char errMsg[64];

  bool dataReady = false;
  err = scd4x.getDataReadyStatus(dataReady);
  if (err) {
    errorToString((uint16_t)err, errMsg, sizeof(errMsg));
    Serial.printf("SCD4x getDataReadyStatus failed: %s\n", errMsg);
    return false;
  }
  if (!dataReady) return false;

  err = scd4x.readMeasurement(co2ppm, tempC, rh);
  if (err) {
    errorToString((uint16_t)err, errMsg, sizeof(errMsg));
    Serial.printf("SCD4x readMeasurement failed: %s\n", errMsg);
    return false;
  }

  if (co2ppm == 0) return false;  // invalid / first measurement
  return true;
}

// ---------- Zigbee reset / manual report ----------
static void handleButton() {
  if (digitalRead(button) != LOW) return;

  delay(100);  // debounce
  uint32_t start = millis();

  while (digitalRead(button) == LOW) {
    delay(50);
    if (millis() - start > 3000) {
      Serial.println("Factory reset Zigbee + reboot...");
      setLedRGB(120, 0, 0);
      delay(300);
      Zigbee.factoryReset();  // reboots the device
      delay(1000);            // fallback if the stack did not reboot
      ESP.restart();
    }
  }

  Serial.println("Manual report()");
  reportMeasurements();
}

// ---------- Arduino ----------
void setup() {
  Serial.begin(115200);
  delay(200);

  pinMode(button, INPUT_PULLUP);

  pixels.begin();
  pixels.setBrightness(40);
  pixels.clear();
  pixels.show();

  setLedRGB(0, 0, 60);  // boot blue

  if (!initScd4x()) {
    setLedRGB(80, 0, 80);  // sensor error purple
  }

  // ---- Sensor endpoints ----
  zbTempHum.setManufacturerAndModel("Custom", "ESP32C5_SCD4x");
  zbTempHum.setMinMaxValue(-10, 60);
  zbTempHum.setTolerance(0.2f);
  zbTempHum.addHumiditySensor(0, 100, 1.0f);

  zbCO2.setManufacturerAndModel("Custom", "ESP32C5_SCD4x");
  zbCO2.setMinMaxValue(0, 10000);
  zbCO2.setTolerance(50);

  // ---- LED dimmer endpoint (brightness control from HA) ----
  zbLedDim.setManufacturerAndModel("Custom", "ESP32C5_SCD4x_LED");
  zbLedDim.onLightChange(onLedChange);

  // ---- CO2 alarm endpoint (binary input) ----
  // The binary input cluster MUST be added before the endpoint is registered
  // with Zigbee.addEndpoint(); adding it after begin() has no effect.
  zbAlarm.setManufacturerAndModel("Custom", "ESP32C5_SCD4x");
  zbAlarm.addBinaryInput();
  zbAlarm.setBinaryInputApplication(BINARY_INPUT_APPLICATION_TYPE_SECURITY_CARBON_DIOXIDE_DETECTION);
  zbAlarm.setBinaryInputDescription("CO2 alarm");

  Zigbee.addEndpoint(&zbAlarm);
  Zigbee.addEndpoint(&zbLedDim);
  Zigbee.addEndpoint(&zbTempHum);
  Zigbee.addEndpoint(&zbCO2);

  Serial.println("Starting Zigbee...");
  if (!Zigbee.begin()) {
    Serial.println("Zigbee failed to start -> reboot");
    setLedRGB(120, 0, 0);
    delay(500);
    ESP.restart();
  }

  uint32_t waitStart = millis();
  while (!Zigbee.connected()) {
    delay(100);
    if (millis() - waitStart > 5000) {
      Serial.println("Waiting for Zigbee network...");
      waitStart = millis();
    }
  }
  Serial.println("Zigbee connected.");

  // Endpoints are registered now, so initial attribute values can be set.
  zbAlarm.setBinaryInput(false);
  zbLedDim.setLight(g_ledEnabled, g_ledLevel100);  // publishes state to HA

  // Reporting intervals (must be configured after Zigbee.begin()).
  zbTempHum.setReporting(10, 300, 0.2f);
  zbTempHum.setHumidityReporting(10, 300, 1.0f);
  zbCO2.setReporting(0, 30, 0);

  setLedRGB(0, 60, 0);  // ready green until the first CO2 reading
}

void loop() {
  handleButton();

  const uint32_t now = millis();

  if (now - lastPoll >= SENSOR_POLL_MS) {
    lastPoll = now;

    uint16_t co2ppm = 0;
    float tempC = NAN;
    float rh = NAN;

    if (readScd4x(co2ppm, tempC, rh)) {
      Serial.printf("SCD4x: CO2=%u ppm, T=%.2f C, RH=%.2f %%\n",
                    (unsigned)co2ppm, tempC, rh);

      g_lastCO2 = co2ppm;
      g_hasCO2 = true;

      zbCO2.setCarbonDioxide((float)co2ppm);
      zbTempHum.setTemperature(tempC);
      zbTempHum.setHumidity(rh);
      updateCo2Alarm(co2ppm);

      if (now - lastReport >= ZB_REPORT_MS && Zigbee.connected()) {
        lastReport = now;
        const bool ok = reportMeasurements();
        Serial.printf("Zigbee report %s\n", ok ? "sent." : "FAILED.");
      }
    }
  }

  // Refresh the LED every loop so the alarm blink stays smooth and HA changes
  // are applied immediately, even between sensor updates.
  if (g_hasCO2 || !g_ledEnabled) {
    updateLedByCO2(g_lastCO2);
  }

  delay(20);
}
