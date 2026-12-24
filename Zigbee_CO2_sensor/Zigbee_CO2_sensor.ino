#if !defined(ZIGBEE_MODE_ED) && !defined(ZIGBEE_MODE_ZCZR)
#error "Zigbee mode is not selected (Tools -> Zigbee mode -> End Device, or ZCZR to run as a router)."
#endif

#include <Wire.h>
#include <Zigbee.h>
#include <Preferences.h>
#include <esp_partition.h>
#include <math.h>

#include <Adafruit_NeoPixel.h>
#include <SensirionI2cScd4x.h>
#include <SensirionCore.h>   // for errorToString()

// ---------- Board ----------
#if CONFIG_IDF_TARGET_ESP32C5
// esp32-c5 dev board
#define I2C_SDA 2
#define I2C_SCL 3
#define WS2812_GPIO 27
#define ZB_MODEL "ESP32C5_SCD4x"
#else
// esp32-h2 Super Mini
#define I2C_SDA 10
#define I2C_SCL 11
#define WS2812_GPIO 8
#define ZB_MODEL "ESP32H2_SCD4x"
#endif
#define ZB_MANUFACTURER "Custom"
#define WS2812_LEDS 1

// ---------- Zigbee role ----------
// The device is USB powered and always on, so it can also run as a router and
// extend the mesh: select Tools -> Zigbee mode -> ZCZR. Changing the role
// requires a factory reset (hold BOOT for 3 s) and pairing again.
#ifdef ZIGBEE_MODE_ZCZR
static constexpr zigbee_role_t ZB_ROLE = ZIGBEE_ROUTER;
#else
static constexpr zigbee_role_t ZB_ROLE = ZIGBEE_END_DEVICE;
#endif

// ---------- SCD4x ----------
static constexpr uint8_t SCD4X_I2C_ADDR = 0x62;

// Temperature offset compensating for self-heating; it also affects the
// humidity reading. 4.0 C is the sensor's factory default. To calibrate inside
// the case, compare against a reference thermometer after ~30 min of runtime:
//   new offset = T_reported - T_reference + current offset
static constexpr float SCD4X_TEMP_OFFSET_C = 4.0f;

// ---------- Zigbee endpoints ----------
#define EP_TEMP_HUM 10
#define EP_CO2      11
#define EP_LED_DIM  12
#define EP_ALARM    13

// ---------- Timing ----------
static constexpr uint32_t SENSOR_POLL_MS    = 1000;
static constexpr uint32_t ZB_REPORT_MS      = 30000;
static constexpr uint32_t SENSOR_STALE_MS   = 30000;  // no sample for this long -> sensor fault
static constexpr uint32_t SENSOR_RETRY_MS   = 30000;  // re-init interval while in fault
static constexpr uint32_t LED_SAVE_DELAY_MS = 3000;   // settle time before saving LED settings
static constexpr uint32_t BUTTON_HOLD_MS    = 3000;   // hold time for factory reset
static constexpr uint32_t ZB_FAIL_WINDOW_MS = 10000;  // factory-reset window after a failed start

// ---------- CO2 levels (ppm) ----------
static constexpr uint16_t green_ppm       = 800;
static constexpr uint16_t yellow_ppm      = 1200;
static constexpr uint16_t orange_ppm      = 1800;
static constexpr uint16_t red_ppm         = 1999;  // alarm turns on at/above this level
static constexpr uint16_t alarm_clear_ppm = 1800;  // alarm turns off below this level (hysteresis)

// ---------- LED ----------
static constexpr uint8_t LED_LEVEL_MAX     = 254;   // ZCL CurrentLevel range is 0..254
static constexpr uint8_t LED_LEVEL_DEFAULT = 102;   // ~40 %
static constexpr float   LED_STATUS_K      = 0.2f;  // status colors relative to max brightness

// ---------- Objects ----------
Adafruit_NeoPixel pixels(WS2812_LEDS, WS2812_GPIO, NEO_GRB + NEO_KHZ800);

SensirionI2cScd4x scd4x;
Preferences prefs;

ZigbeeTempSensor zbTempHum(EP_TEMP_HUM);
ZigbeeCarbonDioxideSensor zbCO2(EP_CO2);
ZigbeeDimmableLight zbLedDim(EP_LED_DIM);
ZigbeeBinary zbAlarm(EP_ALARM);

// ---------- State ----------
// LED settings are written by the Zigbee task (onLedChange) and read by loop().
static volatile bool g_ledEnabled = true;
static volatile uint8_t g_ledLevel = LED_LEVEL_DEFAULT;  // max brightness, ZCL level 0..254

// LED settings as stored in NVS.
static bool g_savedLedEnabled = true;
static uint8_t g_savedLedLevel = LED_LEVEL_DEFAULT;

static uint16_t g_lastCO2 = 0;
static bool g_hasCO2 = false;
static bool g_alarm = false;

static bool g_sensorFault = false;
static uint32_t g_lastSampleMs = 0;      // last valid sample
static uint32_t g_lastSensorInitMs = 0;  // last (re)initialization attempt

// Delivery failures counted by the Zigbee task, logged by loop().
static volatile uint32_t g_txFailTotal = 0;
static volatile esp_err_t g_txLastErr = ESP_OK;

static uint32_t lastPoll = 0;
static uint32_t lastReport = 0;

static const uint8_t button = BOOT_PIN;

// ---------- LED ----------
// The NeoPixel driver is not thread-safe and is driven by setup()/loop() only.
// Brightness is applied here per channel (the strip brightness stays at 255),
// and the strip is only re-rendered when the color actually changes.
static void setLedRGB(uint8_t r, uint8_t g, uint8_t b) {
  static uint32_t shown = 0xFF000000;  // impossible color -> first call always renders
  const uint32_t color = pixels.Color(r, g, b);
  if (color == shown) return;
  shown = color;
  pixels.setPixelColor(0, color);
  pixels.show();
}

// Scale one color channel by k (0..1). A nonzero channel stays at least 1
// while k > 0, so low brightness neither switches the LED off nor drops a
// channel (which would shift the hue).
static uint8_t scaleChannel(uint8_t c, float k) {
  if (c == 0 || k <= 0.0f) return 0;
  const float v = c * k + 0.5f;
  if (v < 1.0f) return 1;
  return (v > 255.0f) ? 255 : (uint8_t)v;
}

static void setLedScaled(uint8_t r, uint8_t g, uint8_t b, float k) {
  setLedRGB(scaleChannel(r, k), scaleChannel(g, k), scaleChannel(b, k));
}

// Maximum brightness requested from Home Assistant as a 0..1 factor.
static float ledMaxK() {
  const uint8_t level = g_ledLevel;
  return (level >= LED_LEVEL_MAX) ? 1.0f : (float)level / LED_LEVEL_MAX;
}

// Status color (boot, error, ...). Honors the LED switch and max brightness.
static void showStatus(uint8_t r, uint8_t g, uint8_t b) {
  if (!g_ledEnabled) {
    setLedRGB(0, 0, 0);
    return;
  }
  setLedScaled(r, g, b, ledMaxK() * LED_STATUS_K);
}

// Called from the Zigbee stack task, so only store the requested state here.
// level is the ZCL CurrentLevel (0..254).
static void onLedChange(bool state, uint8_t level) {
  g_ledEnabled = state;
  g_ledLevel = (level > LED_LEVEL_MAX) ? LED_LEVEL_MAX : level;
}

static void updateLed() {
  if (!g_ledEnabled) {
    setLedRGB(0, 0, 0);
    return;
  }
  if (g_sensorFault) {
    showStatus(160, 0, 160);  // sensor error purple
    return;
  }
  if (!g_hasCO2) {
    showStatus(0, 120, 0);  // ready green until the first CO2 reading
    return;
  }

  const uint16_t ppm = g_lastCO2;

  // Blink while the alarm is active (1 Hz).
  if (g_alarm && ((millis() / 500) % 2 != 0)) {
    setLedRGB(0, 0, 0);
    return;
  }

  // Exponential brightness scale based on CO2:
  //  - near 400 ppm: almost dark
  //  - around 1500 ppm: sharp increase
  //  - >= red_ppm: maximum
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

  const float gamma = 3.0f;   // 2.0 softer, 3.0 sharp, 4.0 very sharp
  const float k_min = 0.08f;  // keep the LED faintly lit so status is visible
  const float k = k_min + (1.0f - k_min) * powf(x, gamma);

  // Color steps.
  uint8_t r = 0, g = 0, b = 0;
  if (ppm < green_ppm)        { g = 120; }           // green
  else if (ppm < yellow_ppm)  { r = 120; g = 120; }  // yellow
  else if (ppm < orange_ppm)  { r = 160; g = 60; }   // orange
  else                        { r = 160; }           // red

  setLedScaled(r, g, b, ledMaxK() * k);
}

// ---------- LED settings persistence ----------
static void loadLedSettings() {
  prefs.begin("co2led", false);
  g_savedLedEnabled = prefs.getBool("on", true);
  g_savedLedLevel = prefs.getUChar("level", LED_LEVEL_DEFAULT);
  if (g_savedLedLevel > LED_LEVEL_MAX) g_savedLedLevel = LED_LEVEL_MAX;
  g_ledEnabled = g_savedLedEnabled;
  g_ledLevel = g_savedLedLevel;
}

// Store the LED switch/brightness once they have been stable for a while, so
// dragging the brightness slider does not cause a flash write per step.
static void serviceLedSettings(uint32_t now) {
  static bool seenOn = g_savedLedEnabled;
  static uint8_t seenLevel = g_savedLedLevel;
  static uint32_t changedAt = 0;

  const bool on = g_ledEnabled;
  const uint8_t level = g_ledLevel;

  if (on != seenOn || level != seenLevel) {
    seenOn = on;
    seenLevel = level;
    changedAt = now;
  }
  if (on == g_savedLedEnabled && level == g_savedLedLevel) return;
  if (now - changedAt < LED_SAVE_DELAY_MS) return;

  if (on != g_savedLedEnabled) {
    prefs.putBool("on", on);
    g_savedLedEnabled = on;
  }
  if (level != g_savedLedLevel) {
    prefs.putUChar("level", level);
    g_savedLedLevel = level;
  }
  Serial.printf("LED settings saved: %s, level %u\n", on ? "on" : "off", (unsigned)level);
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
// ZCL endpoint 1. This does not depend on the binding table. It is the only
// reporting mechanism used by this sketch; the library's setReporting() is
// deliberately not called, to avoid sending every value twice when a binding
// does exist.
//
// A true return value only means the frame was queued. Actual delivery
// failures are counted in onZclSendStatus().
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

static bool reportAlarm() {
  return reportAttribute(
    EP_ALARM,
    ESP_ZB_ZCL_CLUSTER_ID_BINARY_INPUT,
    ESP_ZB_ZCL_ATTR_BINARY_INPUT_PRESENT_VALUE_ID);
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
  // The alarm is also reported on every transition; repeating it here lets
  // Home Assistant recover if that single frame was lost.
  const bool alarm = reportAlarm();
  return co2 && temp && hum && alarm;
}

// Called from the Zigbee stack task for every ZCL frame this device sends.
// Zigbee.connected() stays true once the device has joined, so this is the
// only indication that frames no longer reach their destination.
static void onZclSendStatus(esp_zb_zcl_command_send_status_message_t message) {
  if (message.status == ESP_OK) return;
  g_txLastErr = message.status;
  g_txFailTotal = g_txFailTotal + 1;
}

static void logSendFailures() {
  static uint32_t logged = 0;
  const uint32_t total = g_txFailTotal;
  if (total == logged) return;
  const esp_err_t err = g_txLastErr;
  Serial.printf("Zigbee: %u frame(s) not delivered (last error 0x%x, %s)\n",
                (unsigned)(total - logged), (unsigned)err, esp_err_to_name(err));
  logged = total;
}

// ----------- Alarm --------------
// Turns on at red_ppm and off again below alarm_clear_ppm, so a reading that
// hovers around the threshold does not toggle the alarm on every sample.
static void updateCo2Alarm(uint16_t ppm) {
  const bool newAlarm = g_alarm ? (ppm >= alarm_clear_ppm) : (ppm >= red_ppm);
  if (newAlarm == g_alarm) return;

  g_alarm = newAlarm;
  Serial.printf("CO2 alarm %s\n", g_alarm ? "ON" : "off");
  zbAlarm.setBinaryInput(g_alarm);
  // setBinaryInput() only updates the attribute locally; an explicit report
  // is required for the coordinator (Home Assistant) to see the change.
  reportAlarm();
}

// ---------- SCD4x init ----------
static void logScd4xError(const char *what, int16_t err) {
  char errMsg[64];
  errorToString((uint16_t)err, errMsg, sizeof(errMsg));
  Serial.printf("SCD4x %s failed: %s\n", what, errMsg);
}

// Configures the sensor and starts periodic measurement. Safe to call again
// at runtime to recover a sensor that stopped responding.
static bool initScd4x() {
  int16_t err = 0;

  // Leaving periodic mode is required before changing the configuration.
  // The library's stopPeriodicMeasurement() already waits ~500 ms.
  err = scd4x.stopPeriodicMeasurement();
  if (err) logScd4xError("stopPeriodicMeasurement", err);

  // ---- ASC target (fresh air reference) ----
  // Outdoor air is normally assumed to be 400 ppm.
  err = scd4x.setAutomaticSelfCalibrationEnabled(1);
  if (err) logScd4xError("setASC enabled", err);

  err = scd4x.setAutomaticSelfCalibrationTarget(400);
  if (err) logScd4xError("setASC target", err);

  err = scd4x.setTemperatureOffset(SCD4X_TEMP_OFFSET_C);
  if (err) logScd4xError("setTemperatureOffset", err);

  err = scd4x.startPeriodicMeasurement();
  if (err) {
    logScd4xError("startPeriodicMeasurement", err);
    return false;
  }

  return true;
}

// ---------- SCD4x read ----------
static bool readScd4x(uint16_t &co2ppm, float &tempC, float &rh) {
  int16_t err = 0;

  bool dataReady = false;
  err = scd4x.getDataReadyStatus(dataReady);
  if (err) {
    logScd4xError("getDataReadyStatus", err);
    return false;
  }
  if (!dataReady) return false;

  err = scd4x.readMeasurement(co2ppm, tempC, rh);
  if (err) {
    logScd4xError("readMeasurement", err);
    return false;
  }

  if (co2ppm == 0) return false;  // invalid / first measurement
  return true;
}

// Flags a fault when no valid sample arrived for SENSOR_STALE_MS (or the
// initial setup failed) and keeps re-initializing the sensor until samples
// come back. The fault is only cleared by a valid sample in loop().
static void serviceSensorHealth(uint32_t now) {
  if (!g_sensorFault && now - g_lastSampleMs >= SENSOR_STALE_MS) {
    g_sensorFault = true;
    Serial.println("SCD4x: no data, sensor fault");
  }
  if (g_sensorFault && now - g_lastSensorInitMs >= SENSOR_RETRY_MS) {
    g_lastSensorInitMs = now;
    Serial.println("SCD4x: re-initializing...");
    initScd4x();
  }
}

// ---------- Zigbee reset / manual report ----------
static void factoryResetAndRestart() {
  Serial.println("Factory reset Zigbee + reboot...");
  setLedRGB(120, 0, 0);  // always shown, even if the LED is switched off
  prefs.clear();         // LED settings back to defaults
  delay(300);

  if (Zigbee.started()) {
    Zigbee.factoryReset();  // erases the Zigbee storage and reboots
    delay(1000);            // fallback below if the stack did not reboot
  }

  // Reached when the stack never started (for example the old network is
  // gone and the rejoin keeps failing) or did not reboot by itself: erase its
  // storage partition directly, which leaves the device factory new.
  const esp_partition_t *zb =
    esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "zb_storage");
  if (zb != nullptr) {
    esp_partition_erase_range(zb, 0, zb->size);
  }
  ESP.restart();
}

// Returns true after a short press. A long press (BUTTON_HOLD_MS) performs a
// factory reset and never returns.
static bool pollButton() {
  if (digitalRead(button) != LOW) return false;
  delay(50);  // debounce
  if (digitalRead(button) != LOW) return false;

  const uint32_t start = millis();
  while (digitalRead(button) == LOW) {
    delay(50);
    if (millis() - start >= BUTTON_HOLD_MS) {
      factoryResetAndRestart();
    }
  }
  return true;
}

static void handleButton() {
  if (!pollButton()) return;

  if (!g_hasCO2) {
    Serial.println("Manual report skipped: no measurement yet");
    return;
  }
  Serial.println("Manual report()");
  reportMeasurements();
}

static void configureEndpoint(ZigbeeEP &ep) {
  ep.setManufacturerAndModel(ZB_MANUFACTURER, ZB_MODEL);
  ep.setPowerSource(ZB_POWER_SOURCE_MAINS);
}

// ---------- Arduino ----------
void setup() {
  Serial.begin(115200);
  delay(200);

  pinMode(button, INPUT_PULLUP);

  loadLedSettings();

  pixels.begin();
  pixels.setBrightness(255);  // brightness is applied per channel, see setLedRGB()
  pixels.clear();
  pixels.show();

  showStatus(0, 0, 120);  // boot blue

  Wire.begin(I2C_SDA, I2C_SCL);
  scd4x.begin(Wire, SCD4X_I2C_ADDR);

  g_lastSensorInitMs = millis();
  if (!initScd4x()) {
    g_sensorFault = true;       // shown in purple once loop() runs; retried there
    showStatus(160, 0, 160);
  }

  // ---- Sensor endpoints ----
  configureEndpoint(zbTempHum);
  zbTempHum.setMinMaxValue(-10, 60);
  zbTempHum.setTolerance(0.2f);
  zbTempHum.addHumiditySensor(0, 100, 1.0f);

  configureEndpoint(zbCO2);
  zbCO2.setMinMaxValue(0, 10000);
  zbCO2.setTolerance(50);

  // ---- LED dimmer endpoint (brightness control from HA) ----
  configureEndpoint(zbLedDim);
  zbLedDim.onLightChange(onLedChange);

  // ---- CO2 alarm endpoint (binary input) ----
  // The binary input cluster MUST be added before the endpoint is registered
  // with Zigbee.addEndpoint(); adding it after begin() has no effect.
  configureEndpoint(zbAlarm);
  zbAlarm.addBinaryInput();
  zbAlarm.setBinaryInputApplication(BINARY_INPUT_APPLICATION_TYPE_SECURITY_CARBON_DIOXIDE_DETECTION);
  zbAlarm.setBinaryInputDescription("CO2 alarm");

  Zigbee.addEndpoint(&zbAlarm);
  Zigbee.addEndpoint(&zbLedDim);
  Zigbee.addEndpoint(&zbTempHum);
  Zigbee.addEndpoint(&zbCO2);

  Serial.println("Starting Zigbee...");
  if (!Zigbee.begin(ZB_ROLE)) {
    // Typically the network the device was paired with is unreachable. Give
    // the user a chance to factory reset before trying again.
    Serial.println("Zigbee failed to start. Hold BOOT for 3 s to factory reset; rebooting in 10 s...");
    showStatus(160, 0, 0);
    const uint32_t failedAt = millis();
    while (millis() - failedAt < ZB_FAIL_WINDOW_MS) {
      pollButton();
      delay(20);
    }
    ESP.restart();
  }

  esp_zb_lock_acquire(portMAX_DELAY);
  esp_zb_zcl_command_send_status_handler_register(onZclSendStatus);
  esp_zb_lock_release();

  uint32_t waitStart = millis();
  while (!Zigbee.connected()) {
    pollButton();  // a long press factory resets while waiting to join
    delay(100);
    if (millis() - waitStart > 5000) {
      Serial.println("Waiting for Zigbee network...");
      waitStart = millis();
    }
  }
  Serial.println("Zigbee connected.");

  // Endpoints are registered now, so initial attribute values can be set.
  zbAlarm.setBinaryInput(false);
  zbLedDim.setLight(g_ledEnabled, g_ledLevel);  // publishes the stored state to HA

  // Joining can take a long time; do not count it as missing sensor data.
  g_lastSampleMs = millis();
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

      g_lastSampleMs = now;
      if (g_sensorFault) {
        g_sensorFault = false;
        Serial.println("SCD4x: recovered");
      }

      g_lastCO2 = co2ppm;
      g_hasCO2 = true;

      zbCO2.setCarbonDioxide((float)co2ppm);
      zbTempHum.setTemperature(tempC);
      zbTempHum.setHumidity(rh);
      updateCo2Alarm(co2ppm);

      if (now - lastReport >= ZB_REPORT_MS) {
        lastReport = now;
        const bool ok = reportMeasurements();
        Serial.printf("Zigbee report %s\n", ok ? "queued." : "FAILED.");
      }
    }

    serviceSensorHealth(now);
  }

  serviceLedSettings(now);
  logSendFailures();

  // Refresh the LED every loop so the alarm blink stays smooth and HA changes
  // are applied immediately, even between sensor updates.
  updateLed();

  delay(20);
}
