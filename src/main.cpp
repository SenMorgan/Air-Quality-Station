// Glue of the Air Quality Station: WiFi, OTA, BSEC, the PM1006 serial port and the pins around
// StationApp (lib/station). Everything that decides something lives in lib/ and is host-tested.

#include <Arduino.h>
#include <ArduinoOTA.h>
#include <ESP8266WiFi.h>
#include <PubSubClient.h>
#include <SoftwareSerial.h>
#include <Wire.h>
#include <bsec.h>

#include <hakit/config_check.h>
#include <hakit/esp/platform.h>
#include <hakit/pubsubclient_port.h>
#include <hakit/wifi_selector.h>

#include "boot_guard.h"
#include "bsec_persist.h"
#include "def.h"
#include "ha_discovery.h"
#include "station_app.h"

// Without these the device would be unreachable or would accept updates with an empty password
HAKIT_REQUIRE_STRING(WIFI_SSID);
HAKIT_REQUIRE_STRING(WIFI_PASSWORD);
HAKIT_REQUIRE_STRING(MQTT_HOST);
HAKIT_REQUIRE_NONZERO(MQTT_PORT);
HAKIT_REQUIRE_STRING(MQTT_PASSWORD);
HAKIT_REQUIRE_STRING(OTA_PASSWORD);
static_assert((sizeof(WIFI_SSID_2) > 1) == (sizeof(WIFI_PASSWORD_2) > 1),
              "WIFI_SSID_2 and WIFI_PASSWORD_2 must be set together");

// BSEC configuration: 3.3 V, one sample every 3 s, 4 days of calibration history
static const uint8_t kBsecConfig[] = {
#include "config/generic_33v_3s_4d/bsec_iaq.txt"
};

typedef hakit::PubSubClientPort<PubSubClient, WiFiClient> Port;
typedef hakit::MqttLink<Port> Link;
typedef StationApp<Link> App;

static hakit::DiscoverySource discovery;         // filled in setup(), it needs the MAC address

static hakit::LinkConfig makeLinkConfig() {
    hakit::LinkConfig config;                     // no subscriptions: the station takes no commands
    config.connect.clientId = HAKIT_SLUG;
    config.connect.user = HAKIT_SLUG;             // rule 10.8: the login is the slug
    config.connect.password = MQTT_PASSWORD;
    config.connect.willTopic = HA_TOPIC_AVAILABILITY;
    config.connect.willPayload = HA_PAYLOAD_OFFLINE;
    config.discovery = &discovery;
    config.random = [](uint32_t limit) { return static_cast<uint32_t>(random(static_cast<long>(limit))); };
    return config;
}

static WiFiClient sock;
static PubSubClient mqtt(sock);
static Port port(mqtt, sock);
static const hakit::LinkConfig linkConfig = makeLinkConfig();
static Link mqttLink(port, linkConfig);
static App* app = nullptr;                       // created in setup(), not in the safe mode

static const hakit::WifiNetwork kNetworks[] = {{WIFI_SSID, WIFI_PASSWORD}, {WIFI_SSID_2, WIFI_PASSWORD_2}};
static hakit::WifiSelector wifi(kNetworks, 2);

static hakit::esp::RtcStorage safeModeRtc(boot_guard::kSafeModeBlock, boot_guard::kRtcBytes);
static hakit::esp::RtcStorage restartMarkRtc(boot_guard::kRestartMarkBlock, boot_guard::kRtcBytes);
static hakit::SafeModeCounter safeMode(safeModeRtc, boot_guard::kCrashLimit, boot_guard::kHealthyAfterMs);
static SensorRestartMark restartMark(restartMarkRtc);

// Below the EEPROM sector, which keeps the 1.x calibration untouched for a rollback
static hakit::esp::FlashStorage flash(hakit::esp::belowEepromFlashRegion());
static BsecStore bsecStore(flash);

static Bsec iaqSensor;
static bool sensorReady = false;
static SoftwareSerial pmSerial(IKEA_VKG_RX_PIN, IKEA_VKG_TX_PIN);
static bool restartPending = false;
static uint32_t restartRequestedMs = 0;

// A panic, abort or failed assert restarts as "software", which would clear the crash count. This
// leaves a mark for restartReason(). Only in this file: from lib/ it would silently not be linked
HAKIT_CRASH_MARK_CALLBACK();

// One restart may cure the sensor; loop() blinks first, with WiFi and OTA still running
static void handleSensorError(SensorErrorSource source, int code) {
    Serial.printf("%s error code : %d\n", source == SensorErrorSource::Sensor ? "BME680" : "BSEC", code);
    if (!app->onSensorError(source)) {
        Serial.println("Working without the BME680");
        return;
    }
    restartMark.set(true);                       // survives the restart, not a power cut
    if (iaqSensor.bsecStatus >= BSEC_OK && iaqSensor.iaqAccuracy >= 3) saveBsecState(iaqSensor, bsecStore);
    app->shutdown();
    restartPending = true;
    restartRequestedMs = millis();
}

// BSEC keeps its statuses between run() calls, so only changes are reported
static bool checkSensorStatus() {
    static decltype(iaqSensor.bsecStatus) lastBsec = BSEC_OK;
    static decltype(iaqSensor.bme68xStatus) lastBme = BME68X_OK;

    if (iaqSensor.bsecStatus != lastBsec) {
        lastBsec = iaqSensor.bsecStatus;
        if (lastBsec < BSEC_OK) handleSensorError(SensorErrorSource::Algorithm, lastBsec);
        else if (lastBsec > BSEC_OK) Serial.printf("BSEC warning code : %d\n", lastBsec);
    }
    if (iaqSensor.bme68xStatus != lastBme) {
        lastBme = iaqSensor.bme68xStatus;
        if (lastBme < BME68X_OK) handleSensorError(SensorErrorSource::Sensor, lastBme);
        else if (lastBme > BME68X_OK) Serial.printf("BME680 warning code : %d\n", lastBme);
    }
    return iaqSensor.bsecStatus >= BSEC_OK && iaqSensor.bme68xStatus >= BME68X_OK;
}

static bool initSensor() {
    iaqSensor.begin(BME68X_I2C_ADDR_HIGH, Wire);
    Serial.printf("BSEC library %d.%d.%d.%d\n", iaqSensor.version.major, iaqSensor.version.minor,
                  iaqSensor.version.major_bugfix, iaqSensor.version.minor_bugfix);
    if (!checkSensorStatus()) return false;
    iaqSensor.setConfig(kBsecConfig);
    if (!checkSensorStatus()) return false;
    loadBsecState(iaqSensor, bsecStore);         // or the IAQ accuracy would start from 0 again

    bsec_virtual_sensor_t outputs[] = {
        BSEC_OUTPUT_RAW_TEMPERATURE,   BSEC_OUTPUT_RAW_PRESSURE,
        BSEC_OUTPUT_RAW_HUMIDITY,      BSEC_OUTPUT_RAW_GAS,
        BSEC_OUTPUT_IAQ,               BSEC_OUTPUT_STATIC_IAQ,
        BSEC_OUTPUT_CO2_EQUIVALENT,    BSEC_OUTPUT_BREATH_VOC_EQUIVALENT,
        BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_TEMPERATURE,
        BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_HUMIDITY,
    };
    iaqSensor.updateSubscription(outputs, sizeof outputs / sizeof outputs[0], BSEC_SAMPLE_RATE_LP);
    return checkSensorStatus();
}

static void readSensor() {
    if (!iaqSensor.run()) {
        checkSensorStatus();
        return;
    }
    Serial.printf("%lu ms: %.2f C %.2f %% %.0f Pa %.0f Ohm, IAQ %.1f/%.1f (%u/%u), CO2 %.0f, VOC %.3f\n",
                  millis(), iaqSensor.temperature, iaqSensor.humidity, iaqSensor.pressure,
                  iaqSensor.gasResistance, iaqSensor.iaq, iaqSensor.staticIaq, iaqSensor.iaqAccuracy,
                  iaqSensor.staticIaqAccuracy, iaqSensor.co2Equivalent, iaqSensor.breathVocEquivalent);

    const BsecReadings readings = {iaqSensor.temperature,   iaqSensor.humidity,
                                   iaqSensor.pressure,      iaqSensor.staticIaq,
                                   iaqSensor.co2Equivalent, iaqSensor.breathVocEquivalent,
                                   iaqSensor.staticIaqAccuracy};
    if (app->onBsecSample(readings, millis())) restartMark.set(false);
    if (bsecStore.due(iaqSensor.iaqAccuracy, millis())) saveBsecState(iaqSensor, bsecStore);
}

static void setupOta() {
    ArduinoOTA.setHostname(HAKIT_SLUG);          // mDNS stays on (rule 10.7)
    ArduinoOTA.setPassword(OTA_PASSWORD);
    ArduinoOTA.onStart([]() {
        if (sensorReady && iaqSensor.iaqAccuracy >= 3) saveBsecState(iaqSensor, bsecStore);
        if (app != nullptr) app->shutdown();     // "offline" before the update
    });
    ArduinoOTA.onProgress([](unsigned int, unsigned int) { digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN)); });
    ArduinoOTA.onEnd([]() { digitalWrite(LED_BUILTIN, HIGH); });
    ArduinoOTA.onError([](ota_error_t) {
        if (app != nullptr && !restartPending) app->resume();
    });
    ArduinoOTA.begin();
}

void setup() {
    Serial.begin(115200);
    const char* reason = hakit::esp::restartReason();   // on every boot, safe mode too: uses up the crash mark
    Serial.printf("\n%s %s, restart reason %s\n", HAKIT_SLUG, HAKIT_FW_VERSION, reason);
    const bool safe = boot_guard::begin(safeMode, safeModeRtc, reason, millis());

    pinMode(LED_BUILTIN, OUTPUT);
    digitalWrite(LED_BUILTIN, HIGH);

    // Network and OTA first, before anything that can fail. loop() joins the network
    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    WiFi.hostname(HAKIT_SLUG);                   // before WiFi.begin(), or it is not applied
    WiFi.setAutoReconnect(true);
    setupOta();
    if (safe) {
        Serial.println("SAFE MODE: repeated crashes, only WiFi and OTA run");
        return;
    }

    pmSerial.begin(9600);
    Wire.begin(SDA_PIN, SCL_PIN);
    StationConfig config = {DIGITAL_INPUTS_ENABLED != 0, reason, restartMark.used(), true, true};
#if DIGITAL_INPUTS_ENABLED
    pinMode(DIG_INPUT_1_PIN, INPUT_PULLUP);
    pinMode(DIG_INPUT_2_PIN, INPUT_PULLUP);
    config.input1Level = digitalRead(DIG_INPUT_1_PIN);
    config.input2Level = digitalRead(DIG_INPUT_2_PIN);
#endif

    static char serial[13];
    hakit::esp::serialNumber(serial);
    discovery = hakit::makeDiscoverySource(HA_TOPIC_DISCOVERY, kDiscoveryPayload, sizeof kDiscoveryPayload - 1, serial);
    if (!mqtt.setBufferSize(MQTT_BUFFER_SIZE)) Serial.println("No memory for the MQTT buffer");
    port.begin(MQTT_HOST, MQTT_PORT);
    hakit::esp::setTcpTimeout(sock, TCP_TIMEOUT_MS);
    mqtt.setCallback([](char* topic, uint8_t* payload, size_t length) { mqttLink.onMessage(topic, payload, length); });
    app = new App(mqttLink, config);             // once, lives as long as the device runs

    if (!flash.begin()) Serial.println("BSEC state cannot be stored on this flash layout");
    sensorReady = initSensor();
    app->setSensorUsable(sensorReady);
}

void loop() {
    ArduinoOTA.handle();
    const uint32_t now = millis();
    const bool networkUp = WiFi.status() == WL_CONNECTED;
    if (wifi.poll(now, networkUp)) WiFi.begin(wifi.current().ssid, wifi.current().password);

    if (safeMode.safeMode()) {
        if (safeMode.safeModeExpired(now, boot_guard::kSafeModeMs)) {
            safeMode.clear();
            ESP.restart();
        }
        return;
    }
    safeMode.poll(now);

    if (restartPending) {
        digitalWrite(LED_BUILTIN, (now / 100) % 2);
        if (now - restartRequestedMs >= ERROR_RESTART_DELAY_MS) ESP.restart();
        return;
    }
    // On the second network for hours: nothing is moving, a reconnect costs nothing
    if (wifi.shouldRetryPreferred(now)) {
        wifi.retryPreferred(now);
        WiFi.begin(wifi.current().ssid, wifi.current().password);
    }

    while (pmSerial.available()) app->onPm25Byte(static_cast<uint8_t>(pmSerial.read()), millis());
    if (sensorReady) readSensor();
#if DIGITAL_INPUTS_ENABLED
    app->onInputs(digitalRead(DIG_INPUT_1_PIN), digitalRead(DIG_INPUT_2_PIN), millis());
#endif
    app->loop(millis(), networkUp, WiFi.RSSI(), hakit::esp::uptimeSeconds());

#ifdef TEST_CRASH_AFTER_S                        // hardware check of the safe mode only
    if (millis() > TEST_CRASH_AFTER_S * 1000UL) {
        volatile int* volatile nowhere = nullptr;
        *nowhere = 0;
    }
#endif
}
