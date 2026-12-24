#include <Arduino.h>
#include <ArduinoOTA.h>
#include <EEPROM.h>
#include <PubSubClient.h>
#include "bsec.h"
#include "def.h"
#include "ha_discovery.h"
#include "ikea_vkg.h"
#include "publish_filter.h"
#include "sensor_guard.h"

/* Configure the BSEC library with information about the sensor
    18v/33v = Voltage at Vdd. 1.8V or 3.3V
    3s/300s = BSEC operating mode, BSEC_SAMPLE_RATE_LP or BSEC_SAMPLE_RATE_ULP
    4d/28d = Operating age of the sensor in days
    generic_18v_3s_4d
    generic_18v_3s_28d
    generic_18v_300s_4d
    generic_18v_300s_28d
    generic_33v_3s_4d
    generic_33v_3s_28d
    generic_33v_300s_4d
    generic_33v_300s_28d

    https://community.bosch-sensortec.com/t5/MEMS-sensors-forum/Units-and-Ranges-for-IAQ-IAQ-accuracy-Static-IAQ-CO2-equivalent/td-p/11582

    Can I use the IAQ output, or base my algorithm on it to fulfill my use-case ?
        Use IAQ output. (For most mobile applications such as
        a PERSONAL air quality monitor, this is the best option)
    Can I use the static IAQ (sIAQ) output, or base my algorithm on it to fulfill
        my use-case ? Use sIAQ output, or its derivatives, such as CO2 or bVOC estimation.
        (For most static applications, such as smart home or HVAC, this is the best option)
    Can I develop an algorithm based on the compensated gas resistance value ?
        Use compensated raw resistance. Some knowledge of MOX sensing technology is required,
        especially for baseline tracking, but you can leverage the humidity and
        temperature compensation from BSEC. This output is a gas resistance value
        in ohms after removing the effect of humidity and temperature.
*/
const uint8_t bsec_config_iaq[] = {
#include "config/generic_33v_3s_4d/bsec_iaq.txt"
};

// Mandatory settings: without them the device would be unreachable
// or would accept OTA updates with an empty password
#define SETUP_HINT " is empty, set it in platformio_override.ini (see platformio_override.ini.example)"
static_assert(sizeof(WIFI_SSID) > 1, "WIFI_SSID" SETUP_HINT);
static_assert(sizeof(MQTT_SERVER) > 1, "MQTT_SERVER" SETUP_HINT);
static_assert(MQTT_SERVER_PORT > 0, "MQTT_SERVER_PORT" SETUP_HINT);
static_assert(sizeof(HOSTNAME) > 1, "HOSTNAME" SETUP_HINT);
static_assert(sizeof(OTA_HOSTNAME) > 1, "OTA_HOSTNAME" SETUP_HINT);
static_assert(sizeof(OTA_PASSWORD) > 1, "OTA_PASSWORD" SETUP_HINT);

const char ssid[] = WIFI_SSID;
const char pass[] = WIFI_PASSWD;

particleSensorState_t state;

WiFiClient espClient;
PubSubClient mqttClient(espClient);

// Create an object of the class Bsec
Bsec iaqSensor;
uint8_t bsecState[BSEC_MAX_STATE_BLOB_SIZE] = {0};
static_assert(BSEC_MAX_STATE_BLOB_SIZE < 0xFF, "State size must fit the EEPROM marker byte");

String output;

#if DIGITAL_INPUTS_ENABLED
// Debounced states of the digital inputs (pulled up, so idle state is HIGH)
uint8_t dig_input_1_state = HIGH, dig_input_2_state = HIGH;
#endif

// Set when Home Assistant comes online, discovery is (re)published from loop()
// because publishing inside the MQTT callback would overwrite its buffer
bool discoveryPending = false;
uint32_t discoveryRequestMs = 0, discoveryDelay = 0;
// Publish all states once after discovery, even if they have not changed,
// so freshly discovered entities get values
bool forceDataPublish = false;
uint32_t lastDiscoveryMs = 0;

// Marks in RTC memory that the restart on a sensor error was already used.
// The offset is in 4-byte blocks, the first 32 blocks are used by OTA
#define RTC_RESTART_MARK        0x42534543UL
#define RTC_RESTART_MARK_OFFSET 64

SensorGuard sensorGuard(SENSOR_STABLE_TIME);
// False if the BME680 initialization failed, the sensor is not used then
bool sensorReady = false;

// millis() of the last BSEC sample, to detect a stalled sensor
bool bsecDataValid = false;
uint32_t lastBsecDataMs = 0;

// Set once a calibration state exists in EEPROM (restored or saved)
bool bsecStateStored = false;
uint32_t lastBsecSaveMs = 0;

// Helper functions declarations
bool initSensor(void);
bool checkIaqSensorStatus(void);
void handleSensorError(const char *source, int code);
void errLeds(void);
void loadBsecState(void);
void updateBsecState(void);
void saveBsecState(void);
#if DIGITAL_INPUTS_ENABLED
void read_publish_inputs(void);
static void publish_inputs(bool force);
#endif
uint8_t reconnect(void);
void publish_data(void);
bool publish_discovery(void);
void mqtt_callback(char *topic, uint8_t *payload, unsigned int length);

void setup(void)
{
    Serial.begin(115200);
    SerialCom::setup();

    Wire.begin(SDA_PIN, SCL_PIN);

    pinMode(LED_BUILTIN, OUTPUT);
#if DIGITAL_INPUTS_ENABLED
    pinMode(DIG_INPUT_1_PIN, INPUT_PULLUP);
    pinMode(DIG_INPUT_2_PIN, INPUT_PULLUP);
#endif

    // Network and OTA go before the sensor, so they work even if the sensor fails
    WiFi.mode(WIFI_STA);
    // Hostname must be set before WiFi.begin(), otherwise it is not applied
    WiFi.hostname(HOSTNAME);
    WiFi.begin(ssid, pass);

    // Arduino OTA initializing
    ArduinoOTA.setHostname(OTA_HOSTNAME);
    ArduinoOTA.setPassword(OTA_PASSWORD);
    ArduinoOTA.begin();
    // Keep the calibration learned since the last periodic save
    ArduinoOTA.onStart([]()
                       { if (iaqSensor.iaqAccuracy >= 3) saveBsecState(); });
    ArduinoOTA.onProgress([](uint16_t progress, uint16_t total)
                          { digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN)); });
    ArduinoOTA.onEnd([]()
                     { digitalWrite(LED_BUILTIN, 1); });

    uint32_t restartMark = 0;
    ESP.rtcUserMemoryRead(RTC_RESTART_MARK_OFFSET, &restartMark, sizeof(restartMark));
    sensorGuard.begin(restartMark == RTC_RESTART_MARK);

    EEPROM.begin(BSEC_MAX_STATE_BLOB_SIZE + 1);
    sensorReady = initSensor();

    // Make sure that status led is off
    digitalWrite(LED_BUILTIN, HIGH);

    // MQTT initializing
    // Connection itself is established in loop() once WiFi is up
    mqttClient.setServer(MQTT_SERVER, MQTT_SERVER_PORT);
    mqttClient.setCallback(mqtt_callback);
    // connect() blocks, the default timeouts (5 s TCP + 15 s MQTT) would
    // break the BSEC sampling timing while the broker is down
    espClient.setTimeout(MQTT_TCP_TIMEOUT);
    mqttClient.setSocketTimeout(MQTT_RESPONSE_TIMEOUT);

    // Print the header
    output = "Timestamp [ms], raw temperature [°C], pressure [hPa], raw relative humidity [%], gas [Ohm], IAQ, IAQ accuracy, temperature [°C], relative humidity [%], Static IAQ, CO2 equivalent, breath VOC equivalent";
    Serial.println(output);
}

// Function that is looped forever
void loop(void)
{
    ArduinoOTA.handle();
    SerialCom::handleUart(state);

    uint8_t connectedToServer = mqttClient.loop();

    // Home Assistant restarted: announce the device again
    if (connectedToServer && discoveryPending && millis() - discoveryRequestMs >= discoveryDelay)
    {
        discoveryPending = false;
        publish_discovery();
        connectedToServer = mqttClient.connected();
    }

    if (sensorReady && iaqSensor.run())
    { // If new data is available
        output = String(millis());
        output += ", " + String(iaqSensor.rawTemperature);
        output += ", " + String(iaqSensor.pressure);
        output += ", " + String(iaqSensor.rawHumidity);
        output += ", " + String(iaqSensor.gasResistance);
        output += ", " + String(iaqSensor.iaq);
        output += ", " + String(iaqSensor.iaqAccuracy);
        output += ", " + String(iaqSensor.temperature);
        output += ", " + String(iaqSensor.humidity);
        output += ", " + String(iaqSensor.staticIaq);
        output += ", " + String(iaqSensor.co2Equivalent);
        output += ", " + String(iaqSensor.breathVocEquivalent);
        Serial.println(output);
        bsecDataValid = true;
        lastBsecDataMs = millis();
        if (sensorGuard.onSample(lastBsecDataMs))
        {
            uint32_t restartMark = 0;
            ESP.rtcUserMemoryWrite(RTC_RESTART_MARK_OFFSET, &restartMark, sizeof(restartMark));
        }
        updateBsecState();
    }
    else if (sensorReady)
    {
        checkIaqSensorStatus();
    }

    // Not tied to new BSEC data: PM2.5, inputs and diagnostics
    // must be published even if the BME680 is stalled
    if (connectedToServer)
        publish_data();

    // Reconnect is throttled: connect() blocks, and long blocking
    // breaks the BSEC sampling timing
    static uint32_t lastReconnectAttempt = 0;
    if (!connectedToServer && WiFi.status() == WL_CONNECTED &&
        (lastReconnectAttempt == 0 || millis() - lastReconnectAttempt >= RECONNECT_DELAY))
    {
        reconnect();
        // Count the delay from the end of the blocking attempt
        lastReconnectAttempt = millis();
    }

#if DIGITAL_INPUTS_ENABLED
    read_publish_inputs();
#endif

    yield();
}

// Helper function definitions
/**
 * @brief Initialize the BME680 and BSEC.
 * @return false if the sensor can't be used
 */
bool initSensor(void)
{
    iaqSensor.begin(BME68X_I2C_ADDR_HIGH, Wire);
    output = "\nBSEC library version " + String(iaqSensor.version.major) + "." +
             String(iaqSensor.version.minor) + "." + String(iaqSensor.version.major_bugfix) +
             "." + String(iaqSensor.version.minor_bugfix);
    Serial.println(output);
    if (!checkIaqSensorStatus())
        return false;

    iaqSensor.setConfig(bsec_config_iaq);
    if (!checkIaqSensorStatus())
        return false;

    // Restore the calibration so IAQ accuracy does not restart from 0 after reboot
    loadBsecState();

    bsec_virtual_sensor_t sensorList[10] = {
        BSEC_OUTPUT_RAW_TEMPERATURE,
        BSEC_OUTPUT_RAW_PRESSURE,
        BSEC_OUTPUT_RAW_HUMIDITY,
        BSEC_OUTPUT_RAW_GAS,
        BSEC_OUTPUT_IAQ,
        BSEC_OUTPUT_STATIC_IAQ,
        BSEC_OUTPUT_CO2_EQUIVALENT,
        BSEC_OUTPUT_BREATH_VOC_EQUIVALENT,
        BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_TEMPERATURE,
        BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_HUMIDITY,
    };

    iaqSensor.updateSubscription(sensorList, 10, BSEC_SAMPLE_RATE_LP);
    return checkIaqSensorStatus();
}

/**
 * @brief Report changes of the sensor statuses and handle errors.
 * @return false if there is an error
 */
bool checkIaqSensorStatus(void)
{
    // Statuses persist between run() calls, so report only changes
    // to avoid flooding the serial port on every loop iteration
    static decltype(iaqSensor.bsecStatus) lastBsecStatus = BSEC_OK;
    static decltype(iaqSensor.bme68xStatus) lastBme68xStatus = BME68X_OK;

    if (iaqSensor.bsecStatus != lastBsecStatus)
    {
        lastBsecStatus = iaqSensor.bsecStatus;
        if (iaqSensor.bsecStatus < BSEC_OK)
            handleSensorError("BSEC", iaqSensor.bsecStatus);
        else if (iaqSensor.bsecStatus > BSEC_OK)
            Serial.println("BSEC warning code : " + String(iaqSensor.bsecStatus));
    }

    if (iaqSensor.bme68xStatus != lastBme68xStatus)
    {
        lastBme68xStatus = iaqSensor.bme68xStatus;
        if (iaqSensor.bme68xStatus < BME68X_OK)
            handleSensorError("BME680", iaqSensor.bme68xStatus);
        else if (iaqSensor.bme68xStatus > BME68X_OK)
            Serial.println("BME680 warning code : " + String(iaqSensor.bme68xStatus));
    }

    return iaqSensor.bsecStatus >= BSEC_OK && iaqSensor.bme68xStatus >= BME68X_OK;
}

/**
 * @brief Restart once, if it did not help keep working without the sensor.
 */
void handleSensorError(const char *source, int code)
{
    Serial.printf("%s error code : %d\n", source, code);
    const bool restart = sensorGuard.onError(source, code);
    if (!restart)
    {
        Serial.println("Restart did not help, working without BME680");
        return;
    }

    // RTC memory survives the restart, but not a power loss
    uint32_t restartMark = RTC_RESTART_MARK;
    ESP.rtcUserMemoryWrite(RTC_RESTART_MARK_OFFSET, &restartMark, sizeof(restartMark));
    // Keep the calibration, unless BSEC itself has failed
    if (iaqSensor.bsecStatus >= BSEC_OK && iaqSensor.iaqAccuracy >= 3)
        saveBsecState();
    errLeds();
}

/**
 * @brief Restore BSEC calibration state from EEPROM.
 * Byte 0 holds the blob size as a "valid" marker, the blob follows.
 * An incompatible blob (e.g. after a BSEC update) is discarded instead of
 * being treated as a fatal error, to avoid a reboot loop.
 */
void loadBsecState(void)
{
    if (EEPROM.read(0) != BSEC_MAX_STATE_BLOB_SIZE)
    {
        Serial.println("No saved BSEC state, starting calibration from scratch");
        return;
    }

    for (uint16_t i = 0; i < BSEC_MAX_STATE_BLOB_SIZE; i++)
        bsecState[i] = EEPROM.read(i + 1);

    iaqSensor.setState(bsecState);
    if (iaqSensor.bsecStatus != BSEC_OK)
    {
        Serial.println("Saved BSEC state is invalid (code " + String(iaqSensor.bsecStatus) + "), erasing it");
        EEPROM.write(0, 0);
        EEPROM.commit();
        iaqSensor.bsecStatus = BSEC_OK;
        return;
    }
    // The stored state is good, so the next save is due in BSEC_STATE_SAVE_PERIOD:
    // saving right after every boot would wear the flash in a reboot loop
    bsecStateStored = true;
    lastBsecSaveMs = millis();
    Serial.println("BSEC state restored from EEPROM");
}

/**
 * @brief Save BSEC calibration state to EEPROM when it is due.
 * Only a complete calibration (accuracy 3) is saved, so a good stored state is
 * never replaced by a worse one. If nothing is stored yet it is saved at once,
 * then every BSEC_STATE_SAVE_PERIOD to limit flash wear.
 */
void updateBsecState(void)
{
    if (iaqSensor.iaqAccuracy < 3)
        return;
    if (bsecStateStored && millis() - lastBsecSaveMs < BSEC_STATE_SAVE_PERIOD)
        return;

    saveBsecState();
}

/**
 * @brief Write the current BSEC calibration state to EEPROM.
 */
void saveBsecState(void)
{
    iaqSensor.getState(bsecState);
    if (iaqSensor.bsecStatus != BSEC_OK)
    {
        // Not fatal: just skip saving and retry on the next sample
        Serial.println("Failed to get BSEC state (code " + String(iaqSensor.bsecStatus) + ")");
        iaqSensor.bsecStatus = BSEC_OK;
        return;
    }

    for (uint16_t i = 0; i < BSEC_MAX_STATE_BLOB_SIZE; i++)
        EEPROM.write(i + 1, bsecState[i]);
    EEPROM.write(0, BSEC_MAX_STATE_BLOB_SIZE);

    // Updated even if the commit fails, to not retry the flash write on every sample
    bsecStateStored = true;
    lastBsecSaveMs = millis();
    if (EEPROM.commit())
        Serial.println("BSEC state saved to EEPROM");
    else
        Serial.println("Failed to write BSEC state to EEPROM");
}

/**
 * @brief Blink the status LED for a while and restart the device.
 * Lets the station recover from transient sensor failures, see handleSensorError().
 */
void errLeds(void)
{
    pinMode(LED_BUILTIN, OUTPUT);
    const uint32_t start = millis();
    while (millis() - start < ERROR_RESTART_DELAY)
    {
        digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
        ArduinoOTA.handle();
        delay(100);
    }
    ESP.restart();
}

#if DIGITAL_INPUTS_ENABLED
/**
 * @brief Debounce a digital input.
 * The state is accepted only after the raw reading has stayed unchanged
 * for DIG_IN_DEBOUNCE_DELAY ms.
 *
 * @return true if the stable state has changed
 */
static bool debounceInput(uint8_t pin, uint8_t &stableState, uint8_t &lastRaw, uint32_t &lastChange)
{
    const uint8_t raw = digitalRead(pin);
    if (raw != lastRaw)
    {
        lastRaw = raw;
        lastChange = millis();
        return false;
    }
    if (raw != stableState && millis() - lastChange >= DIG_IN_DEBOUNCE_DELAY)
    {
        stableState = raw;
        return true;
    }
    return false;
}

void read_publish_inputs()
{
    static uint8_t last_raw_1 = HIGH, last_raw_2 = HIGH;
    static uint32_t last_change_1 = 0, last_change_2 = 0;

    if (debounceInput(DIG_INPUT_1_PIN, dig_input_1_state, last_raw_1, last_change_1))
    {
        publish_inputs(false);
        Serial.println("dig_input_1_state changed: " + String(dig_input_1_state));
    }

    if (debounceInput(DIG_INPUT_2_PIN, dig_input_2_state, last_raw_2, last_change_2))
    {
        publish_inputs(false);
        Serial.println("dig_input_2_state changed: " + String(dig_input_2_state));
    }
}

#endif // DIGITAL_INPUTS_ENABLED

/**
 * @brief Connecting to MQTT server
 *
 * @return true if successfully reconnected to MQTT server, otherwise false
 */
uint8_t reconnect(void)
{
    if (mqttClient.connect(HOSTNAME, MQTT_LOGIN, MQTT_PASSWORD,
                           MQTT_WILL_TOPIC, MQTT_QOS, MQTT_RETAIN, MQTT_WILL_MESSAGE))
    {
        Serial.println("Successfully connected to " MQTT_SERVER);
        // Retained, so it overrides the retained "offline" last will message
        mqttClient.publish(MQTT_AVAILABILITY_TOPIC, MQTT_AVAILABILITY_MESSAGE, true);
        // Republish discovery when Home Assistant sends its "online" birth message
        if (!mqttClient.subscribe(HA_STATUS_TOPIC))
            Serial.println("Failed to subscribe to " HA_STATUS_TOPIC);
        if (!publish_discovery())
            return 0;
        return 1;
    }
    Serial.println("Can't connect to MQTT server...");
    return 0;
}

/**
 * @brief Handle incoming MQTT messages (only Home Assistant status for now)
 */
void mqtt_callback(char *topic, uint8_t *payload, unsigned int length)
{
    static const char online[] = "online";
    if (strcmp(topic, HA_STATUS_TOPIC) == 0 &&
        length == sizeof(online) - 1 && memcmp(payload, online, length) == 0)
    {
        Serial.println("Home Assistant is online, discovery will be republished");
        discoveryPending = true;
        // Recommended by Home Assistant, to not load the broker with all devices at once
        discoveryRequestMs = millis();
        discoveryDelay = random(DISCOVERY_MAX_DELAY);
    }
}

/**
 * @brief Publish the retained Home Assistant discovery config.
 * The payload lives in flash and is streamed in small chunks, so no large
 * MQTT buffer is needed. If streaming fails midway the TCP connection is
 * closed: the broker drops the incomplete packet instead of storing a
 * partial (or empty) retained config, and discovery is retried on reconnect.
 *
 * @return true if the whole payload was sent
 */
bool publish_discovery(void)
{
    const size_t length = sizeof(HA_DISCOVERY_PAYLOAD) - 1; // without the trailing '\0'
    size_t sent = 0;

    if (mqttClient.beginPublish(HA_DISCOVERY_TOPIC, length, true))
    {
        uint8_t chunk[256];
        while (sent < length)
        {
            const size_t n = std::min(sizeof(chunk), length - sent);
            memcpy_P(chunk, HA_DISCOVERY_PAYLOAD + sent, n);
            const size_t written = mqttClient.write(chunk, n);
            sent += written;
            if (written != n)
                break;
        }
    }

    if (sent != length || !mqttClient.endPublish())
    {
        Serial.printf("Failed to publish discovery: %u of %u bytes sent\n", sent, length);
        espClient.stop();
        return false;
    }

    Serial.printf("Discovery published (%u bytes)\n", length);
    forceDataPublish = true;
    lastDiscoveryMs = millis();
    return true;
}

/**
 * @brief Publish a value if it has changed enough or its heartbeat is due.
 * NaN/Inf (failed or not ready readings) are skipped.
 */
static void publish_value(PublishFilter &filter, const char *topic, float value, bool force,
                          const char *format = "%0.2f")
{
    if (isnan(value) || isinf(value))
        return;
    const uint32_t now = millis();
    if (!force && !filter.isDue(value, now))
        return;
    char buff[20];
    snprintf(buff, sizeof(buff), format, value);
    if (mqttClient.publish(topic, buff))
        filter.markPublished(value, now);
}

#if DIGITAL_INPUTS_ENABLED
static void publish_inputs(bool force)
{
    static PublishFilter input1(1, MQTT_HEARTBEAT_INTERVAL), input2(1, MQTT_HEARTBEAT_INTERVAL);
    publish_value(input1, DEFAULT_TOPIC "dig_input_1", dig_input_1_state, force, "%.0f");
    publish_value(input2, DEFAULT_TOPIC "dig_input_2", dig_input_2_state, force, "%.0f");
}
#endif

/**
 * @brief Publish the values that have changed, and every value at least
 * once per MQTT_HEARTBEAT_INTERVAL
 */
void publish_data(void)
{
    static uint32_t lastCheckMs = 0;
    static PublishFilter temperature(MIN_CHANGE_TEMPERATURE, MQTT_HEARTBEAT_INTERVAL);
    static PublishFilter humidity(MIN_CHANGE_HUMIDITY, MQTT_HEARTBEAT_INTERVAL);
    static PublishFilter pressure(MIN_CHANGE_PRESSURE, MQTT_HEARTBEAT_INTERVAL);
    static PublishFilter iaqAccuracy(1, MQTT_HEARTBEAT_INTERVAL);
    static PublishFilter iaq(MIN_CHANGE_IAQ, MQTT_HEARTBEAT_INTERVAL);
    static PublishFilter co2(MIN_CHANGE_CO2, MQTT_HEARTBEAT_INTERVAL);
    static PublishFilter voc(MIN_CHANGE_VOC, MQTT_HEARTBEAT_INTERVAL);
    static PublishFilter pm25(MIN_CHANGE_PM25, MQTT_HEARTBEAT_INTERVAL);
    static PublishFilter rssi(MIN_CHANGE_RSSI, MQTT_HEARTBEAT_INTERVAL);
    // Not compared by value, only the heartbeat is used
    static PublishFilter heartbeat(1, MQTT_HEARTBEAT_INTERVAL);
    static PublishFilter statusHeartbeat(1, MQTT_HEARTBEAT_INTERVAL);
    static char lastStatus[32] = "";

    const uint32_t now = millis();
    // Home Assistant needs some time to subscribe to the state topics after discovery
    const bool force = forceDataPublish && now - lastDiscoveryMs >= STATES_AFTER_DISCOVERY_DELAY;
    if (!force && now - lastCheckMs < MQTT_CHECK_INTERVAL)
        return;
    lastCheckMs = now;
    if (force)
        forceDataPublish = false;

    if (force || heartbeat.isDue(0, now))
    {
        // Plain integer seconds, HA "duration" sensor.
        // 64-bit clock, because millis() wraps after 49.7 days
        char buff[20];
        snprintf(buff, sizeof(buff), "%lu", (unsigned long)(micros64() / 1000000ULL));
        if (mqttClient.publish(MQTT_AVAILABILITY_TOPIC, MQTT_AVAILABILITY_MESSAGE, true) &&
            mqttClient.publish(MQTT_UPTIME_TOPIC, buff))
            heartbeat.markPublished(0, now);
    }
    publish_value(rssi, MQTT_RSSI_TOPIC, WiFi.RSSI(), force, "%.0f");

    const bool bsecDataFresh = bsecDataValid && now - lastBsecDataMs < BSEC_STALE_TIMEOUT;
    const char *status = sensorGuard.status(bsecDataFresh);
    if ((force || strcmp(status, lastStatus) != 0 || statusHeartbeat.isDue(0, now)) &&
        mqttClient.publish(MQTT_BME680_STATUS_TOPIC, status))
    {
        strlcpy(lastStatus, status, sizeof(lastStatus));
        statusHeartbeat.markPublished(0, now);
    }

    // Skip BME680 values before the first sample and if the sensor stalled
    if (bsecDataFresh)
    {
        publish_value(temperature, DEFAULT_TOPIC "temperature", iaqSensor.temperature, force);
        publish_value(humidity, DEFAULT_TOPIC "humidity", iaqSensor.humidity, force);
        if (iaqSensor.pressure > 0)
            publish_value(pressure, DEFAULT_TOPIC "pressure", iaqSensor.pressure / 100.0F, force);

        publish_value(iaqAccuracy, DEFAULT_TOPIC "iaqAccuracy", iaqSensor.staticIaqAccuracy, force, "%.0f");
        // With accuracy 0 BSEC is still stabilizing (or had a timing violation) and
        // reports default values (IAQ 25/50, CO2 500 ppm...), which are not real readings
        if (iaqSensor.staticIaqAccuracy > 0)
        {
            publish_value(iaq, DEFAULT_TOPIC "iaq", iaqSensor.staticIaq, force);
            publish_value(co2, DEFAULT_TOPIC "co2Equivalent", iaqSensor.co2Equivalent, force);
            publish_value(voc, DEFAULT_TOPIC "breathVocEquivalent", iaqSensor.breathVocEquivalent, force);
        }
    }

    // Skip PM2.5 before the first full averaging window and if the sensor went silent
    if (state.valid && now - state.lastFrameMs < PM25_STALE_TIMEOUT)
        publish_value(pm25, DEFAULT_TOPIC "pm25", state.avgPM25, force, "%.0f");

#if DIGITAL_INPUTS_ENABLED
    publish_inputs(force);
#endif
}
