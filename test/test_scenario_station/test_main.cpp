// Layer 2: the whole station logic on the kit fakes (clock, broker, MQTT client).

#include <string.h>
#include <string>
#include <unity.h>

#include <hakit/discovery.h>
#include <hakit/mqtt_link.h>
#include <hakit/pubsubclient_port.h>
#include <hakit/testing/fake_broker.h>
#include <hakit/testing/fake_clock.h>
#include <hakit/testing/fake_pubsubclient.h>

#include "ha_discovery.h"
#include "station_app.h"

using hakit::testing::FakeBroker;
using hakit::testing::FakeClock;
using hakit::testing::FakePubSubClient;
using hakit::testing::FakeSocket;
using hakit::testing::Message;

typedef hakit::PubSubClientPort<FakePubSubClient, FakeSocket> Port;
typedef hakit::MqttLink<Port> Link;
typedef StationApp<Link> App;

static const char* const kDiscovery = "homeassistant/device/air_quality_station/config";
static const char* const kState = "air-quality-station/state";
static const char* const kAvailability = "air-quality-station/availability";

static const char* const kInventedLogin = "invented";
static uint32_t fixedRandom(uint32_t) { return 3200; }

struct Rig {
    FakeClock clock;
    FakeBroker broker;
    FakeSocket socket;
    FakePubSubClient mqtt{broker, clock, socket};
    Port port{mqtt, socket};
    hakit::DiscoverySource discovery;
    hakit::LinkConfig config;
    Link mqttLink{port, config};
    App app;
    bool raw1 = true, raw2 = true;
    int sampleAccuracy = -1;                 // -1: the BME680 delivers nothing
    float temperature = 22.5f;
    float pressurePa = 101325.0f;
    float iaq = 52.5f, co2 = 612, voc = 0.625f;
    int rssi = -61;
    uint32_t lastSample = 0;
    bool sampled = false;
    int restartAllowedAgain = 0;

    static StationConfig stationConfig(bool inputs, bool restartUsed) {
        StationConfig c;
        c.digitalInputs = inputs;
        c.restartReason = "power_on";
        c.sensorRestartUsed = restartUsed;
        c.input1Level = true;
        c.input2Level = true;
        return c;
    }

    explicit Rig(bool inputs = true, bool restartUsed = false) : app(mqttLink, stationConfig(inputs, restartUsed)) {
        discovery = hakit::makeDiscoverySource(HA_TOPIC_DISCOVERY, kDiscoveryPayload, sizeof kDiscoveryPayload - 1,
                                                "0123456789ab");
        config.connect.clientId = "air-quality-station";
        config.connect.user = "air-quality-station";
        config.connect.password = kInventedLogin;
        config.connect.willTopic = kAvailability;
        config.connect.willPayload = "offline";
        config.discovery = &discovery;
        config.random = fixedRandom;
        mqtt.setBufferSize(512);
        port.begin("broker.invalid", 1883);
        mqtt.setCallback([this](char* t, uint8_t* p, size_t n) { mqttLink.onMessage(t, p, n); });
    }

    void sample(int accuracy) {
        BsecReadings r;
        r.temperature = temperature;
        r.humidity = 41.25f;
        r.pressurePa = pressurePa;
        r.staticIaq = iaq;
        r.co2 = co2;
        r.voc = voc;
        r.staticIaqAccuracy = static_cast<uint8_t>(accuracy);
        if (app.onBsecSample(r, clock.now())) ++restartAllowedAgain;
        lastSample = clock.now();
        sampled = true;
    }

    void step() {
        if (sampleAccuracy >= 0 && (!sampled || clock.now() - lastSample >= 3000)) sample(sampleAccuracy);
        app.onInputs(raw1, raw2, clock.now());
        app.loop(clock.now(), true, rssi, clock.now() / 1000);
    }

    void run(uint32_t ms) {
        step();
        while (ms > 0) {
            const uint32_t delta = ms < 10 ? ms : 10;
            clock.advance(delta);
            ms -= delta;
            step();
        }
    }

    void runWithSamples(uint32_t ms, int accuracy) {
        sampleAccuracy = accuracy;
        run(ms);
    }

    void pmFrames(int count, uint16_t value) {
        uint8_t f[20] = {0x16, 0x11, 0x0B};
        f[5] = static_cast<uint8_t>(value >> 8);
        f[6] = static_cast<uint8_t>(value);
        uint8_t sum = 0;
        for (int i = 0; i < 19; ++i) sum += f[i];
        f[19] = static_cast<uint8_t>(0 - sum);
        for (int n = 0; n < count; ++n) {
            for (int i = 0; i < 20; ++i) app.onPm25Byte(f[i], clock.now());
        }
    }

    size_t stateCount() const { return broker.count(kState); }
    std::string lastState() const {
        const Message* m = broker.last(kState);
        return m == nullptr ? std::string() : m->payload;
    }
    bool lastHas(const char* text) const { return lastState().find(text) != std::string::npos; }
};

static Rig* rig;

void setUp() { rig = new Rig(); }
void tearDown() {
    delete rig;
    rig = nullptr;
}

static void restartRig(bool inputs, bool restartUsed) {
    delete rig;
    rig = new Rig(inputs, restartUsed);
}

void test_boot_announces_then_reports_after_10_s() {
    rig->run(9999);
    TEST_ASSERT_EQUAL(2, rig->broker.log.size());
    TEST_ASSERT_EQUAL_STRING(kDiscovery, rig->broker.log[0].topic.c_str());
    TEST_ASSERT_TRUE(rig->broker.log[0].retained);
    TEST_ASSERT_EQUAL_STRING(kAvailability, rig->broker.log[1].topic.c_str());
    TEST_ASSERT_EQUAL_STRING("online", rig->broker.log[1].payload.c_str());
    TEST_ASSERT_TRUE(rig->broker.log[1].retained);
    rig->run(1);
    TEST_ASSERT_EQUAL(1, rig->stateCount());
    TEST_ASSERT_EQUAL_STRING(
        "{\"rssi\":-61,\"restart_reason\":\"power_on\",\"uptime\":10,\"temperature\":null,\"humidity\":null,"
        "\"pressure\":null,\"iaq\":null,\"iaq_accuracy\":null,\"co2\":null,\"voc\":null,\"pm25\":null,"
        "\"environment_sensor_status\":\"no_data\",\"digital_input_1\":\"ON\",\"digital_input_2\":\"ON\"}",
        rig->lastState().c_str());
}

void test_state_is_never_retained_and_only_two_topics_are() {
    rig->runWithSamples(600000, 3);
    for (const Message& m : rig->broker.log) {
        if (m.topic == kState) TEST_ASSERT_FALSE(m.retained);
        else TEST_ASSERT_TRUE(m.topic == kDiscovery || m.topic == kAvailability);
    }
    TEST_ASSERT_NOT_NULL(rig->broker.retained(kDiscovery));
    TEST_ASSERT_NOT_NULL(rig->broker.retained(kAvailability));
    TEST_ASSERT_NULL(rig->broker.retained(kState));
}

void test_values_appear_with_samples() {
    rig->pmFrames(5, 7);
    rig->runWithSamples(10000, 3);
    TEST_ASSERT_EQUAL_STRING(
        "{\"rssi\":-61,\"restart_reason\":\"power_on\",\"uptime\":10,\"temperature\":22.50,\"humidity\":41.25,"
        "\"pressure\":1013.25,\"iaq\":52.5,\"iaq_accuracy\":\"calibrated\",\"co2\":612,\"voc\":0.625,\"pm25\":7,"
        "\"environment_sensor_status\":\"ok\",\"digital_input_1\":\"ON\",\"digital_input_2\":\"ON\"}",
        rig->lastState().c_str());
}

void test_accuracy_zero_withholds_iaq_co2_voc() {
    rig->runWithSamples(10000, 0);
    TEST_ASSERT_TRUE(rig->lastHas("\"iaq\":null,\"iaq_accuracy\":\"stabilizing\",\"co2\":null,\"voc\":null"));
    TEST_ASSERT_TRUE(rig->lastHas("\"temperature\":22.50"));
}

void test_non_positive_pressure_is_null() {
    rig->pressurePa = 0;
    rig->runWithSamples(10000, 3);
    TEST_ASSERT_TRUE(rig->lastHas("\"pressure\":null"));
}

void test_stalled_bme_turns_null_within_75_s() {
    rig->runWithSamples(20000, 3);
    rig->sampleAccuracy = -1;
    const uint32_t stoppedAt = rig->lastSample;
    while (!(rig->lastHas("\"temperature\":null") && rig->lastHas("\"no_data\""))) {
        rig->run(10);
        TEST_ASSERT_TRUE(rig->clock.now() - stoppedAt <= 75000);
    }
    TEST_ASSERT_TRUE(rig->clock.now() - stoppedAt >= 60000);
}

void test_stalled_bme_stays_null_after_rollover() {
    rig->runWithSamples(20000, 3);
    rig->sampleAccuracy = -1;
    rig->run(61000);
    rig->broker.clearLog();
    for (uint64_t done = 0; done < 0x100000000ULL; done += 15000) {
        rig->clock.advance(15000);
        rig->step();
    }
    TEST_ASSERT_TRUE(rig->stateCount() > 1000);
    for (const Message& m : rig->broker.log) {
        if (m.topic == kState) TEST_ASSERT_TRUE(m.payload.find("\"temperature\":null") != std::string::npos);
    }
}

void test_pm25_needs_five_frames_and_expires_after_5_min() {
    rig->pmFrames(4, 7);
    rig->run(10000);
    TEST_ASSERT_TRUE(rig->lastHas("\"pm25\":null"));
    rig->pmFrames(1, 7);
    rig->run(20000);
    TEST_ASSERT_TRUE(rig->lastHas("\"pm25\":7"));
    rig->run(300000);
    TEST_ASSERT_TRUE(rig->lastHas("\"pm25\":null"));
    rig->pmFrames(5, 20);
    rig->run(15000);
    TEST_ASSERT_TRUE(rig->lastHas("\"pm25\":20"));
}

void test_pm25_partial_window_is_dropped_when_stale() {
    rig->pmFrames(3, 999);
    rig->run(301000);
    rig->pmFrames(5, 10);
    rig->run(15000);
    TEST_ASSERT_TRUE(rig->lastHas("\"pm25\":10,"));
}

void test_input_change_is_published_at_once() {
    rig->run(20000);
    const size_t before = rig->stateCount();
    rig->raw1 = false;
    const uint32_t t0 = rig->clock.now();
    while (rig->stateCount() == before) {
        rig->run(10);
        TEST_ASSERT_TRUE(rig->clock.now() - t0 <= 60);
    }
    TEST_ASSERT_TRUE(rig->clock.now() - t0 >= 50);
    TEST_ASSERT_TRUE(rig->lastHas("\"digital_input_1\":\"OFF\""));
}

void test_input_bounce_publishes_nothing() {
    rig->run(20000);
    const size_t before = rig->stateCount();
    rig->raw1 = false;
    rig->run(30);
    rig->raw1 = true;
    rig->run(14000);
    TEST_ASSERT_EQUAL(before, rig->stateCount());
}

void test_input_changed_during_outage_is_reported_after_reconnect() {
    rig->run(20000);
    rig->broker.up = false;
    rig->mqtt.linkDown = true;
    rig->run(100);
    rig->raw2 = false;
    rig->run(120000);
    rig->broker.clearLog();
    rig->broker.up = true;
    rig->mqtt.linkDown = false;
    rig->run(90000);
    bool announced = false;
    for (const Message& m : rig->broker.log) {
        if (m.topic == kDiscovery) announced = true;
        if (m.topic != kState) continue;
        TEST_ASSERT_TRUE(announced);
        TEST_ASSERT_TRUE(m.payload.find("\"digital_input_2\":\"OFF\"") != std::string::npos);
        return;
    }
    TEST_FAIL_MESSAGE("no state after the reconnect");
}

void test_no_inputs_build_has_no_input_keys() {
    restartRig(false, false);
    rig->raw1 = false;
    rig->run(20000);
    TEST_ASSERT_EQUAL(1, rig->stateCount());
    TEST_ASSERT_FALSE(rig->lastHas("digital_input"));
}

void test_small_changes_are_not_published_heartbeat_is() {
    rig->run(314999);
    TEST_ASSERT_EQUAL(1, rig->stateCount());
    rig->run(1);
    TEST_ASSERT_EQUAL(2, rig->stateCount());
}

void test_change_above_threshold_is_published_at_the_next_check() {
    rig->runWithSamples(16000, 3);
    TEST_ASSERT_EQUAL(1, rig->stateCount());
    rig->temperature = 22.7f;
    rig->run(13999);
    TEST_ASSERT_EQUAL(1, rig->stateCount());
    rig->run(1);
    TEST_ASSERT_EQUAL(2, rig->stateCount());
    TEST_ASSERT_TRUE(rig->lastHas("\"temperature\":22.70"));
}

// Seen on the real device: with the absolute thresholds alone a message went out every 15 s
void test_noise_in_polluted_air_leaves_only_the_heartbeat() {
    static const float measured[4][3] = {
        {211.5f, 2115, 19.465f}, {210.3f, 2103, 18.929f}, {211.5f, 2115, 19.486f}, {210.6f, 2106, 19.075f}};
    static const int rssi[4] = {-49, -49, -46, -47};
    rig->sampleAccuracy = 3;
    for (int i = 0; i < 240; ++i) {                    // an hour of 15 s steps
        rig->iaq = measured[i % 4][0];
        rig->co2 = measured[i % 4][1];
        rig->voc = measured[i % 4][2];
        rig->rssi = rssi[i % 4];
        rig->run(15000);
    }
    TEST_ASSERT_INT_WITHIN(1, 12, rig->stateCount());
}

void test_rssi_alone_never_publishes() {
    rig->runWithSamples(16000, 3);
    TEST_ASSERT_EQUAL(1, rig->stateCount());
    rig->rssi = -95;
    rig->run(280000);
    TEST_ASSERT_EQUAL(1, rig->stateCount());
    rig->run(20000);                                   // the heartbeat carries it
    TEST_ASSERT_EQUAL(2, rig->stateCount());
    TEST_ASSERT_TRUE(rig->lastHas("\"rssi\":-95"));
}

// A failed publish closes the connection (kit): the state goes out after the reconnect
void test_failed_publish_is_retried() {
    rig->run(9999);
    rig->mqtt.failPublishes = 1;
    rig->run(1);
    TEST_ASSERT_EQUAL(0, rig->stateCount());
    rig->run(16000);
    TEST_ASSERT_EQUAL(1, rig->stateCount());
}

void test_ha_online_gives_a_state_after_jitter() {
    rig->run(20000);
    const size_t before = rig->stateCount();
    rig->broker.publishFrom("homeassistant/status", "online");
    rig->run(3190);
    TEST_ASSERT_EQUAL(before, rig->stateCount());
    rig->run(20);
    TEST_ASSERT_EQUAL(before + 1, rig->stateCount());
}

void test_broker_restart_reannounces_and_reports() {
    rig->run(20000);
    rig->broker.clearLog();
    rig->broker.restart(false);
    rig->run(16000);
    TEST_ASSERT_EQUAL(1, rig->broker.count(kDiscovery));
    TEST_ASSERT_TRUE(rig->broker.has(kAvailability, "online"));
    TEST_ASSERT_EQUAL(1, rig->stateCount());
}

// Audit A1: a connect blocks for seconds, right after a sample the 3 s schedule has the most slack
void test_connect_waits_for_the_sample_window() {
    rig->broker.up = false;
    rig->sampleAccuracy = 3;
    uint32_t attempts = 0;
    for (uint32_t i = 0; i < 30000; ++i) {
        rig->run(10);
        if (static_cast<uint32_t>(rig->mqtt.connectAttempts) != attempts) {
            attempts = rig->mqtt.connectAttempts;
            TEST_ASSERT_TRUE(rig->mqtt.connectTimes.back() - rig->lastSample < 500);
        }
    }
    TEST_ASSERT_TRUE(attempts >= 4);
}

void test_connect_is_not_blocked_when_the_sensor_is_silent() {
    rig->run(1000);
    TEST_ASSERT_EQUAL(1, rig->broker.count(kDiscovery));
}

void test_sensor_error_restarts_once() {
    TEST_ASSERT_TRUE(rig->app.onSensorError(SensorErrorSource::Sensor));
    restartRig(true, true);
    TEST_ASSERT_FALSE(rig->app.onSensorError(SensorErrorSource::Sensor));
    rig->pmFrames(5, 7);
    rig->run(10000);
    TEST_ASSERT_TRUE(rig->lastHas("\"environment_sensor_status\":\"sensor_error\""));
    TEST_ASSERT_TRUE(rig->lastHas("\"temperature\":null"));
    TEST_ASSERT_TRUE(rig->lastHas("\"pm25\":7"));
    TEST_ASSERT_TRUE(rig->lastHas("\"digital_input_1\":\"ON\""));
}

void test_an_error_withholds_the_last_values_at_once() {
    restartRig(true, true);
    rig->runWithSamples(10000, 3);
    rig->sampleAccuracy = -1;
    rig->app.onSensorError(SensorErrorSource::Algorithm);
    rig->run(5000);
    TEST_ASSERT_TRUE(rig->lastHas("\"temperature\":null"));
    TEST_ASSERT_TRUE(rig->lastHas("\"algorithm_error\""));
}

void test_recovery_after_an_hour_rearms_the_restart() {
    restartRig(true, true);
    rig->runWithSamples(3700000, 3);
    TEST_ASSERT_EQUAL(1, rig->restartAllowedAgain);
}

void test_unusable_sensor_reports_error_status() {
    restartRig(true, true);
    rig->app.onSensorError(SensorErrorSource::Sensor);
    rig->app.setSensorUsable(false);
    rig->run(10000);
    TEST_ASSERT_TRUE(rig->lastHas("\"environment_sensor_status\":\"sensor_error\""));
    TEST_ASSERT_EQUAL(1, rig->broker.count(kDiscovery));
}

void test_shutdown_publishes_offline() {
    rig->run(1000);
    rig->app.shutdown();
    TEST_ASSERT_NOT_NULL(rig->broker.retained(kAvailability));
    TEST_ASSERT_EQUAL_STRING("offline", rig->broker.retained(kAvailability)->c_str());
}

// A failed OTA update: MQTT comes back and announces again
void test_resume_after_shutdown_reconnects() {
    rig->run(20000);
    rig->app.shutdown();
    rig->broker.clearLog();
    rig->run(5000);
    TEST_ASSERT_EQUAL(0, rig->broker.log.size());
    rig->app.resume();
    rig->run(11000);
    TEST_ASSERT_EQUAL(1, rig->broker.count(kDiscovery));
    TEST_ASSERT_EQUAL_STRING("online", rig->broker.retained(kAvailability)->c_str());
    TEST_ASSERT_EQUAL(1, rig->stateCount());
}

// A refused OTA password calls the error handler although nothing was shut down
void test_resume_without_shutdown_keeps_publishing() {
    rig->run(20000);
    const size_t before = rig->stateCount();
    rig->app.resume();
    rig->run(300000);
    TEST_ASSERT_TRUE(rig->stateCount() > before);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_resume_without_shutdown_keeps_publishing);
    RUN_TEST(test_resume_after_shutdown_reconnects);
    RUN_TEST(test_boot_announces_then_reports_after_10_s);
    RUN_TEST(test_state_is_never_retained_and_only_two_topics_are);
    RUN_TEST(test_values_appear_with_samples);
    RUN_TEST(test_accuracy_zero_withholds_iaq_co2_voc);
    RUN_TEST(test_non_positive_pressure_is_null);
    RUN_TEST(test_stalled_bme_turns_null_within_75_s);
    RUN_TEST(test_stalled_bme_stays_null_after_rollover);
    RUN_TEST(test_pm25_needs_five_frames_and_expires_after_5_min);
    RUN_TEST(test_pm25_partial_window_is_dropped_when_stale);
    RUN_TEST(test_input_change_is_published_at_once);
    RUN_TEST(test_input_bounce_publishes_nothing);
    RUN_TEST(test_input_changed_during_outage_is_reported_after_reconnect);
    RUN_TEST(test_no_inputs_build_has_no_input_keys);
    RUN_TEST(test_small_changes_are_not_published_heartbeat_is);
    RUN_TEST(test_change_above_threshold_is_published_at_the_next_check);
    RUN_TEST(test_noise_in_polluted_air_leaves_only_the_heartbeat);
    RUN_TEST(test_rssi_alone_never_publishes);
    RUN_TEST(test_failed_publish_is_retried);
    RUN_TEST(test_ha_online_gives_a_state_after_jitter);
    RUN_TEST(test_broker_restart_reannounces_and_reports);
    RUN_TEST(test_connect_waits_for_the_sample_window);
    RUN_TEST(test_connect_is_not_blocked_when_the_sensor_is_silent);
    RUN_TEST(test_sensor_error_restarts_once);
    RUN_TEST(test_an_error_withholds_the_last_values_at_once);
    RUN_TEST(test_recovery_after_an_hour_rearms_the_restart);
    RUN_TEST(test_unusable_sensor_reports_error_status);
    RUN_TEST(test_shutdown_publishes_offline);
    return UNITY_END();
}
