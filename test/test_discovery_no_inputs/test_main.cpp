#define DIGITAL_INPUTS_ENABLED 0

#include <string.h>
#include <unity.h>

#include <hakit/testing/golden.h>

#include "ha_discovery.h"

void setUp() {}
void tearDown() {}

static bool has(const char* text) { return strstr(kDiscoveryPayload, text) != nullptr; }

void test_discovery_matches_golden() {
    TEST_ASSERT_TRUE(hakit::testing::matchesGolden("contract/no_inputs/discovery.json", kDiscoveryPayload,
                                                   sizeof(kDiscoveryPayload) - 1));
}

void test_topics() {
    TEST_ASSERT_EQUAL_STRING("homeassistant/device/air_quality_station/config", HA_TOPIC_DISCOVERY);
    TEST_ASSERT_EQUAL_STRING("air-quality-station/state", HA_TOPIC_STATE);
    TEST_ASSERT_EQUAL_STRING("air-quality-station/availability", HA_TOPIC_AVAILABILITY);
}

void test_pm25_keeps_its_old_entity_id() {
    TEST_ASSERT_TRUE(has("\"uniq_id\":\"air_quality_station_pm25\",\"def_ent_id\":\"sensor.air_quality_station_pm2_5\""));
}

void test_no_legacy_unique_id_remains() {
    TEST_ASSERT_FALSE(has("mqtt_sensor_"));
    TEST_ASSERT_FALSE(has("mqtt_binary_sensor_"));
}

void test_inputs_are_tombstones() {
    TEST_ASSERT_TRUE(has("\"digital_input_1\":{\"p\":\"binary_sensor\"}"));
    TEST_ASSERT_TRUE(has("\"digital_input_2\":{\"p\":\"binary_sensor\"}"));
}

void test_payload_size_is_sane() {
    TEST_ASSERT_TRUE(sizeof(kDiscoveryPayload) > 1500);
    TEST_ASSERT_TRUE(sizeof(kDiscoveryPayload) < 6000);   // 4.3 kB with inputs
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_discovery_matches_golden);
    RUN_TEST(test_topics);
    RUN_TEST(test_pm25_keeps_its_old_entity_id);
    RUN_TEST(test_no_legacy_unique_id_remains);
    RUN_TEST(test_inputs_are_tombstones);
    RUN_TEST(test_payload_size_is_sane);
    return UNITY_END();
}
