#include <stdio.h>
#include <string.h>
#include <unity.h>

#include "sensor_guard.h"

static const uint32_t HOUR = 60UL * 60 * 1000;
static const uint32_t SAMPLE = 3000;

void setUp() {}
void tearDown() {}

static void assertStatus(SensorStatus expected, SensorStatus actual) {
    TEST_ASSERT_EQUAL_STRING(sensorStatusToken(expected), sensorStatusToken(actual));
}

// Dead sensor: every boot fails, but only the first one may restart the device
void test_dead_sensor_restarts_once() {
    bool rtcFlag = false;
    int restarts = 0;
    for (int boot = 0; boot < 10; boot++) {
        SensorGuard guard(HOUR);
        guard.begin(rtcFlag);
        if (!guard.onError(SensorErrorSource::Sensor)) {
            assertStatus(SensorStatus::SensorError, guard.status(false));
            break;
        }
        rtcFlag = true;
        restarts++;
    }
    TEST_ASSERT_EQUAL_INT(1, restarts);
}

void test_transient_error_is_cured_by_restart() {
    SensorGuard first(HOUR);
    first.begin(false);
    TEST_ASSERT_TRUE(first.onError(SensorErrorSource::Sensor));

    SensorGuard second(HOUR);
    second.begin(true);
    second.onSample(SAMPLE);
    TEST_ASSERT_FALSE(second.hasError());
    assertStatus(SensorStatus::Ok, second.status(true));
}

// Sensor fails every 10 minutes for a day: a single restart, then only errors
void test_flaky_sensor_does_not_loop() {
    SensorGuard guard(HOUR);
    guard.begin(false);
    int restarts = 0;
    for (uint32_t t = SAMPLE; t < 24 * HOUR; t += SAMPLE) {
        if (t % (10UL * 60 * 1000) == 0) restarts += guard.onError(SensorErrorSource::Sensor);
        else guard.onSample(t);
    }
    TEST_ASSERT_EQUAL_INT(1, restarts);
}

void test_restart_is_allowed_again_after_stable_work() {
    SensorGuard guard(HOUR);
    guard.begin(true);
    TEST_ASSERT_FALSE(guard.onSample(SAMPLE));
    TEST_ASSERT_FALSE(guard.onSample(SAMPLE + HOUR - 1));
    TEST_ASSERT_TRUE(guard.onSample(SAMPLE + HOUR));
    TEST_ASSERT_FALSE(guard.onSample(SAMPLE + HOUR + SAMPLE));   // reported once only
    TEST_ASSERT_TRUE(guard.onError(SensorErrorSource::Algorithm));
}

void test_stable_time_survives_millis_rollover() {
    SensorGuard guard(HOUR);
    guard.begin(true);
    const uint32_t start = UINT32_MAX - HOUR / 2;
    TEST_ASSERT_FALSE(guard.onSample(start));
    TEST_ASSERT_FALSE(guard.onSample(start + HOUR - 1));
    TEST_ASSERT_TRUE(guard.onSample(start + HOUR));
}

void test_error_is_cleared_when_sensor_recovers() {
    SensorGuard guard(HOUR);
    guard.begin(true);
    assertStatus(SensorStatus::NoData, guard.status(false));
    TEST_ASSERT_FALSE(guard.onError(SensorErrorSource::Algorithm));
    // An error has priority over old but still fresh data
    assertStatus(SensorStatus::AlgorithmError, guard.status(true));
    guard.onSample(SAMPLE);
    assertStatus(SensorStatus::Ok, guard.status(true));
    assertStatus(SensorStatus::NoData, guard.status(false));
}

static bool listed(const char* ops, const char* token) {
    char quoted[40];
    snprintf(quoted, sizeof quoted, "\"%s\"", token);
    return strstr(ops, quoted) != nullptr;
}

void test_every_status_token_is_in_the_ops_macro() {
    TEST_ASSERT_TRUE(listed(ENV_SENSOR_STATUS_OPS, sensorStatusToken(SensorStatus::Ok)));
    TEST_ASSERT_TRUE(listed(ENV_SENSOR_STATUS_OPS, sensorStatusToken(SensorStatus::NoData)));
    TEST_ASSERT_TRUE(listed(ENV_SENSOR_STATUS_OPS, sensorStatusToken(SensorStatus::SensorError)));
    TEST_ASSERT_TRUE(listed(ENV_SENSOR_STATUS_OPS, sensorStatusToken(SensorStatus::AlgorithmError)));
}

void test_every_accuracy_token_is_in_the_ops_macro() {
    const char* expected[] = {"stabilizing", "uncertain", "calibrating", "calibrated"};
    for (int i = 0; i < 4; ++i) {
        TEST_ASSERT_EQUAL_STRING(expected[i], iaqAccuracyToken(i));
        TEST_ASSERT_TRUE(listed(IAQ_ACCURACY_OPS, iaqAccuracyToken(i)));
    }
}

void test_accuracy_out_of_range_is_null() {
    TEST_ASSERT_NULL(iaqAccuracyToken(4));
    TEST_ASSERT_NULL(iaqAccuracyToken(-1));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_dead_sensor_restarts_once);
    RUN_TEST(test_transient_error_is_cured_by_restart);
    RUN_TEST(test_flaky_sensor_does_not_loop);
    RUN_TEST(test_restart_is_allowed_again_after_stable_work);
    RUN_TEST(test_stable_time_survives_millis_rollover);
    RUN_TEST(test_error_is_cleared_when_sensor_recovers);
    RUN_TEST(test_every_status_token_is_in_the_ops_macro);
    RUN_TEST(test_every_accuracy_token_is_in_the_ops_macro);
    RUN_TEST(test_accuracy_out_of_range_is_null);
    return UNITY_END();
}
