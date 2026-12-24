#include <unity.h>
#include "sensor_guard.h"

static const uint32_t HOUR = 60UL * 60 * 1000;
static const uint32_t SAMPLE = 3000;

void setUp() {}
void tearDown() {}

// Dead sensor: every boot fails, but only the first one may restart the device
void test_dead_sensor_restarts_once()
{
    bool rtcFlag = false;
    int restarts = 0;
    for (int boot = 0; boot < 10; boot++)
    {
        SensorGuard guard(HOUR);
        guard.begin(rtcFlag);
        if (!guard.onError("BME68X", -2))
        {
            TEST_ASSERT_EQUAL_STRING("BME68X error -2", guard.status(false));
            break;
        }
        rtcFlag = true;
        restarts++;
    }
    TEST_ASSERT_EQUAL_INT(1, restarts);
}

void test_transient_error_is_cured_by_restart()
{
    SensorGuard first(HOUR);
    first.begin(false);
    TEST_ASSERT_TRUE(first.onError("BME68X", -2));

    SensorGuard second(HOUR);
    second.begin(true);
    second.onSample(SAMPLE);
    TEST_ASSERT_FALSE(second.hasError());
    TEST_ASSERT_EQUAL_STRING("OK", second.status(true));
}

// Sensor fails every 10 minutes for a day: a single restart, then only errors
void test_flaky_sensor_does_not_loop()
{
    SensorGuard guard(HOUR);
    guard.begin(false);
    int restarts = 0;
    for (uint32_t t = SAMPLE; t < 24 * HOUR; t += SAMPLE)
    {
        if (t % (10UL * 60 * 1000) == 0)
            restarts += guard.onError("BME68X", -2);
        else
            guard.onSample(t);
    }
    TEST_ASSERT_EQUAL_INT(1, restarts);
}

void test_restart_is_allowed_again_after_stable_work()
{
    SensorGuard guard(HOUR);
    guard.begin(true);
    TEST_ASSERT_FALSE(guard.onSample(SAMPLE));
    TEST_ASSERT_FALSE(guard.onSample(SAMPLE + HOUR - 1));
    TEST_ASSERT_TRUE(guard.onSample(SAMPLE + HOUR));
    // Reported once only
    TEST_ASSERT_FALSE(guard.onSample(SAMPLE + HOUR + SAMPLE));
    TEST_ASSERT_TRUE(guard.onError("BSEC", -10));
}

void test_stable_time_survives_millis_rollover()
{
    SensorGuard guard(HOUR);
    guard.begin(true);
    const uint32_t start = UINT32_MAX - HOUR / 2;
    TEST_ASSERT_FALSE(guard.onSample(start));
    TEST_ASSERT_FALSE(guard.onSample(start + HOUR - 1));
    TEST_ASSERT_TRUE(guard.onSample(start + HOUR));
}

void test_error_is_cleared_when_sensor_recovers()
{
    SensorGuard guard(HOUR);
    guard.begin(true);
    TEST_ASSERT_EQUAL_STRING("No data", guard.status(false));
    TEST_ASSERT_FALSE(guard.onError("BSEC", -10));
    // An error has priority over old but still fresh data
    TEST_ASSERT_EQUAL_STRING("BSEC error -10", guard.status(true));
    guard.onSample(SAMPLE);
    TEST_ASSERT_EQUAL_STRING("OK", guard.status(true));
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_dead_sensor_restarts_once);
    RUN_TEST(test_transient_error_is_cured_by_restart);
    RUN_TEST(test_flaky_sensor_does_not_loop);
    RUN_TEST(test_restart_is_allowed_again_after_stable_work);
    RUN_TEST(test_stable_time_survives_millis_rollover);
    RUN_TEST(test_error_is_cleared_when_sensor_recovers);
    return UNITY_END();
}
