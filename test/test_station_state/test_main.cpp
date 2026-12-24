#include <math.h>
#include <string.h>
#include <unity.h>

#include "station_filter.h"

void setUp() {}
void tearDown() {}

static StationValues sample() {
    StationValues v;
    v.rssi = -61;
    v.restartReason = "power_on";
    v.uptimeS = 10;
    v.temperature = 22.5f;
    v.humidity = 41.25f;
    v.pressure = 1013.25f;
    v.iaq = 52.5f;
    v.iaqAccuracy = 3;
    v.co2 = 612;
    v.voc = 0.625f;
    v.pm25 = 7;
    v.status = SensorStatus::Ok;
    v.digitalInputs = true;
    v.input1 = true;
    v.input2 = false;
    return v;
}

void test_full_document() {
    char buffer[STATE_JSON_SIZE];
    hakit::JsonState json(buffer, sizeof buffer);
    TEST_ASSERT_TRUE(writeStateJson(sample(), json));
    TEST_ASSERT_EQUAL_STRING(
        "{\"rssi\":-61,\"restart_reason\":\"power_on\",\"uptime\":10,\"temperature\":22.50,\"humidity\":41.25,"
        "\"pressure\":1013.25,\"iaq\":52.5,\"iaq_accuracy\":\"calibrated\",\"co2\":612,\"voc\":0.625,\"pm25\":7,"
        "\"environment_sensor_status\":\"ok\",\"digital_input_1\":\"ON\",\"digital_input_2\":\"OFF\"}",
        json.c_str());
}

void test_nothing_measured_yet() {
    StationValues v = sample();
    v.temperature = v.humidity = v.pressure = v.iaq = v.co2 = v.voc = NAN;
    v.iaqAccuracy = -1;
    v.pm25 = -1;
    v.status = SensorStatus::NoData;
    char buffer[STATE_JSON_SIZE];
    hakit::JsonState json(buffer, sizeof buffer);
    TEST_ASSERT_TRUE(writeStateJson(v, json));
    TEST_ASSERT_EQUAL_STRING(
        "{\"rssi\":-61,\"restart_reason\":\"power_on\",\"uptime\":10,\"temperature\":null,\"humidity\":null,"
        "\"pressure\":null,\"iaq\":null,\"iaq_accuracy\":null,\"co2\":null,\"voc\":null,\"pm25\":null,"
        "\"environment_sensor_status\":\"no_data\",\"digital_input_1\":\"ON\",\"digital_input_2\":\"OFF\"}",
        json.c_str());
}

void test_without_inputs_has_no_input_keys() {
    StationValues v = sample();
    v.digitalInputs = false;
    char buffer[STATE_JSON_SIZE];
    hakit::JsonState json(buffer, sizeof buffer);
    TEST_ASSERT_TRUE(writeStateJson(v, json));
    TEST_ASSERT_NULL(strstr(json.c_str(), "digital_input"));
    const char* tail = "\"environment_sensor_status\":\"ok\"}";
    TEST_ASSERT_EQUAL_STRING(tail, json.c_str() + json.length() - strlen(tail));
}

void test_worst_case_document_fits() {
    StationValues v = sample();
    v.rssi = -100;
    v.restartReason = "deep_sleep";
    v.uptimeS = 4294967295u;
    v.temperature = -40;
    v.humidity = 100;
    v.pressure = 1100;
    v.iaq = 500;
    v.iaqAccuracy = 2;
    v.co2 = 99999;
    v.voc = 1000;
    v.pm25 = 1000;
    v.status = SensorStatus::AlgorithmError;
    v.input1 = v.input2 = false;
    char buffer[STATE_JSON_SIZE];
    hakit::JsonState json(buffer, sizeof buffer);
    TEST_ASSERT_TRUE(writeStateJson(v, json));
    TEST_ASSERT_TRUE(json.length() < STATE_JSON_SIZE);
}

void test_small_buffer_fails_instead_of_truncating() {
    char buffer[64];
    hakit::JsonState json(buffer, sizeof buffer);
    TEST_ASSERT_FALSE(writeStateJson(sample(), json));
}

void test_filter_vector_maps_null_to_nan() {
    StationValues v = sample();
    v.pm25 = -1;
    v.iaqAccuracy = -1;
    v.status = SensorStatus::SensorError;
    float out[kFilterValues];
    filterVector(v, out);
    TEST_ASSERT_TRUE(isnan(out[6]));
    TEST_ASSERT_TRUE(isnan(out[9]));
    TEST_ASSERT_EQUAL_FLOAT(2, out[10]);
    TEST_ASSERT_EQUAL_FLOAT(1, out[11]);
    TEST_ASSERT_EQUAL_FLOAT(0, out[12]);
    v.digitalInputs = false;
    filterVector(v, out);
    TEST_ASSERT_TRUE(isnan(out[11]));
}

void test_thresholds() {
    const float expected[kFilterValues] = {INFINITY, INFINITY, 0.1f, 0.2f, 0.1f, 2, 0.5f, 10, 0.02f, 1, 0.5f, 0.5f, 0.5f};
    for (size_t i = 0; i < kFilterValues; ++i) TEST_ASSERT_TRUE(expected[i] == kMinChange[i]);
}

// The filter after a publish of these three values, everything else constant
struct Published {
    StationFilter filter;
    StationValues v = sample();
    Published(float iaq, float co2, float voc) {
        set(iaq, co2, voc);
        float vector[kFilterValues];
        filterVector(v, vector);
        filter.markPublished(vector, 0);
    }
    void set(float iaq, float co2, float voc) {
        v.iaq = iaq;
        v.co2 = co2;
        v.voc = voc;
    }
    bool due(uint32_t now = 15000) const {
        float vector[kFilterValues];
        filterVector(v, vector);
        return filter.isDue(vector, now);
    }
};

// One minute on the real device in polluted air
static const float kMeasured[4][3] = {
    {211.5f, 2115, 19.465f}, {210.3f, 2103, 18.929f}, {211.5f, 2115, 19.486f}, {210.6f, 2106, 19.075f}};

void test_measured_noise_is_below_the_thresholds() {
    for (const auto& reference : kMeasured) {
        Published p(reference[0], reference[1], reference[2]);
        for (const auto& later : kMeasured) {
            p.set(later[0], later[1], later[2]);
            TEST_ASSERT_FALSE(p.due());
        }
    }
}

void test_absolute_thresholds_hold_in_clean_air() {
    Published p(50, 500, 0.5f);
    p.set(51.9f, 509, 0.519f);
    TEST_ASSERT_FALSE(p.due());
    p.set(50, 500, 0.521f);
    TEST_ASSERT_TRUE(p.due());
    p.set(50, 500, 0.479f);
    TEST_ASSERT_TRUE(p.due());
    p.set(50, 511, 0.5f);
    TEST_ASSERT_TRUE(p.due());
    p.set(52.1f, 500, 0.5f);
    TEST_ASSERT_TRUE(p.due());
}

void test_relative_thresholds_in_polluted_air() {
    Published p(200, 2000, 20);
    p.set(203.9f, 2039, 20.79f);
    TEST_ASSERT_FALSE(p.due());
    p.set(196.1f, 1961, 19.21f);
    TEST_ASSERT_FALSE(p.due());
    p.set(204.1f, 2000, 20);
    TEST_ASSERT_TRUE(p.due());
    p.set(200, 1959, 20);
    TEST_ASSERT_TRUE(p.due());
    p.set(200, 2000, 20.81f);
    TEST_ASSERT_TRUE(p.due());
}

void test_thresholds_follow_the_last_published_value() {
    Published p(200, 2000, 20);
    p.set(50, 500, 0.5f);
    TEST_ASSERT_TRUE(p.due());
    float vector[kFilterValues];
    filterVector(p.v, vector);
    p.filter.markPublished(vector, 0);
    p.set(50, 500, 0.521f);                  // the threshold of 0.8 ppm is gone
    TEST_ASSERT_TRUE(p.due());
}

void test_slow_drift_is_published() {
    Published p(200, 2000, 20);
    int steps = 0;
    while (!p.due() && steps < 100) p.set(200, 2000, 20 + 0.01f * static_cast<float>(++steps));
    TEST_ASSERT_INT_WITHIN(1, 80, steps);    // 4 % of 20 ppm, in steps far below it
}

void test_null_transitions_are_published() {
    Published p(200, 2000, 20);
    p.set(NAN, NAN, NAN);
    TEST_ASSERT_TRUE(p.due());
    Published null(NAN, NAN, NAN);
    TEST_ASSERT_FALSE(null.due());
    null.set(50, 500, 0.5f);
    TEST_ASSERT_TRUE(null.due());
}

void test_heartbeat_after_five_minutes() {
    Published p(200, 2000, 20);
    TEST_ASSERT_FALSE(p.due(299999));
    TEST_ASSERT_TRUE(p.due(300000));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_full_document);
    RUN_TEST(test_nothing_measured_yet);
    RUN_TEST(test_without_inputs_has_no_input_keys);
    RUN_TEST(test_worst_case_document_fits);
    RUN_TEST(test_small_buffer_fails_instead_of_truncating);
    RUN_TEST(test_filter_vector_maps_null_to_nan);
    RUN_TEST(test_thresholds);
    RUN_TEST(test_measured_noise_is_below_the_thresholds);
    RUN_TEST(test_absolute_thresholds_hold_in_clean_air);
    RUN_TEST(test_relative_thresholds_in_polluted_air);
    RUN_TEST(test_thresholds_follow_the_last_published_value);
    RUN_TEST(test_slow_drift_is_published);
    RUN_TEST(test_null_transitions_are_published);
    RUN_TEST(test_heartbeat_after_five_minutes);
    return UNITY_END();
}
