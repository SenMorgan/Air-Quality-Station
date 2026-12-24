#include <math.h>
#include <string.h>
#include <unity.h>

#include "station_state.h"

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
    const float expected[kFilterValues] = {5, INFINITY, 0.1f, 0.2f, 0.1f, 2, 0.5f, 10, 0.02f, 1, 0.5f, 0.5f, 0.5f};
    for (size_t i = 0; i < kFilterValues; ++i) TEST_ASSERT_TRUE(expected[i] == kMinChange[i]);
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
    return UNITY_END();
}
