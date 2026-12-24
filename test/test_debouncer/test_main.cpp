#include <unity.h>

#include "debouncer.h"

void setUp() {}
void tearDown() {}

void test_initial_level_is_reported_without_a_change() {
    Debouncer input(false);
    TEST_ASSERT_FALSE(input.level());
    TEST_ASSERT_FALSE(input.update(false, 0));
}

void test_change_is_accepted_at_50_ms_not_49() {
    Debouncer input(false);
    TEST_ASSERT_FALSE(input.update(true, 100));
    TEST_ASSERT_FALSE(input.update(true, 149));
    TEST_ASSERT_TRUE(input.update(true, 150));
    TEST_ASSERT_TRUE(input.level());
}

void test_bounce_restarts_the_timer() {
    Debouncer input(false);
    input.update(true, 100);
    input.update(false, 120);
    input.update(true, 130);
    TEST_ASSERT_FALSE(input.update(true, 179));
    TEST_ASSERT_TRUE(input.update(true, 180));
}

void test_short_pulse_is_ignored() {
    Debouncer input(false);
    input.update(true, 100);
    input.update(true, 130);
    for (uint32_t t = 131; t < 400; ++t) TEST_ASSERT_FALSE(input.update(false, t));
    TEST_ASSERT_FALSE(input.level());
}

void test_change_is_reported_once() {
    Debouncer input(true);
    input.update(false, 10);
    TEST_ASSERT_TRUE(input.update(false, 60));
    TEST_ASSERT_FALSE(input.update(false, 61));
    TEST_ASSERT_FALSE(input.update(false, 1000));
}

void test_survives_rollover() {
    Debouncer input(false);
    input.update(true, 0xFFFFFFE0u);
    TEST_ASSERT_FALSE(input.update(true, 0x00000011u));
    TEST_ASSERT_TRUE(input.update(true, 0x00000012u));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_initial_level_is_reported_without_a_change);
    RUN_TEST(test_change_is_accepted_at_50_ms_not_49);
    RUN_TEST(test_bounce_restarts_the_timer);
    RUN_TEST(test_short_pulse_is_ignored);
    RUN_TEST(test_change_is_reported_once);
    RUN_TEST(test_survives_rollover);
    return UNITY_END();
}
