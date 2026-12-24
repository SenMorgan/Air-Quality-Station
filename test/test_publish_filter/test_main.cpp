#include <unity.h>
#include "publish_filter.h"

static const uint32_t HEARTBEAT = 5UL * 60 * 1000;
static const uint32_t CHECK = 15000;

void setUp() {}
void tearDown() {}

void test_first_value_is_published()
{
    PublishFilter filter(0.1f, HEARTBEAT);
    TEST_ASSERT_TRUE(filter.isDue(0, 0));
}

void test_noise_is_ignored_and_change_is_published()
{
    PublishFilter filter(0.1f, HEARTBEAT);
    filter.markPublished(21.50f, 0);
    TEST_ASSERT_FALSE(filter.isDue(21.55f, CHECK));
    TEST_ASSERT_FALSE(filter.isDue(21.45f, CHECK));
    TEST_ASSERT_TRUE(filter.isDue(21.65f, CHECK));
    TEST_ASSERT_TRUE(filter.isDue(21.35f, CHECK));
}

void test_slow_drift_is_not_lost()
{
    PublishFilter filter(0.1f, HEARTBEAT);
    filter.markPublished(20.0f, 0);
    TEST_ASSERT_FALSE(filter.isDue(20.04f, CHECK));
    TEST_ASSERT_FALSE(filter.isDue(20.08f, 2 * CHECK));
    TEST_ASSERT_TRUE(filter.isDue(20.12f, 3 * CHECK));
}

void test_integer_step_is_published()
{
    PublishFilter filter(1, HEARTBEAT);
    filter.markPublished(1, 0);
    TEST_ASSERT_FALSE(filter.isDue(1, CHECK));
    TEST_ASSERT_TRUE(filter.isDue(0, CHECK));
}

// A constant value for an hour: 1 initial message + a heartbeat every 5 minutes
void test_constant_value_is_sent_every_heartbeat()
{
    PublishFilter filter(0.1f, HEARTBEAT);
    int sent = 0;
    for (uint32_t t = 0; t <= 60UL * 60 * 1000; t += CHECK)
    {
        if (filter.isDue(21.5f, t))
        {
            filter.markPublished(21.5f, t);
            sent++;
        }
    }
    TEST_ASSERT_EQUAL_INT(13, sent);
}

void test_failed_publish_is_retried()
{
    PublishFilter filter(0.1f, HEARTBEAT);
    filter.markPublished(20.0f, 0);
    TEST_ASSERT_TRUE(filter.isDue(25.0f, CHECK));
    // Not marked as published
    TEST_ASSERT_TRUE(filter.isDue(25.0f, 2 * CHECK));
}

void test_heartbeat_survives_millis_rollover()
{
    PublishFilter filter(0.1f, HEARTBEAT);
    const uint32_t start = UINT32_MAX - HEARTBEAT / 2;
    filter.markPublished(20.0f, start);
    TEST_ASSERT_FALSE(filter.isDue(20.0f, start + HEARTBEAT - 1));
    TEST_ASSERT_TRUE(filter.isDue(20.0f, start + HEARTBEAT));
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_first_value_is_published);
    RUN_TEST(test_noise_is_ignored_and_change_is_published);
    RUN_TEST(test_slow_drift_is_not_lost);
    RUN_TEST(test_integer_step_is_published);
    RUN_TEST(test_constant_value_is_sent_every_heartbeat);
    RUN_TEST(test_failed_publish_is_retried);
    RUN_TEST(test_heartbeat_survives_millis_rollover);
    return UNITY_END();
}
