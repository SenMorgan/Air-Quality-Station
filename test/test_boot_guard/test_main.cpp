#include <unity.h>

#include <hakit/crash_mark.h>
#include <hakit/testing/fake_storage.h>

#include "boot_guard.h"

using hakit::testing::FakeRtc;

void setUp() {}
void tearDown() {}

// One boot: what main.cpp does before anything else
static bool boot(FakeRtc& rtc, const char* reason, uint32_t runForMs = 0) {
    hakit::SafeModeCounter counter(rtc, boot_guard::kCrashLimit, boot_guard::kHealthyAfterMs);
    const bool safe = boot_guard::begin(counter, rtc, reason, 0);
    if (runForMs > 0) counter.poll(runForMs);
    return safe;
}

void test_power_on_garbage_is_zero_crashes() {
    FakeRtc rtc(20);
    for (int i = 0; i < 100; ++i) {
        rtc.powerLoss();
        TEST_ASSERT_FALSE(boot(rtc, "power_on"));
    }
}

void test_three_crashes_in_a_row_enter_safe_mode() {
    FakeRtc rtc(20);
    TEST_ASSERT_FALSE(boot(rtc, "exception"));
    TEST_ASSERT_FALSE(boot(rtc, "watchdog"));
    TEST_ASSERT_TRUE(boot(rtc, "exception"));
}

void test_a_blob_of_another_kind_does_not_disable_safe_mode() {
    FakeRtc rtc(20);
    const uint32_t foreign = 1;
    TEST_ASSERT_TRUE(hakit::saveBlob(rtc, 0x11223344, 1, foreign));
    boot(rtc, "exception");
    boot(rtc, "exception");
    TEST_ASSERT_TRUE(boot(rtc, "exception"));
}

void test_crashes_days_apart_never_add_up() {
    FakeRtc rtc(20);
    for (int i = 0; i < 5; ++i) TEST_ASSERT_FALSE(boot(rtc, "exception", boot_guard::kHealthyAfterMs));
}

void test_a_run_shorter_than_five_minutes_is_not_healthy() {
    FakeRtc rtc(20);
    boot(rtc, "exception", boot_guard::kHealthyAfterMs - 1);
    boot(rtc, "exception", boot_guard::kHealthyAfterMs - 1);
    TEST_ASSERT_TRUE(boot(rtc, "exception"));
}

void test_safe_mode_expires_after_15_min() {
    FakeRtc rtc(20);
    boot(rtc, "exception");
    boot(rtc, "exception");
    hakit::SafeModeCounter counter(rtc, boot_guard::kCrashLimit, boot_guard::kHealthyAfterMs);
    TEST_ASSERT_TRUE(boot_guard::begin(counter, rtc, "exception", 0));
    TEST_ASSERT_FALSE(counter.safeModeExpired(899999, boot_guard::kSafeModeMs));
    TEST_ASSERT_TRUE(counter.safeModeExpired(900000, boot_guard::kSafeModeMs));
}

void test_restart_mark_is_unset_after_power_on() {
    FakeRtc rtc(20);
    for (int i = 0; i < 100; ++i) {
        rtc.powerLoss();
        TEST_ASSERT_FALSE(SensorRestartMark(rtc).used());
    }
}

void test_restart_mark_survives_a_restart() {
    FakeRtc rtc(20);
    SensorRestartMark(rtc).set(true);
    TEST_ASSERT_TRUE(SensorRestartMark(rtc).used());
    SensorRestartMark(rtc).set(false);
    TEST_ASSERT_FALSE(SensorRestartMark(rtc).used());
}

void test_restart_mark_is_written_only_on_a_change() {
    FakeRtc rtc(20);
    SensorRestartMark mark(rtc);
    mark.set(true);
    const int writes = rtc.writeCount;
    mark.set(true);
    TEST_ASSERT_EQUAL(writes, rtc.writeCount);
}

void test_rtc_ranges_do_not_overlap() {
    TEST_ASSERT_TRUE(hakit::esp::isProjectRtcRange(boot_guard::kSafeModeBlock, boot_guard::kRtcBytes));
    TEST_ASSERT_TRUE(hakit::esp::isProjectRtcRange(boot_guard::kRestartMarkBlock, boot_guard::kRtcBytes));
    TEST_ASSERT_TRUE(boot_guard::kSafeModeBlock + boot_guard::kRtcBytes / 4 <= boot_guard::kRestartMarkBlock);
    TEST_ASSERT_TRUE(boot_guard::kRtcBytes >= hakit::SafeModeCounter::kStorageBytes);
}

// A panic restarts as "software"; the crash mark turns it into "exception" (main.cpp:
// HAKIT_CRASH_MARK_CALLBACK and restartReason())
void test_three_panics_enter_safe_mode_and_ota_restarts_do_not() {
    FakeRtc rtc(20), mark(hakit::kCrashMarkBytes);
    const uint32_t panic = 254;
    for (int i = 0; i < 3; ++i) {
        TEST_ASSERT_TRUE(hakit::markCrash(mark, panic));
        TEST_ASSERT_EQUAL(i == 2, boot(rtc, hakit::consumeCrashMark(mark, "software")));
    }
    // The mark is used up in the safe mode too: the clean restart after it is no crash
    for (int i = 0; i < 3; ++i) TEST_ASSERT_FALSE(boot(rtc, hakit::consumeCrashMark(mark, "software")));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_power_on_garbage_is_zero_crashes);
    RUN_TEST(test_three_crashes_in_a_row_enter_safe_mode);
    RUN_TEST(test_a_blob_of_another_kind_does_not_disable_safe_mode);
    RUN_TEST(test_crashes_days_apart_never_add_up);
    RUN_TEST(test_a_run_shorter_than_five_minutes_is_not_healthy);
    RUN_TEST(test_safe_mode_expires_after_15_min);
    RUN_TEST(test_restart_mark_is_unset_after_power_on);
    RUN_TEST(test_restart_mark_survives_a_restart);
    RUN_TEST(test_restart_mark_is_written_only_on_a_change);
    RUN_TEST(test_rtc_ranges_do_not_overlap);
    RUN_TEST(test_three_panics_enter_safe_mode_and_ota_restarts_do_not);
    return UNITY_END();
}
