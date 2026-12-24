#include <string.h>
#include <unity.h>

#include <hakit/testing/fake_storage.h>

#include "bsec_state_store.h"

using hakit::testing::FakeFlash;
typedef BsecStateStore<139> Store;

static const uint32_t PERIOD = 21600000UL;
static const uint32_t RETRY = 600000UL;

void setUp() {}
void tearDown() {}

static void fill(uint8_t (&blob)[139], uint8_t seed) {
    for (int i = 0; i < 139; ++i) blob[i] = static_cast<uint8_t>(seed + i);
}

// The 1.x EEPROM content: byte 0 is the blob size, the blob follows
static void legacy(uint8_t (&image)[140], const uint8_t (&blob)[139]) {
    image[0] = 139;
    memcpy(image + 1, blob, 139);
}

void test_erased_flash_loads_none_and_first_calibration_is_saved_at_once() {
    FakeFlash flash(2, 4096);
    Store store(flash);
    uint8_t out[139], blob[139];
    fill(blob, 1);
    TEST_ASSERT_TRUE(store.load(out, 0) == Store::Loaded::None);
    TEST_ASSERT_FALSE(store.due(2, 0));
    TEST_ASSERT_TRUE(store.due(3, 0));
    TEST_ASSERT_TRUE(store.save(blob, 0));
    TEST_ASSERT_EQUAL(1, flash.writeCount);
}

void test_period_is_six_hours() {
    FakeFlash flash;
    Store store(flash);
    uint8_t blob[139];
    fill(blob, 1);
    TEST_ASSERT_TRUE(store.save(blob, 0));
    TEST_ASSERT_FALSE(store.due(3, PERIOD - 1));
    TEST_ASSERT_TRUE(store.due(3, PERIOD));
}

void test_round_trip() {
    FakeFlash flash;
    uint8_t blob[139], out[139];
    fill(blob, 7);
    Store first(flash);
    TEST_ASSERT_TRUE(first.save(blob, 0));
    Store second(flash);
    TEST_ASSERT_TRUE(second.load(out, 0) == Store::Loaded::Current);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(blob, out, 139);
}

void test_load_does_not_schedule_an_immediate_save() {
    FakeFlash flash;
    uint8_t blob[139], out[139];
    fill(blob, 7);
    Store first(flash);
    first.save(blob, 0);
    Store store(flash);
    TEST_ASSERT_TRUE(store.load(out, 5000) == Store::Loaded::Current);
    TEST_ASSERT_FALSE(store.due(3, 5000));
    TEST_ASSERT_TRUE(store.due(3, 5000 + PERIOD));
    TEST_ASSERT_EQUAL(1, flash.writeCount);
}

void test_legacy_layout_is_imported() {
    FakeFlash flash;
    Store store(flash);
    uint8_t blob[139], out[139], image[140];
    fill(blob, 3);
    legacy(image, blob);
    TEST_ASSERT_TRUE(store.load(out, 0, image) == Store::Loaded::Legacy);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(blob, out, 139);
    TEST_ASSERT_EQUAL(0, flash.writeCount);
    TEST_ASSERT_FALSE(store.due(3, 1000));
}

void test_own_state_wins_over_the_legacy_one() {
    FakeFlash flash;
    uint8_t mine[139], old[139], out[139], image[140];
    fill(mine, 9);
    fill(old, 3);
    legacy(image, old);
    Store first(flash);
    first.save(mine, 0);
    Store store(flash);
    TEST_ASSERT_TRUE(store.load(out, 0, image) == Store::Loaded::Current);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(mine, out, 139);
}

void test_wrong_marker_or_erased_sector_is_not_legacy() {
    FakeFlash flash;
    uint8_t out[139], image[140];
    const uint8_t markers[] = {138, 0, 0xFF};
    for (uint8_t marker : markers) {
        memset(image, 0x11, sizeof image);
        image[0] = marker;
        Store store(flash);
        TEST_ASSERT_TRUE(store.load(out, 0, image) == Store::Loaded::None);
    }
}

void test_corrupt_current_blob_is_none_not_legacy() {
    FakeFlash flash;
    uint8_t blob[139], out[139], image[140];
    fill(blob, 5);
    legacy(image, blob);
    Store first(flash);
    first.save(blob, 0);
    flash.corrupt(0, 20);
    flash.corrupt(1, 20);
    Store store(flash);
    TEST_ASSERT_TRUE(store.load(out, 0, image) == Store::Loaded::None);
}

void test_rejected_blob_is_replaced_by_the_next_calibration() {
    FakeFlash flash;
    uint8_t blob[139], out[139];
    fill(blob, 5);
    Store first(flash);
    first.save(blob, 0);
    Store store(flash);
    TEST_ASSERT_TRUE(store.load(out, 100) == Store::Loaded::Current);
    store.rejected();
    TEST_ASSERT_TRUE(store.due(3, 100));
}

void test_failed_write_is_retried_after_ten_minutes() {
    FakeFlash flash;
    flash.failWrites = true;
    Store store(flash);
    uint8_t blob[139];
    fill(blob, 1);
    TEST_ASSERT_FALSE(store.save(blob, 0));
    TEST_ASSERT_FALSE(store.due(3, RETRY - 1));
    TEST_ASSERT_TRUE(store.due(3, RETRY));
}

void test_torn_write_keeps_the_previous_state() {
    FakeFlash flash;
    uint8_t first[139], second[139], out[139];
    fill(first, 1);
    fill(second, 2);
    Store store(flash);
    TEST_ASSERT_TRUE(store.save(first, 0));
    flash.tearNextWriteAfter = 9;
    TEST_ASSERT_FALSE(store.save(second, PERIOD));
    Store after(flash);
    TEST_ASSERT_TRUE(after.load(out, 0) == Store::Loaded::Current);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(first, out, 139);
}

static int writesInADay(int accuracy) {
    FakeFlash flash;
    Store store(flash);
    uint8_t blob[139];
    for (uint32_t now = 0; now <= 86399000UL; now += 3000) {
        if (!store.due(accuracy, now)) continue;
        fill(blob, static_cast<uint8_t>(now / PERIOD));      // the state changes over time
        store.save(blob, now);
    }
    return flash.writeCount;
}

void test_wear_budget_is_four_writes_a_day() {
    TEST_ASSERT_EQUAL(4, writesInADay(3));
}

void test_nothing_is_saved_below_accuracy_three() {
    TEST_ASSERT_EQUAL(0, writesInADay(2));
}

void test_period_latch_survives_rollover() {
    FakeFlash flash;
    Store store(flash);
    uint8_t blob[139];
    fill(blob, 1);
    store.save(blob, 0);
    uint32_t now = 0;
    for (uint32_t minute = 0; minute < 50UL * 24 * 60; ++minute) {
        now += 60000UL;                                      // wraps after 49.7 days
        TEST_ASSERT_FALSE(store.due(2, now));
    }
    TEST_ASSERT_TRUE(store.due(3, now));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_erased_flash_loads_none_and_first_calibration_is_saved_at_once);
    RUN_TEST(test_period_is_six_hours);
    RUN_TEST(test_round_trip);
    RUN_TEST(test_load_does_not_schedule_an_immediate_save);
    RUN_TEST(test_legacy_layout_is_imported);
    RUN_TEST(test_own_state_wins_over_the_legacy_one);
    RUN_TEST(test_wrong_marker_or_erased_sector_is_not_legacy);
    RUN_TEST(test_corrupt_current_blob_is_none_not_legacy);
    RUN_TEST(test_rejected_blob_is_replaced_by_the_next_calibration);
    RUN_TEST(test_failed_write_is_retried_after_ten_minutes);
    RUN_TEST(test_torn_write_keeps_the_previous_state);
    RUN_TEST(test_wear_budget_is_four_writes_a_day);
    RUN_TEST(test_nothing_is_saved_below_accuracy_three);
    RUN_TEST(test_period_latch_survives_rollover);
    return UNITY_END();
}
