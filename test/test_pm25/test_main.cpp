#include <unity.h>

#include "pm25_parser.h"

void setUp() {}
void tearDown() {}

static const uint8_t kReference[20] = {0x16, 0x11, 0x0B, 0, 0, 0, 0x0C, 0, 0, 0x03,
                                       0xCB, 0, 0, 0, 0x0C, 0x01, 0, 0, 0, 0xE7};

static void frame(uint8_t (&out)[20], uint16_t pm25) {
    for (int i = 0; i < 20; ++i) out[i] = 0;
    out[0] = 0x16;
    out[1] = 0x11;
    out[2] = 0x0B;
    out[5] = static_cast<uint8_t>(pm25 >> 8);
    out[6] = static_cast<uint8_t>(pm25 & 0xFF);
    uint8_t sum = 0;
    for (int i = 0; i < 19; ++i) sum += out[i];
    out[19] = static_cast<uint8_t>(0 - sum);
}

// Returns how many frames completed; the value of the last one goes to pm25
static int feed(Pm25Parser& parser, const uint8_t* bytes, int count, uint32_t now, uint16_t& pm25) {
    int frames = 0;
    for (int i = 0; i < count; ++i) frames += parser.feed(bytes[i], now, pm25) ? 1 : 0;
    return frames;
}

void test_reference_frame_gives_12() {
    Pm25Parser parser;
    uint16_t pm25 = 0;
    TEST_ASSERT_EQUAL(0, feed(parser, kReference, 19, 0, pm25));
    TEST_ASSERT_TRUE(parser.feed(kReference[19], 0, pm25));
    TEST_ASSERT_EQUAL_UINT16(12, pm25);
}

void test_high_byte_is_used() {
    Pm25Parser parser;
    uint8_t f[20];
    frame(f, 513);
    uint16_t pm25 = 0;
    TEST_ASSERT_EQUAL(1, feed(parser, f, 20, 0, pm25));
    TEST_ASSERT_EQUAL_UINT16(513, pm25);
}

void test_bad_checksum_is_rejected() {
    Pm25Parser parser;
    uint16_t pm25 = 0;
    TEST_ASSERT_EQUAL(0, feed(parser, kReference, 19, 0, pm25));
    TEST_ASSERT_FALSE(parser.feed(0xE8, 0, pm25));
    TEST_ASSERT_EQUAL_UINT32(1, parser.rejected());
}

void test_garbage_before_header_is_skipped() {
    Pm25Parser parser;
    const uint8_t garbage[] = {0x00, 0xFF, 0x16, 0x42};
    uint16_t pm25 = 0;
    TEST_ASSERT_EQUAL(0, feed(parser, garbage, 4, 0, pm25));
    TEST_ASSERT_EQUAL(1, feed(parser, kReference, 20, 0, pm25));
    TEST_ASSERT_EQUAL_UINT16(12, pm25);
}

void test_header_byte_inside_garbage_resyncs() {
    Pm25Parser parser;
    const uint8_t start[] = {0x16, 0x16, 0x11};
    uint16_t pm25 = 0;
    TEST_ASSERT_EQUAL(0, feed(parser, start, 3, 0, pm25));
    TEST_ASSERT_EQUAL(1, feed(parser, kReference + 2, 18, 0, pm25));
    TEST_ASSERT_EQUAL_UINT16(12, pm25);
}

void test_truncated_frame_does_not_eat_the_next_one() {
    Pm25Parser parser;
    uint16_t pm25 = 0;
    TEST_ASSERT_EQUAL(0, feed(parser, kReference, 5, 0, pm25));
    uint8_t f[20];
    frame(f, 30);
    TEST_ASSERT_EQUAL(1, feed(parser, f, 20, 1000, pm25));
    TEST_ASSERT_EQUAL_UINT16(30, pm25);
}

void test_truncated_frame_without_a_pause_does_not_eat_the_next_one() {
    Pm25Parser parser;
    uint16_t pm25 = 0;
    TEST_ASSERT_EQUAL(0, feed(parser, kReference, 5, 0, pm25));
    uint8_t f[20];
    frame(f, 30);
    TEST_ASSERT_EQUAL(1, feed(parser, f, 20, 10, pm25));
    TEST_ASSERT_EQUAL_UINT16(30, pm25);
    TEST_ASSERT_EQUAL_UINT32(1, parser.rejected());
}

void test_value_above_range_is_rejected() {
    Pm25Parser parser;
    uint8_t f[20];
    uint16_t pm25 = 0;
    frame(f, 1001);
    TEST_ASSERT_EQUAL(0, feed(parser, f, 20, 0, pm25));
    TEST_ASSERT_EQUAL_UINT32(1, parser.rejected());
    frame(f, 1000);
    TEST_ASSERT_EQUAL(1, feed(parser, f, 20, 0, pm25));
    TEST_ASSERT_EQUAL_UINT16(1000, pm25);
}

void test_two_frames_back_to_back() {
    Pm25Parser parser;
    uint8_t a[20], b[20];
    frame(a, 10);
    frame(b, 20);
    uint16_t pm25 = 0;
    TEST_ASSERT_EQUAL(1, feed(parser, a, 20, 0, pm25));
    TEST_ASSERT_EQUAL_UINT16(10, pm25);
    TEST_ASSERT_EQUAL(1, feed(parser, b, 20, 0, pm25));
    TEST_ASSERT_EQUAL_UINT16(20, pm25);
}

void test_gap_check_survives_rollover() {
    Pm25Parser parser;
    uint16_t pm25 = 0;
    TEST_ASSERT_EQUAL(0, feed(parser, kReference, 10, 0xFFFFFFF0u, pm25));
    TEST_ASSERT_EQUAL(1, feed(parser, kReference + 10, 10, 0x00000005u, pm25));
}

static bool addAll(Pm25Average& average, const uint16_t* readings, int count, uint16_t& out) {
    bool complete = false;
    for (int i = 0; i < count; ++i) complete = average.add(readings[i], out);
    return complete;
}

void test_average_needs_five() {
    Pm25Average average;
    uint16_t out = 0;
    const uint16_t readings[] = {10, 20, 30, 40};
    TEST_ASSERT_FALSE(addAll(average, readings, 4, out));
    TEST_ASSERT_TRUE(average.add(50, out));
    TEST_ASSERT_EQUAL_UINT16(30, out);
}

void test_average_rounds_to_nearest() {
    Pm25Average average;
    uint16_t out = 0;
    const uint16_t low[] = {1, 1, 1, 1, 2};
    const uint16_t high[] = {1, 2, 2, 2, 2};
    TEST_ASSERT_TRUE(addAll(average, low, 5, out));
    TEST_ASSERT_EQUAL_UINT16(1, out);
    TEST_ASSERT_TRUE(addAll(average, high, 5, out));
    TEST_ASSERT_EQUAL_UINT16(2, out);
}

void test_average_windows_do_not_overlap() {
    Pm25Average average;
    uint16_t out = 0;
    const uint16_t first[] = {900, 900, 900, 900, 900};
    const uint16_t second[] = {100, 100, 100, 100, 100};
    addAll(average, first, 5, out);
    TEST_ASSERT_TRUE(addAll(average, second, 5, out));
    TEST_ASSERT_EQUAL_UINT16(100, out);
}

void test_average_reset_drops_partial_window() {
    Pm25Average average;
    uint16_t out = 0;
    const uint16_t old[] = {999, 999, 999};
    const uint16_t fresh[] = {10, 10, 10, 10, 10};
    addAll(average, old, 3, out);
    average.reset();
    TEST_ASSERT_TRUE(addAll(average, fresh, 5, out));
    TEST_ASSERT_EQUAL_UINT16(10, out);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_reference_frame_gives_12);
    RUN_TEST(test_high_byte_is_used);
    RUN_TEST(test_bad_checksum_is_rejected);
    RUN_TEST(test_garbage_before_header_is_skipped);
    RUN_TEST(test_header_byte_inside_garbage_resyncs);
    RUN_TEST(test_truncated_frame_does_not_eat_the_next_one);
    RUN_TEST(test_truncated_frame_without_a_pause_does_not_eat_the_next_one);
    RUN_TEST(test_value_above_range_is_rejected);
    RUN_TEST(test_two_frames_back_to_back);
    RUN_TEST(test_gap_check_survives_rollover);
    RUN_TEST(test_average_needs_five);
    RUN_TEST(test_average_rounds_to_nearest);
    RUN_TEST(test_average_windows_do_not_overlap);
    RUN_TEST(test_average_reset_drops_partial_window);
    return UNITY_END();
}
