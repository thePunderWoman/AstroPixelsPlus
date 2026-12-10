#include <unity.h>
#include "DomePieTrigger.h"

typedef DomePieTrigger T;

static T trig;

void setUp() { trig = T(); }
void tearDown() {}

// ---- parsePercent ----------------------------------------------------------

static void assertParses(const char* s, uint8_t expected)
{
    uint8_t pct = 0xEE;
    TEST_ASSERT_TRUE_MESSAGE(T::parsePercent(s, pct), s);
    TEST_ASSERT_EQUAL_UINT8(expected, pct);
}

static void assertRejects(const char* s)
{
    uint8_t pct = 0xEE;
    TEST_ASSERT_FALSE_MESSAGE(T::parsePercent(s, pct), s == nullptr ? "null" : s);
    TEST_ASSERT_EQUAL_UINT8(0xEE, pct);  // untouched
}

static void test_parse_valid_values()
{
    assertParses("0", 0);
    assertParses("7", 7);
    assertParses("42", 42);
    assertParses("100", 100);
    assertParses("007", 7);
}

static void test_parse_clamps_above_100()
{
    assertParses("101", 100);
    assertParses("999", 100);
}

static void test_parse_rejects_bad_input()
{
    assertRejects(nullptr);
    assertRejects("");
    assertRejects("-1");
    assertRejects("4a");
    assertRejects(" 4");
    assertRejects("50 ");
    assertRejects("1000");          // more than 3 digits
    assertRejects("4.5");
}

// ---- pulseFor ---------------------------------------------------------------

static void test_pulse_endpoints_and_midpoint()
{
    TEST_ASSERT_EQUAL_UINT16(1400, T::pulseFor(0, 1400, 2050));
    TEST_ASSERT_EQUAL_UINT16(2050, T::pulseFor(100, 1400, 2050));
    TEST_ASSERT_EQUAL_UINT16(1725, T::pulseFor(50, 1400, 2050));
}

static void test_pulse_works_when_open_is_below_closed()
{
    // Reversed servo: open pulse smaller than closed pulse.
    TEST_ASSERT_EQUAL_UINT16(2000, T::pulseFor(0, 2000, 1000));
    TEST_ASSERT_EQUAL_UINT16(1500, T::pulseFor(50, 2000, 1000));
    TEST_ASSERT_EQUAL_UINT16(1000, T::pulseFor(100, 2000, 1000));
}

static void test_pulse_clamps_percent()
{
    TEST_ASSERT_EQUAL_UINT16(2050, T::pulseFor(200, 1400, 2050));
}

// ---- moveTimeFor ------------------------------------------------------------

static void test_move_time_scales_with_distance()
{
    TEST_ASSERT_EQUAL_UINT32(150, T::moveTimeFor(0, 100, 150, 20));
    TEST_ASSERT_EQUAL_UINT32(150, T::moveTimeFor(100, 0, 150, 20));
    TEST_ASSERT_EQUAL_UINT32(75, T::moveTimeFor(25, 75, 150, 20));
}

static void test_move_time_has_a_floor()
{
    TEST_ASSERT_EQUAL_UINT32(20, T::moveTimeFor(50, 52, 150, 20));
    TEST_ASSERT_EQUAL_UINT32(20, T::moveTimeFor(50, 50, 150, 20));
}

// ---- state --------------------------------------------------------------------

static void test_nothing_pending_by_default()
{
    uint8_t pct = 0xEE;
    TEST_ASSERT_FALSE(trig.pending());
    TEST_ASSERT_FALSE(trig.held());
    TEST_ASSERT_FALSE(trig.takeUpdate(pct));
    TEST_ASSERT_EQUAL_UINT8(0xEE, pct);
}

static void test_take_update_hands_out_value_once()
{
    uint8_t pct = 0;
    trig.set(40);
    TEST_ASSERT_TRUE(trig.pending());
    TEST_ASSERT_TRUE(trig.takeUpdate(pct));
    TEST_ASSERT_EQUAL_UINT8(40, pct);
    TEST_ASSERT_EQUAL_UINT8(40, trig.applied());
    TEST_ASSERT_TRUE(trig.held());
    TEST_ASSERT_FALSE(trig.pending());
    TEST_ASSERT_FALSE(trig.takeUpdate(pct));
}

static void test_newest_value_wins()
{
    uint8_t pct = 0;
    trig.set(10);
    trig.set(60);
    trig.set(35);
    TEST_ASSERT_TRUE(trig.takeUpdate(pct));
    TEST_ASSERT_EQUAL_UINT8(35, pct);
}

static void test_zero_releases_hold()
{
    uint8_t pct = 0;
    trig.set(80);
    trig.takeUpdate(pct);
    trig.set(0);
    TEST_ASSERT_TRUE(trig.held());  // not applied yet: still holding
    trig.takeUpdate(pct);
    TEST_ASSERT_FALSE(trig.held());
    TEST_ASSERT_EQUAL_UINT8(0, trig.applied());
}

static void test_cancel_drops_pending_and_hold()
{
    uint8_t pct = 0;
    trig.set(80);
    trig.takeUpdate(pct);
    trig.set(90);
    trig.cancel();
    TEST_ASSERT_FALSE(trig.pending());
    TEST_ASSERT_FALSE(trig.held());
    TEST_ASSERT_EQUAL_UINT8(0, trig.applied());
    TEST_ASSERT_FALSE(trig.takeUpdate(pct));
}

static void test_set_after_cancel_applies()
{
    uint8_t pct = 0;
    trig.cancel();
    trig.set(25);
    TEST_ASSERT_TRUE(trig.takeUpdate(pct));
    TEST_ASSERT_EQUAL_UINT8(25, pct);
}

static void test_set_clamps_above_100()
{
    uint8_t pct = 0;
    trig.set(250);
    trig.takeUpdate(pct);
    TEST_ASSERT_EQUAL_UINT8(100, pct);
}

int main(int, char**)
{
    UNITY_BEGIN();
    RUN_TEST(test_parse_valid_values);
    RUN_TEST(test_parse_clamps_above_100);
    RUN_TEST(test_parse_rejects_bad_input);
    RUN_TEST(test_pulse_endpoints_and_midpoint);
    RUN_TEST(test_pulse_works_when_open_is_below_closed);
    RUN_TEST(test_pulse_clamps_percent);
    RUN_TEST(test_move_time_scales_with_distance);
    RUN_TEST(test_move_time_has_a_floor);
    RUN_TEST(test_nothing_pending_by_default);
    RUN_TEST(test_take_update_hands_out_value_once);
    RUN_TEST(test_newest_value_wins);
    RUN_TEST(test_zero_releases_hold);
    RUN_TEST(test_cancel_drops_pending_and_hold);
    RUN_TEST(test_set_after_cancel_applies);
    RUN_TEST(test_set_clamps_above_100);
    return UNITY_END();
}
