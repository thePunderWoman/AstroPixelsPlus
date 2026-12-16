#include <unity.h>
#include "DomePanelTrigger.h"

typedef DomePanelTrigger T;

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

static void test_pulse_rounds_to_nearest_us()
{
    TEST_ASSERT_EQUAL_UINT16(1458, T::pulseFor(1, 1450, 2225));        // 7.75 rounds up
    TEST_ASSERT_EQUAL_UINT16(1556, T::pulseFor(1, 1550, 2100));        // 5.5 rounds up
    TEST_ASSERT_EQUAL_UINT16(2094, T::pulseFor(1, 2100, 1550));        // -5.5 rounds away from zero
    TEST_ASSERT_EQUAL_UINT16(1505, T::pulseFor(1, 1500, 2025));        // 5.25 rounds down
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

// ---- DomeTriggeredPanels ------------------------------------------------------

static const uint8_t kPies[] = { 8, 9, 10, 11 };
static const uint8_t kWave[] = { 3 };

static void hold(DomeTriggeredPanels& g, uint8_t pct)
{
    uint8_t out;
    g.trigger.set(pct);
    g.trigger.takeUpdate(out);
}

static void test_group_contains_only_its_servos()
{
    DomeTriggeredPanels pies(kPies, 4, nullptr);
    TEST_ASSERT_TRUE(pies.contains(8));
    TEST_ASSERT_TRUE(pies.contains(11));
    TEST_ASSERT_FALSE(pies.contains(3));
    TEST_ASSERT_FALSE(pies.contains(12));
}

static void test_group_holds_only_while_trigger_held()
{
    DomeTriggeredPanels wave(kWave, 1, nullptr);
    TEST_ASSERT_FALSE(wave.holds(3));
    hold(wave, 60);
    TEST_ASSERT_TRUE(wave.holds(3));
    TEST_ASSERT_FALSE(wave.holds(8));     // not one of its servos
    hold(wave, 0);
    TEST_ASSERT_FALSE(wave.holds(3));
}

static void test_any_holds_checks_every_group()
{
    DomeTriggeredPanels pies(kPies, 4, nullptr);
    DomeTriggeredPanels wave(kWave, 1, nullptr);
    DomeTriggeredPanels* const groups[] = { &pies, &wave };

    hold(wave, 30);
    TEST_ASSERT_TRUE(DomeTriggeredPanels::anyHolds(groups, 2, 3));
    TEST_ASSERT_FALSE(DomeTriggeredPanels::anyHolds(groups, 2, 9));   // pies not held

    hold(pies, 100);
    TEST_ASSERT_TRUE(DomeTriggeredPanels::anyHolds(groups, 2, 9));

    wave.trigger.cancel();
    TEST_ASSERT_FALSE(DomeTriggeredPanels::anyHolds(groups, 2, 3));
    TEST_ASSERT_FALSE(DomeTriggeredPanels::anyHolds(groups, 2, 0));   // in no group
}

int main(int, char**)
{
    UNITY_BEGIN();
    RUN_TEST(test_parse_valid_values);
    RUN_TEST(test_parse_clamps_above_100);
    RUN_TEST(test_parse_rejects_bad_input);
    RUN_TEST(test_pulse_endpoints_and_midpoint);
    RUN_TEST(test_pulse_rounds_to_nearest_us);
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
    RUN_TEST(test_group_contains_only_its_servos);
    RUN_TEST(test_group_holds_only_while_trigger_held);
    RUN_TEST(test_any_holds_checks_every_group);
    return UNITY_END();
}
