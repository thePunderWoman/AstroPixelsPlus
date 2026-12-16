#include <unity.h>
#include <string.h>

#include "CapiServoTable.h"
#include "DomePanelTrigger.h"
#include "capabilities/request.h"

using namespace capabilities;

static const CapiServoInfo kInfo[] = {
    { "P1",  "Dome/Panels", "Door 1",     0x4000, false, true,  1450, 1950, 150 },
    { "P2",  "Dome/Panels", "Door 2",     0x8000, false, true,  2100, 1500, 300 },  // mounted reversed
    { "P17", "Dome/Holos",  "Front Holo", 0x1000, true,  false, 800,  2200, 150 },
};
typedef CapiServoTable<3> Table;

static Table* table;

void setUp() { table = new Table(kInfo); }
void tearDown() { delete table; }

// Parses a request line as board ASTRO, as the firmware's Board does.
static Request request(const char* line)
{
    Request r;
    RequestStatus status = parseRequest(line, strlen(line), "ASTRO", kServoCapability, r);
    TEST_ASSERT_EQUAL_MESSAGE((int)RequestStatus::kOk, (int)status, line);
    return r;
}

static void assertSpan(const char* expected, Span actual)
{
    TEST_ASSERT_EQUAL_UINT8(strlen(expected), actual.size);
    TEST_ASSERT_EQUAL_MEMORY(expected, actual.data, actual.size);
}

// ---- record ------------------------------------------------------------------

static void test_record_reports_defaults_and_facts()
{
    ServoRecord r;
    table->record(0, ServoState::kMoving, r);
    TEST_ASSERT_EQUAL_UINT8(0, r.index);
    assertSpan("P1", r.channel);
    assertSpan("Dome/Panels", r.group);
    TEST_ASSERT_EQUAL_HEX32(0x4000, r.legacyMask);
    assertSpan("P", r.flags);
    TEST_ASSERT_EQUAL_UINT16(1450, r.closedUs);
    TEST_ASSERT_EQUAL_UINT16(1950, r.openUs);
    TEST_ASSERT_EQUAL_UINT16(150, r.speedMs);
    TEST_ASSERT_FALSE(r.hasAccel);
    TEST_ASSERT_EQUAL((int)ServoState::kMoving, (int)r.state);
    assertSpan("Door 1", r.label);
}

static void test_record_flags_managed_servo()
{
    ServoRecord r;
    table->record(2, ServoState::kIdle, r);
    assertSpan("M", r.flags);
}

// ---- set -----------------------------------------------------------------------

static void test_set_ends_and_speed()
{
    TEST_ASSERT_TRUE(table->set(0, request("CAPI,ASTRO,SERVO,SET,0,CLOSED,1400")).ok);
    TEST_ASSERT_TRUE(table->set(0, request("CAPI,ASTRO,SERVO,SET,0,OPEN,2000")).ok);
    TEST_ASSERT_TRUE(table->set(0, request("CAPI,ASTRO,SERVO,SET,0,SPEED,500")).ok);
    TEST_ASSERT_EQUAL_UINT16(1400, table->settings(0).closedUs);
    TEST_ASSERT_EQUAL_UINT16(2000, table->settings(0).openUs);
    TEST_ASSERT_EQUAL_UINT16(500, table->settings(0).speedMs);
}

static void test_set_end_outside_servo_range_is_refused()
{
    Result low = table->set(0, request("CAPI,ASTRO,SERVO,SET,0,CLOSED,499"));
    Result high = table->set(0, request("CAPI,ASTRO,SERVO,SET,0,OPEN,2501"));
    TEST_ASSERT_FALSE(low.ok);
    TEST_ASSERT_EQUAL((int)ErrorReason::kRange, (int)low.reason);
    TEST_ASSERT_FALSE(high.ok);
    TEST_ASSERT_EQUAL((int)ErrorReason::kRange, (int)high.reason);
    TEST_ASSERT_EQUAL_UINT16(1450, table->settings(0).closedUs);  // unchanged
    TEST_ASSERT_EQUAL_UINT16(1950, table->settings(0).openUs);
    TEST_ASSERT_TRUE(table->set(0, request("CAPI,ASTRO,SERVO,SET,0,CLOSED,500")).ok);
    TEST_ASSERT_TRUE(table->set(0, request("CAPI,ASTRO,SERVO,SET,0,OPEN,2500")).ok);
}

static void test_set_label_and_group()
{
    TEST_ASSERT_TRUE(table->set(1, request("CAPI,ASTRO,SERVO,SET,1,LABEL,Wave Door")).ok);
    TEST_ASSERT_TRUE(table->set(1, request("CAPI,ASTRO,SERVO,SET,1,GROUP,Dome/Front")).ok);
    TEST_ASSERT_EQUAL_STRING("Wave Door", table->settings(1).label);
    TEST_ASSERT_EQUAL_STRING("Dome/Front", table->settings(1).group);
}

static void test_set_empty_label()
{
    TEST_ASSERT_TRUE(table->set(1, request("CAPI,ASTRO,SERVO,SET,1,LABEL,")).ok);
    TEST_ASSERT_EQUAL_STRING("", table->settings(1).label);
}

static void test_set_accel_is_readonly()
{
    Result r = table->set(0, request("CAPI,ASTRO,SERVO,SET,0,ACCEL,10"));
    TEST_ASSERT_FALSE(r.ok);
    TEST_ASSERT_EQUAL((int)ErrorReason::kReadonly, (int)r.reason);
}

// ---- reset ---------------------------------------------------------------------

static void test_reset_one_servo()
{
    table->set(0, request("CAPI,ASTRO,SERVO,SET,0,CLOSED,1400"));
    table->set(1, request("CAPI,ASTRO,SERVO,SET,1,LABEL,Changed"));
    table->reset(0);
    TEST_ASSERT_EQUAL_UINT16(1450, table->settings(0).closedUs);
    TEST_ASSERT_EQUAL_STRING("Changed", table->settings(1).label);  // untouched
}

static void test_reset_all_servos()
{
    table->set(0, request("CAPI,ASTRO,SERVO,SET,0,SPEED,900"));
    table->set(1, request("CAPI,ASTRO,SERVO,SET,1,GROUP,Elsewhere"));
    table->reset(kAllItems);
    TEST_ASSERT_EQUAL_UINT16(150, table->settings(0).speedMs);
    TEST_ASSERT_EQUAL_STRING("Dome/Panels", table->settings(1).group);
}

// ---- percent -------------------------------------------------------------------

static void test_pulse_for_percent_follows_the_live_ends()
{
    TEST_ASSERT_EQUAL_UINT16(1450, table->pulseForPercent(0, 0));
    TEST_ASSERT_EQUAL_UINT16(1950, table->pulseForPercent(0, 100));
    TEST_ASSERT_EQUAL_UINT16(1700, table->pulseForPercent(0, 50));
    table->set(0, request("CAPI,ASTRO,SERVO,SET,0,OPEN,2050"));
    TEST_ASSERT_EQUAL_UINT16(2050, table->pulseForPercent(0, 100));
}

static void test_pulse_for_percent_on_a_reversed_servo()
{
    TEST_ASSERT_EQUAL_UINT16(2100, table->pulseForPercent(1, 0));
    TEST_ASSERT_EQUAL_UINT16(1500, table->pulseForPercent(1, 100));
    TEST_ASSERT_EQUAL_UINT16(1800, table->pulseForPercent(1, 50));
}

// The DM: sequences turn percentages into pulses with DomePanelTrigger::pulseFor and
// CAPI MOVE with the library's percentToUs: the same percentage must give the same
// pulse, either way round, at every step.
static void test_dm_and_capi_percentages_agree()
{
    static const uint16_t ends[][2] = {
        { 1450, 1950 }, { 1550, 2100 }, { 1500, 2025 }, { 2100, 1500 }, { 800, 2200 }, { 1600, 1600 },
    };
    for (size_t e = 0; e < sizeof(ends) / sizeof(ends[0]); e++)
    {
        ServoRecord r;
        table->record(0, ServoState::kIdle, r);
        r.closedUs = ends[e][0];
        r.openUs = ends[e][1];
        for (uint8_t pct = 0; pct <= 100; pct++)
            TEST_ASSERT_EQUAL_UINT16(percentToUs(r, pct), DomePanelTrigger::pulseFor(pct, ends[e][0], ends[e][1]));
    }
}

// ---- save / load ---------------------------------------------------------------

static void saved(uint8_t (&blob)[Table::kBlobSize])
{
    TEST_ASSERT_EQUAL(Table::kBlobSize, table->save(blob, sizeof(blob)));
}

static void test_save_and_load_round_trip()
{
    table->set(0, request("CAPI,ASTRO,SERVO,SET,0,CLOSED,1400"));
    table->set(1, request("CAPI,ASTRO,SERVO,SET,1,LABEL,Wave Door"));
    table->set(2, request("CAPI,ASTRO,SERVO,SET,2,GROUP,Dome/Holos/Front"));
    uint8_t blob[Table::kBlobSize];
    saved(blob);

    Table fresh(kInfo);
    TEST_ASSERT_TRUE(fresh.load(blob, sizeof(blob)));
    TEST_ASSERT_EQUAL_UINT16(1400, fresh.settings(0).closedUs);
    TEST_ASSERT_EQUAL_UINT16(1950, fresh.settings(0).openUs);
    TEST_ASSERT_EQUAL_STRING("Wave Door", fresh.settings(1).label);
    TEST_ASSERT_EQUAL_STRING("Dome/Holos/Front", fresh.settings(2).group);
    TEST_ASSERT_EQUAL_UINT16(300, fresh.settings(1).speedMs);
}

static void test_save_refuses_a_small_buffer()
{
    uint8_t blob[Table::kBlobSize - 1];
    TEST_ASSERT_EQUAL(0, table->save(blob, sizeof(blob)));
}

static void assertLoadRejected(const uint8_t* blob, size_t size)
{
    table->set(0, request("CAPI,ASTRO,SERVO,SET,0,SPEED,777"));
    TEST_ASSERT_FALSE(table->load(blob, size));
    TEST_ASSERT_EQUAL_UINT16(777, table->settings(0).speedMs);  // nothing changed
}

static void test_load_rejects_wrong_size_or_header()
{
    uint8_t blob[Table::kBlobSize];
    saved(blob);
    assertLoadRejected(nullptr, 0);
    assertLoadRejected(blob, sizeof(blob) - 1);
    for (int i = 0; i < 4; i++)
    {
        uint8_t bad[Table::kBlobSize];
        memcpy(bad, blob, sizeof(bad));
        bad[i] ^= 0x01;  // magic, version, servo count
        assertLoadRejected(bad, sizeof(bad));
    }
}

static void test_load_rejects_out_of_range_pulse()
{
    uint8_t blob[Table::kBlobSize];
    saved(blob);
    blob[4] = 0xFF;  // servo 0 closed_us low byte
    blob[5] = 0xFF;  // 65535 µs
    assertLoadRejected(blob, sizeof(blob));
}

static void test_load_rejects_unterminated_or_invalid_text()
{
    const size_t label = 4 + 6;  // servo 0's label
    uint8_t blob[Table::kBlobSize];
    saved(blob);
    memset(blob + label, 'A', sizeof(CapiServoSettings::label));  // no NUL
    assertLoadRejected(blob, sizeof(blob));

    saved(blob);
    blob[label] = ',';  // a label can't contain a comma
    assertLoadRejected(blob, sizeof(blob));
}

int main(int, char**)
{
    UNITY_BEGIN();
    RUN_TEST(test_record_reports_defaults_and_facts);
    RUN_TEST(test_record_flags_managed_servo);
    RUN_TEST(test_set_ends_and_speed);
    RUN_TEST(test_set_end_outside_servo_range_is_refused);
    RUN_TEST(test_set_label_and_group);
    RUN_TEST(test_set_empty_label);
    RUN_TEST(test_set_accel_is_readonly);
    RUN_TEST(test_reset_one_servo);
    RUN_TEST(test_reset_all_servos);
    RUN_TEST(test_pulse_for_percent_follows_the_live_ends);
    RUN_TEST(test_pulse_for_percent_on_a_reversed_servo);
    RUN_TEST(test_dm_and_capi_percentages_agree);
    RUN_TEST(test_save_and_load_round_trip);
    RUN_TEST(test_save_refuses_a_small_buffer);
    RUN_TEST(test_load_rejects_wrong_size_or_header);
    RUN_TEST(test_load_rejects_out_of_range_pulse);
    RUN_TEST(test_load_rejects_unterminated_or_invalid_text);
    return UNITY_END();
}
