#include <unity.h>
#include <string.h>
#include <string>
#include <vector>

#include "CapiLineServer.h"
#include "capabilities/checksum.h"

using namespace capabilities;

// Records the lines a server writes.
class RecordingSink : public CapiLineSink
{
public:
    void writeLine(const char* line, size_t size) override { lines.push_back(std::string(line, size)); }
    std::vector<std::string> lines;
};

static const BoardDescription kDescription = {
    "ASTRO", "AstroPixels Dome", "ESP32", "1.0+gabc1234", "2026-12-16", "Test board.", 0,
};

static uint16_t sDelay;
static uint16_t fixedDelay() { return sDelay; }

static Board* board;
static RecordingSink* serial2Sink;
static RecordingSink* usbSink;
static CapiLineServer* serial2;
static CapiLineServer* usb;

void setUp()
{
    sDelay = 100;
    board = new Board(kDescription, nullptr, nullptr, 42);
    serial2Sink = new RecordingSink();
    usbSink = new RecordingSink();
    serial2 = new CapiLineServer(*board, *serial2Sink, fixedDelay);
    usb = new CapiLineServer(*board, *usbSink, fixedDelay);
}

void tearDown()
{
    delete serial2;
    delete usb;
    delete serial2Sink;
    delete usbSink;
    delete board;
}

static void feed(CapiLineServer& server, const char* text, uint32_t now)
{
    for (const char* p = text; *p; p++)
        server.feed(*p, now);
}

static void assertChecksumValid(const std::string& line)
{
    size_t body;
    TEST_ASSERT_EQUAL_MESSAGE((int)ChecksumStatus::kValid, (int)checkChecksum(line.c_str(), line.size(), body),
                              line.c_str());
}

static bool startsWith(const std::string& s, const char* prefix)
{
    return s.compare(0, strlen(prefix), prefix) == 0;
}

// ---- roll call -----------------------------------------------------------------

static void test_roll_call_reply_waits_for_its_delay()
{
    feed(*serial2, "CAPI,*,WHO?,7\r", 1000);
    TEST_ASSERT_TRUE(serial2->hereQueued());
    serial2->poll(1099);
    TEST_ASSERT_EQUAL(0, serial2Sink->lines.size());
    serial2->poll(1100);
    TEST_ASSERT_EQUAL(1, serial2Sink->lines.size());
    const std::string& here = serial2Sink->lines[0];
    TEST_ASSERT_TRUE_MESSAGE(startsWith(here, "CAPI,ASTRO,CAPS,HERE,7,1,AstroPixels Dome,1.0+gabc1234,2026-12-16,42*"),
                             here.c_str());
    assertChecksumValid(here);
    serial2->poll(5000);
    TEST_ASSERT_EQUAL(1, serial2Sink->lines.size());  // sent once
}

static void test_roll_call_delay_is_capped_at_250ms()
{
    sDelay = 60000;
    feed(*serial2, "CAPI,*,WHO?,8\n", 0);
    serial2->poll(250);
    TEST_ASSERT_EQUAL(1, serial2Sink->lines.size());
}

static void test_roll_call_delay_survives_millis_wrap()
{
    feed(*serial2, "CAPI,*,WHO?,9\r", 0xFFFFFFF0u);
    serial2->poll(0xFFFFFFF0u + 99);
    TEST_ASSERT_EQUAL(0, serial2Sink->lines.size());
    serial2->poll(0x00000054u);  // 100 ms later, after the wrap
    TEST_ASSERT_EQUAL(1, serial2Sink->lines.size());
}

static void test_a_nonce_on_two_paths_is_answered_once_on_the_first()
{
    feed(*serial2, "CAPI,*,WHO?,AB\r", 0);
    feed(*usb, "CAPI,*,WHO?,AB\r", 10);
    serial2->poll(1000);
    usb->poll(1000);
    TEST_ASSERT_EQUAL(1, serial2Sink->lines.size());
    TEST_ASSERT_EQUAL(0, usbSink->lines.size());
}

// ---- other requests ------------------------------------------------------------

static void test_discovery_answers_every_line_at_once()
{
    feed(*serial2, "CAPI,ASTRO,CAPS?\r\n", 0);
    TEST_ASSERT_EQUAL(3, serial2Sink->lines.size());  // HDR, DESC, END
    TEST_ASSERT_TRUE(startsWith(serial2Sink->lines[0], "CAPI,ASTRO,CAPS,HDR,1,ESP32,1.0+gabc1234,2026-12-16,42,0,"));
    TEST_ASSERT_TRUE(startsWith(serial2Sink->lines[1], "CAPI,ASTRO,CAPS,DESC,Test board."));
    TEST_ASSERT_TRUE(startsWith(serial2Sink->lines[2], "CAPI,ASTRO,CAPS,END*"));
    for (size_t i = 0; i < serial2Sink->lines.size(); i++)
        assertChecksumValid(serial2Sink->lines[i]);
    TEST_ASSERT_EQUAL(0, usbSink->lines.size());  // answered on its own path only
}

static void test_unsupported_capability_gets_an_error()
{
    feed(*serial2, "CAPI,ASTRO,SERVO,LIST?\r", 0);
    TEST_ASSERT_EQUAL(1, serial2Sink->lines.size());
    TEST_ASSERT_TRUE_MESSAGE(startsWith(serial2Sink->lines[0], "CAPI,ASTRO,SERVO,ERR,LIST?,-,unknown*"),
                             serial2Sink->lines[0].c_str());
}

// ---- lines that aren't for this board -----------------------------------------

static void test_marcduino_commands_get_no_answer()
{
    feed(*serial2, ":OP01\r*HP001\rDM:PIES\r@1T5\r$213\r", 0);
    serial2->poll(1000);
    TEST_ASSERT_EQUAL(0, serial2Sink->lines.size());
}

static void test_another_boards_request_gets_no_answer()
{
    feed(*serial2, "CAPI,BODY,CAPS?\rCAPI,*,CAPS?\r", 0);
    TEST_ASSERT_EQUAL(0, serial2Sink->lines.size());
}

static void test_a_bad_checksum_gets_no_answer()
{
    feed(*serial2, "CAPI,ASTRO,CAPS?*00\r", 0);
    TEST_ASSERT_EQUAL(0, serial2Sink->lines.size());
}

static void test_handle_line_ignores_short_lines()
{
    serial2->handleLine("CAP", 3, 0);
    serial2->handleLine("", 0, 0);
    TEST_ASSERT_EQUAL(0, serial2Sink->lines.size());
}

int main(int, char**)
{
    UNITY_BEGIN();
    RUN_TEST(test_roll_call_reply_waits_for_its_delay);
    RUN_TEST(test_roll_call_delay_is_capped_at_250ms);
    RUN_TEST(test_roll_call_delay_survives_millis_wrap);
    RUN_TEST(test_a_nonce_on_two_paths_is_answered_once_on_the_first);
    RUN_TEST(test_discovery_answers_every_line_at_once);
    RUN_TEST(test_unsupported_capability_gets_an_error);
    RUN_TEST(test_marcduino_commands_get_no_answer);
    RUN_TEST(test_another_boards_request_gets_no_answer);
    RUN_TEST(test_a_bad_checksum_gets_no_answer);
    RUN_TEST(test_handle_line_ignores_short_lines);
    return UNITY_END();
}
