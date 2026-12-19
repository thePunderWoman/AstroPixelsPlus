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

static void test_discovery_lists_the_command_prefixes()
{
    BoardDescription withPrefixes = kDescription;
    withPrefixes.commandPrefixes = "DM: : #AP";
    Board prefixBoard(withPrefixes, nullptr, nullptr, 42);
    RecordingSink sink;
    CapiLineServer server(prefixBoard, sink, fixedDelay);
    feed(server, "CAPI,ASTRO,CAPS?\r", 0);
    std::vector<std::string> prefixes;
    for (size_t i = 0; i < sink.lines.size(); i++)
    {
        assertChecksumValid(sink.lines[i]);
        if (startsWith(sink.lines[i], "CAPI,ASTRO,CAPS,PREFIX,"))
            prefixes.push_back(sink.lines[i].substr(23, sink.lines[i].size() - 23 - 3));
    }
    TEST_ASSERT_EQUAL(3, prefixes.size());
    TEST_ASSERT_EQUAL_STRING("DM:", prefixes[0].c_str());
    TEST_ASSERT_EQUAL_STRING(":", prefixes[1].c_str());
    TEST_ASSERT_EQUAL_STRING("#AP", prefixes[2].c_str());
    TEST_ASSERT_TRUE(startsWith(sink.lines.back(), "CAPI,ASTRO,CAPS,END*"));
}

static void test_unsupported_capability_gets_an_error()
{
    feed(*serial2, "CAPI,ASTRO,SERVO,LIST?\r", 0);
    TEST_ASSERT_EQUAL(1, serial2Sink->lines.size());
    TEST_ASSERT_TRUE_MESSAGE(startsWith(serial2Sink->lines[0], "CAPI,ASTRO,SERVO,ERR,LIST?,-,unknown*"),
                             serial2Sink->lines[0].c_str());
}

// A servo handler whose motion is held by the board's own stop, as DomeCapi.h's is
// during DM:ESTOP.
class StoppedServos : public ServoHandler
{
public:
    uint8_t servoCount() override { return 1; }
    void servoRecord(uint8_t index, ServoRecord& r) override
    {
        r.index = index;
        r.channel = Span::of("P1");
        r.group = Span::of("Dome/Panels");
        r.legacyMask = 0;
        r.flags = Span::of("P");
        r.closedUs = 1400;
        r.openUs = 2100;
        r.speedMs = 150;
        r.hasAccel = false;
        r.accel = 0;
        r.state = ServoState::kIdle;
        r.label = Span::of("Door 1");
    }
    Result setServo(uint8_t, const Request&) override { return Result::success(); }
    Result moveServo(uint8_t, const ServoMove&) override { return Result::failure(ErrorReason::kStopped); }
    Result homeServos() override { return Result::failure(ErrorReason::kStopped); }
    Result relaxServos(uint8_t) override { return Result::success(); }
    Result resetServos(uint8_t) override { return Result::success(); }
    Result saveServos() override { return Result::success(); }
};

static void test_a_stopped_move_is_refused_with_stopped()
{
    StoppedServos servos;
    Board stoppedBoard(kDescription, &servos, nullptr, 1);
    RecordingSink sink;
    CapiLineServer server(stoppedBoard, sink, fixedDelay);
    feed(server, "CAPI,ASTRO,SERVO,MOVE,0,50%\rCAPI,ASTRO,SERVO,MOVES,1,50%\rCAPI,ASTRO,SERVO,HOME\rCAPI,ASTRO,SERVO,RELAX,0\r", 0);
    TEST_ASSERT_EQUAL(4, sink.lines.size());
    TEST_ASSERT_TRUE_MESSAGE(startsWith(sink.lines[0], "CAPI,ASTRO,SERVO,ERR,MOVE,0,stopped*"), sink.lines[0].c_str());
    TEST_ASSERT_TRUE_MESSAGE(startsWith(sink.lines[1], "CAPI,ASTRO,SERVO,ERR,MOVES,-,stopped*"), sink.lines[1].c_str());
    TEST_ASSERT_TRUE_MESSAGE(startsWith(sink.lines[2], "CAPI,ASTRO,SERVO,ERR,HOME,-,stopped*"), sink.lines[2].c_str());
    TEST_ASSERT_TRUE_MESSAGE(startsWith(sink.lines[3], "CAPI,ASTRO,SERVO,OK,RELAX,0*"), sink.lines[3].c_str());
    for (size_t i = 0; i < sink.lines.size(); i++)
        assertChecksumValid(sink.lines[i]);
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
    RUN_TEST(test_discovery_lists_the_command_prefixes);
    RUN_TEST(test_unsupported_capability_gets_an_error);
    RUN_TEST(test_a_stopped_move_is_refused_with_stopped);
    RUN_TEST(test_marcduino_commands_get_no_answer);
    RUN_TEST(test_another_boards_request_gets_no_answer);
    RUN_TEST(test_a_bad_checksum_gets_no_answer);
    RUN_TEST(test_handle_line_ignores_short_lines);
    return UNITY_END();
}
