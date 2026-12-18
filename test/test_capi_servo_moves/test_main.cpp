#include <unity.h>
#include <string.h>
#include <string>
#include <vector>

#include "CapiLineServer.h"
#include "CapiServoMoves.h"
#include "CapiServoTable.h"
#include "capabilities/checksum.h"

using namespace capabilities;

static const CapiServoInfo kInfo[] = {
    { "P1",  "Dome/Panels", "Door 1",     0x4000, false, true,  1450, 1950, 150 },
    { "P2",  "Dome/Panels", "Door 2",     0x8000, false, true,  2100, 1500, 300 },  // reversed polarity
    { "P3",  "Dome/Panels", "Door 3",     0x0100, false, true,  1000, 2000, 150 },
    { "P17", "Dome/Holos",  "Front Holo", 0x1000, true,  false, 800,  2200, 150 },  // managed
};
typedef CapiServoTable<4> Table;
typedef CapiServoMoveQueue<4> Queue;

class RecordingSink : public CapiLineSink
{
public:
    void writeLine(const char* line, size_t size) override { lines.push_back(std::string(line, size)); }
    std::vector<std::string> lines;
};

class QueueServoHandler : public ServoHandler
{
public:
    QueueServoHandler(Table& table, Queue& queue) : fTable(table), fQueue(queue), eStopActive(false), preemptCount(0) {}

    uint8_t servoCount() override { return fTable.count(); }

    void servoRecord(uint8_t index, ServoRecord& record) override
    {
        ServoState state = fQueue.isPending(index) ? ServoState::kMoving : ServoState::kIdle;
        fTable.record(index, state, record);
    }

    Result setServo(uint8_t index, const Request& request) override { return fTable.set(index, request); }

    Result moveServo(uint8_t index, const ServoMove& move) override
    {
        Result result = fQueue.queueMove(index, move, fTable, eStopActive);
        if (result.ok)
            preemptCount++;
        return result;
    }

    Result moveServos(uint32_t mask, const ServoMove& move) override
    {
        Result result = fQueue.queueMoves(mask, move, fTable, eStopActive);
        if (result.ok)
            preemptCount++;
        return result;
    }

    Result homeServos() override
    {
        Result result = fQueue.queueHome(fTable, eStopActive);
        if (result.ok)
            preemptCount++;
        return result;
    }

    Result relaxServos(uint8_t index) override
    {
        for (uint8_t i = 0; i < fTable.count(); i++)
        {
            if ((index == kAllItems || index == i) && !fTable.info(i).managed)
                fQueue.clear(i);
        }
        return Result::success();
    }

    Result resetServos(uint8_t index) override
    {
        fTable.reset(index);
        return Result::success();
    }

    Result saveServos() override { return Result::success(); }

    Table& fTable;
    Queue& fQueue;
    bool eStopActive;
    uint32_t preemptCount;
};

static const BoardDescription kDescription = {
    "ASTRO", "AstroPixels Dome", "ESP32", "1.0+gabc1234", "2026-12-18", "Test board.", 0, "DM:"
};

static uint16_t fixedDelay() { return 0; }

static Table* table;
static Queue* queue;
static QueueServoHandler* handler;
static Board* board;
static RecordingSink* sink;
static CapiLineServer* server;

void setUp()
{
    table = new Table(kInfo);
    queue = new Queue();
    handler = new QueueServoHandler(*table, *queue);
    board = new Board(kDescription, handler, nullptr, 1);
    sink = new RecordingSink();
    server = new CapiLineServer(*board, *sink, fixedDelay);
}

void tearDown()
{
    delete server;
    delete sink;
    delete board;
    delete handler;
    delete queue;
    delete table;
}

static void send(const char* line)
{
    for (const char* p = line; *p; p++)
        server->feed(*p, 0);
    server->feed('\r', 0);
}

static bool startsWith(const std::string& s, const char* prefix)
{
    return s.compare(0, strlen(prefix), prefix) == 0;
}

static void assertChecksumValid(const std::string& line)
{
    size_t body;
    TEST_ASSERT_EQUAL_MESSAGE((int)ChecksumStatus::kValid, (int)checkChecksum(line.c_str(), line.size(), body),
                              line.c_str());
}

static Request parse(const char* line)
{
    Request r;
    TEST_ASSERT_EQUAL((int)RequestStatus::kOk, (int)parseRequest(line, strlen(line), "ASTRO", kServoCapability, r));
    return r;
}

// ---- queueMove ----------------------------------------------------------------

static void test_queue_move_stores_easing_and_duration()
{
    ServoMove move = { 1700, false, 0, true, 130, MoveEasing::kEaseInOut };
    TEST_ASSERT_TRUE(queue->queueMove(0, move, *table, false).ok);
    TEST_ASSERT_TRUE(queue->isPending(0));
    TEST_ASSERT_FALSE(queue->isPending(1));
    const CapiPendingMove& p = queue->pending(0);
    TEST_ASSERT_EQUAL_UINT16(1700, p.us);
    TEST_ASSERT_TRUE(p.hasMs);
    TEST_ASSERT_EQUAL_UINT16(130, p.ms);
    TEST_ASSERT_EQUAL((int)MoveEasing::kEaseInOut, (int)p.easing);
}

static void test_queue_move_refuses_estop_index_and_managed()
{
    ServoMove move = { 1700, false, 0, false, 0, MoveEasing::kLinear };
    TEST_ASSERT_EQUAL((int)ErrorReason::kStopped, (int)queue->queueMove(0, move, *table, true).reason);
    TEST_ASSERT_EQUAL((int)ErrorReason::kIndex, (int)queue->queueMove(4, move, *table, false).reason);
    TEST_ASSERT_EQUAL((int)ErrorReason::kManaged, (int)queue->queueMove(3, move, *table, false).reason);
    TEST_ASSERT_FALSE(queue->anyPending());
}

// ---- queueMoves ---------------------------------------------------------------

static void test_queue_moves_only_sets_masked_servos()
{
    ServoMove move = { 0, true, 50, true, 130, MoveEasing::kEaseOut };
    Result r = queue->queueMoves(0x05, move, *table, false);  // servos 0 and 2
    TEST_ASSERT_TRUE(r.ok);
    TEST_ASSERT_TRUE(queue->isPending(0));
    TEST_ASSERT_FALSE(queue->isPending(1));
    TEST_ASSERT_TRUE(queue->isPending(2));
    TEST_ASSERT_FALSE(queue->isPending(3));
    TEST_ASSERT_EQUAL_UINT16(1700, queue->pending(0).us);
    TEST_ASSERT_EQUAL_UINT16(1500, queue->pending(2).us);
    TEST_ASSERT_EQUAL((int)MoveEasing::kEaseOut, (int)queue->pending(0).easing);
    TEST_ASSERT_EQUAL((int)MoveEasing::kEaseOut, (int)queue->pending(2).easing);
}

static void test_queue_moves_percent_handles_mixed_polarity_and_live_ends()
{
    const uint8_t pcts[] = { 0, 50, 77, 100 };
    for (size_t i = 0; i < sizeof(pcts); i++)
    {
        queue->clearAll();
        ServoMove move = { 0, true, pcts[i], false, 0, MoveEasing::kLinear };
        TEST_ASSERT_TRUE(queue->queueMoves(0x03, move, *table, false).ok);
        TEST_ASSERT_EQUAL_UINT16(table->pulseForPercent(0, pcts[i]), queue->pending(0).us);
        TEST_ASSERT_EQUAL_UINT16(table->pulseForPercent(1, pcts[i]), queue->pending(1).us);
    }
}

static void test_queue_moves_percent_opposite_directions_and_after_set()
{
    ServoMove zero = { 0, true, 0, false, 0, MoveEasing::kLinear };
    TEST_ASSERT_TRUE(queue->queueMoves(0x03, zero, *table, false).ok);
    TEST_ASSERT_EQUAL_UINT16(1450, queue->pending(0).us);
    TEST_ASSERT_EQUAL_UINT16(2100, queue->pending(1).us);

    ServoMove full = { 0, true, 100, false, 0, MoveEasing::kLinear };
    TEST_ASSERT_TRUE(queue->queueMoves(0x03, full, *table, false).ok);
    TEST_ASSERT_EQUAL_UINT16(1950, queue->pending(0).us);
    TEST_ASSERT_EQUAL_UINT16(1500, queue->pending(1).us);

    // Live SET calibration updates subsequent MOVES percentages.
    TEST_ASSERT_TRUE(table->set(0, parse("CAPI,ASTRO,SERVO,SET,0,OPEN,2050")).ok);
    TEST_ASSERT_TRUE(table->set(1, parse("CAPI,ASTRO,SERVO,SET,1,OPEN,1400")).ok);
    TEST_ASSERT_TRUE(queue->queueMoves(0x03, full, *table, false).ok);
    TEST_ASSERT_EQUAL_UINT16(2050, queue->pending(0).us);
    TEST_ASSERT_EQUAL_UINT16(1400, queue->pending(1).us);
}

static void test_queue_moves_microseconds_target()
{
    ServoMove move = { 1700, false, 0, true, 200, MoveEasing::kBounceOut };
    TEST_ASSERT_TRUE(queue->queueMoves(0x07, move, *table, false).ok);
    for (uint8_t i = 0; i < 3; i++)
    {
        TEST_ASSERT_TRUE(queue->isPending(i));
        TEST_ASSERT_EQUAL_UINT16(1700, queue->pending(i).us);
        TEST_ASSERT_TRUE(queue->pending(i).hasMs);
        TEST_ASSERT_EQUAL_UINT16(200, queue->pending(i).ms);
        TEST_ASSERT_EQUAL((int)MoveEasing::kBounceOut, (int)queue->pending(i).easing);
    }
    TEST_ASSERT_FALSE(queue->isPending(3));
}

static void test_queue_moves_rejections_are_atomic()
{
    ServoMove move = { 0, true, 50, false, 0, MoveEasing::kLinear };

    TEST_ASSERT_EQUAL((int)ErrorReason::kStopped, (int)queue->queueMoves(0x03, move, *table, true).reason);
    TEST_ASSERT_FALSE(queue->anyPending());

    TEST_ASSERT_EQUAL((int)ErrorReason::kRange, (int)queue->queueMoves(0x00, move, *table, false).reason);
    TEST_ASSERT_FALSE(queue->anyPending());

    TEST_ASSERT_EQUAL((int)ErrorReason::kIndex, (int)queue->queueMoves(0x11, move, *table, false).reason);
    TEST_ASSERT_FALSE(queue->anyPending());

    // Managed bit 3 mixed with valid bits 0 and 1 must reject without queueing 0 or 1.
    TEST_ASSERT_EQUAL((int)ErrorReason::kManaged, (int)queue->queueMoves(0x0B, move, *table, false).reason);
    TEST_ASSERT_FALSE(queue->anyPending());
}

// ---- queueHome / take ---------------------------------------------------------

static void test_queue_home_skips_managed_and_checks_estop()
{
    TEST_ASSERT_EQUAL((int)ErrorReason::kStopped, (int)queue->queueHome(*table, true).reason);
    TEST_ASSERT_FALSE(queue->anyPending());

    TEST_ASSERT_TRUE(queue->queueHome(*table, false).ok);
    TEST_ASSERT_TRUE(queue->isPending(0));
    TEST_ASSERT_TRUE(queue->isPending(1));
    TEST_ASSERT_TRUE(queue->isPending(2));
    TEST_ASSERT_FALSE(queue->isPending(3));
    TEST_ASSERT_EQUAL_UINT16(1450, queue->pending(0).us);
    TEST_ASSERT_EQUAL_UINT16(2100, queue->pending(1).us);
    TEST_ASSERT_EQUAL_UINT16(1000, queue->pending(2).us);
    TEST_ASSERT_EQUAL((int)MoveEasing::kLinear, (int)queue->pending(0).easing);

    CapiPendingMove out;
    TEST_ASSERT_TRUE(queue->take(0, out));
    TEST_ASSERT_FALSE(queue->isPending(0));
    TEST_ASSERT_EQUAL_UINT16(1450, out.us);
    TEST_ASSERT_FALSE(queue->take(0, out));
}

// ---- end-to-end wire parsing --------------------------------------------------

static void test_wire_moves_and_move_with_easing()
{
    send("CAPI,ASTRO,SERVO,MOVES,3,50%,130,IO");
    TEST_ASSERT_EQUAL(1, sink->lines.size());
    TEST_ASSERT_TRUE_MESSAGE(startsWith(sink->lines[0], "CAPI,ASTRO,SERVO,OK,MOVES,-*"), sink->lines[0].c_str());
    assertChecksumValid(sink->lines[0]);
    TEST_ASSERT_EQUAL_UINT32(1, handler->preemptCount);  // preempted once for both servos
    TEST_ASSERT_EQUAL_UINT16(1700, queue->pending(0).us);
    TEST_ASSERT_EQUAL_UINT16(1800, queue->pending(1).us);
    TEST_ASSERT_TRUE(queue->pending(0).hasMs);
    TEST_ASSERT_EQUAL_UINT16(130, queue->pending(0).ms);
    TEST_ASSERT_EQUAL((int)MoveEasing::kEaseInOut, (int)queue->pending(0).easing);
    TEST_ASSERT_EQUAL((int)MoveEasing::kEaseInOut, (int)queue->pending(1).easing);

    send("CAPI,ASTRO,SERVO,MOVES,3,1700,200,B");
    TEST_ASSERT_EQUAL(2, sink->lines.size());
    TEST_ASSERT_TRUE_MESSAGE(startsWith(sink->lines[1], "CAPI,ASTRO,SERVO,OK,MOVES,-*"), sink->lines[1].c_str());
    assertChecksumValid(sink->lines[1]);
    TEST_ASSERT_EQUAL_UINT32(2, handler->preemptCount);
    TEST_ASSERT_EQUAL_UINT16(1700, queue->pending(0).us);
    TEST_ASSERT_EQUAL_UINT16(1700, queue->pending(1).us);
    TEST_ASSERT_EQUAL_UINT16(200, queue->pending(0).ms);
    TEST_ASSERT_EQUAL((int)MoveEasing::kBounceOut, (int)queue->pending(0).easing);

    send("CAPI,ASTRO,SERVO,MOVE,0,75%,,I");
    TEST_ASSERT_EQUAL(3, sink->lines.size());
    TEST_ASSERT_TRUE_MESSAGE(startsWith(sink->lines[2], "CAPI,ASTRO,SERVO,OK,MOVE,0*"), sink->lines[2].c_str());
    assertChecksumValid(sink->lines[2]);
    TEST_ASSERT_EQUAL_UINT32(3, handler->preemptCount);
    TEST_ASSERT_EQUAL_UINT16(1825, queue->pending(0).us);
    TEST_ASSERT_FALSE(queue->pending(0).hasMs);
    TEST_ASSERT_EQUAL((int)MoveEasing::kEaseIn, (int)queue->pending(0).easing);

    queue->clearAll();
    send("CAPI,ASTRO,SERVO,MOVES,B,50%");  // includes managed servo 3
    TEST_ASSERT_EQUAL(4, sink->lines.size());
    TEST_ASSERT_TRUE_MESSAGE(startsWith(sink->lines[3], "CAPI,ASTRO,SERVO,ERR,MOVES,-,managed*"),
                             sink->lines[3].c_str());
    assertChecksumValid(sink->lines[3]);
    TEST_ASSERT_EQUAL_UINT32(3, handler->preemptCount);
    TEST_ASSERT_FALSE(queue->anyPending());

    handler->eStopActive = true;
    send("CAPI,ASTRO,SERVO,MOVES,3,50%");
    TEST_ASSERT_EQUAL(5, sink->lines.size());
    TEST_ASSERT_TRUE_MESSAGE(startsWith(sink->lines[4], "CAPI,ASTRO,SERVO,ERR,MOVES,-,stopped*"),
                             sink->lines[4].c_str());
    assertChecksumValid(sink->lines[4]);
    TEST_ASSERT_EQUAL_UINT32(3, handler->preemptCount);
    TEST_ASSERT_FALSE(queue->anyPending());
}

// ---- easing mapping -----------------------------------------------------------

static void test_easing_mapping_covers_all_values()
{
    const CapiEasingTable<int> table = { 1, 2, 3, 4, 5 };
    TEST_ASSERT_EQUAL(1, capiMapEasing(MoveEasing::kLinear, table));
    TEST_ASSERT_EQUAL(2, capiMapEasing(MoveEasing::kEaseIn, table));
    TEST_ASSERT_EQUAL(3, capiMapEasing(MoveEasing::kEaseOut, table));
    TEST_ASSERT_EQUAL(4, capiMapEasing(MoveEasing::kEaseInOut, table));
    TEST_ASSERT_EQUAL(5, capiMapEasing(MoveEasing::kBounceOut, table));
    TEST_ASSERT_EQUAL(1, capiMapEasing(static_cast<MoveEasing>(99), table));
}

// ---- idle auto-relax timing ---------------------------------------------------

static void test_idle_release_arms_pushes_and_wraps()
{
    // Disarmed with stale currentReleaseAt=0 past 24.8 days: must still arm.
    TEST_ASSERT_EQUAL_UINT32(0x80000100u + 150u + 400u,
                             capiNextIdleReleaseAt(0x80000100u, 150u, 400u, false, 0u));

    // Armed with an earlier deadline: pushes forward.
    TEST_ASSERT_EQUAL_UINT32(2000u, capiNextIdleReleaseAt(1000u, 600u, 400u, true, 1500u));

    // Armed with a later deadline: preserves the later one.
    TEST_ASSERT_EQUAL_UINT32(2500u, capiNextIdleReleaseAt(1000u, 150u, 400u, true, 2500u));

    // 32-bit millis() wraparound: 0xFFFFFF00 + 200 + 400 = 0x00000158 > 0xFFFFFF80 (signed delta > 0).
    TEST_ASSERT_EQUAL_UINT32(0x00000158u,
                             capiNextIdleReleaseAt(0xFFFFFF00u, 200u, 400u, true, 0xFFFFFF80u));

    // 32-bit millis() wraparound: earlier wrapped deadline must not replace later one.
    TEST_ASSERT_EQUAL_UINT32(0x00000200u,
                             capiNextIdleReleaseAt(0xFFFFFF00u, 100u, 400u, true, 0x00000200u));
}

int main(int, char**)
{
    UNITY_BEGIN();
    RUN_TEST(test_queue_move_stores_easing_and_duration);
    RUN_TEST(test_queue_move_refuses_estop_index_and_managed);
    RUN_TEST(test_queue_moves_only_sets_masked_servos);
    RUN_TEST(test_queue_moves_percent_handles_mixed_polarity_and_live_ends);
    RUN_TEST(test_queue_moves_percent_opposite_directions_and_after_set);
    RUN_TEST(test_queue_moves_microseconds_target);
    RUN_TEST(test_queue_moves_rejections_are_atomic);
    RUN_TEST(test_queue_home_skips_managed_and_checks_estop);
    RUN_TEST(test_wire_moves_and_move_with_easing);
    RUN_TEST(test_easing_mapping_covers_all_values);
    RUN_TEST(test_idle_release_arms_pushes_and_wraps);
    return UNITY_END();
}
