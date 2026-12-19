#include <unity.h>
#include <string.h>
#include <string>
#include <vector>

#include "CapiLineServer.h"
#include "CapiWifiAp.h"
#include "capabilities/checksum.h"
#include "capabilities/reply.h"

using namespace capabilities;

class FakeWifiApBackend : public CapiWifiApBackend
{
public:
    bool active = false;
    bool otaInProgress = false;
    bool failStart = false;
    uint32_t startCalls = 0;
    uint32_t stopCalls = 0;
    std::string ssid = "AstroPixels";
    std::string ip = "192.168.4.1";

    bool isApActive() const override { return active; }
    bool isOtaInProgress() const override { return otaInProgress; }

    void readConfiguredSsid(char* out, size_t capacity) const override
    {
        if (capacity == 0)
            return;
        size_t n = ssid.size() < capacity - 1 ? ssid.size() : capacity - 1;
        memcpy(out, ssid.data(), n);
        out[n] = '\0';
    }

    void readActiveIp(char* out, size_t capacity) const override
    {
        if (capacity == 0)
            return;
        size_t n = ip.size() < capacity - 1 ? ip.size() : capacity - 1;
        memcpy(out, ip.data(), n);
        out[n] = '\0';
    }

    bool startAp() override
    {
        startCalls++;
        if (failStart)
            return false;
        active = true;
        return true;
    }

    void stopAp() override
    {
        stopCalls++;
        active = false;
    }
};

class RecordingSink : public CapiLineSink
{
public:
    void writeLine(const char* line, size_t size) override { lines.push_back(std::string(line, size)); }
    std::vector<std::string> lines;
};

static const BoardDescription kDescription = {
    "ASTRO", "AstroPixels Dome", "ESP32", "1.0+gabc1234", "2026-12-19", "Test board.",
    kOtaFlag | kWifiApFlag, "DM:"
};

static uint16_t fixedDelay() { return 0; }

static FakeWifiApBackend* backend;
static CapiWifiApHandler* handler;
static Board* board;
static RecordingSink* sink;
static CapiLineServer* server;

void setUp()
{
    backend = new FakeWifiApBackend();
    handler = new CapiWifiApHandler(*backend);
    board = new Board(kDescription, nullptr, nullptr, 7);
    board->setWifiApHandler(handler);
    sink = new RecordingSink();
    server = new CapiLineServer(*board, *sink, fixedDelay);
}

void tearDown()
{
    delete server;
    delete sink;
    delete board;
    delete handler;
    delete backend;
}

static void send(const char* line)
{
    sink->lines.clear();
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

static void test_discovery_reports_wifiap_v2_once_without_v1_flag()
{
    send("CAPI,ASTRO,CAPS?");
    int wifiApV2Count = 0;
    int wifiApV1Count = 0;
    int otaCount = 0;
    for (size_t i = 0; i < sink->lines.size(); i++)
    {
        assertChecksumValid(sink->lines[i]);
        if (startsWith(sink->lines[i], "CAPI,ASTRO,CAPS,CAP,WIFIAP,2*"))
            wifiApV2Count++;
        if (startsWith(sink->lines[i], "CAPI,ASTRO,CAPS,CAP,WIFIAP,1*"))
            wifiApV1Count++;
        if (startsWith(sink->lines[i], "CAPI,ASTRO,CAPS,CAP,OTA,1*"))
            otaCount++;
    }
    TEST_ASSERT_EQUAL(1, wifiApV2Count);
    TEST_ASSERT_EQUAL(0, wifiApV1Count);
    TEST_ASSERT_EQUAL(1, otaCount);
}

static void test_status_when_off_reports_ssid_and_empty_ip()
{
    backend->active = false;
    backend->ip = "192.168.4.1";  // stale IP must be suppressed while off
    send("CAPI,ASTRO,WIFIAP,STATUS?");
    TEST_ASSERT_EQUAL(2, sink->lines.size());
    TEST_ASSERT_TRUE_MESSAGE(startsWith(sink->lines[0], "CAPI,ASTRO,WIFIAP,STAT,off,AstroPixels,*"),
                             sink->lines[0].c_str());
    TEST_ASSERT_TRUE_MESSAGE(startsWith(sink->lines[1], "CAPI,ASTRO,WIFIAP,END*"), sink->lines[1].c_str());
    assertChecksumValid(sink->lines[0]);
    assertChecksumValid(sink->lines[1]);
}

static void test_on_off_are_runtime_only_and_idempotent()
{
    TEST_ASSERT_EQUAL_UINT16(7, board->configRev());
    TEST_ASSERT_FALSE(board->dirty());

    send("CAPI,ASTRO,WIFIAP,ON");
    TEST_ASSERT_EQUAL(1, sink->lines.size());
    TEST_ASSERT_TRUE_MESSAGE(startsWith(sink->lines[0], "CAPI,ASTRO,WIFIAP,OK,ON,-*"), sink->lines[0].c_str());
    assertChecksumValid(sink->lines[0]);
    TEST_ASSERT_EQUAL_UINT32(1, backend->startCalls);
    TEST_ASSERT_TRUE(backend->active);
    TEST_ASSERT_EQUAL_UINT16(7, board->configRev());
    TEST_ASSERT_FALSE(board->dirty());

    // Repeating ON is idempotent.
    send("CAPI,ASTRO,WIFIAP,ON");
    TEST_ASSERT_TRUE_MESSAGE(startsWith(sink->lines[0], "CAPI,ASTRO,WIFIAP,OK,ON,-*"), sink->lines[0].c_str());
    TEST_ASSERT_EQUAL_UINT32(1, backend->startCalls);

    send("CAPI,ASTRO,WIFIAP,STATUS?");
    TEST_ASSERT_EQUAL(2, sink->lines.size());
    TEST_ASSERT_TRUE_MESSAGE(startsWith(sink->lines[0], "CAPI,ASTRO,WIFIAP,STAT,on,AstroPixels,192.168.4.1*"),
                             sink->lines[0].c_str());
    assertChecksumValid(sink->lines[0]);

    send("CAPI,ASTRO,WIFIAP,OFF");
    TEST_ASSERT_EQUAL(1, sink->lines.size());
    TEST_ASSERT_TRUE_MESSAGE(startsWith(sink->lines[0], "CAPI,ASTRO,WIFIAP,OK,OFF,-*"), sink->lines[0].c_str());
    assertChecksumValid(sink->lines[0]);
    TEST_ASSERT_EQUAL_UINT32(1, backend->stopCalls);
    TEST_ASSERT_FALSE(backend->active);
    TEST_ASSERT_EQUAL_UINT16(7, board->configRev());
    TEST_ASSERT_FALSE(board->dirty());

    // Repeating OFF is idempotent.
    send("CAPI,ASTRO,WIFIAP,OFF");
    TEST_ASSERT_TRUE_MESSAGE(startsWith(sink->lines[0], "CAPI,ASTRO,WIFIAP,OK,OFF,-*"), sink->lines[0].c_str());
    TEST_ASSERT_EQUAL_UINT32(1, backend->stopCalls);

    send("CAPI,ASTRO,WIFIAP,STATUS?");
    TEST_ASSERT_TRUE_MESSAGE(startsWith(sink->lines[0], "CAPI,ASTRO,WIFIAP,STAT,off,AstroPixels,*"),
                             sink->lines[0].c_str());
}

static void test_repeated_on_off_cycles()
{
    for (uint32_t cycle = 1; cycle <= 3; cycle++)
    {
        send("CAPI,ASTRO,WIFIAP,ON");
        TEST_ASSERT_TRUE_MESSAGE(startsWith(sink->lines[0], "CAPI,ASTRO,WIFIAP,OK,ON,-*"), sink->lines[0].c_str());
        TEST_ASSERT_TRUE(backend->active);
        TEST_ASSERT_EQUAL_UINT32(cycle, backend->startCalls);

        send("CAPI,ASTRO,WIFIAP,OFF");
        TEST_ASSERT_TRUE_MESSAGE(startsWith(sink->lines[0], "CAPI,ASTRO,WIFIAP,OK,OFF,-*"), sink->lines[0].c_str());
        TEST_ASSERT_FALSE(backend->active);
        TEST_ASSERT_EQUAL_UINT32(cycle, backend->stopCalls);
    }
}

static void test_start_failure_returns_unknown_and_stays_off()
{
    backend->failStart = true;
    send("CAPI,ASTRO,WIFIAP,ON");
    TEST_ASSERT_EQUAL(1, sink->lines.size());
    TEST_ASSERT_TRUE_MESSAGE(startsWith(sink->lines[0], "CAPI,ASTRO,WIFIAP,ERR,ON,-,unknown*"),
                             sink->lines[0].c_str());
    assertChecksumValid(sink->lines[0]);
    TEST_ASSERT_FALSE(backend->active);
}

static void test_off_refused_during_ota_upload()
{
    backend->active = true;
    backend->otaInProgress = true;
    send("CAPI,ASTRO,WIFIAP,OFF");
    TEST_ASSERT_EQUAL(1, sink->lines.size());
    TEST_ASSERT_TRUE_MESSAGE(startsWith(sink->lines[0], "CAPI,ASTRO,WIFIAP,ERR,OFF,-,readonly*"),
                             sink->lines[0].c_str());
    assertChecksumValid(sink->lines[0]);
    TEST_ASSERT_EQUAL_UINT32(0, backend->stopCalls);
    TEST_ASSERT_TRUE(backend->active);
}

static void test_ssid_and_ip_are_sanitized_and_round_trip()
{
    backend->active = true;
    backend->ssid = "Astro,Pixels\n123456789012345678901234567890";
    backend->ip = "192.168.4.1,\x07";
    send("CAPI,ASTRO,WIFIAP,STATUS?");
    TEST_ASSERT_EQUAL(2, sink->lines.size());
    assertChecksumValid(sink->lines[0]);

    Reply parsed;
    TEST_ASSERT_TRUE_MESSAGE(parseReply(sink->lines[0].c_str(), sink->lines[0].size(), parsed),
                             sink->lines[0].c_str());
    TEST_ASSERT_EQUAL((int)WifiApState::kOn, (int)parsed.wifiAp.state);
    TEST_ASSERT_TRUE(parsed.wifiAp.ssid.size <= kMaxWifiApSsidLength);
    TEST_ASSERT_FALSE(parsed.wifiAp.ssid.contains(','));
    TEST_ASSERT_TRUE(parsed.wifiAp.ip.equals("192.168.4.1"));
}

int main(int, char**)
{
    UNITY_BEGIN();
    RUN_TEST(test_discovery_reports_wifiap_v2_once_without_v1_flag);
    RUN_TEST(test_status_when_off_reports_ssid_and_empty_ip);
    RUN_TEST(test_on_off_are_runtime_only_and_idempotent);
    RUN_TEST(test_repeated_on_off_cycles);
    RUN_TEST(test_start_failure_returns_unknown_and_stays_off);
    RUN_TEST(test_off_refused_during_ota_upload);
    RUN_TEST(test_ssid_and_ip_are_sanitized_and_round_trip);
    return UNITY_END();
}
