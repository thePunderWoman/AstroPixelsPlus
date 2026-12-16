// Checks every entry of the dome's CAPI servo and command tables against the spec's
// field limits (docs/model.md), so a bad entry can't produce a malformed reply line.
#include <unity.h>
#include <string.h>

#include "DomeCapiTables.h"
#include "capabilities/text.h"

using namespace capabilities;

#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

void setUp() {}
void tearDown() {}

static void test_servo_entries_are_valid()
{
    TEST_ASSERT_EQUAL(19, COUNT(capiServoInfo));  // servoSettings[] in AstroPixelsPlus.ino
    for (size_t i = 0; i < COUNT(capiServoInfo); i++)
    {
        const CapiServoInfo& s = capiServoInfo[i];
        TEST_ASSERT_TRUE_MESSAGE(isValidChannel(Span::of(s.channel)), s.channel);
        TEST_ASSERT_TRUE_MESSAGE(isValidGroup(Span::of(s.group)), s.group);
        TEST_ASSERT_TRUE_MESSAGE(isValidLabel(Span::of(s.label)), s.label);
        TEST_ASSERT_FALSE_MESSAGE(s.managed && s.panel, s.label);
    }
}

static void test_channels_are_unique()
{
    for (size_t i = 0; i < COUNT(capiServoInfo); i++)
        for (size_t j = i + 1; j < COUNT(capiServoInfo); j++)
            TEST_ASSERT_TRUE_MESSAGE(strcmp(capiServoInfo[i].channel, capiServoInfo[j].channel) != 0,
                                     capiServoInfo[i].channel);
}

static void test_holos_are_managed_and_panels_are_not()
{
    for (size_t i = 0; i < COUNT(capiServoInfo); i++)
    {
        bool holo = strcmp(capiServoInfo[i].group, CAPI_GROUP_HOLOS) == 0;
        TEST_ASSERT_EQUAL_MESSAGE(holo, capiServoInfo[i].managed, capiServoInfo[i].label);
        TEST_ASSERT_EQUAL_MESSAGE(!holo, capiServoInfo[i].panel, capiServoInfo[i].label);
    }
}

// CAPS,PREFIX lines: at most kMaxPrefixes, each 1-8 printable characters with no comma.
static void test_command_prefixes_are_valid()
{
    const char* p = CAPI_COMMAND_PREFIXES;
    uint8_t count = 0;
    while (*p)
    {
        const char* end = strchr(p, ' ');
        size_t len = end ? (size_t)(end - p) : strlen(p);
        Span prefix = Span::of(p, len);
        TEST_ASSERT_TRUE(isValidText(prefix, 1, kMaxPrefixLength));
        TEST_ASSERT_FALSE(prefix.contains(','));
        count++;
        p += len;
        if (*p == ' ')
            p++;
    }
    TEST_ASSERT_EQUAL_UINT8(6, count);
    TEST_ASSERT_TRUE(count <= kMaxPrefixes);
}

static void test_command_entries_are_valid()
{
    TEST_ASSERT_TRUE(COUNT(capiCommandInfo) <= kMaxIndex + 1);
    for (size_t i = 0; i < COUNT(capiCommandInfo); i++)
    {
        const CapiCommandInfo& c = capiCommandInfo[i];
        Span command = Span::of(c.command);
        TEST_ASSERT_TRUE_MESSAGE(isValidText(command, 1, kMaxCommandLength), c.command);
        TEST_ASSERT_FALSE_MESSAGE(command.contains(','), c.command);
        TEST_ASSERT_TRUE_MESSAGE(isValidText(Span::of(c.description), 0, kMaxDescriptionLength), c.description);
    }
}

static void test_commands_are_unique()
{
    for (size_t i = 0; i < COUNT(capiCommandInfo); i++)
        for (size_t j = i + 1; j < COUNT(capiCommandInfo); j++)
            TEST_ASSERT_TRUE_MESSAGE(strcmp(capiCommandInfo[i].command, capiCommandInfo[j].command) != 0,
                                     capiCommandInfo[i].command);
}

int main(int, char**)
{
    UNITY_BEGIN();
    RUN_TEST(test_servo_entries_are_valid);
    RUN_TEST(test_channels_are_unique);
    RUN_TEST(test_holos_are_managed_and_panels_are_not);
    RUN_TEST(test_command_prefixes_are_valid);
    RUN_TEST(test_command_entries_are_valid);
    RUN_TEST(test_commands_are_unique);
    return UNITY_END();
}
