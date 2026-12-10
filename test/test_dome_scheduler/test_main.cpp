#include <unity.h>
#include "DomeSequenceScheduler.h"

static void seqA() {}
static void seqB() {}
static void seqC() {}

typedef DomeSequenceScheduler S;

static S sched;

void setUp() { sched = S(); }
void tearDown() {}

static void assertRun(S::Sequence expected)
{
    S::Step step = sched.next();
    TEST_ASSERT_EQUAL(S::kRun, step.kind);
    TEST_ASSERT_TRUE(step.sequence == expected);
}

static void assertKind(S::StepKind kind)
{
    TEST_ASSERT_EQUAL(kind, sched.next().kind);
}

static void test_idle_by_default()
{
    assertKind(S::kIdle);
}

static void test_request_when_idle_runs_without_cleanup()
{
    sched.request(seqA);
    assertRun(seqA);
    TEST_ASSERT_TRUE(sched.running());
    TEST_ASSERT_FALSE(sched.cancelRequested());
    sched.finished();
    TEST_ASSERT_FALSE(sched.running());
    assertKind(S::kIdle);
}

static void test_request_while_running_cancels_cleans_up_then_runs_new()
{
    sched.request(seqA);
    assertRun(seqA);

    sched.request(seqB);
    TEST_ASSERT_TRUE(sched.cancelRequested());
    assertKind(S::kIdle);           // nothing starts until A has unwound

    sched.finished();
    TEST_ASSERT_FALSE(sched.cancelRequested());
    assertKind(S::kCleanup);
    assertRun(seqB);
    TEST_ASSERT_FALSE(sched.cancelRequested());
    sched.finished();
    assertKind(S::kIdle);           // B completed normally: no cleanup
}

static void test_newest_queued_request_wins()
{
    sched.request(seqA);
    assertRun(seqA);
    sched.request(seqB);
    sched.request(seqC);
    sched.finished();
    assertKind(S::kCleanup);
    assertRun(seqC);
}

static void test_requests_before_start_replace_each_other()
{
    sched.request(seqA);
    sched.request(seqB);
    assertRun(seqB);
}

static void test_stop_while_running_cleans_up_once_and_runs_nothing()
{
    sched.request(seqA);
    assertRun(seqA);
    sched.requestStop();
    TEST_ASSERT_TRUE(sched.cancelRequested());
    sched.finished();
    assertKind(S::kCleanup);
    assertKind(S::kIdle);
}

static void test_stop_when_idle_still_cleans_up()
{
    sched.requestStop();
    assertKind(S::kCleanup);
    assertKind(S::kIdle);
}

static void test_stop_drops_queued_request()
{
    sched.request(seqA);
    assertRun(seqA);
    sched.request(seqB);
    sched.requestStop();
    sched.finished();
    assertKind(S::kCleanup);
    assertKind(S::kIdle);
}

static void test_request_after_stop_overrides_it()
{
    sched.request(seqA);
    assertRun(seqA);
    sched.requestStop();
    sched.request(seqB);
    sched.finished();
    assertKind(S::kCleanup);
    assertRun(seqB);
}

static void test_abandon_drops_queue_and_owed_cleanup()
{
    sched.request(seqA);
    assertRun(seqA);
    sched.request(seqB);            // would normally cancel A and clean up
    sched.abandon();                // ESTOP: freeze in place, nothing else
    TEST_ASSERT_FALSE(sched.cancelRequested());
    sched.finished();
    assertKind(S::kIdle);
}

static void test_request_after_abandon_runs()
{
    sched.request(seqA);
    assertRun(seqA);
    sched.abandon();
    sched.finished();
    sched.request(seqB);            // e.g. DM:RESET after ESTOP
    assertRun(seqB);
}

static void test_nothing_starts_until_running_sequence_finishes()
{
    sched.request(seqA);
    assertRun(seqA);
    sched.request(seqB);
    assertKind(S::kIdle);
    assertKind(S::kIdle);
    TEST_ASSERT_TRUE(sched.running());
    sched.finished();
    assertKind(S::kCleanup);
}

static void test_preempt_when_idle_does_nothing()
{
    sched.preempt();
    TEST_ASSERT_FALSE(sched.cancelRequested());
    assertKind(S::kIdle);           // no cleanup: an idle dome is left alone
}

static void test_preempt_while_running_cancels_and_cleans_up_only()
{
    sched.request(seqA);
    assertRun(seqA);
    sched.preempt();
    TEST_ASSERT_TRUE(sched.cancelRequested());
    sched.finished();
    assertKind(S::kCleanup);
    assertKind(S::kIdle);           // nothing new starts
}

static void test_preempt_drops_queued_request()
{
    sched.request(seqA);
    sched.preempt();
    assertKind(S::kIdle);
}

static void test_preempt_keeps_owed_stop_cleanup()
{
    sched.requestStop();
    sched.preempt();
    assertKind(S::kCleanup);
}

static void test_request_after_preempt_runs()
{
    sched.preempt();
    sched.request(seqC);
    assertRun(seqC);
}

int main(int, char**)
{
    UNITY_BEGIN();
    RUN_TEST(test_idle_by_default);
    RUN_TEST(test_request_when_idle_runs_without_cleanup);
    RUN_TEST(test_request_while_running_cancels_cleans_up_then_runs_new);
    RUN_TEST(test_newest_queued_request_wins);
    RUN_TEST(test_requests_before_start_replace_each_other);
    RUN_TEST(test_stop_while_running_cleans_up_once_and_runs_nothing);
    RUN_TEST(test_stop_when_idle_still_cleans_up);
    RUN_TEST(test_stop_drops_queued_request);
    RUN_TEST(test_request_after_stop_overrides_it);
    RUN_TEST(test_abandon_drops_queue_and_owed_cleanup);
    RUN_TEST(test_request_after_abandon_runs);
    RUN_TEST(test_nothing_starts_until_running_sequence_finishes);
    RUN_TEST(test_preempt_when_idle_does_nothing);
    RUN_TEST(test_preempt_while_running_cancels_and_cleans_up_only);
    RUN_TEST(test_preempt_drops_queued_request);
    RUN_TEST(test_preempt_keeps_owed_stop_cleanup);
    RUN_TEST(test_request_after_preempt_runs);
    return UNITY_END();
}
