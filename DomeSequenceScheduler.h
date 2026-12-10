//-----------------------------------------------------------------------------------------------
// DomeSequenceScheduler — decides which dome sequence runs next ("newest command wins").
//
// Hardware-free so it can be unit tested natively (test/test_dome_scheduler).
//
// Command handlers call request()/requestStop(); they never run a sequence themselves.
// The runner (domeService() in DomeSequences.h, called from mainLoop()) asks next() what
// to do, runs it, and reports back with finished(). While a sequence runs, a newer request
// sets cancelRequested(); the sequence's wait/move helpers poll it and unwind early, the
// runner then performs a cleanup, and only after that starts the newest request.
//-----------------------------------------------------------------------------------------------

#pragma once

class DomeSequenceScheduler
{
public:
    typedef void (*Sequence)();

    enum StepKind
    {
        kIdle,      // nothing to do
        kRun,       // run step.sequence, then call finished()
        kCleanup    // put the dome back to rest (a sequence was cancelled, or STOP was sent)
    };

    struct Step
    {
        StepKind kind;
        Sequence sequence;
    };

    // ---- Command side ------------------------------------------------------

    // Queue seq to run next, cancelling whatever is running. A newer request
    // replaces an older one that has not started yet.
    void request(Sequence seq)
    {
        fPending = seq;
        fStopRequested = false;
        if (fRunning)
            fCancel = true;
    }

    // Cancel whatever is running and clean up, without starting anything new.
    void requestStop()
    {
        fPending = nullptr;
        fStopRequested = true;
        if (fRunning)
            fCancel = true;
    }

    // Something outside the scheduler (the pie trigger) is taking over: cancel whatever
    // is running and drop a queued request. Unlike requestStop(), an idle dome is left
    // alone: cleanup only follows if a sequence was actually cancelled.
    void preempt()
    {
        fPending = nullptr;
        if (fRunning)
            fCancel = true;
    }

    // Forget queued work and any cleanup still owed. Used by ESTOP, which freezes
    // servos in place: the running sequence unwinds on the ESTOP latch itself, and
    // no cleanup may move panels afterwards.
    void abandon()
    {
        fPending = nullptr;
        fStopRequested = false;
        fCleanupNeeded = false;
        fCancel = false;
    }

    // ---- Runner side -------------------------------------------------------

    // True while the running sequence should unwind as fast as it can.
    bool cancelRequested() const { return fCancel; }

    bool running() const { return fRunning; }

    Step next()
    {
        if (fRunning)
            return Step { kIdle, nullptr };   // finished() has not been called yet

        if (fCleanupNeeded || fStopRequested)
        {
            fCleanupNeeded = false;
            fStopRequested = false;
            return Step { kCleanup, nullptr };
        }
        if (fPending != nullptr)
        {
            Sequence seq = fPending;
            fPending = nullptr;
            fCancel = false;
            fRunning = true;
            return Step { kRun, seq };
        }
        return Step { kIdle, nullptr };
    }

    // The sequence returned by the last kRun step has returned.
    void finished()
    {
        if (fCancel)
            fCleanupNeeded = true;
        fCancel = false;
        fRunning = false;
    }

private:
    // Requests can arrive from another core (web console), so keep these volatile.
    Sequence volatile fPending = nullptr;
    volatile bool fStopRequested = false;
    volatile bool fCancel = false;
    volatile bool fRunning = false;
    volatile bool fCleanupNeeded = false;
};
