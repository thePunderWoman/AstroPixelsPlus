//-----------------------------------------------------------------------------------------------
// CapiServoMoves — pending CAPI servo moves, easing mapping, and idle auto-relax timing.
//
// Hardware-free so it can be unit tested natively (test/test_capi_servo_moves).
// DomeCapi.h queues MOVE/MOVES/HOME here, preempts the dome once per accepted command,
// and drains the queue in one tight loop when the dome is idle.
//-----------------------------------------------------------------------------------------------
#pragma once

#include <stdint.h>

#include "CapiServoTable.h"
#include "capabilities/board.h"

// How long after the longest CAPI move completes before idle panels are released.
static const uint32_t kCapiIdleReleaseSettleMs = 400;

// A MOVE, MOVES entry, or HOME waiting for the dome to be idle.
struct CapiPendingMove
{
    bool pending;
    uint16_t us;
    bool hasMs;
    uint16_t ms;
    capabilities::MoveEasing easing;
};

template <typename T>
struct CapiEasingTable
{
    T linear;
    T easeIn;
    T easeOut;
    T easeInOut;
    T bounceOut;
};

template <typename T>
static inline T capiMapEasing(capabilities::MoveEasing easing, const CapiEasingTable<T>& table)
{
    switch (easing)
    {
        case capabilities::MoveEasing::kEaseIn:
            return table.easeIn;
        case capabilities::MoveEasing::kEaseOut:
            return table.easeOut;
        case capabilities::MoveEasing::kEaseInOut:
            return table.easeInOut;
        case capabilities::MoveEasing::kBounceOut:
            return table.bounceOut;
        case capabilities::MoveEasing::kLinear:
        default:
            return table.linear;
    }
}

// Returns the next idle-release deadline after scheduling moves of up to `longestMs`.
// Always arms `nowMs + longestMs + settleMs` when not already armed; when already armed,
// pushes the deadline forward only if the new deadline is later (rollover-safe).
static inline uint32_t capiNextIdleReleaseAt(uint32_t nowMs, uint32_t longestMs, uint32_t settleMs,
                                             bool alreadyArmed, uint32_t currentReleaseAt)
{
    uint32_t releaseAt = nowMs + longestMs + settleMs;
    if (!alreadyArmed || static_cast<int32_t>(releaseAt - currentReleaseAt) > 0)
        return releaseAt;
    return currentReleaseAt;
}

template <uint8_t N>
class CapiServoMoveQueue
{
public:
    CapiServoMoveQueue()
    {
        clearAll();
    }

    bool isPending(uint8_t index) const
    {
        return index < N && fMoves[index].pending;
    }

    bool anyPending() const
    {
        for (uint8_t i = 0; i < N; i++)
        {
            if (fMoves[i].pending)
                return true;
        }
        return false;
    }

    const CapiPendingMove& pending(uint8_t index) const
    {
        return fMoves[index];
    }

    bool take(uint8_t index, CapiPendingMove& out)
    {
        if (index >= N || !fMoves[index].pending)
            return false;
        out = fMoves[index];
        fMoves[index].pending = false;
        return true;
    }

    void clear(uint8_t index)
    {
        if (index < N)
            fMoves[index].pending = false;
    }

    void clearAll()
    {
        for (uint8_t i = 0; i < N; i++)
            fMoves[i] = CapiPendingMove { false, 0, false, 0, capabilities::MoveEasing::kLinear };
    }

    capabilities::Result queueMove(uint8_t index, const capabilities::ServoMove& move,
                                   const CapiServoTable<N>& table, bool eStopActive)
    {
        using capabilities::ErrorReason;
        using capabilities::Result;
        if (eStopActive)
            return Result::failure(ErrorReason::kStopped);
        if (index >= N)
            return Result::failure(ErrorReason::kIndex);
        if (table.info(index).managed)
            return Result::failure(ErrorReason::kManaged);
        uint16_t targetUs = move.percent ? table.pulseForPercent(index, move.percentValue) : move.us;
        fMoves[index] = CapiPendingMove { true, targetUs, move.hasMs, move.ms, move.easing };
        return Result::success();
    }

    capabilities::Result queueMoves(uint32_t mask, const capabilities::ServoMove& move,
                                    const CapiServoTable<N>& table, bool eStopActive)
    {
        using capabilities::ErrorReason;
        using capabilities::Result;
        if (eStopActive)
            return Result::failure(ErrorReason::kStopped);
        if (mask == 0)
            return Result::failure(ErrorReason::kRange);
        const uint32_t validMask = (N >= 32)
            ? 0xFFFFFFFFu
            : ((static_cast<uint32_t>(1) << (N < 32 ? N : 0)) - 1u);
        if ((mask & ~validMask) != 0)
            return Result::failure(ErrorReason::kIndex);

        const uint8_t limit = (N < 32) ? N : 32;
        for (uint8_t i = 0; i < limit; i++)
        {
            if ((mask & (static_cast<uint32_t>(1) << i)) != 0 && table.info(i).managed)
                return Result::failure(ErrorReason::kManaged);
        }
        for (uint8_t i = 0; i < limit; i++)
        {
            if ((mask & (static_cast<uint32_t>(1) << i)) == 0)
                continue;
            uint16_t targetUs = move.percent ? table.pulseForPercent(i, move.percentValue) : move.us;
            fMoves[i] = CapiPendingMove { true, targetUs, move.hasMs, move.ms, move.easing };
        }
        return Result::success();
    }

    capabilities::Result queueHome(const CapiServoTable<N>& table, bool eStopActive)
    {
        using capabilities::ErrorReason;
        using capabilities::Result;
        if (eStopActive)
            return Result::failure(ErrorReason::kStopped);
        for (uint8_t i = 0; i < N; i++)
        {
            if (!table.info(i).managed)
                fMoves[i] = CapiPendingMove { true, table.settings(i).closedUs, false, 0,
                                              capabilities::MoveEasing::kLinear };
        }
        return Result::success();
    }

private:
    CapiPendingMove fMoves[N];
};
