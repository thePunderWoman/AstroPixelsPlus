//-----------------------------------------------------------------------------------------------
// DomePieTrigger — direct, analog control of the pie panels ("DM:PIEPCT<0-100>").
//
// Hardware-free so it can be unit tested natively (test/test_dome_pie_trigger).
//
// Not a sequence: a controller's analog trigger streams a percentage, and the pie panels
// follow it. The command handler calls set(); domeService() (DomeSequences.h) calls
// takeUpdate() when no sequence is running and moves the pies. Any sequence, STOP, RESET
// or ESTOP calls cancel(): it owns the pies from then on, until the next trigger value.
//-----------------------------------------------------------------------------------------------

#pragma once

#include <stdint.h>

class DomePieTrigger
{
public:
    // Parses the argument of DM:PIEPCT: 1 to 3 decimal digits and nothing else.
    // Values above 100 are clamped to 100. Returns false (pct untouched) on bad input.
    static bool parsePercent(const char* s, uint8_t& pct)
    {
        if (s == nullptr)
            return false;
        unsigned value = 0;
        uint8_t digits = 0;
        for (; *s != '\0'; s++, digits++)
        {
            if (*s < '0' || *s > '9' || digits == 3)
                return false;
            value = value * 10 + (unsigned)(*s - '0');
        }
        if (digits == 0)
            return false;
        pct = (uint8_t)(value > 100 ? 100 : value);
        return true;
    }

    // Pulse width for pct percent of the way from closedPulse to openPulse.
    static uint16_t pulseFor(uint8_t pct, uint16_t closedPulse, uint16_t openPulse)
    {
        if (pct > 100)
            pct = 100;
        int32_t range = (int32_t)openPulse - (int32_t)closedPulse;
        return (uint16_t)((int32_t)closedPulse + range * pct / 100);
    }

    // Move time for travelling from one percentage to another, so the panels move at
    // a steady speed however big the jump is: fullTravelMs for 0 to 100, never less
    // than minMs.
    static uint32_t moveTimeFor(uint8_t fromPct, uint8_t toPct, uint32_t fullTravelMs, uint32_t minMs)
    {
        uint32_t delta = (fromPct > toPct) ? (uint32_t)(fromPct - toPct) : (uint32_t)(toPct - fromPct);
        if (delta > 100)
            delta = 100;
        uint32_t ms = fullTravelMs * delta / 100;
        return (ms < minMs) ? minMs : ms;
    }

    // ---- Command side ------------------------------------------------------

    // Record the newest trigger position. Only the latest value is kept.
    void set(uint8_t pct)
    {
        fTarget = (pct > 100) ? 100 : pct;
        fDirty = true;
    }

    // Something else (a sequence, STOP, RESET, ESTOP) takes over the pies. Drops any
    // unapplied value; the pies are assumed to end up closed.
    void cancel()
    {
        fDirty = false;
        fHeld = false;
        fApplied = 0;
    }

    // ---- Runner side -------------------------------------------------------

    // True when set() has a value that takeUpdate() has not handed out yet.
    bool pending() const { return fDirty; }

    // True while the trigger holds the pies open (last applied value above 0).
    // The pies must not be released (unpowered) while this is true.
    bool held() const { return fHeld; }

    // The last value handed out by takeUpdate() (0 after cancel()).
    uint8_t applied() const { return fApplied; }

    // Hands out the newest value, if there is one, and marks it applied.
    bool takeUpdate(uint8_t& pct)
    {
        if (!fDirty)
            return false;
        fDirty = false;
        pct = fTarget;
        fApplied = pct;
        fHeld = (pct > 0);
        return true;
    }

private:
    // set() can arrive from another core (web console), so keep these volatile.
    volatile uint8_t fTarget = 0;
    volatile bool fDirty = false;
    volatile bool fHeld = false;
    volatile uint8_t fApplied = 0;
};
