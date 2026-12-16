//-----------------------------------------------------------------------------------------------
// Dome Panel Servo Sequences — AstroPixelsPlus (ESP32 / PCA9685)
//
// Ported from DomeSequences.cpp (VarSpeedServo / Arduino Pro Mini)
// Jessica Janiuk (thePunderWoman) 1-2023, ported 2026
//
// Receives commands on COMMAND_SERIAL (Serial2, defined in AstroPixelsPlus.ino)
// with prefix "DM:" — e.g. "DM:PIES\r".
//
// Servo motion uses ServoDispatchPCA9685 (servoDispatch global from .ino).
// Panel indices below map 1-to-1 to the servoSettings[] array in the .ino.
//
// The newest command wins. DM: handlers never run a sequence themselves: they
// ask domeScheduler for it, and domeService() (called from mainLoop()) runs it.
// A command that arrives while a sequence is running cancels it: the wait and
// move helpers see domeShouldAbort() and unwind, domeAbortCleanup() closes the
// panels, resets holos/logics/PSIs and sends BD:STOP, and then the new sequence
// starts. DM:STOP does the cancel and cleanup without starting anything.
//
// DM:ESTOP stops every panel servo where it is, mid-sequence if necessary, and
// latches out all other panel motion until DM:RESET is received. No cleanup
// runs after an ESTOP. The panels are not held there under power: see
// domeFreezeAllServos(). COMMAND_SERIAL is also routed through
// DomeCommandSniffStream in setup() (see AstroPixelsPlus.ino) so the freeze
// happens the moment the bytes are read.
//
// DM:PIEPCT<0-100> and DM:WAVEPCT<0-100> are not sequences: they drive the four
// pie panels, or the Hello There wave panel (P1), directly to that percentage
// open, for an analog trigger (see DomePanelTrigger.h). They preempt a running
// sequence like any other command, and any later sequence, STOP, RESET or ESTOP
// takes the panels back from them.
//-----------------------------------------------------------------------------------------------

#pragma once

#include "DomeSequenceScheduler.h"
#include "DomePanelTrigger.h"

// =============================================================================
// Panel servo indices — these are servoSettings[] array positions, NOT pin numbers.
// =============================================================================
//   servoSettings[0]  door 4       → P4   (SMALL_PANEL  / PANEL_GROUP_4)
//   servoSettings[1]  door 3       → P3   (SMALL_PANEL  / PANEL_GROUP_3)
//   servoSettings[2]  door 2       → P2   (SMALL_PANEL  / PANEL_GROUP_2)
//   servoSettings[3]  door 1       → P1   (SMALL_PANEL  / PANEL_GROUP_1)
//   servoSettings[4]  door 5       → P7   (MEDIUM_PANEL / PANEL_GROUP_5)
//   servoSettings[5]  door 9       → P10  (BIG_PANEL    / PANEL_GROUP_6)
//   servoSettings[6]  mini door 2  → P11  (MINI_PANEL)
//   servoSettings[7]  mini PSI     → P13  (MINI_PANEL)
//   servoSettings[8]  pie panel 1  → PP1  (PIE_PANEL    / PANEL_GROUP_10)
//   servoSettings[9]  pie panel 2  → PP2  (PIE_PANEL    / PANEL_GROUP_9)
//   servoSettings[10] pie panel 3  → PP5  (PIE_PANEL    / PANEL_GROUP_8)
//   servoSettings[11] pie panel 4  → PP6  (PIE_PANEL    / PANEL_GROUP_7)
//   servoSettings[12] dome top     → (TOP_PIE_PANEL — not used in sequences below)

#define P4    0
#define P3    1
#define P2    2
#define P1    3
#define P7    4
#define P10   5
#define P11   6
#define P13   7
#define PP1   8
#define PP2   9
#define PP5  10
#define PP6  11

// =============================================================================
// Panel positions, in percent open: 0 is a servo's closed end and 100 its open end.
// The ends are each servo's own calibration, its servoDispatch start and end
// pulses: servoSettings[] by default, or what a client set through the
// Capabilities API (DomeCapi.h). Calibrate a panel there, not here.
// =============================================================================
#define DOME_PANEL_OPEN       100
#define DOME_PIE_PANEL_OPEN   100
#define DOME_PANEL_CLOSE      0
#define DOME_PANEL_75_OPEN    75
#define DOME_PANEL_50_OPEN    50
#define DOME_PANEL_25_OPEN    25
#define DOME_PIE_PANEL_FLUTTER 77  // Bloom's wiggle: just short of open

// =============================================================================
// Move-time constants (milliseconds). 
// Smaller = faster.  Tune to taste for your servos.
// =============================================================================
#define DOME_MOVE_SLOWSPEED    500   // deliberate/dramatic
#define DOME_MOVE_VLOWSPEED    350
#define DOME_MOVE_LOWSPEED     200
#define DOME_MOVE_SPEED        150   // normal open/close
#define DOME_MOVE_FASTSPEED    100   // burst/snap open
#define DOME_MOVE_OPENSPEED    100
#define DOME_MOVE_CLOSESPEED   100
#define DOME_MOVE_OVERLOAD     300   // intentionally very slow drift

// DM:PIEPCT / DM:WAVEPCT (analog trigger): time for a full 0→100% sweep, so the
// panels move at a steady speed however far the trigger jumps, and the shortest
// move time for the small steps a trigger streams.
#define DOME_PANEL_TRIGGER_FULL_TRAVEL_MS  DOME_MOVE_SPEED
#define DOME_PANEL_TRIGGER_MIN_MOVE_MS     20

// =============================================================================
// Panel open/close state (toggle tracking)
// =============================================================================
static bool dome_PiesOpen = false;
static bool dome_AllOpen  = false;
static bool dome_LowOpen  = false;

// Decides which sequence runs next: the newest DM: command wins. See
// DomeSequenceScheduler.h and domeService() below.
static DomeSequenceScheduler domeScheduler;

static const uint8_t domePieIndices[]  = { PP1, PP2, PP5, PP6 };
static const uint8_t domeWaveIndices[] = { P1 };  // the Hello There wave panel

static DomeTriggeredPanels domePieTrigger(domePieIndices, SizeOfArray(domePieIndices), &dome_PiesOpen);
static DomeTriggeredPanels domeWaveTrigger(domeWaveIndices, SizeOfArray(domeWaveIndices), nullptr);
// Panels driven directly by an analog trigger, applied by domeService().
static DomeTriggeredPanels* const domePanelTriggers[] = { &domePieTrigger, &domeWaveTrigger };

// A sequence, STOP, RESET or ESTOP takes every triggered panel back.
static void domeCancelPanelTriggers()
{
    for (uint8_t i = 0; i < SizeOfArray(domePanelTriggers); i++)
        domePanelTriggers[i]->trigger.cancel();
}

// Set by domeAbortCleanup(): once nothing else is queued and the panels have
// settled, domeService() releases every panel servo (servoDispatch.disable(),
// see domeFreezeAllServos()).
static bool dome_releasePanelsWhenIdle = false;

// ESTOP latch: freezes every panel servo in place and blocks all further panel
// motion until DM:RESET is received. Cleared only by domeResetAll().
static volatile bool dome_eStopActive = false;

// True while the running sequence must unwind as fast as it can: ESTOP, or a
// newer command has cancelled it. Every wait and move helper checks this.
static inline bool domeShouldAbort()
{
    return dome_eStopActive || domeScheduler.cancelRequested();
}

// =============================================================================
// Core helpers
// =============================================================================

// Pump the full ReelTwo event loop while waiting.
// This lets PCA9685 servo tweens animate smoothly during blocking sequences.
// Always pumps at least once (even when aborting) so serial commands keep
// being read instead of starving mid-sequence. Returns early on abort.
static void domeWaitTime(unsigned long ms)
{
    unsigned long end = millis() + ms;
    do {
        AnimatedEvent::process();
    } while (millis() < end && !domeShouldAbort());
}

// Write a BD: command to the body controller via COMMAND_SERIAL (Serial2), unconditionally.
static void domeWriteToBody(const char* cmd)
{
    COMMAND_SERIAL.print("BD:");
    COMMAND_SERIAL.print(cmd);
    COMMAND_SERIAL.print('\r');
}

// Send a command to the body from a sequence. Dropped while the sequence is
// unwinding, so a cancelled sequence doesn't fire e.g. its closing BD:HAPPY
// on its way out.
static void domeSendToBody(const char* cmd)
{
    if (!domeShouldAbort())
        domeWriteToBody(cmd);
}

// =============================================================================
// ESTOP — emergency stop
// =============================================================================
// Stops every dome panel servo where it is and latches the board so no further
// panel motion is accepted until DM:RESET clears it (domeResetAll()).
//
// DM:ESTOP is recognized two ways:
//  1. The normal MARCDUINO_ACTION path below (DomeEStop). Sequences run from
//     domeService(), not from inside the AnimationPlayer, so this action also
//     runs while a sequence is mid-move (the sequence's waits pump the player).
//  2. domeEstopSniff(), fed every raw byte read from COMMAND_SERIAL via
//     DomeCommandSniffStream. A second, independent path: it sets
//     dome_eStopActive and freezes servos the moment the bytes are read, from
//     any call depth, without touching player state.
// =============================================================================
static const uint8_t domeAllPanelIndices[] = { PP1, PP2, PP5, PP6, P1, P2, P3, P4, P7, P10, P11, P13 };

// servoDispatch.disable() only clears the library's move state for a servo, so
// a move in progress stops where it is. It does not write to the PCA9685, and it
// neither holds the servo nor cuts its pulse:
//  - after a finished move the pulse is already off: ServoDispatchPCA9685 turns
//    a channel fully off as soon as its move ends;
//  - mid-move, the last pulse keeps going until the library's output auto-off
//    turns every channel off, about 500 ms after the last move started.
// So the servos are unpowered (no pulse) within about half a second either way.
static void domeFreezeAllServos()
{
    for (uint8_t i = 0; i < SizeOfArray(domeAllPanelIndices); i++)
        servoDispatch.disable(domeAllPanelIndices[i]);
}

static void domeTriggerEstop()
{
    if (dome_eStopActive)
        return; // already latched
    dome_eStopActive = true;
    domeScheduler.abandon();   // drop anything queued; no cleanup may move panels
    domeCancelPanelTriggers(); // and no trigger may move its panels either
    servoSequencer.stop();     // stop any DM:WAVE-style sequencer animation too
    domeFreezeAllServos();
    domeWriteToBody("ESTOP");
}

// Scans bytes read from COMMAND_SERIAL for the literal "DM:ESTOP\r" line, byte by
// byte, independent of the Marcduino command parser reading the same stream.
static void domeEstopSniff(char ch)
{
    static const char kPattern[] = "DM:ESTOP\r";
    static uint8_t matched = 0;
    if (ch == kPattern[matched])
    {
        if (kPattern[++matched] == '\0')
        {
            matched = 0;
            domeTriggerEstop();
        }
    }
    else
    {
        matched = (ch == kPattern[0]) ? 1 : 0;
    }
}

// Hands each byte read from COMMAND_SERIAL to the Capabilities API reader (DomeCapi.h).
static void capiFeedSerial2(char ch);

// Transparent Stream wrapper: passes every byte through to the real stream
// unchanged, while feeding a copy of each read byte to domeEstopSniff() and to
// the Capabilities API reader.
class DomeCommandSniffStream : public Stream
{
public:
    explicit DomeCommandSniffStream(Stream& upstream) : fUpstream(upstream) {}

    virtual int available() override { return fUpstream.available(); }
    virtual int peek() override { return fUpstream.peek(); }
    virtual size_t write(uint8_t b) override { return fUpstream.write(b); }

    virtual int read() override
    {
        int ch = fUpstream.read();
        if (ch != -1)
        {
            domeEstopSniff((char)ch);
            capiFeedSerial2((char)ch);
        }
        return ch;
    }

private:
    Stream& fUpstream;
};

// Wraps COMMAND_SERIAL (Serial2). AstroPixelsPlus.ino points marcduinoSerial at this
// instead of COMMAND_SERIAL directly, so every byte still reaches the normal Marcduino
// parser unchanged while also passing through domeEstopSniff().
static DomeCommandSniffStream domeEstopSniffStream(COMMAND_SERIAL);

// Servo idx's calibrated closed and open ends (DomeCapi.h). Read from the
// Capabilities API settings rather than servoDispatch, because the web Servo Tester
// briefly widens a servo's start and end there to 500-2500 µs while it moves it.
static void capiServoEnds(uint8_t idx, uint16_t& closedUs, uint16_t& openUs);

// The pulse width `pct` percent of the way from servo idx's closed end to its open end.
static inline uint16_t domePulse(uint8_t idx, uint8_t pct)
{
    uint16_t closedUs, openUs;
    capiServoEnds(idx, closedUs, openUs);
    return DomePanelTrigger::pulseFor(pct, closedUs, openUs);
}

// Moves servo idx to pct percent open (DOME_PANEL_OPEN, DOME_PANEL_CLOSE, ...).
static inline void domeMove(uint8_t idx, uint8_t pct, uint32_t moveMs, bool wait = false)
{
    if (domeShouldAbort())
        return;
    servoDispatch.moveToPulse(idx, moveMs, domePulse(idx, pct));
    if (wait) {
        // Blocking: move a servo and wait until it actually arrives.
        while (servoDispatch.isActive(idx) && !domeShouldAbort())
            AnimatedEvent::process();
    }
}

// =============================================================================
// Easing helpers — drive multiple servos with ServoDispatch easing methods.
// =============================================================================
static void domeEaseSineInOut(const uint8_t* idx, uint8_t count,
                              uint8_t /*fromPct*/, uint8_t toPct, unsigned int durationMs)
{
    if (domeShouldAbort())
        return;
    for (uint8_t i = 0; i < count; i++)
        servoDispatch.setServoEasingMethod(idx[i], Easing::SineEaseInOut);
    for (uint8_t i = 0; i < count; i++)
        servoDispatch.moveToPulse(idx[i], durationMs, domePulse(idx[i], toPct));
    domeWaitTime(durationMs + 50);
    for (uint8_t i = 0; i < count; i++)
        servoDispatch.setServoEasingMethod(idx[i], Easing::LinearInterpolation);
}

static void domeEaseOut(const uint8_t* idx, uint8_t count,
                        uint8_t /*fromPct*/, uint8_t toPct, unsigned int durationMs)
{
    if (domeShouldAbort())
        return;
    for (uint8_t i = 0; i < count; i++)
        servoDispatch.setServoEasingMethod(idx[i], Easing::SineEaseOut);
    for (uint8_t i = 0; i < count; i++)
        servoDispatch.moveToPulse(idx[i], durationMs, domePulse(idx[i], toPct));
    domeWaitTime(durationMs + 50);
    for (uint8_t i = 0; i < count; i++)
        servoDispatch.setServoEasingMethod(idx[i], Easing::LinearInterpolation);
}

// =============================================================================
// Random panel selection (Fisher-Yates shuffle; indices = servoDispatch indices)
// =============================================================================
static uint8_t domeRandomPanels(uint8_t numLower, uint8_t numPie, uint8_t* out)
{
    static const uint8_t lowerPanels[] = { P1, P2, P3, P4, P7, P10, P11, P13 };
    static const uint8_t piePanels[]   = { PP1, PP2, PP5, PP6 };

    uint8_t lower[8], pie[4];
    memcpy(lower, lowerPanels, sizeof(lower));
    memcpy(pie,   piePanels,   sizeof(pie));

    for (uint8_t i = 7; i > 0; i--) { uint8_t j = random(i + 1); uint8_t t = lower[i]; lower[i] = lower[j]; lower[j] = t; }
    for (uint8_t i = 3; i > 0; i--) { uint8_t j = random(i + 1); uint8_t t = pie[i];   pie[i]   = pie[j];   pie[j]   = t; }

    if (numLower > 8) numLower = 8;
    if (numPie   > 4) numPie   = 4;

    uint8_t total = 0;
    for (uint8_t i = 0; i < numLower; i++) out[total++] = lower[i];
    for (uint8_t i = 0; i < numPie;   i++) out[total++] = pie[i];
    return total;
}

// =============================================================================
// Reset helpers — forward to local Marcduino command processor
// =============================================================================
static void domeResetHolos()
{
    CommandEvent::process(F("HPS9"));
}

static void domeResetLogics()
{
    RLD.selectSequence(LogicEngineRenderer::NORMAL);
    FLD.selectSequence(LogicEngineRenderer::NORMAL);
}

static void domeResetPSIs()
{
    COMMAND_SERIAL.println("4T1");
    COMMAND_SERIAL.println("5T1");
}

static void domeResetBody()
{
    domeSendToBody("RESET");
}

// =============================================================================
// Open / Close Pie Panels
// =============================================================================
static void domeOpenClosePies()
{
    if (dome_PiesOpen)
    {
        dome_PiesOpen = false;
        domeResetHolos();
        domeSendToBody("HAPPY");

        domeMove(PP1, DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
        domeMove(PP2, DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
        domeMove(PP5, DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
        domeMove(PP6, DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);

        domeWaitTime(800);
        servoDispatch.disable(PP1); servoDispatch.disable(PP2);
        servoDispatch.disable(PP5); servoDispatch.disable(PP6);
    }
    else
    {
        dome_PiesOpen = true;
        domeWaitTime(100);
        domeSendToBody("HAPPY");

        for (int i = 0; i < 2; i++)
        {
            // wave open
            domeMove(PP2, DOME_PIE_PANEL_OPEN,  DOME_MOVE_FASTSPEED, true);
            domeMove(PP1, DOME_PIE_PANEL_OPEN,  DOME_MOVE_FASTSPEED, true);
            domeMove(PP6, DOME_PIE_PANEL_OPEN,  DOME_MOVE_FASTSPEED, true);
            domeMove(PP5, DOME_PIE_PANEL_OPEN,  DOME_MOVE_FASTSPEED, true);
            // wave close
            domeMove(PP5, DOME_PANEL_CLOSE, DOME_MOVE_FASTSPEED, true);
            domeMove(PP6, DOME_PANEL_CLOSE, DOME_MOVE_FASTSPEED, true);
            domeMove(PP1, DOME_PANEL_CLOSE, DOME_MOVE_FASTSPEED, true);
            domeMove(PP2, DOME_PANEL_CLOSE, DOME_MOVE_FASTSPEED, true);
            // reopen
            domeMove(PP2, DOME_PIE_PANEL_OPEN,  DOME_MOVE_FASTSPEED, true);
            domeMove(PP1, DOME_PIE_PANEL_OPEN,  DOME_MOVE_FASTSPEED, true);
            domeMove(PP6, DOME_PIE_PANEL_OPEN,  DOME_MOVE_FASTSPEED, true);
            domeMove(PP5, DOME_PIE_PANEL_OPEN,  DOME_MOVE_FASTSPEED, true);
        }

        domeWaitTime(1000);
        servoDispatch.disable(PP1); servoDispatch.disable(PP2);
        servoDispatch.disable(PP5); servoDispatch.disable(PP6);
    }
}

// =============================================================================
// Open / Close Low Panels
// =============================================================================
static void domeOpenCloseLow()
{
    if (dome_LowOpen)
    {
        dome_LowOpen = false;
        domeResetHolos();
        domeSendToBody("HAPPY");

        domeMove(P4,  DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
        domeMove(P2,  DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
        domeMove(P1,  DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
        domeMove(P3,  DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
        domeMove(P11, DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
        domeMove(P13, DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
        domeMove(P7,  DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
        domeMove(P10, DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);

        domeWaitTime(1000);
        servoDispatch.disable(P1);  servoDispatch.disable(P2);
        servoDispatch.disable(P3);  servoDispatch.disable(P4);
        servoDispatch.disable(P7);  servoDispatch.disable(P10);
        servoDispatch.disable(P11); servoDispatch.disable(P13);
    }
    else
    {
        dome_LowOpen = true;
        domeSendToBody("HAPPY");

        for (int i = 0; i < 2; i++)
        {
            // wave open — P11/P13/P10 non-blocking so they move with P1
            domeMove(P1,  DOME_PANEL_OPEN, DOME_MOVE_SPEED, true);
            domeMove(P11, DOME_PANEL_OPEN, DOME_MOVE_SPEED, true);
            domeMove(P13, DOME_PANEL_OPEN, DOME_MOVE_SPEED, true);
            domeMove(P10, DOME_PANEL_OPEN, DOME_MOVE_SPEED, true);
            domeMove(P2,  DOME_PANEL_OPEN, DOME_MOVE_SPEED, true);
            domeMove(P3,  DOME_PANEL_OPEN, DOME_MOVE_SPEED, true);
            domeMove(P4,  DOME_PANEL_OPEN, DOME_MOVE_SPEED, true);
            domeMove(P7,  DOME_PANEL_OPEN, DOME_MOVE_SPEED, true);

            // wave close
            domeMove(P7,  DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
            domeMove(P4,  DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
            domeMove(P3,  DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
            domeMove(P2,  DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
            domeMove(P1,  DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
            domeWaitTime(50);
            domeMove(P11, DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
            domeMove(P13, DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
            domeWaitTime(50);
            domeMove(P10, DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
        }

        // final open
        domeMove(P10, DOME_PANEL_OPEN, DOME_MOVE_FASTSPEED);
        domeMove(P11, DOME_PANEL_OPEN, DOME_MOVE_FASTSPEED);
        domeMove(P13, DOME_PANEL_OPEN, DOME_MOVE_FASTSPEED);
        domeMove(P1,  DOME_PANEL_OPEN, DOME_MOVE_FASTSPEED, true);
        domeMove(P2,  DOME_PANEL_OPEN, DOME_MOVE_FASTSPEED, true);
        domeMove(P3,  DOME_PANEL_OPEN, DOME_MOVE_FASTSPEED, true);
        domeMove(P4,  DOME_PANEL_OPEN, DOME_MOVE_FASTSPEED, true);
        domeMove(P7,  DOME_PANEL_OPEN, DOME_MOVE_FASTSPEED, true);

        domeWaitTime(1000);
        servoDispatch.disable(P1);  servoDispatch.disable(P2);
        servoDispatch.disable(P3);  servoDispatch.disable(P4);
        servoDispatch.disable(P7);  servoDispatch.disable(P10);
        servoDispatch.disable(P11); servoDispatch.disable(P13);
    }
}

// =============================================================================
// Open / Close All Panels
// =============================================================================
static void domeOpenCloseAll()
{
    if (dome_AllOpen)
    {
        dome_AllOpen = false;
        domeSendToBody("HAPPY");

        domeMove(PP2, DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
        domeMove(PP6, DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
        domeMove(PP5, DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
        domeMove(PP1, DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
        domeMove(P10, DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
        domeMove(P7,  DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
        domeMove(P4,  DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
        domeMove(P3,  DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
        domeMove(P2,  DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
        domeMove(P1,  DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
        domeMove(P11, DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
        domeMove(P13, DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);

        domeWaitTime(500);
        servoDispatch.disable(PP1); servoDispatch.disable(PP2);
        servoDispatch.disable(PP5); servoDispatch.disable(PP6);
        servoDispatch.disable(P1);  servoDispatch.disable(P2);
        servoDispatch.disable(P3);  servoDispatch.disable(P4);
        servoDispatch.disable(P7);  servoDispatch.disable(P10);
        servoDispatch.disable(P11); servoDispatch.disable(P13);
    }
    else
    {
        dome_AllOpen = true;
        domeSendToBody("HAPPY");

        // open pies
        domeMove(PP2, DOME_PIE_PANEL_OPEN, DOME_MOVE_SPEED, true);
        domeMove(PP5, DOME_PIE_PANEL_OPEN, DOME_MOVE_SPEED, true);
        domeMove(PP1, DOME_PIE_PANEL_OPEN, DOME_MOVE_SPEED, true);
        domeMove(PP6, DOME_PIE_PANEL_OPEN, DOME_MOVE_SPEED, true);

        // open lows (non-blocking except last)
        domeMove(P10, DOME_PANEL_OPEN, DOME_MOVE_FASTSPEED);
        domeMove(P11, DOME_PANEL_OPEN, DOME_MOVE_FASTSPEED);
        domeMove(P13, DOME_PANEL_OPEN, DOME_MOVE_FASTSPEED);
        domeMove(P1,  DOME_PANEL_OPEN, DOME_MOVE_FASTSPEED);
        domeMove(P2,  DOME_PANEL_OPEN, DOME_MOVE_FASTSPEED);
        domeMove(P3,  DOME_PANEL_OPEN, DOME_MOVE_FASTSPEED);
        domeMove(P4,  DOME_PANEL_OPEN, DOME_MOVE_FASTSPEED);
        domeMove(P7, DOME_PANEL_OPEN, DOME_MOVE_FASTSPEED, true);

        // twinkle P1/P2 and PP2/PP5
        for (int i = 0; i < 2; i++)
        {
            domeMove(P1, DOME_PANEL_75_OPEN, DOME_MOVE_FASTSPEED, true);
            domeMove(P1, DOME_PANEL_OPEN, DOME_MOVE_FASTSPEED);
            domeWaitTime(80);
            domeMove(P2, DOME_PANEL_OPEN, DOME_MOVE_FASTSPEED, true);
            domeMove(P2, DOME_PANEL_75_OPEN, DOME_MOVE_FASTSPEED);
            domeWaitTime(80);
            domeMove(P2, DOME_PANEL_OPEN, DOME_MOVE_FASTSPEED);
            domeWaitTime(100);

            domeMove(PP2, DOME_PANEL_75_OPEN, DOME_MOVE_FASTSPEED, true);
            domeMove(PP2, DOME_PIE_PANEL_OPEN, DOME_MOVE_FASTSPEED, true);
            domeWaitTime(80);
            domeMove(PP5, DOME_PANEL_75_OPEN, DOME_MOVE_FASTSPEED, true);
            domeMove(PP5, DOME_PIE_PANEL_OPEN, DOME_MOVE_FASTSPEED, true);
        }

        domeWaitTime(800);
        servoDispatch.disable(PP1); servoDispatch.disable(PP2);
        servoDispatch.disable(PP5); servoDispatch.disable(PP6);
        servoDispatch.disable(P1);  servoDispatch.disable(P2);
        servoDispatch.disable(P3);  servoDispatch.disable(P4);
        servoDispatch.disable(P7);  servoDispatch.disable(P10);
        servoDispatch.disable(P11); servoDispatch.disable(P13);
    }
}

// =============================================================================
// Flutter — quick open-close flap, all panels end closed
// =============================================================================
static void domeFlutter()
{
    domeMove(P1,  DOME_PANEL_75_OPEN, DOME_MOVE_SPEED, true);
    domeMove(P2,  DOME_PANEL_75_OPEN, DOME_MOVE_SPEED, true);
    domeMove(P3,  DOME_PANEL_75_OPEN, DOME_MOVE_SPEED, true);
    domeWaitTime(20);
    domeMove(P4,  DOME_PANEL_75_OPEN, DOME_MOVE_SPEED, true);
    domeWaitTime(20);
    domeMove(P7,  DOME_PANEL_75_OPEN, DOME_MOVE_SPEED, true);
    domeMove(P10, DOME_PANEL_75_OPEN, DOME_MOVE_SPEED, true);
    domeMove(P11, DOME_PANEL_75_OPEN, DOME_MOVE_SPEED, true);
    domeMove(P13, DOME_PANEL_75_OPEN, DOME_MOVE_SPEED, true);

    domeMove(PP2, DOME_PANEL_75_OPEN, DOME_MOVE_SPEED, true);
    domeMove(PP1, DOME_PANEL_75_OPEN, DOME_MOVE_SPEED, true);
    domeMove(PP6, DOME_PANEL_75_OPEN, DOME_MOVE_SPEED, true);
    domeWaitTime(20);
    domeMove(PP5, DOME_PANEL_75_OPEN, DOME_MOVE_SPEED, true);

    domeMove(P1,  DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
    domeMove(P2,  DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
    domeMove(P3,  DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
    domeMove(P4,  DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
    domeMove(P7,  DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
    domeMove(P10, DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
    domeMove(P11, DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
    domeMove(P13, DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);

    domeMove(PP2, DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
    domeMove(PP1, DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
    domeMove(PP6, DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);
    domeWaitTime(20);
    domeMove(PP5, DOME_PANEL_CLOSE, DOME_MOVE_SPEED, true);

    domeSendToBody("FLUTTER");

    domeWaitTime(500);

    servoDispatch.disable(PP1); servoDispatch.disable(PP2);
    servoDispatch.disable(PP5); servoDispatch.disable(PP6);
    servoDispatch.disable(P1);  servoDispatch.disable(P2);
    servoDispatch.disable(P3);  servoDispatch.disable(P4);
    servoDispatch.disable(P7);  servoDispatch.disable(P10);
    servoDispatch.disable(P11); servoDispatch.disable(P13);

    dome_PiesOpen = false;
    dome_AllOpen  = false;
    dome_LowOpen  = false;
}

// =============================================================================
// Bloom — pie panels ease open, wiggle, close
// =============================================================================
static void domeBloom()
{
    static const uint8_t pies[] = { PP1, PP2, PP5, PP6 };

    domeEaseOut(pies, 4, DOME_PANEL_CLOSE, DOME_PANEL_OPEN, 1200);
    domeWaitTime(2000);

    for (uint8_t i = 0; i < 3; i++)
    {
        domeEaseSineInOut(pies, 4, DOME_PIE_PANEL_OPEN, DOME_PIE_PANEL_FLUTTER, 130);
        domeEaseSineInOut(pies, 4, DOME_PIE_PANEL_FLUTTER, DOME_PIE_PANEL_OPEN, 130);
    }

    domeWaitTime(1000);

    domeMove(PP1, DOME_PANEL_CLOSE, DOME_MOVE_FASTSPEED);
    domeMove(PP2, DOME_PANEL_CLOSE, DOME_MOVE_FASTSPEED);
    domeMove(PP5, DOME_PANEL_CLOSE, DOME_MOVE_FASTSPEED);
    domeMove(PP6, DOME_PANEL_CLOSE, DOME_MOVE_FASTSPEED);

    domeWaitTime(500);
    servoDispatch.disable(PP1); servoDispatch.disable(PP2);
    servoDispatch.disable(PP5); servoDispatch.disable(PP6);

    dome_PiesOpen = false;
}

// =============================================================================
// Scream — all panels burst open with random fluttering, then close
// =============================================================================
static void domeScream()
{
    CommandEvent::process(F("HPA0070")); // all holos short circuit random color
    CommandEvent::process(F("HPA105|5")); // all holos wag 5 times
    
    FLD.selectSequence(LogicEngineRenderer::REDALERT, FLD.kDefault, 0, 15);
    RLD.selectSequence(LogicEngineRenderer::REDALERT, RLD.kDefault, 0, 15);

    COMMAND_SERIAL.println("4T5");
    COMMAND_SERIAL.println("5T5");
    domeSendToBody("SCREAM");

    dome_AllOpen = true;

    // burst open
    domeMove(PP2, DOME_PIE_PANEL_OPEN, DOME_MOVE_SPEED);
    domeMove(PP5, DOME_PIE_PANEL_OPEN, DOME_MOVE_SPEED);
    domeMove(PP1, DOME_PIE_PANEL_OPEN, DOME_MOVE_SPEED);
    domeMove(PP6, DOME_PIE_PANEL_OPEN, DOME_MOVE_SPEED);
    domeMove(P10, DOME_PANEL_OPEN, DOME_MOVE_FASTSPEED);
    domeMove(P11, DOME_PANEL_OPEN, DOME_MOVE_FASTSPEED);
    domeMove(P13, DOME_PANEL_OPEN, DOME_MOVE_FASTSPEED);
    domeMove(P1, DOME_PANEL_OPEN, DOME_MOVE_FASTSPEED);
    domeMove(P2, DOME_PANEL_OPEN, DOME_MOVE_FASTSPEED);
    domeMove(P3, DOME_PANEL_OPEN, DOME_MOVE_FASTSPEED);
    domeMove(P4, DOME_PANEL_OPEN, DOME_MOVE_FASTSPEED);
    domeMove(P7, DOME_PANEL_OPEN, DOME_MOVE_FASTSPEED);
    domeWaitTime(DOME_MOVE_FASTSPEED + 100);

    // random flutter
    static const uint8_t allPanels[] = { PP1, PP2, PP5, PP6, P1, P2, P3, P4, P7, P10, P11, P13 };
    randomSeed(analogRead(0));
    for (int i = 0; i < 10; i++)
    {
        uint8_t idx = allPanels[random(12)];
        domeMove(idx, DOME_PANEL_50_OPEN, DOME_MOVE_FASTSPEED, true);
        domeMove(idx, DOME_PIE_PANEL_OPEN, DOME_MOVE_FASTSPEED);
        domeWaitTime(80);
        domeMove(idx, DOME_PANEL_50_OPEN, DOME_MOVE_FASTSPEED, true);
        domeMove(idx, DOME_PIE_PANEL_OPEN, DOME_MOVE_FASTSPEED);
        domeWaitTime(100);
    }

    domeWaitTime(800);
    domeWaitTime(2000);

    // close
    dome_AllOpen = false;
    domeSendToBody("HAPPY");

    domeMove(PP2, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
    domeMove(PP6, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
    domeMove(PP5, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
    domeMove(PP1, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
    domeMove(P10, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
    domeMove(P7, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
    domeMove(P4, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
    domeMove(P3, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
    domeMove(P2, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
    domeMove(P1, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
    domeMove(P11, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
    domeMove(P13, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
    domeWaitTime(DOME_MOVE_SPEED + 500);

    servoDispatch.disable(PP1); servoDispatch.disable(PP2);
    servoDispatch.disable(PP5); servoDispatch.disable(PP6);
    servoDispatch.disable(P1);  servoDispatch.disable(P2);
    servoDispatch.disable(P3);  servoDispatch.disable(P4);
    servoDispatch.disable(P7);  servoDispatch.disable(P10);
    servoDispatch.disable(P11); servoDispatch.disable(P13);

    domeResetHolos();
    domeResetLogics();
    domeResetPSIs();
}

// =============================================================================
// Overload — random panels sluggishly drift open, then snap closed
// =============================================================================
static void domeOverload()
{
    FLD.selectSequence(LogicEngineRenderer::FAILURE);
    RLD.selectSequence(LogicEngineRenderer::FAILURE);
    
    CommandEvent::process(F("HPA0070")); // all holos short circuit random color

    COMMAND_SERIAL.println("4T4");
    COMMAND_SERIAL.println("5T4");

    domeSendToBody("OVERLOAD");

    uint8_t panels[6];
    uint8_t count = domeRandomPanels(4, 2, panels);

    for (uint8_t i = 0; i < count; i++)
    {
        uint8_t pct = (uint8_t)random(DOME_PANEL_25_OPEN, DOME_PANEL_50_OPEN + 1);
        domeMove(panels[i], pct, DOME_MOVE_OVERLOAD);
        domeWaitTime(random(400, 900));
    }

    domeWaitTime(2500);

    for (uint8_t i = 0; i < count; i++)
        domeMove(panels[i], DOME_PANEL_CLOSE, DOME_MOVE_FASTSPEED);
    domeWaitTime(800);
    for (uint8_t i = 0; i < count; i++)
        servoDispatch.disable(panels[i]);

    domeResetHolos();
    domeResetLogics();
    domeResetPSIs();
}

// =============================================================================
// Heart — rainbow holos, sweet message on logics
// =============================================================================
static void domeHeart()
{
    CommandEvent::process(F("HPF006|10"));
    CommandEvent::process(F("HPR006|10"));
    CommandEvent::process(F("HPT006|10"));
    FLD.selectScrollTextLeft("You're\nWonderful", FLD.kDefault, 0, 10);
    COMMAND_SERIAL.println("4T7");
    domeSendToBody("HEART");
}

// =============================================================================
// Alarm — pulsing red holos and logics
// =============================================================================
static void domeAlarm()
{
    CommandEvent::process(F("HPA0021|10")); // all holos red flashes

    FLD.selectSequence(LogicEngineRenderer::ALARM, FLD.kDefault, 0, 10);
    RLD.selectSequence(LogicEngineRenderer::ALARM, RLD.kDefault, 0, 10);

    COMMAND_SERIAL.println("4T3");
    COMMAND_SERIAL.println("5T3");

    domeSendToBody("ALARM");
}

// =============================================================================
// Disco — disco song
// =============================================================================
static void domeDisco()
{
    Marcduino::processCommand(player, ":SE09");

    domeSendToBody("DISCO");
}

// =============================================================================
// Vader — imperial march
// =============================================================================
static void domeVader()
{
    CommandEvent::process(F("HPA0021|60")); // all holos red flashes

    FLD.selectSequence(LogicEngineRenderer::MARCH, FLD.kRed, 0, 60);
    RLD.selectSequence(LogicEngineRenderer::MARCH, RLD.kRed, 0, 60);

    COMMAND_SERIAL.println("4T11");
    COMMAND_SERIAL.println("5T11");

    domeSendToBody("VADER");
}

// =============================================================================
// Rock March — alt imperial march
// =============================================================================
static void domeRockMarch()
{
    CommandEvent::process(F("HPA0021|47")); // all holos red flashes

    FLD.selectSequence(LogicEngineRenderer::MARCH, FLD.kRed, 0, 47);
    RLD.selectSequence(LogicEngineRenderer::MARCH, RLD.kRed, 0, 47);

    COMMAND_SERIAL.println("4T11");
    COMMAND_SERIAL.println("5T11");

    domeSendToBody("ROCKMARCH");
}

// =============================================================================
// Hello There — P1 waves a greeting
// =============================================================================
static void domeHelloThere()
{
    FLD.selectScrollTextLeft("Hello\nThere", FLD.kDefault, 0, 10);
    RLD.selectScrollTextLeft("General Kenobi", RLD.randomColor());

    domeSendToBody("HELLO");

    domeMove(P1, DOME_PANEL_OPEN,     DOME_MOVE_SPEED, true);
    domeWaitTime(10);
    domeMove(P1, DOME_PANEL_50_OPEN,  DOME_MOVE_SPEED, true);
    domeWaitTime(10);
    domeMove(P1, DOME_PANEL_OPEN,     DOME_MOVE_SPEED, true);
    domeWaitTime(10);
    domeMove(P1, DOME_PANEL_50_OPEN,  DOME_MOVE_SPEED, true);
    domeWaitTime(10);
    domeMove(P1, DOME_PANEL_OPEN,     DOME_MOVE_SPEED, true);
    domeWaitTime(10);
    domeMove(P1, DOME_PANEL_CLOSE,    DOME_MOVE_SPEED, true);
    servoDispatch.disable(P1);
}

// =============================================================================
// Farewell and may the force be with you — P1 waves goodbye
// =============================================================================
static void domeFarewell()
{
    FLD.selectScrollTextLeft("Goodbye\nMy friend", FLD.kDefault, 0, 10);
    RLD.selectScrollTextLeft("May the force be with you", RLD.randomColor());

    domeSendToBody("FORCEBEWITHYOU");

    domeMove(P1, DOME_PANEL_OPEN,     DOME_MOVE_SPEED, true);
    domeWaitTime(10);
    domeMove(P1, DOME_PANEL_50_OPEN,  DOME_MOVE_SPEED, true);
    domeWaitTime(10);
    domeMove(P1, DOME_PANEL_OPEN,     DOME_MOVE_SPEED, true);
    domeWaitTime(10);
    domeMove(P1, DOME_PANEL_50_OPEN,  DOME_MOVE_SPEED, true);
    domeWaitTime(10);
    domeMove(P1, DOME_PANEL_OPEN,     DOME_MOVE_SPEED, true);
    domeWaitTime(10);
    domeMove(P1, DOME_PANEL_CLOSE,    DOME_MOVE_SPEED, true);
    servoDispatch.disable(P1);
}

// =============================================================================
// Leia — front HP runs Leia LED sequence, all other HPs off, logics Leia mode
// =============================================================================
static void domeLeiaMode()
{
    CommandEvent::process(F("HPS101|3")); // front holo leia sequence
    CommandEvent::process(F("HPR02|3")); // rear holo off
    CommandEvent::process(F("HPT02|3")); // top holo off
    
    FLD.selectSequence(LogicEngineRenderer::LEIA, FLD.kDefault, 0, 3);
    RLD.selectSequence(LogicEngineRenderer::LEIA, RLD.kDefault, 0, 3);
    
    COMMAND_SERIAL.println("4T6|3");
    COMMAND_SERIAL.println("5T6|3");
    domeSendToBody("LEIA");
    domeWaitTime(500);
}

// =============================================================================
// Leia Full — front HP runs Leia LED sequence, all other HPs off, logics Leia mode
// =============================================================================
static void domeLeiaModeFull()
{
    CommandEvent::process(F("HPS101|36")); // front holo leia sequence
    CommandEvent::process(F("HPR02|36")); // rear holo off
    CommandEvent::process(F("HPT02|36")); // top holo off

    FLD.selectSequence(LogicEngineRenderer::LEIA, FLD.kDefault, 0, 36);
    RLD.selectSequence(LogicEngineRenderer::LEIA, RLD.kDefault, 0, 36);
    
    COMMAND_SERIAL.println("4T6|36");
    COMMAND_SERIAL.println("5T6|36");
    domeSendToBody("LEIAFULL");
    domeWaitTime(500);
}

// =============================================================================
// Reset All — close every panel, reset holos / logics / PSIs / body
// =============================================================================
static void domeResetAll()
{
    dome_eStopActive = false; // RESET is the only thing that clears a latched ESTOP
    domeMove(PP1, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
    domeMove(PP2, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
    domeMove(PP5, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
    domeMove(PP6, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
    domeMove(P1, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
    domeMove(P2, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
    domeMove(P3, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
    domeMove(P4, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
    domeMove(P7, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
    domeMove(P10, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
    domeMove(P11, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
    domeMove(P13, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
    domeWaitTime(DOME_MOVE_SPEED + 1000);

    servoDispatch.disable(PP1); servoDispatch.disable(PP2);
    servoDispatch.disable(PP5); servoDispatch.disable(PP6);
    servoDispatch.disable(P1);  servoDispatch.disable(P2);
    servoDispatch.disable(P3);  servoDispatch.disable(P4);
    servoDispatch.disable(P7);  servoDispatch.disable(P10);
    servoDispatch.disable(P11); servoDispatch.disable(P13);

    dome_PiesOpen = false;
    dome_AllOpen  = false;
    dome_LowOpen  = false;

    domeResetHolos();
    domeResetLogics();
    domeResetPSIs();
    domeResetBody();
}

// =============================================================================
// Cantina — 15-second alternating panel dance at 130 BPM
// =============================================================================
static void domeCantina()
{
    domeSendToBody("CANTINA");

    Marcduino::processCommand(player, "@1T2|15");
    Marcduino::processCommand(player, "@2T2|15");
    Marcduino::processCommand(player, "@3T2|15");
    
    CommandEvent::process(F("HPA0029|15")); // all holos white flashes

    FLD.selectSequence(LogicEngineRenderer::FLASHCOLOR, FLD.kBlue, 0, 15);
    RLD.selectSequence(LogicEngineRenderer::FLASHCOLOR, RLD.kBlue, 0, 15);

    COMMAND_SERIAL.println("4T13|15");
    COMMAND_SERIAL.println("5T13|15");

    // 130 BPM ≈ 923 ms per beat
    const unsigned long BEAT_MS  = 923;
    const unsigned long DURATION = 15000;
    domeWaitTime(100);

    bool evenOpen = true;
    unsigned long endTime = millis() + DURATION;

    while (millis() < endTime && !domeShouldAbort())
    {
        if (evenOpen)
        {
            domeMove(PP1, DOME_PIE_PANEL_OPEN, DOME_MOVE_SPEED);
            domeMove(PP5, DOME_PIE_PANEL_OPEN, DOME_MOVE_SPEED);
            domeMove(PP2, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
            domeMove(PP6, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
            domeMove(P1, DOME_PANEL_OPEN, DOME_MOVE_SPEED);
            domeMove(P3, DOME_PANEL_OPEN, DOME_MOVE_SPEED);
            domeMove(P7, DOME_PANEL_OPEN, DOME_MOVE_SPEED);
            domeMove(P11, DOME_PANEL_OPEN, DOME_MOVE_SPEED);
            domeMove(P2, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
            domeMove(P4, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
            domeMove(P10, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
            domeMove(P13, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
        }
        else
        {
            domeMove(PP1, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
            domeMove(PP5, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
            domeMove(PP2, DOME_PIE_PANEL_OPEN, DOME_MOVE_SPEED);
            domeMove(PP6, DOME_PIE_PANEL_OPEN, DOME_MOVE_SPEED);
            domeMove(P1, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
            domeMove(P3, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
            domeMove(P7, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
            domeMove(P11, DOME_PANEL_CLOSE, DOME_MOVE_SPEED);
            domeMove(P2, DOME_PANEL_OPEN, DOME_MOVE_SPEED);
            domeMove(P4, DOME_PANEL_OPEN, DOME_MOVE_SPEED);
            domeMove(P10, DOME_PANEL_OPEN, DOME_MOVE_SPEED);
            domeMove(P13, DOME_PANEL_OPEN, DOME_MOVE_SPEED);
        }
        evenOpen = !evenOpen;
        domeWaitTime(BEAT_MS);
    }

    domeMove(PP1, DOME_PANEL_CLOSE, DOME_MOVE_FASTSPEED);
    domeMove(PP2, DOME_PANEL_CLOSE, DOME_MOVE_FASTSPEED);
    domeMove(PP5, DOME_PANEL_CLOSE, DOME_MOVE_FASTSPEED);
    domeMove(PP6, DOME_PANEL_CLOSE, DOME_MOVE_FASTSPEED);
    domeMove(P1, DOME_PANEL_CLOSE, DOME_MOVE_FASTSPEED);
    domeMove(P2, DOME_PANEL_CLOSE, DOME_MOVE_FASTSPEED);
    domeMove(P3, DOME_PANEL_CLOSE, DOME_MOVE_FASTSPEED);
    domeMove(P4, DOME_PANEL_CLOSE, DOME_MOVE_FASTSPEED);
    domeMove(P7, DOME_PANEL_CLOSE, DOME_MOVE_FASTSPEED);
    domeMove(P10, DOME_PANEL_CLOSE, DOME_MOVE_FASTSPEED);
    domeMove(P11, DOME_PANEL_CLOSE, DOME_MOVE_FASTSPEED);
    domeMove(P13, DOME_PANEL_CLOSE, DOME_MOVE_FASTSPEED, true);

    domeWaitTime(500);

    servoDispatch.disable(PP1); servoDispatch.disable(PP2);
    servoDispatch.disable(PP5); servoDispatch.disable(PP6);
    servoDispatch.disable(P1);  servoDispatch.disable(P2);
    servoDispatch.disable(P3);  servoDispatch.disable(P4);
    servoDispatch.disable(P7);  servoDispatch.disable(P10);
    servoDispatch.disable(P11); servoDispatch.disable(P13);

    dome_PiesOpen = false;
    dome_AllOpen  = false;
    dome_LowOpen  = false;

    domeResetPSIs();
    domeResetLogics();
    domeResetHolos();
}

// =============================================================================
// Abort cleanup — puts the dome back to rest after a cancelled sequence
// =============================================================================
// How long closing panels get before domeService() releases them.
#define DOME_CLEANUP_SETTLE_MS  (DOME_MOVE_FASTSPEED + 400)

static unsigned long dome_releasePanelsAt = 0;

// Close every panel, put holos/logics/PSIs back to normal and stop the body.
// Runs after a sequence is cancelled, on DM:STOP, and before a new sequence
// that would otherwise fight a still-playing servoSequencer animation (DM:WAVE
// and friends). It doesn't block: whatever runs next can retarget the panels
// straight away, and domeService() releases them once things are quiet.
static void domeAbortCleanup()
{
    servoSequencer.stop();
    for (uint8_t i = 0; i < SizeOfArray(domeAllPanelIndices); i++)
        servoDispatch.moveToPulse(domeAllPanelIndices[i], DOME_MOVE_FASTSPEED,
                                  domePulse(domeAllPanelIndices[i], DOME_PANEL_CLOSE));

    dome_PiesOpen = false;
    dome_AllOpen  = false;
    dome_LowOpen  = false;

    domeResetHolos();
    domeResetLogics();
    domeResetPSIs();
    domeWriteToBody("STOP");

    dome_releasePanelsWhenIdle = true;
    dome_releasePanelsAt = millis() + DOME_CLEANUP_SETTLE_MS;
}

// =============================================================================
// Panel triggers (DM:PIEPCT, DM:WAVEPCT) — direct analog control of panels
// =============================================================================

// Release every panel servo except the ones a trigger is holding open: release
// stops a move in progress, and would cut a trigger move short of its target.
// (Holding open costs no power: the pulse stops when each move finishes.)
static void domeReleaseIdlePanels()
{
    for (uint8_t i = 0; i < SizeOfArray(domeAllPanelIndices); i++)
    {
        uint8_t idx = domeAllPanelIndices[i];
        if (!DomeTriggeredPanels::anyHolds(domePanelTriggers, SizeOfArray(domePanelTriggers), idx))
            servoDispatch.disable(idx);
    }
}

// Moves one group of panels to its newest trigger position. Only called from
// domeService() when no sequence is running.
static void domeApplyPanelTrigger(DomeTriggeredPanels& panels)
{
    uint8_t fromPct = panels.trigger.applied();
    uint8_t pct;
    if (dome_eStopActive || !panels.trigger.takeUpdate(pct))
        return;

    // A DM:WAVE-style servoSequencer animation may still be playing after its
    // sequence returned; stop it so it doesn't fight the trigger.
    if (!servoSequencer.isFinished())
        domeAbortCleanup();

    uint32_t moveMs = DomePanelTrigger::moveTimeFor(fromPct, pct,
            DOME_PANEL_TRIGGER_FULL_TRAVEL_MS, DOME_PANEL_TRIGGER_MIN_MOVE_MS);
    for (uint8_t i = 0; i < panels.fCount; i++)
        servoDispatch.moveToPulse(panels.fIndices[i], moveMs, domePulse(panels.fIndices[i], pct));

    if (panels.fOpenFlag != nullptr)
        *panels.fOpenFlag = (pct > 0);  // e.g. so a following DM:PIES closes them
    if (pct == 0)
    {
        // Trigger let go: release the panels once they have closed.
        dome_releasePanelsWhenIdle = true;
        dome_releasePanelsAt = millis() + moveMs + 400;
    }
}

static void domeApplyPanelTriggers()
{
    for (uint8_t i = 0; i < SizeOfArray(domePanelTriggers); i++)
        domeApplyPanelTrigger(*domePanelTriggers[i]);
}

// =============================================================================
// Sequence runner — call from mainLoop()
// =============================================================================
// Runs whatever domeScheduler hands out until it is idle. Sequences block (their
// waits pump AnimatedEvent::process(), which is where new DM: commands are read);
// running them here instead of inside the AnimationPlayer means a new command is
// only ever recorded, never run nested inside the old sequence.
static void domeService()
{
    for (;;)
    {
        DomeSequenceScheduler::Step step = domeScheduler.next();
        if (step.kind == DomeSequenceScheduler::kCleanup)
        {
            if (!dome_eStopActive)  // ESTOP freezes in place: nothing may move
                domeAbortCleanup();
            continue;
        }
        if (step.kind == DomeSequenceScheduler::kRun)
        {
            if (!servoSequencer.isFinished() && !dome_eStopActive)
                domeAbortCleanup();
            COMMAND_SERIAL.print("dome=seqon\r");
            step.sequence();
            domeScheduler.finished();
            COMMAND_SERIAL.print("dome=seqoff\r");
            continue;
        }
        break;
    }

    domeApplyPanelTriggers();

    if (dome_releasePanelsWhenIdle && !dome_eStopActive &&
        (long)(millis() - dome_releasePanelsAt) >= 0 && servoSequencer.isFinished())
    {
        dome_releasePanelsWhenIdle = false;
        domeReleaseIdlePanels();  // same servoDispatch.disable() the sequences end with
    }
}

// =============================================================================
// MarcduinoSequence.h aliases that move panels — run through domeScheduler like
// the dome sequences, so they preempt and get preempted the same way.
// =============================================================================
static void domeSeqScream()        { CommandEvent::process("LE3010003"); CommandEvent::process("LE1010003"); sMarcSound.handleCommand("$S"); SEQUENCE_PLAY_ONCE(servoSequencer, SeqPanelAllOpenClose, ALL_DOME_PANELS_MASK); }
static void domeSeqWave()          { sMarcSound.handleCommand("$213"); SEQUENCE_PLAY_ONCE(servoSequencer, SeqPanelWave, ALL_DOME_PANELS_MASK); }
static void domeSeqSmirkWave()     { sMarcSound.handleCommand("$34");  SEQUENCE_PLAY_ONCE(servoSequencer, SeqPanelWaveFast, ALL_DOME_PANELS_MASK); }
static void domeSeqOCWave()        { sMarcSound.handleCommand("$36");  SEQUENCE_PLAY_ONCE(servoSequencer, SeqPanelOpenCloseWave, ALL_DOME_PANELS_MASK); }
static void domeSeqBeepCantina()   { Marcduino::processCommand(player, ":SE05"); }
static void domeSeqShort()         { Marcduino::processCommand(player, ":SE06"); }
static void domeSeqSecantina()     { Marcduino::processCommand(player, ":SE07"); }
static void domeSeqSeleia()        { Marcduino::processCommand(player, ":SE08"); }
static void domeSeqScreamPanel()   { SEQUENCE_PLAY_ONCE(servoSequencer, SeqPanelAllOpenClose, ALL_DOME_PANELS_MASK); }
static void domeSeqWavePanel()     { SEQUENCE_PLAY_ONCE(servoSequencer, SeqPanelWave, ALL_DOME_PANELS_MASK); }
static void domeSeqSmirkWavePanel(){ SEQUENCE_PLAY_ONCE(servoSequencer, SeqPanelWaveFast, ALL_DOME_PANELS_MASK); }
static void domeSeqOpenWave()      { sMarcSound.handleCommand("$36"); SEQUENCE_PLAY_ONCE(servoSequencer, SeqPanelOpenCloseWave, ALL_DOME_PANELS_MASK); }
static void domeSeqMarchingAnts()  { SEQUENCE_PLAY_ONCE(servoSequencer, SeqPanelMarchingAnts, ALL_DOME_PANELS_MASK); }
static void domeSeqFaint()         { SEQUENCE_PLAY_ONCE_VARSPEED(servoSequencer, SeqPanelAllOpenCloseLong, ALL_DOME_PANELS_MASK, 700, 900); }
static void domeSeqRythmic()       { SEQUENCE_PLAY_ONCE_SPEED(servoSequencer, SeqPanelAllOpenCloseLong, ALL_DOME_PANELS_MASK, 900); }

// =============================================================================
// Marcduino serial command handlers — prefix "DM:" on COMMAND_SERIAL
//
// Send from any Marcduino-compatible device as:   DM:PIES\r
//
// Handlers only ask domeScheduler for a sequence; domeService() runs it. The
// newest command wins: it cancels whatever is running (see the top of this file).
// =============================================================================

// Every sequence request is refused while ESTOP is latched. A sequence takes
// the panels back from the triggers.
static void domeRequest(DomeSequenceScheduler::Sequence seq)
{
    if (!dome_eStopActive)
    {
        domeCancelPanelTriggers();
        domeScheduler.request(seq);
    }
}

// DM:PIEPCT<0-100> / DM:WAVEPCT<0-100>: e.g. DM:PIEPCT0 (closed), DM:PIEPCT50,
// DM:PIEPCT100 (open). Records the newest value and preempts a running or
// queued sequence; the panels move in domeService() once that has unwound.
// Malformed values are ignored.
static void domePanelTriggerCommand(DomeTriggeredPanels& panels, const char* arg)
{
    uint8_t pct;
    if (dome_eStopActive || !DomePanelTrigger::parsePercent(arg, pct))
        return;
    panels.trigger.set(pct);
    domeScheduler.preempt();
}

// DM:RESET and DM:ESTOP are always accepted: RESET is the only way to clear a
// latched ESTOP, and ESTOP must work regardless of what else is going on.
// DM:STOP cancels whatever is running and cleans up, without starting anything.
MARCDUINO_ACTION(DomeReset,     DM:RESET,       ({ domeCancelPanelTriggers(); domeScheduler.request(domeResetAll); }))
MARCDUINO_ACTION(DomeEStop,     DM:ESTOP,       ({ domeTriggerEstop(); }))
MARCDUINO_ACTION(DomeStop,      DM:STOP,        ({ if (!dome_eStopActive) { domeCancelPanelTriggers(); domeScheduler.requestStop(); } }))
// Not a prefix of, or prefixed by, any other DM: name. See DM:WAVEPCT at the
// bottom of this file for why that matters.
MARCDUINO_ACTION(DomePiePct,    DM:PIEPCT,      ({ domePanelTriggerCommand(domePieTrigger, Marcduino::getCommand()); }))
MARCDUINO_ACTION(DomePies,      DM:PIES,        ({ domeRequest(domeOpenClosePies); }))
MARCDUINO_ACTION(DomeLow,       DM:LOWER,       ({ domeRequest(domeOpenCloseLow);  }))
MARCDUINO_ACTION(DomeOpenAll,   DM:OPENALL,     ({ domeRequest(domeOpenCloseAll);  }))
MARCDUINO_ACTION(DomeLeia,      DM:LEIA,        ({ domeRequest(domeLeiaMode);      }))
MARCDUINO_ACTION(DomeLeiaFull,  DM:LEIAFULL,    ({ domeRequest(domeLeiaModeFull);  }))
MARCDUINO_ACTION(DomeHeart,     DM:HEART,       ({ domeRequest(domeHeart);         }))
MARCDUINO_ACTION(DomeHello,     DM:HELLO,       ({ domeRequest(domeHelloThere);    }))
MARCDUINO_ACTION(DomeFarewell,  DM:FAREWELL,    ({ domeRequest(domeFarewell); }))
MARCDUINO_ACTION(DomeScream,    DM:SCREAM,      ({ domeRequest(domeScream);        }))
MARCDUINO_ACTION(DomeFlutter,   DM:FLUTTER,     ({ domeRequest(domeFlutter);       }))
MARCDUINO_ACTION(DomeOverload,  DM:OVERLOAD,    ({ domeRequest(domeOverload);      }))
MARCDUINO_ACTION(DomeBloom,     DM:BLOOM,       ({ domeRequest(domeBloom);         }))
MARCDUINO_ACTION(DomeCantina,   DM:CANTINA,     ({ domeRequest(domeCantina);       }))
MARCDUINO_ACTION(DomeAlarm,     DM:ALARM,       ({ domeRequest(domeAlarm);         }))
MARCDUINO_ACTION(DomeSeqDisco,  DM:DISCO,       ({ domeRequest(domeDisco);         }))
MARCDUINO_ACTION(DomeRockMarch, DM:ROCKMARCH,   ({ domeRequest(domeRockMarch);     }))
MARCDUINO_ACTION(DomeVader,     DM:VADER,       ({ domeRequest(domeVader);         }))

// =============================================================================
// MarcduinoSequence.h aliases — expose predefined SE sequences via DM: names
//
// These forward to the corresponding :SE## / $### commands so all sequences
// are reachable with a single consistent "DM:" prefix.
//
// Conflicts with dome-local sequences (SCREAM, CANTINA, LEIA) get an "SE"
// prefix to make clear they are the standard Marcduino versions.
//
// The ones that move panels go through domeRequest(); the sound-only ones run
// directly and play over whatever the dome is doing.
// =============================================================================
MARCDUINO_ACTION(DomeSeqScream,         DM:SESCREAM,       ({ domeRequest(domeSeqScream);         }))
MARCDUINO_ACTION(DomeSeqWave,           DM:WAVE,           ({ domeRequest(domeSeqWave);           }))
MARCDUINO_ACTION(DomeSeqSmirkWave,      DM:SMIRKWAVE,      ({ domeRequest(domeSeqSmirkWave);      }))
MARCDUINO_ACTION(DomeSeqOCWave,         DM:OCWAVE,         ({ domeRequest(domeSeqOCWave);         }))
MARCDUINO_ACTION(DomeSeqBeepCantina,    DM:BEEPCANTINA,    ({ domeRequest(domeSeqBeepCantina);    }))
MARCDUINO_ACTION(DomeSeqShort,          DM:SHORT,          ({ domeRequest(domeSeqShort);          }))
MARCDUINO_ACTION(DomeSeqSecantina,      DM:SECANTINA,      ({ domeRequest(domeSeqSecantina);      }))
MARCDUINO_ACTION(DomeSeqSeleia,         DM:SELEIA,         ({ domeRequest(domeSeqSeleia);         }))
MARCDUINO_ACTION(DomeSeqScreamNoPanel,  DM:SCREAMNOPANEL,  ({ CommandEvent::process("LE3010003"); CommandEvent::process("LE1010003"); sMarcSound.handleCommand("$S"); }))
MARCDUINO_ACTION(DomeSeqScreamPanel,    DM:SCREAMPANEL,    ({ domeRequest(domeSeqScreamPanel);    }))
MARCDUINO_ACTION(DomeSeqWavePanel,      DM:WAVEPANEL,      ({ domeRequest(domeSeqWavePanel);      }))
MARCDUINO_ACTION(DomeSeqSmirkWavePanel, DM:SMIRKWAVEPANEL, ({ domeRequest(domeSeqSmirkWavePanel); }))
MARCDUINO_ACTION(DomeSeqOpenWave,       DM:OPENWAVE,       ({ domeRequest(domeSeqOpenWave);       }))
MARCDUINO_ACTION(DomeSeqMarchingAnts,   DM:MARCHINGANTS,   ({ domeRequest(domeSeqMarchingAnts);   }))
MARCDUINO_ACTION(DomeSeqFaint,          DM:FAINT,          ({ domeRequest(domeSeqFaint);          }))
MARCDUINO_ACTION(DomeSeqRythmic,        DM:RYTHMIC,        ({ domeRequest(domeSeqRythmic);        }))
MARCDUINO_ACTION(DomeSeqHarlemShake,    DM:HARLEMSHAKE,    ({ Marcduino::processCommand(player, "$815"); }))
MARCDUINO_ACTION(DomeSeqGirlOnFire,     DM:GIRLONFIRE,     ({ Marcduino::processCommand(player, "$821"); }))
MARCDUINO_ACTION(DomeSeqYoda,           DM:YODA,           ({ Marcduino::processCommand(player, "$720"); }))

// =============================================================================
// DM:WAVEPCT<0-100> — the Hello There wave panel (P1), driven by an analog trigger
//
// MUST stay registered after DM:WAVE. Marcduino::processCommand() runs every
// action whose name is a prefix of the received line, in registration order, and
// each one replaces the last (player.animateOnce()), so the last match wins.
// "DM:WAVEPCT50" matches both DM:WAVE and DM:WAVEPCT; registered here, DM:WAVEPCT
// wins and DM:WAVE does not run. (DM:WAVEPANEL and DM:LEIAFULL rely on the same.)
// =============================================================================
MARCDUINO_ACTION(DomeWavePct,   DM:WAVEPCT,     ({ domePanelTriggerCommand(domeWaveTrigger, Marcduino::getCommand()); }))
