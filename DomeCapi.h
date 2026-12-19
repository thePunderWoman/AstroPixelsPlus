//-----------------------------------------------------------------------------------------------
// DomeCapi — the dome answers the Capabilities API (CAPI) as board ASTRO.
//
// Spec: https://github.com/PunderWorks/CapabilitiesAPI (v0.5.0). A client such as Amidala
// finds the board with a roll call (CAPI,*,WHO?,<nonce>), reads its servos and commands,
// and moves and calibrates the servos. Included from AstroPixelsPlus.ino after
// DomeSequences.h.
//
// Paths. CAPI is read on two paths, and each answers on the one its request came in on:
//  - Serial2 (COMMAND_SERIAL), through the WCB: DomeCommandSniffStream hands every byte
//    it reads to capiFeedSerial2(), next to the Marcduino parser reading the same bytes.
//    No Marcduino command starts with "CAPI,", so the parser ignores these lines.
//  - USB Serial, for testing from a serial monitor: mainLoop() calls capiFeedUsb().
// WiFi Marcduino lines can't be answered (the receiver gives the handler no client to
// write to), so CAPI never reads them, as the spec requires. By default a WiFi or USB
// line is still passed through out of Serial2, so a roll call typed there also reaches
// the boards behind the WCB, and they answer on their own paths.
//
// Servos. The fixed facts are in capiServoInfo[], with servoSettings[] in the .ino as the
// source of the default closed (startPulse) and open (endPulse) ends. The live settings
// are in capiServos (CapiServoTable.h). SAVE writes them to NVS; setup() loads them and
// pushes them into servoDispatch, so :OPnn/:CLnn and every move use them. The holo
// servos are managed (flag M): the holo code animates them, so CAPI lists but never
// moves them.
//
// Moves. The newest command wins, as for DM: commands: a MOVE, MOVES or HOME is recorded, the
// running sequence or trigger is preempted, and capiService() makes the move once the
// dome is idle (after any cleanup the cancelled sequence owes).
//-----------------------------------------------------------------------------------------------
#pragma once

#include <CapabilitiesAPI.h>

#include "CapiLineServer.h"
#include "CapiServoMoves.h"
#include "CapiServoTable.h"
#ifdef USE_WIFI
#include "CapiWifiAp.h"
#endif
#include "DomeCapiTables.h"

// This board's CAPI id. Unique among the boards one client can reach.
#define CAPI_BOARD_ID "ASTRO"
#define CAPI_BOARD_NAME "AstroPixels Dome"
#define CAPI_PREFERENCE_SERVOS "capiservos"
#define CAPI_SERIAL_TX_BUFFER 6144  // bytes; see setup() in AstroPixelsPlus.ino

// Written by scripts/build_version.py from git on every PlatformIO build.
#if __has_include("capi_build_version.h")
#include "capi_build_version.h"
#endif
#ifndef CAPI_FIRMWARE
#define CAPI_FIRMWARE "unknown"
#endif
#ifndef CAPI_FIRMWARE_DATE
#define CAPI_FIRMWARE_DATE ""
#endif

// =============================================================================
// Servos (capiServoInfo[] is in DomeCapiTables.h)
// =============================================================================

#ifndef USE_I2C_ADDRESS

static_assert(kCapiDefaultSpeedMs == DOME_MOVE_SPEED, "kCapiDefaultSpeedMs is the DM: sequences' normal move time");
static_assert(SizeOfArray(capiServoInfo) == SizeOfArray(servoSettings),
              "capiServoInfo[] needs one entry per servoSettings[] entry");

static const uint8_t kCapiServoCount = SizeOfArray(capiServoInfo);
static CapiServoTable<kCapiServoCount> capiServos(capiServoInfo);

// MOVE, MOVES or HOME entries waiting for the dome to be idle. capiService() makes them.
static CapiServoMoveQueue<kCapiServoCount> capiPendingMoves;

static const CapiEasingTable<Easing::Method> kCapiEasingMethods = {
    Easing::LinearInterpolation,
    Easing::QuadraticEaseIn,
    Easing::QuadraticEaseOut,
    Easing::QuadraticEaseInOut,
    Easing::BounceEaseOut,
};

// Where a servo really is after a SET. Changing an end through servoDispatch resets
// the library's idea of the servo's position to its start pulse, so the next CAPI move
// starts from here instead and the servo doesn't jump. 0: no SET since the last move.
static uint16_t capiPositionAfterSet[kCapiServoCount];

// Pushes servo `i`'s live ends into servoDispatch.
static void capiApplyEnds(uint8_t i)
{
    const CapiServoSettings& s = capiServos.settings(i);
    if (servoDispatch.getStart(i) == s.closedUs && servoDispatch.getEnd(i) == s.openUs)
        return;
    uint16_t pos = servoDispatch.currentPos(i);
    servoDispatch.setServo(i, servoDispatch.getPin(i), s.closedUs, s.openUs,
                           servoDispatch.getNeutral(i), servoDispatch.getGroup(i));
    capiPositionAfterSet[i] = pos;
}

static void capiApplyAllEnds()
{
    for (uint8_t i = 0; i < kCapiServoCount; i++)
        capiApplyEnds(i);
}

// The live closed and open ends of servo idx, for the DM: sequences (DomeSequences.h).
static void capiServoEnds(uint8_t idx, uint16_t& closedUs, uint16_t& openUs)
{
    const CapiServoSettings& s = capiServos.settings(idx);
    closedUs = s.closedUs;
    openUs = s.openUs;
}

// Takes the panels from whatever is driving them now, as a DM: command does.
static void capiPreemptDome()
{
    domeCancelPanelTriggers();
    domeScheduler.preempt();
}

class CapiDomeServos : public capabilities::ServoHandler
{
public:
    uint8_t servoCount() override { return kCapiServoCount; }

    void servoRecord(uint8_t index, capabilities::ServoRecord& record) override
    {
        capabilities::ServoState state = (servoDispatch.isActive(index) || capiPendingMoves.isPending(index)) ?
            capabilities::ServoState::kMoving : capabilities::ServoState::kIdle;
        capiServos.record(index, state, record);
    }

    capabilities::Result setServo(uint8_t index, const capabilities::Request& request) override
    {
        capabilities::Result result = capiServos.set(index, request);
        if (result.ok)
            capiApplyEnds(index);
        return result;
    }

    capabilities::Result moveServo(uint8_t index, const capabilities::ServoMove& move) override
    {
        capabilities::Result result = capiPendingMoves.queueMove(index, move, capiServos, dome_eStopActive);
        if (result.ok)
            capiPreemptDome();
        return result;
    }

    capabilities::Result moveServos(uint32_t mask, const capabilities::ServoMove& move) override
    {
        capabilities::Result result = capiPendingMoves.queueMoves(mask, move, capiServos, dome_eStopActive);
        if (result.ok)
            capiPreemptDome();
        return result;
    }

    capabilities::Result homeServos() override
    {
        capabilities::Result result = capiPendingMoves.queueHome(capiServos, dome_eStopActive);
        if (result.ok)
            capiPreemptDome();
        return result;
    }

    capabilities::Result relaxServos(uint8_t index) override
    {
        for (uint8_t i = 0; i < kCapiServoCount; i++)
        {
            if ((index == capabilities::kAllItems || index == i) && !capiServos.info(i).managed)
            {
                capiPendingMoves.clear(i);
                servoDispatch.disable(i);
            }
        }
        return capabilities::Result::success();
    }

    capabilities::Result resetServos(uint8_t index) override
    {
        capiServos.reset(index);
        capiApplyAllEnds();
        return capabilities::Result::success();
    }

    capabilities::Result saveServos() override
    {
        uint8_t blob[CapiServoTable<kCapiServoCount>::kBlobSize];
        size_t size = capiServos.save(blob, sizeof(blob));
        if (size == 0 || preferences.putBytes(CAPI_PREFERENCE_SERVOS, blob, size) != size)
            return capabilities::Result::failure(capabilities::ErrorReason::kStorage);
        return capabilities::Result::success();
    }
};
static CapiDomeServos capiDomeServos;

// Makes the CAPI moves waiting for the dome to be idle. Called from mainLoop() after
// domeService(), so a sequence the move preempted has unwound and cleaned up.
static void capiApplyPendingMoves()
{
    if (domeScheduler.running())
        return;
    if (!capiPendingMoves.anyPending())
        return;
    if (dome_eStopActive)
    {
        // ESTOP arrived after the move was accepted: it wins.
        capiPendingMoves.clearAll();
        return;
    }
    // A DM:WAVE-style servoSequencer animation may still be playing; stop it so it
    // doesn't fight the move.
    if (!servoSequencer.isFinished())
        domeAbortCleanup();

    uint32_t longestMs = 0;
    for (uint8_t i = 0; i < kCapiServoCount; i++)
    {
        CapiPendingMove m;
        if (!capiPendingMoves.take(i, m))
            continue;
        // Use the position saved at a SET only if nothing has moved the servo since:
        // the library then still reports it at its start pulse.
        uint16_t from = servoDispatch.currentPos(i);
        if (capiPositionAfterSet[i] != 0 && from == servoDispatch.getStart(i))
            from = capiPositionAfterSet[i];
        capiPositionAfterSet[i] = 0;
        capabilities::ServoRecord r;
        capiServos.record(i, capabilities::ServoState::kIdle, r);
        uint16_t ms = m.hasMs ? m.ms : capabilities::moveDurationMs(r, from, m.us, r.speedMs);
        servoDispatch.setServoEasingMethod(i, capiMapEasing(m.easing, kCapiEasingMethods));
        servoDispatch.moveToPulse(i, 0, ms, from, m.us);
        if (ms > longestMs)
            longestMs = ms;
    }
    // Relax the PCA9685 panels once the longest CAPI move has settled (and push any
    // earlier release from a cancelled sequence past these moves).
    dome_releasePanelsAt = capiNextIdleReleaseAt(millis(), longestMs, kCapiIdleReleaseSettleMs,
                                                 dome_releasePanelsWhenIdle, dome_releasePanelsAt);
    dome_releasePanelsWhenIdle = true;
}

#endif  // !USE_I2C_ADDRESS

#ifdef USE_I2C_ADDRESS
// Slave mode has no servos of its own; the DM: sequences fall back to servoDispatch.
static void capiServoEnds(uint8_t idx, uint16_t& closedUs, uint16_t& openUs)
{
    closedUs = servoDispatch.getStart(idx);
    openUs = servoDispatch.getEnd(idx);
}
#endif

// =============================================================================
// Commands (CMD): the DM: commands (capiCommandInfo[] in DomeCapiTables.h), for a
// client's command picker
// =============================================================================

class CapiDomeCommands : public capabilities::CommandHandler
{
public:
    uint8_t commandCount() override { return SizeOfArray(capiCommandInfo); }

    void commandRecord(uint8_t index, capabilities::CommandRecord& record, capabilities::Span& description) override
    {
        record.index = index;
        record.hasDuration = false;
        record.durationMs = 0;
        record.command = capabilities::Span::of(capiCommandInfo[index].command);
        description = capabilities::Span::of(capiCommandInfo[index].description);
    }
};
static CapiDomeCommands capiDomeCommands;

// =============================================================================
// The board and its two paths
// =============================================================================

static const capabilities::BoardDescription kCapiDescription = {
    CAPI_BOARD_ID,
    CAPI_BOARD_NAME,
    "ESP32",
    CAPI_FIRMWARE,
    CAPI_FIRMWARE_DATE,
    "Dome panels, holoprojectors and lights on two PCA9685s.",
#ifdef USE_WIFI
    capabilities::kOtaFlag | capabilities::kWifiApFlag,
#else
    0,
#endif
    CAPI_COMMAND_PREFIXES,
};

static capabilities::Board* capiBoard = nullptr;

static uint16_t capiRollCallDelay()
{
    return (uint16_t)random(0, CapiLineServer::kMaxRollCallDelayMs + 1);
}

class CapiStreamSink : public CapiLineSink
{
public:
    explicit CapiStreamSink(Stream& stream) : fStream(stream) {}
    // \r\n: the spec's \n, plus the \r that Marcduino-style forwarders end a line on.
    void writeLine(const char* line, size_t size) override
    {
        fStream.write(line, size);
        fStream.write("\r\n", 2);
    }

private:
    Stream& fStream;
};

static CapiStreamSink capiSerial2Sink(COMMAND_SERIAL);
static CapiStreamSink capiUsbSink(Serial);
static CapiLineServer* capiSerial2 = nullptr;
static CapiLineServer* capiUsb = nullptr;

// Every byte DomeCommandSniffStream reads from COMMAND_SERIAL (declared in DomeSequences.h).
static void capiFeedSerial2(char ch)
{
    if (capiSerial2 != nullptr)
        capiSerial2->feed(ch, millis());
}

// Every byte mainLoop() reads from USB Serial.
static void capiFeedUsb(char ch)
{
    if (capiUsb != nullptr)
        capiUsb->feed(ch, millis());
}

// Sends roll-call replies when their delay is up. An AnimatedEvent, so it also runs
// while a dome sequence blocks mainLoop() (their waits pump AnimatedEvent::process()).
class CapiRollCallPoller : public AnimatedEvent
{
public:
    virtual void animate() override
    {
        uint32_t now = millis();
        if (capiSerial2 != nullptr)
            capiSerial2->poll(now);
        if (capiUsb != nullptr)
            capiUsb->poll(now);
    }
};
static CapiRollCallPoller capiRollCallPoller;

// Call from setup() after preferences.begin() and before anything moves a servo.
static void capiSetup()
{
#ifndef USE_I2C_ADDRESS
    for (uint8_t i = 0; i < kCapiServoCount; i++)
    {
        capiServoInfo[i].legacyMask = pgm_read_dword(&servoSettings[i].group);
        capiServoInfo[i].closedUs = pgm_read_word(&servoSettings[i].startPulse);
        capiServoInfo[i].openUs = pgm_read_word(&servoSettings[i].endPulse);
    }
    capiServos.reset(capabilities::kAllItems);
    size_t size = preferences.getBytesLength(CAPI_PREFERENCE_SERVOS);
    if (size == CapiServoTable<kCapiServoCount>::kBlobSize)
    {
        uint8_t blob[CapiServoTable<kCapiServoCount>::kBlobSize];
        preferences.getBytes(CAPI_PREFERENCE_SERVOS, blob, size);
        if (!capiServos.load(blob, size))
            DEBUG_PRINTLN("CAPI: saved servo settings are invalid; using the firmware defaults");
    }
    capiApplyAllEnds();
    for (uint8_t i = 0; i < kCapiServoCount; i++)
        capiPositionAfterSet[i] = 0;  // nothing has moved yet
    capabilities::ServoHandler* servos = &capiDomeServos;
#else
    capabilities::ServoHandler* servos = nullptr;  // slave mode has no servos
#endif
    // config_rev isn't stored, so it starts at a random value (docs/model.md).
    static capabilities::Board board(kCapiDescription, servos, &capiDomeCommands,
                                     (uint16_t)(esp_random() & 0xFFFF));
    static CapiLineServer serial2(board, capiSerial2Sink, capiRollCallDelay);
    static CapiLineServer usb(board, capiUsbSink, capiRollCallDelay);
    capiBoard = &board;
    capiSerial2 = &serial2;
    capiUsb = &usb;
}

#ifdef USE_WIFI
static void capiSetWifiApBackend(CapiWifiApBackend* backend)
{
    if (capiBoard == nullptr || backend == nullptr)
        return;
    static CapiWifiApHandler handler(*backend);
    capiBoard->setWifiApHandler(&handler);
}
#endif

// Call from mainLoop() after domeService().
static void capiService()
{
#ifndef USE_I2C_ADDRESS
    capiApplyPendingMoves();
#endif
}
