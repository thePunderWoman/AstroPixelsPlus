//-----------------------------------------------------------------------------------------------
// CapiLineServer — answers Capabilities API (CAPI) request lines on one serial path.
//
// Hardware-free so it can be unit tested natively (test/test_capi_line_server).
//
// The library's StreamBoard does the same job, but it reads its Stream itself, and on
// AstroPixelsPlus the Marcduino parser already reads COMMAND_SERIAL. So the firmware
// feeds every character it reads to one of these instead (from DomeCommandSniffStream
// for Serial2, and from mainLoop() for USB), and it writes the answer back on the same
// path through a CapiLineSink. Lines that aren't CAPI requests for this board get no
// answer, so the Marcduino commands sharing the link are untouched.
//
// Several servers can share one Board: it remembers the last WHO? nonce, so a roll
// call that reaches the board on two paths is answered once, on the first.
//-----------------------------------------------------------------------------------------------
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "capabilities/board.h"
#include "capabilities/line_reader.h"

// Where a server's reply lines go: the path its requests came in on.
class CapiLineSink
{
public:
    // Writes one reply line, with its terminator.
    virtual void writeLine(const char* line, size_t size) = 0;

protected:
    ~CapiLineSink() {}
};

class CapiLineServer
{
public:
    // The roll-call delay for a HERE, 0-250 ms (docs/serial.md#roll-call).
    typedef uint16_t (*RandomDelay)();
    static const uint16_t kMaxRollCallDelayMs = 250;

    CapiLineServer(capabilities::Board& board, CapiLineSink& sink, RandomDelay randomDelay) :
        fBoard(board), fSink(sink), fRandomDelay(randomDelay)
    {
    }

    // Takes one character read from the path. A line ends at \r or \n.
    void feed(char c, uint32_t nowMs)
    {
        if (fReader.feed(c))
            handleLine(fReader.line(), fReader.size(), nowMs);
    }

    // Sends a HERE whose delay has run out. Call often, e.g. from the main loop.
    void poll(uint32_t nowMs)
    {
        if (fHereLength != 0 && (uint32_t)(nowMs - fHereAt) >= fHereDelay)
        {
            fSink.writeLine(fHere, fHereLength);
            fHereLength = 0;
        }
    }

    // Answers one whole request line, without its terminator.
    void handleLine(const char* line, size_t size, uint32_t nowMs)
    {
        // Cheap test first: most lines on the link are Marcduino commands.
        if (size < 5 || memcmp(line, "CAPI,", 5) != 0)
            return;
        char out[capabilities::kReplyBufferSize];
        for (uint8_t index = 0;; ++index)
        {
            capabilities::Answer answer = fBoard.answer(line, size, index, out, sizeof(out));
            if (answer.rollCall && answer.length <= capabilities::kMaxHereLength)
            {
                memcpy(fHere, out, answer.length);
                fHereLength = answer.length;
                fHereAt = nowMs;
                uint16_t delay = fRandomDelay();
                fHereDelay = delay > kMaxRollCallDelayMs ? kMaxRollCallDelayMs : delay;
            }
            else if (answer.length != 0)
            {
                fSink.writeLine(out, answer.length);
            }
            if (!answer.more || index == 255)
                break;
        }
    }

    bool hereQueued() const { return fHereLength != 0; }

private:
    capabilities::Board& fBoard;
    CapiLineSink& fSink;
    RandomDelay fRandomDelay;
    capabilities::LineReader fReader;
    char fHere[capabilities::kMaxHereLength + 1];
    size_t fHereLength = 0;
    uint32_t fHereAt = 0;
    uint16_t fHereDelay = 0;
};
