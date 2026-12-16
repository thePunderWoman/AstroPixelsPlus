//-----------------------------------------------------------------------------------------------
// CapiServoTable — the dome's servo settings as the Capabilities API (CAPI) reports them.
//
// Hardware-free so it can be unit tested natively (test/test_capi_servo_table).
//
// Each servo has fixed facts the firmware defines (CapiServoInfo: channel, legacy mask,
// flags, defaults) and live settings a client can change with CAPI SET: the closed and
// open ends (µs), the full-travel time (speed_ms), the label and the group. SET and
// RESET change only the live values; save()/load() turn them into a blob for NVS, which
// the firmware writes on CAPI SAVE and reads at boot.
//
// Closed is a servo's servoSettings[] startPulse and open its endPulse: Reeltwo's panel
// sequences open a panel by moving it to its end pulse.
//-----------------------------------------------------------------------------------------------
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "capabilities/board.h"

// The pulse widths a SET may give an end: the PCA9685's usable servo range.
#define CAPI_SERVO_MIN_US 500
#define CAPI_SERVO_MAX_US 2500

// Facts about one servo that only a firmware change alters.
struct CapiServoInfo
{
    const char* channel;   // e.g. "P1": the Reeltwo PCA9685 pin number, for people
    const char* group;     // default group path, e.g. "Dome/Panels"
    const char* label;     // default label
    uint32_t legacyMask;   // its servoSettings[] group bits (:OPnn, :CLnn, ...)
    bool managed;          // the board drives it itself (holos): flag M
    bool panel;            // it opens a panel: flag P
    uint16_t closedUs;     // default closed end (servoSettings[] startPulse)
    uint16_t openUs;       // default open end (servoSettings[] endPulse)
    uint16_t speedMs;      // default full-travel time
};

// The settings of one servo that CAPI can change.
struct CapiServoSettings
{
    uint16_t closedUs;
    uint16_t openUs;
    uint16_t speedMs;
    char label[capabilities::kMaxLabelLength + 1];
    char group[capabilities::kMaxGroupLength + 1];
};

template <uint8_t N>
class CapiServoTable
{
public:
    // Blob layout: magic "CS", version, servo count, then per servo closed, open and
    // speed (little-endian uint16) and the label and group, each NUL-padded to size.
    static const uint8_t kBlobVersion = 1;
    static const size_t kServoBlobSize = 6 + sizeof(CapiServoSettings::label) + sizeof(CapiServoSettings::group);
    static const size_t kBlobSize = 4 + N * kServoBlobSize;

    // `info` has N entries and must outlive the table.
    explicit CapiServoTable(const CapiServoInfo* info) : fInfo(info)
    {
        reset(capabilities::kAllItems);
    }

    uint8_t count() const { return N; }
    const CapiServoInfo& info(uint8_t index) const { return fInfo[index]; }
    const CapiServoSettings& settings(uint8_t index) const { return fLive[index]; }

    // SET: index is below N, the board has checked the servo isn't managed, and
    // parseRequest() has checked label and group text.
    capabilities::Result set(uint8_t index, const capabilities::Request& request)
    {
        using capabilities::ErrorReason;
        using capabilities::Result;
        using capabilities::ServoField;
        CapiServoSettings& s = fLive[index];
        switch (request.field)
        {
            case ServoField::kClosed:
            case ServoField::kOpen:
                if (!validPulse(request.value))
                    return Result::failure(ErrorReason::kRange);
                if (request.field == ServoField::kClosed)
                    s.closedUs = request.value;
                else
                    s.openUs = request.value;
                return Result::success();
            case ServoField::kSpeed:
                s.speedMs = request.value;
                return Result::success();
            case ServoField::kLabel:
                copyText(s.label, sizeof(s.label), request.text);
                return Result::success();
            case ServoField::kGroup:
                copyText(s.group, sizeof(s.group), request.text);
                return Result::success();
            default:  // kAccel: PCA9685 moves are timed, there is no acceleration to set
                return Result::failure(ErrorReason::kReadonly);
        }
    }

    // RESET: back to the firmware defaults, for one servo or kAllItems.
    void reset(uint8_t index)
    {
        for (uint8_t i = 0; i < N; i++)
        {
            if (index != capabilities::kAllItems && index != i)
                continue;
            CapiServoSettings& s = fLive[i];
            s.closedUs = fInfo[i].closedUs;
            s.openUs = fInfo[i].openUs;
            s.speedMs = fInfo[i].speedMs;
            copyText(s.label, sizeof(s.label), capabilities::Span::of(fInfo[i].label));
            copyText(s.group, sizeof(s.group), capabilities::Span::of(fInfo[i].group));
        }
    }

    // A REC line's fields. The spans point into this table, valid until it next changes.
    void record(uint8_t index, capabilities::ServoState state, capabilities::ServoRecord& record) const
    {
        const CapiServoInfo& info = fInfo[index];
        const CapiServoSettings& s = fLive[index];
        record.index = index;
        record.channel = capabilities::Span::of(info.channel);
        record.group = capabilities::Span::of(s.group);
        record.legacyMask = info.legacyMask;
        record.flags = capabilities::Span::of(flagsFor(info));
        record.closedUs = s.closedUs;
        record.openUs = s.openUs;
        record.speedMs = s.speedMs;
        record.hasAccel = false;
        record.accel = 0;
        record.state = state;
        record.label = capabilities::Span::of(s.label);
    }

    // The pulse width `percent` (0-100) of the way from closed to open.
    uint16_t pulseForPercent(uint8_t index, uint8_t percent) const
    {
        capabilities::ServoRecord r;
        record(index, capabilities::ServoState::kIdle, r);
        return capabilities::percentToUs(r, percent);
    }

    // Writes the live settings as a blob of kBlobSize bytes. Returns its size, or 0
    // if `capacity` is too small.
    size_t save(uint8_t* out, size_t capacity) const
    {
        if (capacity < kBlobSize)
            return 0;
        memset(out, 0, kBlobSize);
        out[0] = 'C';
        out[1] = 'S';
        out[2] = kBlobVersion;
        out[3] = N;
        uint8_t* p = out + 4;
        for (uint8_t i = 0; i < N; i++)
        {
            const CapiServoSettings& s = fLive[i];
            p = putU16(p, s.closedUs);
            p = putU16(p, s.openUs);
            p = putU16(p, s.speedMs);
            memcpy(p, s.label, strlen(s.label));
            p += sizeof(s.label);
            memcpy(p, s.group, strlen(s.group));
            p += sizeof(s.group);
        }
        return kBlobSize;
    }

    // Replaces the live settings with a blob from save(). Returns false, changing
    // nothing, if the blob isn't one this firmware wrote for N servos or any value in
    // it is out of range: the board then keeps its firmware defaults.
    bool load(const uint8_t* data, size_t size)
    {
        if (data == nullptr || size != kBlobSize || data[0] != 'C' || data[1] != 'S' ||
            data[2] != kBlobVersion || data[3] != N)
            return false;
        CapiServoSettings loaded[N];
        const uint8_t* p = data + 4;
        for (uint8_t i = 0; i < N; i++)
        {
            CapiServoSettings& s = loaded[i];
            s.closedUs = getU16(p);
            s.openUs = getU16(p + 2);
            s.speedMs = getU16(p + 4);
            p += 6;
            if (!validPulse(s.closedUs) || !validPulse(s.openUs) ||
                !readText(p, sizeof(s.label), s.label, false) ||
                !readText(p + sizeof(s.label), sizeof(s.group), s.group, true))
                return false;
            p += sizeof(s.label) + sizeof(s.group);
        }
        memcpy(fLive, loaded, sizeof(fLive));
        return true;
    }

    static bool validPulse(uint16_t us)
    {
        return us >= CAPI_SERVO_MIN_US && us <= CAPI_SERVO_MAX_US;
    }

private:
    static const char* flagsFor(const CapiServoInfo& info)
    {
        if (info.managed)
            return info.panel ? "MP" : "M";
        return info.panel ? "P" : "";
    }

    static void copyText(char* dst, size_t dstSize, capabilities::Span text)
    {
        size_t n = text.size < dstSize - 1 ? text.size : dstSize - 1;
        memcpy(dst, text.data, n);
        dst[n] = '\0';
    }

    // A NUL-padded text field from a blob: it must end within `size` and be a valid
    // label (or group).
    static bool readText(const uint8_t* p, size_t size, char* dst, bool group)
    {
        const void* nul = memchr(p, '\0', size);
        if (nul == nullptr)
            return false;
        size_t n = static_cast<const uint8_t*>(nul) - p;
        capabilities::Span text = capabilities::Span::of(reinterpret_cast<const char*>(p), n);
        if (group ? !capabilities::isValidGroup(text) : !capabilities::isValidLabel(text))
            return false;
        memcpy(dst, p, n);
        dst[n] = '\0';
        return true;
    }

    static uint8_t* putU16(uint8_t* p, uint16_t v)
    {
        p[0] = v & 0xFF;
        p[1] = v >> 8;
        return p + 2;
    }

    static uint16_t getU16(const uint8_t* p)
    {
        return static_cast<uint16_t>(p[0] | (p[1] << 8));
    }

    const CapiServoInfo* fInfo;
    CapiServoSettings fLive[N];
};
