//-----------------------------------------------------------------------------------------------
// CapiWifiAp — hardware-free WIFIAP v2 handler for CapabilitiesAPI v0.5.0.
//
// Reports live Wi-Fi AP state, configured SSID, and active IP (empty when off), and
// enables or disables the SoftAP at runtime without persisting to flash or changing
// config_rev/dirty. Unit tested natively in test/test_capi_wifi_ap.
//-----------------------------------------------------------------------------------------------
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "capabilities/board.h"

class CapiWifiApBackend
{
public:
    virtual bool isApActive() const = 0;
    virtual bool isOtaInProgress() const = 0;
    virtual void readConfiguredSsid(char* out, size_t capacity) const = 0;
    virtual void readActiveIp(char* out, size_t capacity) const = 0;
    virtual bool startAp() = 0;
    virtual void stopAp() = 0;

protected:
    ~CapiWifiApBackend() {}
};

class CapiWifiApHandler : public capabilities::WifiApHandler
{
public:
    explicit CapiWifiApHandler(CapiWifiApBackend& backend) : fBackend(backend)
    {
        fSsid[0] = '\0';
        fIp[0] = '\0';
    }

    void wifiApStatus(capabilities::WifiApStatus& status) override
    {
        bool active = fBackend.isApActive();
        status.state = active ? capabilities::WifiApState::kOn : capabilities::WifiApState::kOff;

        char rawSsid[capabilities::kMaxWifiApSsidLength + 1];
        rawSsid[0] = '\0';
        fBackend.readConfiguredSsid(rawSsid, sizeof(rawSsid));
        rawSsid[sizeof(rawSsid) - 1] = '\0';
        sanitizeText(rawSsid, fSsid, capabilities::kMaxWifiApSsidLength);
        status.ssid = capabilities::Span::of(fSsid);

        if (active)
        {
            char rawIp[capabilities::kMaxWifiApIpLength + 1];
            rawIp[0] = '\0';
            fBackend.readActiveIp(rawIp, sizeof(rawIp));
            rawIp[sizeof(rawIp) - 1] = '\0';
            sanitizeText(rawIp, fIp, capabilities::kMaxWifiApIpLength);
            status.ip = capabilities::Span::of(fIp);
        }
        else
        {
            fIp[0] = '\0';
            status.ip = capabilities::Span();
        }
    }

    capabilities::Result setWifiApEnabled(bool enabled) override
    {
        using capabilities::ErrorReason;
        using capabilities::Result;

        if (enabled)
        {
            if (fBackend.isApActive())
                return Result::success();
            return fBackend.startAp() ? Result::success() : Result::failure(ErrorReason::kUnknown);
        }

        if (!fBackend.isApActive())
            return Result::success();
        if (fBackend.isOtaInProgress())
            return Result::failure(ErrorReason::kReadonly);
        fBackend.stopAp();
        return Result::success();
    }

private:
    static void sanitizeText(const char* src, char* dst, size_t maxLen)
    {
        size_t out = 0;
        for (size_t i = 0; src[i] != '\0' && out < maxLen; i++)
        {
            unsigned char c = static_cast<unsigned char>(src[i]);
            if (c >= 0x20 && c <= 0x7E && c != ',')
                dst[out++] = static_cast<char>(c);
        }
        dst[out] = '\0';
    }

    CapiWifiApBackend& fBackend;
    char fSsid[capabilities::kMaxWifiApSsidLength + 1];
    char fIp[capabilities::kMaxWifiApIpLength + 1];
};
