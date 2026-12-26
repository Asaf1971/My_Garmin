#pragma once

#include <cstdint>

namespace nav_wifi {

enum class Mode { STA_ONLY, AP_ONLY, STA_WITH_AP_FALLBACK };

template <typename Driver>
class Network {
public:
    Network(Driver& driver, Mode mode, uint32_t staTimeoutMs, uint32_t retryMs)
        : driver_(driver), mode_(mode), staTimeoutMs_(staTimeoutMs), retryMs_(retryMs) {}

    void begin(uint32_t now) {
        disconnectedAt_ = now;
        if (mode_ != Mode::AP_ONLY) {
            lastStationAttempt_ = now;
            stationStarted_ = driver_.startStation(false);
            if (!stationStarted_ && mode_ == Mode::STA_WITH_AP_FALLBACK)
                disconnectedAt_ = now - staTimeoutMs_;
        }
        poll(now);
    }

    void poll(uint32_t now) {
        bool station = mode_ != Mode::AP_ONLY && driver_.stationConnected();
        if (station) stationStarted_ = true;
        if (mode_ != Mode::AP_ONLY && !station && !stationStarted_ &&
            static_cast<uint32_t>(now - lastStationAttempt_) >= retryMs_) {
            lastStationAttempt_ = now;
            stationStarted_ = driver_.startStation(apStarted_);
            if (stationStarted_ && !apStarted_) disconnectedAt_ = now;
            station = driver_.stationConnected();
        }
        if (station != stationConnected_) {
            stationConnected_ = station;
            if (!station) disconnectedAt_ = now;
            driver_.reportStation(station);
            resetUdp();
        }

        if (apStarted_ && !driver_.apAvailable()) {
            apStarted_ = false;
            apAttempted_ = false;
            driver_.reportApDown();
            resetUdp();
        }

        if (mode_ == Mode::AP_ONLY ||
            (mode_ == Mode::STA_WITH_AP_FALLBACK && !stationConnected_ &&
             static_cast<uint32_t>(now - disconnectedAt_) >= staTimeoutMs_))
            apRequested_ = true;
        if (apRequested_ && !apStarted_ &&
            (!apAttempted_ || static_cast<uint32_t>(now - lastApAttempt_) >= retryMs_)) {
            apAttempted_ = true;
            lastApAttempt_ = now;
            apStarted_ = driver_.startAp(mode_ == Mode::STA_WITH_AP_FALLBACK);
            if (apStarted_) resetUdp();
        }

        if ((stationConnected_ || apStarted_) && !udpReady_ &&
            (!udpAttempted_ || static_cast<uint32_t>(now - lastUdpAttempt_) >= retryMs_)) {
            udpAttempted_ = true;
            lastUdpAttempt_ = now;
            udpReady_ = driver_.startUdp();
        }
    }

    bool stationConnected() const { return stationConnected_; }
    bool apStarted() const { return apStarted_; }

private:
    void resetUdp() {
        driver_.stopUdp();
        udpReady_ = false;
        udpAttempted_ = false;
    }

    Driver& driver_;
    Mode mode_;
    uint32_t staTimeoutMs_;
    uint32_t retryMs_;
    uint32_t disconnectedAt_ = 0;
    uint32_t lastApAttempt_ = 0;
    uint32_t lastStationAttempt_ = 0;
    uint32_t lastUdpAttempt_ = 0;
    bool stationStarted_ = false;
    bool stationConnected_ = false;
    bool apStarted_ = false;
    bool apRequested_ = false;
    bool apAttempted_ = false;
    bool udpReady_ = false;
    bool udpAttempted_ = false;
};

}  // namespace nav_wifi
