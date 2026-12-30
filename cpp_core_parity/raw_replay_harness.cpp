#include "comm_and_io.h"
#include "nav_core.h"
#include "../hw/esp32_amoled_v2/src/navigation_render/diagnostic_ring.h"
#include "../hw/esp32_amoled_v2/src/navigation_render/recording_track.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>

namespace {
void number(double value) {
    if (std::isfinite(value)) std::cout << value;
    else std::cout << "null";
}
}

int main() {
    core::UdpIngress ingress(core::UdpIngressMode::RAW_GPS_FOR_CORE);
    core::NavigationEngine navigation;
    nav_recording::Track track(std::realloc, std::free);
    bool recordingError = false;
    bool everSet = false;
    bool timestampPending = false;
    int sequence = 0;
    double previousElapsed = 0;
    double lastElevation = std::numeric_limits<double>::quiet_NaN();
    std::cout << std::setprecision(17);

    std::string line;
    while (std::getline(std::cin, line)) {
        std::istringstream input(line);
        std::string indexText, gpxTime, elapsedText, rtcText, datagram;
        if (!std::getline(input, indexText, '|') || !std::getline(input, gpxTime, '|') ||
            !std::getline(input, elapsedText, '|') || !std::getline(input, rtcText, '|') ||
            !std::getline(input, datagram)) {
            std::cerr << "invalid replay request\n";
            return 1;
        }
        const int index = std::stoi(indexText);
        const double elapsed = std::stod(elapsedText);
        const double rtcEpoch = std::floor(std::stod(rtcText) + elapsed);
        const std::string sentence = datagram.size() >= 6 ? datagram.substr(3, 3) : "";
        core::UdpIngressResult result;
        std::string error;
        const bool parsed = ingress.parse(datagram, sequence + 1, elapsed, result, error);
        std::string transition = "none";
        std::string reason = parsed ? "none" : error;
        std::string source = "none";
        double selected = std::numeric_limits<double>::quiet_NaN();
        double previous = track.size() ? track[track.size() - 1].utc_epoch_sec :
            std::numeric_limits<double>::quiet_NaN();
        double sampleElevation = std::numeric_limits<double>::quiet_NaN();
        const double previousSpeed = navigation.last_solution.speed_kmh;
        const double previousGain = track.elevationGainM();
        const double previousElevation = lastElevation;
        const bool valid = parsed && result.gps_sample && result.gps_sample->valid;
        if (parsed && result.gps_sample) ++sequence;
        if (valid) {
            const auto& fix = *result.gps_sample;
            source = fix.utc_epoch_sec ? "RMC" : "RTC";
            selected = fix.utc_epoch_sec ? *fix.utc_epoch_sec : rtcEpoch;
            if (fix.altitude_available) sampleElevation = fix.alt_m;
            const auto check = diagnostic::timestampCheck(
                true, selected, track.size() != 0, previous);
            if (check != diagnostic::TimestampCheck::NONE) {
                reason = diagnostic::timestampCheckName(check);
                timestampPending = true;
                if (!recordingError) {
                    transition = everSet ? "re-set" : "set";
                    recordingError = true;
                    everSet = true;
                }
            } else {
                if (!track.reservePoint()) {
                    std::cerr << "track allocation failed\n";
                    return 1;
                }
                track.appendReserved({fix.lat, fix.lon, sampleElevation, selected});
                if (std::isfinite(sampleElevation)) lastElevation = sampleElevation;
                if (timestampPending) {
                    timestampPending = false;
                    recordingError = false;
                    transition = "clear";
                    reason = "later_point_buffered";
                }
            }
            core::NavTickInput tick;
            tick.dt_sec = std::max(0.001, elapsed - previousElapsed);
            tick.sim_time_sec = elapsed;
            tick.gps_samples.push_back(fix);
            navigation.step(tick);
            previousElapsed = elapsed;
        }
        std::cout << "{\"trkpt\":" << index << ",\"gpx_time\":\"" << gpxTime
                  << "\",\"elapsed_s\":" << elapsed << ",\"sentence\":\"" << sentence
                  << "\",\"valid_fix\":" << (valid ? "true" : "false")
                  << ",\"recording_error\":" << (recordingError ? "true" : "false")
                  << ",\"transition\":\"" << transition << "\",\"reason\":\"" << reason
                  << "\",\"timestamp_source\":\"" << source << "\",\"prev_ts\":";
        number(previous);
        std::cout << ",\"curr_ts\":";
        number(selected);
        std::cout << ",\"delta_ms\":";
        number((selected - previous) * 1000.0);
        std::cout << ",\"speed_kmh\":" << navigation.last_solution.speed_kmh
                  << ",\"sample_elevation_m\":";
        number(sampleElevation);
        std::cout << ",\"last_buffered_elevation_m\":";
        number(lastElevation);
        const bool elevationChanged = std::isfinite(lastElevation) &&
            (!std::isfinite(previousElevation) || lastElevation != previousElevation);
        std::cout << ",\"elev_gain_m\":" << track.elevationGainM()
                  << ",\"speed_changed\":"
                  << (navigation.last_solution.speed_kmh != previousSpeed ? "true" : "false")
                  << ",\"elevation_changed\":" << (elevationChanged ? "true" : "false")
                  << ",\"elev_gain_changed\":"
                  << (track.elevationGainM() != previousGain ? "true" : "false")
                  << "}\n";
    }
}
