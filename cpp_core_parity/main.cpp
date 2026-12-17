#include "step_schedular.h"

#include <cctype>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

std::string extract_string(const std::string& text, const std::string& key) {
    std::string needle = "\"" + key + "\"";
    size_t pos = text.find(needle);
    if (pos == std::string::npos) return "";
    pos = text.find(':', pos + needle.size());
    if (pos == std::string::npos) return "";
    ++pos;
    while (pos < text.size() && std::isspace(static_cast<unsigned char>(text[pos]))) ++pos;
    if (pos >= text.size() || text[pos] != '"') return "";
    ++pos;
    std::string result;
    while (pos < text.size() && text[pos] != '"') result.push_back(text[pos++]);
    return result;
}

double extract_number(const std::string& text, const std::string& key, double fallback = 0.0) {
    std::string needle = "\"" + key + "\"";
    size_t pos = text.find(needle);
    if (pos == std::string::npos) return fallback;
    pos = text.find(':', pos + needle.size());
    if (pos == std::string::npos) return fallback;
    ++pos;
    char* end = nullptr;
    double value = std::strtod(text.c_str() + pos, &end);
    return end == text.c_str() + pos ? fallback : value;
}

bool extract_bool(const std::string& text, const std::string& key, bool fallback = false) {
    std::string needle = "\"" + key + "\"";
    size_t pos = text.find(needle);
    if (pos == std::string::npos) return fallback;
    pos = text.find(':', pos + needle.size());
    if (pos == std::string::npos) return fallback;
    pos = text.find_first_not_of(" \t\r\n", pos + 1);
    if (pos == std::string::npos) return fallback;
    if (text.compare(pos, 4, "true") == 0) return true;
    if (text.compare(pos, 5, "false") == 0) return false;
    return fallback;
}

void print_step(const core::StepResult& result,
                const core::NavigationStateMachine& state,
                const core::NavigationEngine& engine) {
    const core::NavSolution& s = result.solution;
    std::cout << "{\"type\":\"step\",\"sim_time_sec\":" << result.sim_time_sec
              << ",\"route_index\":" << result.route_index
              << ",\"state\":\"" << core::system_state_name(state.state) << "\""
              << ",\"nav_substate\":\"" << core::nav_substate_name(state.nav_substate) << "\""
              << ",\"gps_status\":\"" << core::gps_status_name(s.gps_status) << "\""
              << ",\"gps_lost_sec\":" << s.gps_lost_sec
              << ",\"pos_uncertainty_m\":" << s.pos_uncertainty_m
              << ",\"lat\":" << s.lat << ",\"lon\":" << s.lon
              << ",\"heading_deg\":" << s.heading_deg
              << ",\"distance_km\":" << s.distance_km
              << ",\"speed_kmh\":" << s.speed_kmh
              << ",\"elev_gain_m\":" << s.elev_gain_m
              << ",\"brightness_pct\":" << state.brightness_pct
              << ",\"pan_active\":" << (state.pan_active ? "true" : "false")
              << ",\"pan_offset_px\":[" << state.pan_offset_px[0] << "," << state.pan_offset_px[1] << "]"
              << ",\"map_orientation\":\"" << core::map_orientation_name(engine.map_orientation) << "\""
              << ",\"tile_cache_count\":" << engine.tile_cache.tiles.size()
              << ",\"active_tiles\":[";
    for (size_t i = 0; i < s.active_tiles.size(); ++i) {
        if (i) std::cout << ",";
        std::cout << "[" << std::get<0>(s.active_tiles[i]) << ","
                  << std::get<1>(s.active_tiles[i]) << ","
                  << std::get<2>(s.active_tiles[i]) << "]";
    }
    std::cout << "]";
    std::cout << ",\"snapshot\":{\"state\":\"" << result.snapshot.state
              << "\",\"gps_status\":\"" << core::gps_status_name(result.snapshot.gps_status)
              << "\",\"gps_lost_sec\":" << result.snapshot.gps_lost_sec
              << ",\"pos_uncertainty_m\":" << result.snapshot.pos_uncertainty_m
              << ",\"lat\":" << result.snapshot.lat << ",\"lon\":" << result.snapshot.lon
              << ",\"heading_deg\":" << result.snapshot.heading_deg
              << ",\"rec_state\":\"" << result.snapshot.rec_state
              << "\",\"distance_km\":" << result.snapshot.distance_km
              << ",\"speed_kmh\":" << result.snapshot.speed_kmh
              << ",\"elev_gain_m\":" << result.snapshot.elev_gain_m
              << ",\"brightness_pct\":" << result.snapshot.brightness_pct
              << ",\"zoom\":" << result.snapshot.zoom
              << ",\"map_orientation\":\"" << result.snapshot.map_orientation << "\"}}"
              << std::endl;
}

void print_nav_step(const core::NavSolution& solution, const core::RAMTileCache& cache) {
    std::cout << "{\"type\":\"nav_step\",\"heading_deg\":" << solution.heading_deg
              << ",\"active_tiles\":[";
    for (size_t i = 0; i < solution.active_tiles.size(); ++i) {
        if (i) std::cout << ",";
        const auto& tile = solution.active_tiles[i];
        std::cout << "[" << std::get<0>(tile) << "," << std::get<1>(tile)
                  << "," << std::get<2>(tile) << "]";
    }
    std::cout << "],\"cache_tiles\":[";
    for (size_t i = 0; i < cache.tiles.size(); ++i) {
        if (i) std::cout << ",";
        const auto& tile = cache.tiles[i];
        std::cout << "[" << std::get<0>(tile) << "," << std::get<1>(tile)
                  << "," << std::get<2>(tile) << "]";
    }
    std::cout << "],\"tile_events\":[";
    for (size_t i = 0; i < cache.last_events.size(); ++i) {
        if (i) std::cout << ",";
        std::cout << "\"" << cache.last_events[i] << "\"";
    }
    std::cout << "],\"total_loads\":" << cache.total_loads
              << ",\"total_evicts\":" << cache.total_evicts << "}" << std::endl;
}

} // namespace

int main() {
    std::cout << std::setprecision(std::numeric_limits<double>::max_digits10);
    core::StepScheduler scheduler;
    core::NavigationEngine navigation_engine;
    int zoom = 14;
    std::string line;
    while (std::getline(std::cin, line)) {
        if (line.empty()) continue;
        try {
            std::string command = extract_string(line, "command");
            if (command == "init") {
                zoom = static_cast<int>(extract_number(line, "zoom_level", 14.0));
                scheduler = core::StepScheduler();
                navigation_engine = core::NavigationEngine();
                std::cout << "{\"type\":\"ready\",\"route_points\":1}" << std::endl;
            } else if (command == "step") {
                bool toggle = extract_bool(line, "toggle_orientation", false);
                bool cycle = extract_bool(line, "cycle_recording", false);
                std::string orientation = extract_string(line, "map_orientation");
                if (orientation == "NORTH_UP")
                    scheduler.set_map_orientation(core::MapOrientation::NORTH_UP);
                else if (orientation == "HEAD_UP")
                    scheduler.set_map_orientation(core::MapOrientation::HEAD_UP);

                core::RoutePoint point;
                point.lat = extract_number(line, "lat");
                point.lon = extract_number(line, "lon");
                point.alt_m = extract_number(line, "ele", 0.0);
                point.speed_mps = extract_number(line, "speed_mps", 0.0);
                point.bearing_deg = extract_number(line, "bearing_deg", 0.0);
                std::vector<core::RoutePoint> route{point};

                core::StepResult result = scheduler.run_step(
                    extract_number(line, "dt_sec", 1.0),
                    extract_number(line, "sim_time_sec", scheduler.sim_time_sec + 1.0),
                    toggle, cycle, route,
                    static_cast<int>(extract_number(line, "zoom_level", zoom)));
                print_step(result, scheduler.state_machine, scheduler.navigation_engine);
            } else if (command == "nav_step") {
                core::NavTickInput tick;
                tick.dt_sec = extract_number(line, "dt_sec", 1.0);
                tick.sim_time_sec = extract_number(line, "sim_time_sec");
                tick.zoom_level = static_cast<int>(extract_number(line, "zoom_level", 14));
                tick.viewport_width = static_cast<int>(extract_number(line, "viewport_width", 368));
                tick.pan_active = extract_bool(line, "pan_active");
                tick.pan_offset_px = {{extract_number(line, "pan_x"), extract_number(line, "pan_y")}};
                tick.map_orientation = extract_string(line, "map_orientation") == "NORTH_UP"
                    ? core::MapOrientation::NORTH_UP : core::MapOrientation::HEAD_UP;
                if (extract_bool(line, "has_sample", true)) {
                    core::GpsSample sample;
                    sample.seq = static_cast<int>(extract_number(line, "seq", 1));
                    sample.timestamp_sec = tick.sim_time_sec;
                    sample.lat = extract_number(line, "lat");
                    sample.lon = extract_number(line, "lon");
                    sample.alt_m = extract_number(line, "ele");
                    sample.speed_mps = extract_number(line, "speed_mps");
                    sample.bearing_deg = extract_number(line, "bearing_deg");
                    tick.gps_samples.push_back(sample);
                }
                print_nav_step(navigation_engine.step(tick), navigation_engine.tile_cache);
            } else if (command == "reset") {
                scheduler = core::StepScheduler();
                navigation_engine = core::NavigationEngine();
                std::cout << "{\"type\":\"ready\",\"route_points\":1}" << std::endl;
            } else if (command == "shutdown") {
                std::cout << "{\"type\":\"bye\"}" << std::endl;
                break;
            } else {
                std::cout << "{\"type\":\"error\",\"error\":\"unknown command\"}" << std::endl;
            }
        } catch (const std::exception& ex) {
            std::cout << "{\"type\":\"error\",\"error\":\"" << ex.what() << "\"}" << std::endl;
        }
    }
    return 0;
}
