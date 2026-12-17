#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <tuple>
#include <vector>

namespace core {

enum class NavGpsStatus { GPS, IMU, NAV_FAIL };
enum class MapOrientation { HEAD_UP, NORTH_UP };

inline const char* gps_status_name(NavGpsStatus value) {
    switch (value) {
        case NavGpsStatus::GPS: return "GPS";
        case NavGpsStatus::IMU: return "IMU";
        default: return "NAV_FAIL";
    }
}

inline const char* map_orientation_name(MapOrientation value) {
    return value == MapOrientation::HEAD_UP ? "HEAD_UP" : "NORTH_UP";
}

struct GpsSample {
    std::string source = "GPX";
    int seq = 0;
    double timestamp_sec = 0.0;
    double lat = 0.0;
    double lon = 0.0;
    double alt_m = 0.0;
    double speed_mps = 0.0;
    double bearing_deg = 0.0;
    bool valid = true;
};

struct NavTickInput {
    double dt_sec = 1.0;
    double sim_time_sec = 0.0;
    std::vector<GpsSample> gps_samples;
    MapOrientation map_orientation = MapOrientation::HEAD_UP;
    int zoom_level = 14;
    std::array<double, 2> pan_offset_px{{0.0, 0.0}};
    bool pan_active = false;
    int viewport_width = 368;
};

struct NavSolution {
    double lat = 32.7940;
    double lon = 34.9896;
    double speed_kmh = 0.0;
    double heading_deg = 0.0;
    double distance_km = 0.0;
    double elev_gain_m = 0.0;
    NavGpsStatus gps_status = NavGpsStatus::NAV_FAIL;
    double gps_lost_sec = 0.0;
    double pos_uncertainty_m = 25.0;
    std::vector<std::tuple<int, int, int>> active_tiles;
};

struct RenderSnapshot {
    std::string state = "POWER_ON";
    int batt_pct = 100;
    bool charger_connected = false;
    NavGpsStatus gps_status = NavGpsStatus::NAV_FAIL;
    double gps_lost_sec = 0.0;
    double pos_uncertainty_m = 25.0;
    double lat = 32.7940;
    double lon = 34.9896;
    double heading_deg = 0.0;
    std::string map_orientation = "HEAD_UP";
    std::string rec_state = "IDLE_NAV";
    double distance_km = 0.0;
    double speed_kmh = 0.0;
    double elev_gain_m = 0.0;
    int brightness_pct = 100;
    int zoom = 14;
};

bool validate_gps_sample(const GpsSample& sample);
int clamp_zoom(int zoom);

} // namespace core
