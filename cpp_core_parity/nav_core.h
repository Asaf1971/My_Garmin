#pragma once

#include "comm_and_io.h"

#include <string>
#include <vector>

namespace core {

constexpr double kHeadingMinSpeedKmh = 3.0;
constexpr double kSpeedHoldSeconds = 3.0;

double haversine_distance_m(double lat1, double lon1, double lat2, double lon2);
double calc_bearing_deg(double lat1, double lon1, double lat2, double lon2);
double smooth_angle_deg(double current_deg, double target_deg, double alpha);
double damp_heading_deg(double current_deg, double target_deg,
                        double threshold_deg = 1.0, double alpha = 0.18);
double zoom_level_to_idx(int zoom_level);
std::pair<double, double> meters_to_latlon(double lat_ref, double lon_ref,
                                           double dx_east_m, double dy_north_m);

// Tile keys and lifecycle metadata only; the BSP owns tile data and memory.
class RAMTileCache {
public:
    explicit RAMTileCache(int max_tiles = 5) : max_tiles(max_tiles) {}
    void invalidate();
    void update_tiles(const std::vector<std::tuple<int, int, int>>& wanted);

    int max_tiles;
    int total_loads = 0;
    int total_evicts = 0;
    std::vector<std::tuple<int, int, int>> tiles;
    std::vector<std::string> last_events;

private:
    bool has_signature_ = false;
    std::vector<std::tuple<int, int, int>> last_signature_;
};

class NavigationEngine {
public:
    explicit NavigationEngine(double last_lat = 32.7940, double last_lon = 34.9896,
                              bool has_last_known = false,
                              bool extrapolate_without_gps = true);

    NavSolution step(const NavTickInput& tick);
    NavSolution set_last_known_pos(double lat, double lon, double alt_m);
    MapOrientation toggle_map_orientation();
    MapOrientation map_orientation = MapOrientation::HEAD_UP;
    double gps_lost_sec = 0.0;
    NavGpsStatus gps_status = NavGpsStatus::NAV_FAIL;
    NavSolution last_solution;
    std::size_t rejected_samples_total = 0;
    RAMTileCache tile_cache;
    std::string last_error;

private:
    std::vector<std::tuple<int, int, int>> update_tiles(
        int zoom_level, const std::array<double, 2>& pan_offset_px,
        bool pan_active, int viewport_width);

    double origin_lat_;
    double origin_lon_;
    double lat_;
    double lon_;
    bool has_fix_ever_;
    bool extrapolate_without_gps_;
    double last_alt_m_ = 0.0;
    bool has_alt_ = false;
    double speed_kmh_ = 0.0;
    double last_speed_kmh_ = 0.0;
    double speed_age_sec_ = kSpeedHoldSeconds + 1.0;
    double heading_deg_ = 0.0;
    double distance_km_ = 0.0;
    double elev_gain_m_ = 0.0;
    double pos_uncertainty_m_ = 25.0;
    double heading_alpha_ = 0.18;
};

} // namespace core
