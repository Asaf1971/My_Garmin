#include "nav_core.h"

#include <algorithm>
#include <cmath>
#include <tuple>
#include <vector>

namespace core {

namespace {
const double kEarthRadiusM = 6371000.0;
const double kPi = 3.14159265358979323846;
const double kBoundaryEps = 1e-9;
const double kTileSizes[] = {16000.0, 8000.0, 4000.0, 2000.0, 500.0, 150.0};

double wrap_degrees(double value) {
    double wrapped = std::fmod(value, 360.0);
    if (wrapped < 0.0) wrapped += 360.0;
    return wrapped;
}
}

double haversine_distance_m(double lat1, double lon1, double lat2, double lon2) {
    double p1 = lat1 * kPi / 180.0;
    double p2 = lat2 * kPi / 180.0;
    double dp = (lat2 - lat1) * kPi / 180.0;
    double dl = (lon2 - lon1) * kPi / 180.0;
    double a = std::sin(dp / 2.0) * std::sin(dp / 2.0)
             + std::cos(p1) * std::cos(p2) * std::sin(dl / 2.0) * std::sin(dl / 2.0);
    double c = 2.0 * std::atan2(std::sqrt(a), std::sqrt(std::max(0.0, 1.0 - a)));
    return kEarthRadiusM * c;
}

double calc_bearing_deg(double lat1, double lon1, double lat2, double lon2) {
    double p1 = lat1 * (kPi / 180.0);
    double p2 = lat2 * (kPi / 180.0);
    double dl = (lon2 - lon1) * (kPi / 180.0);
    double y = std::sin(dl) * std::cos(p2);
    double x = std::cos(p1) * std::sin(p2)
             - std::sin(p1) * std::cos(p2) * std::cos(dl);
    return std::fmod(std::atan2(y, x) * (180.0 / kPi) + 360.0, 360.0);
}

double smooth_angle_deg(double current_deg, double target_deg, double alpha) {
    double diff = std::fmod(target_deg - current_deg + 180.0, 360.0);
    if (diff < 0) diff += 360.0;
    diff -= 180.0;
    return wrap_degrees(current_deg + diff * alpha);
}

double damp_heading_deg(double current_deg, double target_deg,
                        double threshold_deg, double alpha) {
    double diff = std::fmod(target_deg - current_deg + 180.0, 360.0);
    if (diff < 0) diff += 360.0;
    diff -= 180.0;
    if (std::abs(diff) <= std::max(0.0, threshold_deg)) {
        return wrap_degrees(current_deg);
    }
    return smooth_angle_deg(current_deg, target_deg, alpha);
}

double zoom_level_to_idx(int zoom_level) {
    int z = std::max(11, std::min(16, zoom_level));
    return static_cast<double>(z - 11);
}

std::pair<double, double> meters_to_latlon(double lat_ref, double lon_ref,
                                           double dx_east_m, double dy_north_m) {
    const double meters_per_deg_lat = 111320.0;
    double meters_per_deg_lon = 111320.0 * std::cos(lat_ref * kPi / 180.0);
    return {lat_ref + dy_north_m / meters_per_deg_lat,
            lon_ref + dx_east_m / meters_per_deg_lon};
}

void RAMTileCache::invalidate() {
    has_signature_ = false;
}

void RAMTileCache::update_tiles(const std::vector<std::tuple<int, int, int>>& wanted) {
    last_events.clear();
    if (has_signature_ && wanted == last_signature_) return;

    auto event = [](const char* action, const std::tuple<int, int, int>& key) {
        return std::string(action) + " Z" + std::to_string(std::get<0>(key)) +
               "[" + std::to_string(std::get<1>(key)) + "," +
               std::to_string(std::get<2>(key)) + "]";
    };
    for (const auto& key : tiles) {
        if (std::find(wanted.begin(), wanted.end(), key) == wanted.end()) {
            ++total_evicts;
            last_events.push_back(event("EVICT", key));
        }
    }

    std::vector<std::tuple<int, int, int>> ordered;
    for (const auto& key : wanted) {
        if (std::find(ordered.begin(), ordered.end(), key) != ordered.end()) continue;
        if (std::find(tiles.begin(), tiles.end(), key) == tiles.end()) {
            ++total_loads;
            last_events.push_back(event("LOAD", key));
        }
        ordered.push_back(key);
    }
    while (static_cast<int>(ordered.size()) > max_tiles && !ordered.empty()) {
        ++total_evicts;
        last_events.push_back(event("EVICT", ordered.front()));
        ordered.erase(ordered.begin());
    }
    tiles = ordered;
    last_signature_ = tiles;
    has_signature_ = true;
}

NavigationEngine::NavigationEngine(double last_lat, double last_lon, bool has_last_known,
                                   bool extrapolate_without_gps)
    : origin_lat_(last_lat), origin_lon_(last_lon), lat_(last_lat), lon_(last_lon),
      has_fix_ever_(has_last_known), extrapolate_without_gps_(extrapolate_without_gps) {
    gps_status = has_last_known ? NavGpsStatus::IMU : NavGpsStatus::NAV_FAIL;
    pos_uncertainty_m_ = has_last_known ? 5.0 : 25.0;
    last_solution = {lat_, lon_, 0.0, 0.0, 0.0, 0.0, gps_status,
                     gps_lost_sec, pos_uncertainty_m_, {}};
}

NavSolution NavigationEngine::set_last_known_pos(double lat, double lon, double alt_m) {
    origin_lat_ = lat_; origin_lon_ = lon_;
    lat_ = lat; lon_ = lon;
    origin_lat_ = lat; origin_lon_ = lon;
    has_fix_ever_ = true;
    last_alt_m_ = alt_m; has_alt_ = true;
    gps_lost_sec = 0.0;
    pos_uncertainty_m_ = 5.0;
    gps_status = NavGpsStatus::IMU;
    auto selected = update_tiles(11, {{0.0, 0.0}}, false, 368);
    last_solution = {lat_, lon_, speed_kmh_, heading_deg_, distance_km_, elev_gain_m_,
                     gps_status, 0.0, pos_uncertainty_m_, selected};
    last_solution.elevation_m = last_alt_m_;
    return last_solution;
}

MapOrientation NavigationEngine::toggle_map_orientation() {
    map_orientation = map_orientation == MapOrientation::HEAD_UP
                    ? MapOrientation::NORTH_UP : MapOrientation::HEAD_UP;
    return map_orientation;
}

NavSolution NavigationEngine::step(const NavTickInput& tick) {
    NavTickInput valid_tick;
    std::size_t rejected = 0;
    if (!validate_nav_tick_input(tick, valid_tick, rejected, last_error)) {
        return last_solution;
    }
    rejected_samples_total += rejected;
    map_orientation = valid_tick.map_orientation;
    const std::vector<GpsSample>& accepted = valid_tick.gps_samples;
    speed_age_sec_ = std::min(kSpeedHoldSeconds + 1.0,
                              speed_age_sec_ + valid_tick.speed_elapsed_sec.value_or(valid_tick.dt_sec));
    if (valid_tick.gps_fix_lost) speed_age_sec_ = kSpeedHoldSeconds + 1.0;

    if (!accepted.empty()) {
        for (const GpsSample& sample : accepted) {
            if (has_fix_ever_) {
                double seg = haversine_distance_m(lat_, lon_, sample.lat, sample.lon);
                if (std::isfinite(seg) && seg >= 0.0) distance_km_ += seg / 1000.0;
                if (has_alt_ && sample.altitude_available) {
                    double dalt = sample.alt_m - last_alt_m_;
                    if (dalt > 0.0) elev_gain_m_ += dalt;
                }
            } else {
                origin_lat_ = sample.lat;
                origin_lon_ = sample.lon;
                has_fix_ever_ = true;
            }
            lat_ = sample.lat;
            lon_ = sample.lon;
            if (sample.altitude_available) {
                last_alt_m_ = sample.alt_m;
                has_alt_ = true;
            }
            if (sample.speed_available) {
                last_speed_kmh_ = std::max(0.0, sample.speed_mps * 3.6);
                speed_age_sec_ = 0.0;
            }
            speed_kmh_ = speed_age_sec_ <= kSpeedHoldSeconds ? last_speed_kmh_ : 0.0;
            if (sample.bearing_valid && speed_kmh_ >= kHeadingMinSpeedKmh) {
                double bearing = wrap_degrees(sample.bearing_deg);
                if (map_orientation == MapOrientation::HEAD_UP)
                    heading_deg_ = damp_heading_deg(heading_deg_, bearing, 1.0, heading_alpha_);
                else
                    heading_deg_ = smooth_angle_deg(heading_deg_, bearing, heading_alpha_);
            }
        }
        gps_lost_sec = 0.0;
        pos_uncertainty_m_ = 2.0;
        gps_status = NavGpsStatus::GPS;
    } else {
        gps_lost_sec += valid_tick.dt_sec;
        gps_status = gps_lost_sec <= 300.0 ? NavGpsStatus::IMU : NavGpsStatus::NAV_FAIL;
        if (!extrapolate_without_gps_ && speed_age_sec_ > kSpeedHoldSeconds)
            speed_kmh_ = 0.0;
        double speed_mps = std::max(0.0, speed_kmh_ / 3.6);
        if (extrapolate_without_gps_ && speed_mps > 0.0 && has_fix_ever_) {
            double step_dist = speed_mps * valid_tick.dt_sec;
            double rad = heading_deg_ * kPi / 180.0;
            double east = std::sin(rad) * step_dist;
            double north = std::cos(rad) * step_dist;
            auto moved = meters_to_latlon(lat_, lon_, east, north);
            lat_ = moved.first; lon_ = moved.second;
            distance_km_ += step_dist / 1000.0;
        } else if (speed_mps == 0.0) {
            speed_kmh_ = 0.0;
        }
        double drift = gps_status == NavGpsStatus::IMU ? 0.35 : 1.2;
        pos_uncertainty_m_ = std::min(5000.0, pos_uncertainty_m_ + drift * valid_tick.dt_sec);
    }

    int zoom = has_fix_ever_ ? static_cast<int>(valid_tick.zoom_level) : 11;
    auto selected = update_tiles(zoom, valid_tick.pan_offset_px, valid_tick.pan_active, valid_tick.viewport_width);
    NavSolution candidate{lat_, lon_, speed_kmh_, heading_deg_, distance_km_,
                          elev_gain_m_, gps_status, gps_lost_sec,
                          pos_uncertainty_m_, selected};
    if (has_alt_) candidate.elevation_m = last_alt_m_;
    NavSolution clean;
    if (validate_nav_solution(candidate, clean, last_error)) last_solution = clean;
    return last_solution;
}

std::vector<std::tuple<int, int, int>> NavigationEngine::update_tiles(
    int zoom, const std::array<double, 2>& pan_offset_px, bool pan_active,
    int viewport_width) {
    int zidx = static_cast<int>(zoom_level_to_idx(zoom));
    double tile_size = kTileSizes[zidx];
    double pan_x = pan_active ? pan_offset_px[0] : 0.0;
    double pan_y = pan_active ? pan_offset_px[1] : 0.0;
    if (map_orientation == MapOrientation::HEAD_UP) {
        double rad = -heading_deg_ * kPi / 180.0;
        double rotated_x = pan_x * std::cos(rad) - pan_y * std::sin(rad);
        pan_y = pan_x * std::sin(rad) + pan_y * std::cos(rad);
        pan_x = rotated_x;
    }
    double px_per_m = viewport_width / kZoomWidthsM[zidx];
    auto look = meters_to_latlon(lat_, lon_, -pan_x / px_per_m, pan_y / px_per_m);
    double meters_per_deg_lat = 111320.0;
    double meters_per_deg_lon = 111320.0 * std::cos((origin_lat_ + look.first) * 0.5 * kPi / 180.0);
    double dx = (look.second - origin_lon_) * meters_per_deg_lon;
    double dy = (look.first - origin_lat_) * meters_per_deg_lat;
    int tx = static_cast<int>(std::floor(dx / tile_size + kBoundaryEps));
    int ty = static_cast<int>(std::floor(dy / tile_size + kBoundaryEps));
    double local_x = dx - tx * tile_size;
    double local_y = dy - ty * tile_size;
    double dist_w = local_x;
    double dist_e = tile_size - local_x;
    double dist_s = local_y;
    double dist_n = tile_size - local_y;
    double rad = heading_deg_ * kPi / 180.0;
    double dir_e = std::sin(rad);
    double dir_n = std::cos(rad);

    struct Candidate { int x; int y; double distance; };
    std::vector<Candidate> candidates = {
        {tx + 1, ty, dist_e - 0.25 * tile_size * std::max(0.0, dir_e)},
        {tx - 1, ty, dist_w - 0.25 * tile_size * std::max(0.0, -dir_e)},
        {tx, ty + 1, dist_n - 0.25 * tile_size * std::max(0.0, dir_n)},
        {tx, ty - 1, dist_s - 0.25 * tile_size * std::max(0.0, -dir_n)},
        {tx + 1, ty - 1, std::hypot(dist_e, dist_s) - 0.30 * tile_size * std::max(0.0, dir_e) * std::max(0.0, -dir_n)},
        {tx + 1, ty + 1, std::hypot(dist_e, dist_n) - 0.30 * tile_size * std::max(0.0, dir_e) * std::max(0.0, dir_n)},
        {tx - 1, ty - 1, std::hypot(dist_w, dist_s) - 0.30 * tile_size * std::max(0.0, -dir_e) * std::max(0.0, -dir_n)},
        {tx - 1, ty + 1, std::hypot(dist_w, dist_n) - 0.30 * tile_size * std::max(0.0, -dir_e) * std::max(0.0, dir_n)},
    };
    std::stable_sort(candidates.begin(), candidates.end(),
                     [](const Candidate& a, const Candidate& b) { return a.distance < b.distance; });

    std::vector<std::tuple<int, int, int>> selected;
    selected.push_back({zidx, tx, ty});
    for (const Candidate& candidate : candidates) {
        std::tuple<int, int, int> key{zidx, candidate.x, candidate.y};
        if (std::find(selected.begin(), selected.end(), key) == selected.end())
            selected.push_back(key);
        if (static_cast<int>(selected.size()) >= tile_cache.max_tiles) break;
    }

    tile_cache.update_tiles(selected);
    return selected;
}

} // namespace core
