#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <tuple>
#include <vector>

namespace core {

enum class NavGpsStatus { GPS, IMU, NAV_FAIL };
enum class MapOrientation { HEAD_UP, NORTH_UP };
enum class OverlayType { NONE, BRIGHTNESS, ZOOM };
enum class SettingKey { BRIGHTNESS, ZOOM, MAP_ORIENTATION };
constexpr int kZoomMinLevel = 11;
constexpr int kZoomMaxLevel = 16;
constexpr int kZoomDefaultLevel = 14;
inline constexpr std::array<double, 6> kZoomWidthsM{{
    24000.0, 12000.0, 5000.0, 2500.0, 600.0, 150.0
}};
using TileKey = std::tuple<int, int, int>;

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
    std::optional<int> fix_quality;
    std::optional<int> satellites;
    std::optional<double> hdop;
    std::optional<double> geoid_sep_m;
    std::optional<double> utc_epoch_sec;
    std::optional<double> utc_seconds_of_day;
    bool altitude_available = true;
    // Legacy callers provide a bearing; NMEA ingress explicitly marks missing courses.
    bool bearing_valid = true;
    bool speed_available = true;
};

struct NavTickInput {
    double dt_sec = 1.0;
    double sim_time_sec = 0.0;
    std::vector<GpsSample> gps_samples;
    MapOrientation map_orientation = MapOrientation::HEAD_UP;
    double zoom_level = 14;
    std::array<double, 2> pan_offset_px{{0.0, 0.0}};
    bool pan_active = false;
    int viewport_width = 368;
    bool gps_fix_lost = false;
    std::optional<double> speed_elapsed_sec;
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
    std::vector<TileKey> active_tiles;
    std::optional<double> elevation_m;
};

struct RenderSnapshot {
    std::string state = "IDLE_NAV";
    int batt_pct = 100;
    bool charger_connected = false;
    NavGpsStatus gps_status = NavGpsStatus::GPS;
    double gps_lost_sec = 0.0;
    double pos_uncertainty_m = 0.0;
    double lat = 0.0;
    double lon = 0.0;
    double heading_deg = 0.0;
    std::string map_orientation = "HEAD_UP";
    std::string rec_state = "IDLE";
    double distance_km = 0.0;
    double speed_kmh = 0.0;
    double elev_gain_m = 0.0;
    int brightness_pct = 80;
    int zoom = 14;
    OverlayType active_overlay = OverlayType::NONE;
    bool pan_active = false;
    std::array<double, 2> pan_offset_px{{0.0, 0.0}};
    SettingKey settings_selection = SettingKey::BRIGHTNESS;
    std::string page = "MAP";
    double recording_elapsed_sec = 0.0;
    std::string power_level = "NORMAL";
    std::string main_menu_selection = "NAVIGATION";
    std::string clock_hhmm = "--:--";
    std::optional<double> elevation_m;
};

bool validate_gps_sample(const GpsSample& sample);
bool normalize_gps_sample(const GpsSample& sample, GpsSample& normalized);
int clamp_zoom(int zoom);
bool zoom_level_from_test_index(int index, int& zoom);
// Finite fractional zooms round to nearest, ties to even, then clamp to 11..16.
bool clamp_zoom(double zoom, int& normalized);
int clamp_zoom(double zoom) = delete;
bool validate_nav_tick_input(const NavTickInput& input, NavTickInput& normalized,
                             std::size_t& rejected_samples, std::string& error);
bool validate_nav_solution(const NavSolution& solution, NavSolution& normalized,
                           std::string& error);

class NavSolutionGuard {
public:
    NavSolutionGuard() = default;
    explicit NavSolutionGuard(const NavSolution& initial);
    std::optional<NavSolution> accept_or_fallback(const NavSolution& candidate);
    const std::optional<NavSolution>& last_valid() const { return last_valid_; }
    std::size_t fault_count = 0;
    std::string last_error;
private:
    std::optional<NavSolution> last_valid_;
};

enum class UdpIngressMode { HYBRID_SNAPSHOT, RAW_GPS_FOR_CORE };

struct ScenarioInfo {
    uint32_t id = 0;
    std::string status;
    uint64_t first_seq = 0;
    uint32_t change = 0;
    uint32_t start_ms = 0;
    uint32_t change_ms = 0;
    uint32_t sent_ms = 0;
};

struct UdpIngressResult {
    std::optional<RenderSnapshot> snapshot;
    std::vector<TileKey> active_tiles;
    std::optional<std::vector<TileKey>> render_tiles;
    std::optional<GpsSample> gps_sample;
    std::optional<double> zda_utc_epoch_sec;
    uint32_t boot_id = 0;
    uint64_t seq = 0;
    bool has_fix = false;
    double sim_time_sec = 0.0;
    std::optional<ScenarioInfo> scenario;
};

// The caller owns the socket and supplies sequence/monotonic time for NMEA.
// Complementary RMC/GGA sentences in a datagram are merged by fix time.
// Snapshot tile zoom values are indices (zoom - 11), matching nav_udp_protocol.
class UdpIngress {
public:
    using NmeaErrorObserver = void (*)(void*, const char*, bool, bool);
    explicit UdpIngress(UdpIngressMode mode) : mode_(mode) {}
    void set_mode(UdpIngressMode mode) { mode_ = mode; }
    bool parse(const std::string& datagram, int seq, double timestamp_sec,
               UdpIngressResult& result, std::string& error,
               NmeaErrorObserver observer = nullptr, void* observer_context = nullptr) const;
private:
    UdpIngressMode mode_;
};

} // namespace core
