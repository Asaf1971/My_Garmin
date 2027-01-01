#include "comm_and_io.h"
#include "utc_time.h"

#include <cmath>
#include <algorithm>
#include <cerrno>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <map>
#include <sstream>

namespace core {

namespace {
double wrap_degrees(double value) {
    double result = std::fmod(value, 360.0);
    return result < 0.0 ? result + 360.0 : result;
}

bool valid_orientation(MapOrientation value) {
    return value == MapOrientation::HEAD_UP || value == MapOrientation::NORTH_UP;
}

bool valid_tile_keys(const std::vector<TileKey>& tiles) {
    if (tiles.size() > 5) return false;
    for (auto it = tiles.begin(); it != tiles.end(); ++it) {
        if (std::find(tiles.begin(), it, *it) != it) return false;
    }
    return true;
}
}

bool validate_gps_sample(const GpsSample& sample) {
    if (sample.source != "UDP" && sample.source != "GPX") return false;
    if (sample.seq < 0 || !sample.valid) return false;
    const double nums[] = {
        sample.timestamp_sec, sample.lat, sample.lon, sample.alt_m,
        sample.speed_mps, sample.bearing_deg
    };
    for (double value : nums) if (!std::isfinite(value)) return false;
    if ((sample.fix_quality && (*sample.fix_quality < 0 || *sample.fix_quality > 9)) ||
        (sample.satellites && (*sample.satellites < 0 || *sample.satellites > 99)) ||
        (sample.hdop && (!std::isfinite(*sample.hdop) || *sample.hdop < 0)) ||
        (sample.geoid_sep_m && !std::isfinite(*sample.geoid_sep_m)) ||
        (sample.utc_epoch_sec && (!std::isfinite(*sample.utc_epoch_sec) || *sample.utc_epoch_sec < 0)) ||
        (sample.utc_seconds_of_day && (!std::isfinite(*sample.utc_seconds_of_day) ||
            *sample.utc_seconds_of_day < 0 || *sample.utc_seconds_of_day >= 86400)))
        return false;
    return sample.timestamp_sec >= 0.0 &&
           sample.lat >= -90.0 && sample.lat <= 90.0 &&
           sample.lon >= -180.0 && sample.lon <= 180.0 &&
           sample.speed_mps >= 0.0;
}

bool normalize_gps_sample(const GpsSample& sample, GpsSample& normalized) {
    if (!validate_gps_sample(sample)) return false;
    normalized = sample;
    normalized.bearing_deg = wrap_degrees(sample.bearing_deg);
    return true;
}

int clamp_zoom(int zoom) {
    return std::max(kZoomMinLevel, std::min(kZoomMaxLevel, zoom));
}

bool zoom_level_from_test_index(int index, int& zoom) {
    if (index < 0 || index > kZoomMaxLevel - kZoomMinLevel) return false;
    zoom = kZoomMinLevel + index;
    return true;
}

bool clamp_zoom(double zoom, int& normalized) {
    if (!std::isfinite(zoom)) return false;
    zoom = std::max(static_cast<double>(kZoomMinLevel),
                    std::min(static_cast<double>(kZoomMaxLevel), zoom));
    const double lower = std::floor(zoom);
    const double fraction = zoom - lower;
    normalized = static_cast<int>(fraction > 0.5 ||
        (fraction == 0.5 && static_cast<int>(lower) % 2) ? lower + 1.0 : lower);
    return true;
}

bool validate_nav_tick_input(const NavTickInput& input, NavTickInput& normalized,
                             std::size_t& rejected_samples, std::string& error) {
    rejected_samples = 0;
    error.clear();
    int zoom;
    if (!std::isfinite(input.dt_sec) || input.dt_sec <= 0 ||
        (input.speed_elapsed_sec && (!std::isfinite(*input.speed_elapsed_sec) ||
                                     *input.speed_elapsed_sec < 0)) ||
        !std::isfinite(input.sim_time_sec) || input.sim_time_sec < 0 ||
        !valid_orientation(input.map_orientation) ||
        !clamp_zoom(input.zoom_level, zoom) ||
        !std::isfinite(input.pan_offset_px[0]) || !std::isfinite(input.pan_offset_px[1]) ||
        input.viewport_width <= 0) {
        error = "Invalid NavTickInput";
        return false;
    }
    NavTickInput clean = input;
    clean.zoom_level = zoom;
    clean.gps_samples.clear();
    for (const auto& sample : input.gps_samples) {
        GpsSample clean_sample;
        if (normalize_gps_sample(sample, clean_sample)) clean.gps_samples.push_back(clean_sample);
        else ++rejected_samples;
    }
    normalized = std::move(clean);
    return true;
}

bool validate_nav_solution(const NavSolution& solution, NavSolution& normalized,
                           std::string& error) {
    error.clear();
    const double values[] = {solution.lat, solution.lon, solution.speed_kmh,
        solution.heading_deg, solution.distance_km, solution.elev_gain_m,
        solution.gps_lost_sec, solution.pos_uncertainty_m};
    for (double value : values) {
        if (!std::isfinite(value)) {
            error = "Non-finite value detected in NavSolution";
            return false;
        }
    }
    if (solution.elevation_m && !std::isfinite(*solution.elevation_m)) {
        error = "Invalid elevation in NavSolution";
        return false;
    }
    if (solution.gps_status != NavGpsStatus::GPS && solution.gps_status != NavGpsStatus::IMU &&
        solution.gps_status != NavGpsStatus::NAV_FAIL) {
        error = "Invalid NavGpsStatus";
        return false;
    }
    if (solution.lat < -90 || solution.lat > 90 || solution.lon < -180 || solution.lon > 180 ||
        solution.gps_lost_sec < 0 || solution.pos_uncertainty_m < 0) {
        error = "NavSolution out of range";
        return false;
    }
    if (!valid_tile_keys(solution.active_tiles)) {
        error = "NavSolution active tiles must be unique and contain at most five keys";
        return false;
    }
    normalized = solution;
    normalized.heading_deg = wrap_degrees(solution.heading_deg);
    return true;
}

NavSolutionGuard::NavSolutionGuard(const NavSolution& initial) {
    NavSolution clean;
    std::string error;
    if (validate_nav_solution(initial, clean, error)) last_valid_ = clean;
}

std::optional<NavSolution> NavSolutionGuard::accept_or_fallback(const NavSolution& candidate) {
    NavSolution clean;
    if (validate_nav_solution(candidate, clean, last_error)) last_valid_ = clean;
    else ++fault_count;
    return last_valid_;
}

namespace {

struct Json {
    enum class Type { Null, Boolean, Number, String, Array, Object } type = Type::Null;
    bool boolean = false;
    double number = 0;
    std::string text;
    std::vector<Json> array;
    std::map<std::string, Json> object;
};

bool valid_utf8(const std::string& data) {
    for (std::size_t i = 0; i < data.size();) {
        const unsigned char first = static_cast<unsigned char>(data[i++]);
        if (first < 0x80) continue;
        unsigned count;
        unsigned code;
        unsigned minimum;
        if (first >= 0xc2 && first <= 0xdf) { count = 1; code = first & 0x1f; minimum = 0x80; }
        else if (first >= 0xe0 && first <= 0xef) { count = 2; code = first & 0x0f; minimum = 0x800; }
        else if (first >= 0xf0 && first <= 0xf4) { count = 3; code = first & 0x07; minimum = 0x10000; }
        else return false;
        if (i + count > data.size()) return false;
        while (count--) {
            const unsigned char next = static_cast<unsigned char>(data[i++]);
            if ((next & 0xc0) != 0x80) return false;
            code = (code << 6) | (next & 0x3f);
        }
        if (code < minimum || code > 0x10ffff || (code >= 0xd800 && code <= 0xdfff)) return false;
    }
    return true;
}

class JsonParser {
public:
    explicit JsonParser(const std::string& input) : input_(input) {}
    bool parse(Json& value) {
        return input_.size() <= 8192 && valid_utf8(input_) &&
            parse_value(value, 0) && (space(), pos_ == input_.size());
    }
private:
    const std::string& input_;
    std::size_t pos_ = 0;

    void space() {
        while (pos_ < input_.size() &&
               (input_[pos_] == ' ' || input_[pos_] == '\t' ||
                input_[pos_] == '\r' || input_[pos_] == '\n')) ++pos_;
    }
    bool take(char c) {
        space();
        if (pos_ == input_.size() || input_[pos_] != c) return false;
        ++pos_;
        return true;
    }
    bool literal(const char* value) {
        const std::string token(value);
        if (input_.compare(pos_, token.size(), token) != 0) return false;
        pos_ += token.size();
        return true;
    }
    bool hex_code(unsigned& value) {
        if (pos_ + 4 > input_.size()) return false;
        value = 0;
        for (int i = 0; i < 4; ++i) {
            char h = input_[pos_++];
            value <<= 4;
            if (h >= '0' && h <= '9') value += h - '0';
            else if (h >= 'a' && h <= 'f') value += h - 'a' + 10;
            else if (h >= 'A' && h <= 'F') value += h - 'A' + 10;
            else return false;
        }
        return true;
    }
    bool string(std::string& output) {
        if (!take('"')) return false;
        while (pos_ < input_.size()) {
            unsigned char c = static_cast<unsigned char>(input_[pos_++]);
            if (c == '"') return true;
            if (c < 0x20) return false;
            if (c == '\\') {
                if (pos_ == input_.size()) return false;
                c = static_cast<unsigned char>(input_[pos_++]);
                switch (c) {
                    case '"': case '\\': case '/': output.push_back(static_cast<char>(c)); break;
                    case 'b': output.push_back('\b'); break;
                    case 'f': output.push_back('\f'); break;
                    case 'n': output.push_back('\n'); break;
                    case 'r': output.push_back('\r'); break;
                    case 't': output.push_back('\t'); break;
                    case 'u': {
                        unsigned value;
                        if (!hex_code(value)) return false;
                        if (value >= 0xd800 && value <= 0xdbff) {
                            if (pos_ + 2 > input_.size() || input_[pos_] != '\\' ||
                                input_[pos_ + 1] != 'u') return false;
                            pos_ += 2;
                            unsigned low;
                            if (!hex_code(low) || low < 0xdc00 || low > 0xdfff) return false;
                            value = 0x10000 + ((value - 0xd800) << 10) + low - 0xdc00;
                        }
                        else if (value >= 0xdc00 && value <= 0xdfff) return false;
                        if (value < 0x80) output.push_back(static_cast<char>(value));
                        else if (value < 0x800) {
                            output.push_back(static_cast<char>(0xc0 | (value >> 6)));
                            output.push_back(static_cast<char>(0x80 | (value & 0x3f)));
                        } else if (value < 0x10000) {
                            output.push_back(static_cast<char>(0xe0 | (value >> 12)));
                            output.push_back(static_cast<char>(0x80 | ((value >> 6) & 0x3f)));
                            output.push_back(static_cast<char>(0x80 | (value & 0x3f)));
                        } else {
                            output.push_back(static_cast<char>(0xf0 | (value >> 18)));
                            output.push_back(static_cast<char>(0x80 | ((value >> 12) & 0x3f)));
                            output.push_back(static_cast<char>(0x80 | ((value >> 6) & 0x3f)));
                            output.push_back(static_cast<char>(0x80 | (value & 0x3f)));
                        }
                        break;
                    }
                    default: return false;
                }
            } else output.push_back(static_cast<char>(c));
        }
        return false;
    }
    bool number(Json& result) {
        const std::size_t start = pos_;
        if (pos_ < input_.size() && input_[pos_] == '-') ++pos_;
        if (pos_ == input_.size()) return false;
        if (input_[pos_] == '0') ++pos_;
        else {
            if (input_[pos_] < '1' || input_[pos_] > '9') return false;
            while (pos_ < input_.size() && std::isdigit(static_cast<unsigned char>(input_[pos_]))) ++pos_;
        }
        if (pos_ < input_.size() && input_[pos_] == '.') {
            ++pos_;
            const std::size_t digits = pos_;
            while (pos_ < input_.size() && std::isdigit(static_cast<unsigned char>(input_[pos_]))) ++pos_;
            if (digits == pos_) return false;
        }
        if (pos_ < input_.size() && (input_[pos_] == 'e' || input_[pos_] == 'E')) {
            ++pos_;
            if (pos_ < input_.size() && (input_[pos_] == '+' || input_[pos_] == '-')) ++pos_;
            const std::size_t digits = pos_;
            while (pos_ < input_.size() && std::isdigit(static_cast<unsigned char>(input_[pos_]))) ++pos_;
            if (digits == pos_) return false;
        }
        result.type = Json::Type::Number;
        result.text = input_.substr(start, pos_ - start);
        char* end = nullptr;
        result.number = std::strtod(result.text.c_str(), &end);
        return end && *end == '\0';
    }
    bool parse_value(Json& result, unsigned depth) {
        if (depth > 16) return false;
        space();
        if (pos_ == input_.size()) return false;
        char c = input_[pos_];
        if (c == '"') {
            result.type = Json::Type::String;
            return string(result.text);
        }
        if (c == '{') {
            ++pos_;
            result.type = Json::Type::Object;
            if (take('}')) return true;
            do {
                std::string key;
                Json value;
                if (!string(key) || !take(':') || !parse_value(value, depth + 1) ||
                    !result.object.emplace(key, std::move(value)).second) return false;
                if (take('}')) return true;
            } while (take(','));
            return false;
        }
        if (c == '[') {
            ++pos_;
            result.type = Json::Type::Array;
            if (take(']')) return true;
            do {
                Json value;
                if (!parse_value(value, depth + 1)) return false;
                result.array.push_back(std::move(value));
                if (take(']')) return true;
            } while (take(','));
            return false;
        }
        if (c == 't' || c == 'f') {
            result.type = Json::Type::Boolean;
            result.boolean = c == 't';
            return literal(result.boolean ? "true" : "false");
        }
        if (c == 'n') return literal("null");
        return number(result);
    }
};

const Json* field(const Json& object, const char* name) {
    if (object.type != Json::Type::Object) return nullptr;
    auto it = object.object.find(name);
    return it == object.object.end() ? nullptr : &it->second;
}

bool number(const Json* value, double min, double max, double& out) {
    if (!value || value->type != Json::Type::Number || !std::isfinite(value->number) ||
        value->number < min || value->number > max) return false;
    out = value->number;
    return true;
}

bool integer(const Json* value, int min, int max, int& out) {
    double d;
    if (!number(value, min, max, d) || value->text.find_first_of(".eE") != std::string::npos) return false;
    out = static_cast<int>(d);
    return true;
}

bool unsigned_integer(const Json* value, uint64_t max, uint64_t& out) {
    if (!value || value->type != Json::Type::Number || value->text.empty() ||
        (value->text[0] == '-' && value->text != "-0") ||
        value->text.find_first_of(".eE") != std::string::npos) return false;
    errno = 0;
    char* end = nullptr;
    const unsigned long long parsed = std::strtoull(value->text.c_str(), &end, 10);
    if (errno == ERANGE || !end || *end || parsed > max) return false;
    out = static_cast<uint64_t>(parsed);
    return true;
}

bool boolean(const Json* value, bool& out) {
    if (!value || value->type != Json::Type::Boolean) return false;
    out = value->boolean;
    return true;
}

bool text(const Json* value, std::string& out) {
    if (!value || value->type != Json::Type::String) return false;
    out = value->text;
    return true;
}

bool one_of(const std::string& value, std::initializer_list<const char*> choices) {
    for (const char* choice : choices) if (value == choice) return true;
    return false;
}

bool parse_snapshot(const std::string& data, UdpIngressResult& output, std::string& error) {
    Json root;
    if (!JsonParser(data).parse(root) || root.type != Json::Type::Object) {
        error = "Invalid snapshot JSON";
        return false;
    }
    RenderSnapshot s;
    std::string type, status, overlay, setting, track;
    int version;
    uint64_t boot, seq;
    double sim_time;
    bool has_fix, power_simulated;
    if (!text(field(root, "msg_type"), type) || type != "NAV_RENDER_SNAPSHOT" ||
        !integer(field(root, "version"), 1, 1, version) ||
        !unsigned_integer(field(root, "boot_id"), UINT32_MAX, boot) ||
        !unsigned_integer(field(root, "seq"), UINT64_MAX, seq) ||
        !number(field(root, "sim_time_sec"), 0, 1e15, sim_time) ||
        !integer(field(root, "zoom"), 11, 16, s.zoom) ||
        !number(field(root, "lat"), -90, 90, s.lat) ||
        !number(field(root, "lon"), -180, 180, s.lon) ||
        !number(field(root, "speed_kmh"), 0, 1e7, s.speed_kmh) ||
        !number(field(root, "heading_deg"), 0, 360, s.heading_deg) || s.heading_deg >= 360 ||
        !number(field(root, "distance_km"), 0, 1e12, s.distance_km) ||
        !number(field(root, "elev_gain_m"), 0, 1e12, s.elev_gain_m) ||
        !number(field(root, "gps_lost_sec"), 0, 1e15, s.gps_lost_sec) ||
        !number(field(root, "pos_uncertainty_m"), 0, 1e12, s.pos_uncertainty_m) ||
        !text(field(root, "gps_status"), status) ||
        !one_of(status, {"GPS", "IMU", "NAV_FAIL"}) ||
        !text(field(root, "state"), s.state) ||
        !one_of(s.state, {"POWER_ON", "POWER_OFF", "MAIN_MENU", "NAV_RECORDING", "SETTINGS", "FIRMWARE_UPDATE", "ERROR"}) ||
        !text(field(root, "rec_state"), s.rec_state) ||
        !one_of(s.rec_state, {"IDLE_NAV", "RECORDING", "PAUSED"}) ||
        !text(field(root, "map_orientation"), s.map_orientation) ||
        !one_of(s.map_orientation, {"HEAD_UP", "NORTH_UP"}) ||
        !text(field(root, "active_overlay"), overlay) ||
        !one_of(overlay, {"NONE", "BRIGHTNESS", "ZOOM"}) ||
        !text(field(root, "settings_selection"), setting) ||
        !one_of(setting, {"BRIGHTNESS", "ZOOM", "MAP_ORIENTATION"}) ||
        !text(field(root, "track_status"), track) ||
        !one_of(track, {"PLAYING", "SD_ERROR", "TRACK_ERROR"}) ||
        !integer(field(root, "brightness_pct"), 0, 100, s.brightness_pct) ||
        !integer(field(root, "batt_pct"), 0, 100, s.batt_pct) ||
        !boolean(field(root, "charger_connected"), s.charger_connected) ||
        !boolean(field(root, "pan_active"), s.pan_active) ||
        !boolean(field(root, "has_fix"), has_fix) ||
        !boolean(field(root, "power_simulated"), power_simulated) ||
        (!has_fix && status == "GPS")) {
        error = "Invalid snapshot field";
        return false;
    }
    const Json* elevation = field(root, "elevation_m");
    if (elevation && elevation->type != Json::Type::Null) {
        double value;
        if (!number(elevation, -std::numeric_limits<double>::max(),
                    std::numeric_limits<double>::max(), value)) {
            error = "Invalid snapshot elevation";
            return false;
        }
        s.elevation_m = value;
    }
    s.gps_status = status == "GPS" ? NavGpsStatus::GPS : status == "IMU" ? NavGpsStatus::IMU : NavGpsStatus::NAV_FAIL;
    s.active_overlay = overlay == "BRIGHTNESS" ? OverlayType::BRIGHTNESS : overlay == "ZOOM" ? OverlayType::ZOOM : OverlayType::NONE;
    s.settings_selection = setting == "ZOOM" ? SettingKey::ZOOM : setting == "MAP_ORIENTATION" ? SettingKey::MAP_ORIENTATION : SettingKey::BRIGHTNESS;
    const Json* pan = field(root, "pan_offset_px");
    const Json* tiles = field(root, "active_tiles");
    if (!pan || pan->type != Json::Type::Array || pan->array.size() != 2 ||
        !number(&pan->array[0], -1e7, 1e7, s.pan_offset_px[0]) ||
        !number(&pan->array[1], -1e7, 1e7, s.pan_offset_px[1]) ||
        !tiles || tiles->type != Json::Type::Array || tiles->array.size() > 5) {
        error = "Invalid snapshot pan or tile list";
        return false;
    }
    if (const Json* page = field(root, "page")) {
        if (!text(page, s.page) || !one_of(s.page, {"MAP", "STATS"})) {
            error = "Invalid snapshot page";
            return false;
        }
    }
    if (const Json* elapsed = field(root, "recording_elapsed_sec")) {
        if (!number(elapsed, 0, 1e15, s.recording_elapsed_sec)) {
            error = "Invalid recording elapsed time";
            return false;
        }
    }
    if (const Json* power = field(root, "power_level")) {
        if (!text(power, s.power_level) ||
            !one_of(s.power_level, {"NORMAL", "LOW_POWER", "SAFE_MODE"})) {
            error = "Invalid snapshot power level";
            return false;
        }
    }
    if (const Json* selection = field(root, "main_menu_selection")) {
        if (!text(selection, s.main_menu_selection) ||
            !one_of(s.main_menu_selection, {"NAVIGATION", "BATTERY", "BRIGHTNESS", "SETTINGS"})) {
            error = "Invalid main menu selection";
            return false;
        }
    }
    const Json* clock = field(root, "clock_hhmm");
    if (clock && clock->type != Json::Type::Null) {
        if (!text(clock, s.clock_hhmm)) {
            error = "Invalid snapshot clock";
            return false;
        }
    } else {
        const int minutes = static_cast<int>(std::floor(std::fmod(sim_time, 86400.0) / 60.0));
        char label[6];
        std::snprintf(label, sizeof(label), "%02d:%02d", minutes / 60, minutes % 60);
        s.clock_hhmm = label;
    }
    std::vector<TileKey> keys;
    for (const auto& tile : tiles->array) {
        int z, x, y;
        if (tile.type != Json::Type::Array || tile.array.size() != 3 ||
            !integer(&tile.array[0], 0, 5, z) || z != s.zoom - 11 ||
            !integer(&tile.array[1], std::numeric_limits<int>::min(), std::numeric_limits<int>::max(), x) ||
            !integer(&tile.array[2], std::numeric_limits<int>::min(), std::numeric_limits<int>::max(), y)) {
            error = "Invalid tile key";
            return false;
        }
        TileKey key{z, x, y};
        keys.push_back(key);
    }
    if (!valid_tile_keys(keys)) {
        error = "Duplicate tile key";
        return false;
    }
    std::optional<std::vector<TileKey>> render_keys;
    if (const Json* render = field(root, "render_tiles")) {
        if (render->type != Json::Type::Array || render->array.empty() || render->array.size() > 16) {
            error = "Invalid render tile list";
            return false;
        }
        std::vector<TileKey> osm;
        for (const auto& tile : render->array) {
            int z, x, y;
            if (tile.type != Json::Type::Array || tile.array.size() != 3 ||
                !integer(&tile.array[0], s.zoom, s.zoom, z) ||
                !integer(&tile.array[1], 0, (1 << s.zoom) - 1, x) ||
                !integer(&tile.array[2], 0, (1 << s.zoom) - 1, y)) {
                error = "Invalid OSM render tile";
                return false;
            }
            TileKey key{z, x, y};
            if (std::find(osm.begin(), osm.end(), key) != osm.end()) {
                error = "Duplicate OSM render tile";
                return false;
            }
            osm.push_back(key);
        }
        render_keys = std::move(osm);
    }
    std::optional<ScenarioInfo> scenario_info;
    if (const Json* scenario = field(root, "scenario")) {
        uint64_t id, first, change, start, changed, sent;
        std::string scenario_status;
        if (!unsigned_integer(field(*scenario, "id"), UINT32_MAX, id) || id == 0 ||
            !text(field(*scenario, "status"), scenario_status) ||
            !one_of(scenario_status, {"running", "complete", "aborted"}) ||
            !unsigned_integer(field(*scenario, "first_seq"), seq, first) ||
            !unsigned_integer(field(*scenario, "change"), UINT32_MAX, change) ||
            !unsigned_integer(field(*scenario, "start_ms"), UINT32_MAX, start) ||
            !unsigned_integer(field(*scenario, "change_ms"), UINT32_MAX, changed) ||
            !unsigned_integer(field(*scenario, "sent_ms"), UINT32_MAX, sent)) {
            error = "Invalid scenario";
            return false;
        }
        scenario_info = ScenarioInfo{static_cast<uint32_t>(id), scenario_status, first,
            static_cast<uint32_t>(change), static_cast<uint32_t>(start),
            static_cast<uint32_t>(changed), static_cast<uint32_t>(sent)};
    }
    output.snapshot = s;
    output.active_tiles = std::move(keys);
    output.render_tiles = std::move(render_keys);
    output.boot_id = static_cast<uint32_t>(boot);
    output.seq = seq;
    output.has_fix = has_fix;
    output.sim_time_sec = sim_time;
    output.scenario = std::move(scenario_info);
    return true;
}

bool nmea_number(const std::string& value, double& out) {
    if (value.empty()) return false;
    char* end = nullptr;
    out = std::strtod(value.c_str(), &end);
    return end != value.c_str() && *end == '\0' && std::isfinite(out);
}

bool nmea_coordinate(const std::string& raw, const std::string& hemisphere,
                     bool latitude, double& result) {
    double encoded;
    if (!nmea_number(raw, encoded) || encoded < 0 ||
        (latitude ? !one_of(hemisphere, {"N", "S"}) : !one_of(hemisphere, {"E", "W"}))) return false;
    const double degrees = std::floor(encoded / 100.0);
    const double minutes = encoded - degrees * 100.0;
    if (minutes >= 60.0) return false;
    result = degrees + minutes / 60.0;
    if (hemisphere == "S" || hemisphere == "W") result = -result;
    return latitude ? result >= -90 && result <= 90 : result >= -180 && result <= 180;
}

bool nmea_integer(const std::string& text, int limit, int& value) {
    if (text.empty() || text.size() > 2) return false;
    value = 0;
    for (char c : text) {
        if (c < '0' || c > '9') return false;
        value = value * 10 + c - '0';
    }
    return value <= limit;
}

bool nmea_clock(const std::string& text, int& hour, int& minute, double& second) {
    if (text.size() < 6 ||
        !std::all_of(text.begin(), text.begin() + 6, [](unsigned char c) { return std::isdigit(c); }) ||
        (text.size() > 6 && (text[6] != '.' || text.size() == 7 ||
            !std::all_of(text.begin() + 7, text.end(), [](unsigned char c) { return std::isdigit(c); }))))
        return false;
    hour = (text[0] - '0') * 10 + text[1] - '0';
    minute = (text[2] - '0') * 10 + text[3] - '0';
    return nmea_number(text.substr(4), second) && hour < 24 && minute < 60 &&
        second >= 0 && second < 60;
}

bool parse_nmea(const std::string& data, int seq, double timestamp, UdpIngressResult& output,
                std::string& type, std::string& fix_time, std::string& error,
                bool& negative_speed) {
    negative_speed = false;
    if (data.size() > 2048) {
        error = "NMEA datagram too large";
        return false;
    }
    const auto first = data.find_first_not_of(" \t\r\n");
    const auto last = data.find_last_not_of(" \t\r\n");
    if (first == std::string::npos || data[first] != '$') {
        error = "Invalid NMEA sentence";
        return false;
    }
    std::string sentence = data.substr(first + 1, last - first);
    const auto star = sentence.find('*');
    if (star != std::string::npos) {
        if (star + 3 != sentence.size() ||
            !std::isxdigit(static_cast<unsigned char>(sentence[star + 1])) ||
            !std::isxdigit(static_cast<unsigned char>(sentence[star + 2]))) {
            error = "Invalid NMEA checksum";
            return false;
        }
        unsigned checksum = 0;
        for (std::size_t i = 0; i < star; ++i) checksum ^= static_cast<unsigned char>(sentence[i]);
        const unsigned expected = static_cast<unsigned>(std::strtoul(sentence.c_str() + star + 1, nullptr, 16));
        if (checksum != expected) {
            error = "NMEA checksum mismatch";
            return false;
        }
        sentence.resize(star);
    }
    std::vector<std::string> parts;
    std::size_t start = 0;
    do {
        const auto comma = sentence.find(',', start);
        parts.push_back(sentence.substr(start, comma == std::string::npos ? comma : comma - start));
        if (comma == std::string::npos) break;
        start = comma + 1;
    } while (true);
    GpsSample sample;
    sample.source = "UDP";
    sample.seq = seq;
    sample.timestamp_sec = timestamp;
    sample.bearing_valid = false;
    sample.speed_available = false;
    type = parts.empty() || parts[0].size() < 3 ? "" :
        parts[0].substr(parts[0].size() - 3);
    if (type == "GSA" || type == "GSV" || type == "VTG") return true;
    if (type == "ZDA") {
        int hour, minute, day, month;
        double second, epoch;
        if (parts.size() < 5 || !nmea_clock(parts[1], hour, minute, second) ||
            !nmea_integer(parts[2], 31, day) || !nmea_integer(parts[3], 12, month) ||
            parts[4].size() != 4 ||
            !std::all_of(parts[4].begin(), parts[4].end(), [](unsigned char c) { return std::isdigit(c); }) ||
            !utc_time::epoch((parts[4][0] - '0') * 1000 + (parts[4][1] - '0') * 100 +
                             (parts[4][2] - '0') * 10 + parts[4][3] - '0',
                             month, day, hour, minute, second, epoch)) {
            error = "Invalid ZDA date or time";
            return false;
        }
        output.zda_utc_epoch_sec = epoch;
        return true;
    }
    if ((type != "RMC" && type != "GGA") || parts.size() < 9) {
        error = "Unsupported or invalid NMEA sentence";
        return false;
    }
    int hour = 0, minute = 0;
    double second = 0;
    if (!parts[1].empty() && !nmea_clock(parts[1], hour, minute, second)) {
        error = "Invalid NMEA time";
        return false;
    }
    fix_time = parts[1];
    if (!parts[1].empty()) sample.utc_seconds_of_day = hour * 3600.0 + minute * 60.0 + second;
    sample.altitude_available = false;
    if (type == "RMC") {
        if (parts[2] != "A" && parts[2] != "V") {
            error = "Invalid RMC status";
            return false;
        }
        sample.valid = parts[2] == "A";
        if (parts.size() > 9 && !parts[9].empty()) {
            const auto& date = parts[9];
            if (parts[1].empty() || date.size() != 6 ||
                !std::all_of(date.begin(), date.end(), [](unsigned char c) { return std::isdigit(c); })) {
                error = "Invalid RMC date";
                return false;
            }
            const int day = (date[0] - '0') * 10 + date[1] - '0';
            const int month = (date[2] - '0') * 10 + date[3] - '0';
            const int yy = (date[4] - '0') * 10 + date[5] - '0';
            double epoch;
            if (!utc_time::epoch(yy >= 80 ? 1900 + yy : 2000 + yy,
                                 month, day, hour, minute, second, epoch)) {
                error = "Invalid RMC date";
                return false;
            }
            sample.utc_epoch_sec = epoch;
        }
        if (!sample.valid) {
            output.gps_sample = sample;
            return true;
        }
        if (!nmea_coordinate(parts[3], parts[4], true, sample.lat) ||
            !nmea_coordinate(parts[5], parts[6], false, sample.lon) ||
            (!parts[7].empty() && !nmea_number(parts[7], sample.speed_mps)) ||
            (!parts[8].empty() && !nmea_number(parts[8], sample.bearing_deg))) {
            error = "Invalid RMC fields";
            return false;
        }
        sample.speed_mps *= 0.514444;
        negative_speed = sample.speed_mps < 0;
        sample.bearing_valid = !parts[8].empty();
        sample.speed_available = !parts[7].empty();
    } else {
        int quality, satellites;
        if (parts.size() < 10 || !nmea_integer(parts[6], 9, quality) ||
            (!parts[7].empty() && !nmea_integer(parts[7], 99, satellites))) {
            error = "Invalid GGA quality or satellites";
            return false;
        }
        sample.fix_quality = quality;
        if (!parts[7].empty()) sample.satellites = satellites;
        double value;
        if (!parts[8].empty()) {
            if (!nmea_number(parts[8], value) || value < 0) {
                error = "Invalid GGA HDOP";
                return false;
            }
            sample.hdop = value;
        }
        if (parts.size() > 11 && !parts[11].empty()) {
            if (!nmea_number(parts[11], value) || (parts.size() > 12 && parts[12] != "M")) {
                error = "Invalid GGA geoid separation";
                return false;
            }
            sample.geoid_sep_m = value;
        }
        sample.valid = quality != 0;
        if (!sample.valid) {
            output.gps_sample = sample;
            return true;
        }
        if (!nmea_coordinate(parts[2], parts[3], true, sample.lat) ||
            !nmea_coordinate(parts[4], parts[5], false, sample.lon) ||
            (!parts[9].empty() && (!nmea_number(parts[9], sample.alt_m) ||
                                    (parts.size() > 10 && parts[10] != "M")))) {
            error = "Invalid GGA fields";
            return false;
        }
        sample.altitude_available = !parts[9].empty();
    }
    GpsSample clean;
    if (!normalize_gps_sample(sample, clean)) {
        error = "Invalid GPS sample";
        return false;
    }
    output.gps_sample = clean;
    return true;
}
} // namespace

bool UdpIngress::parse(const std::string& datagram, int seq, double timestamp_sec,
                       UdpIngressResult& result, std::string& error,
                       NmeaErrorObserver observer, void* observer_context) const {
    result = UdpIngressResult{};
    error.clear();
    switch (mode_) {
        case UdpIngressMode::HYBRID_SNAPSHOT:
            return parse_snapshot(datagram, result, error);
        case UdpIngressMode::RAW_GPS_FOR_CORE: {
            if (datagram.size() > 2048) {
                error = "NMEA datagram too large";
                return false;
            }
            std::istringstream lines(datagram);
            std::string line, line_error;
            bool accepted = false;
            bool ignored = false;
            bool have_rmc = false;
            std::string current_time;
            GpsSample merged_sample;
            while (std::getline(lines, line)) {
                if (line.find_first_not_of(" \t\r\n") == std::string::npos) continue;
                UdpIngressResult candidate;
                std::string type, fix_time;
                bool negative_speed = false;
                if (parse_nmea(line, seq, timestamp_sec, candidate, type, fix_time, line_error,
                               negative_speed)) {
                    if (candidate.zda_utc_epoch_sec)
                        result.zda_utc_epoch_sec = candidate.zda_utc_epoch_sec;
                    if (!candidate.gps_sample) {
                        ignored = true;
                        continue;
                    }
                    const GpsSample& parsed_sample = *candidate.gps_sample;
                    double current_number, fix_number;
                    const bool different_time = !current_time.empty() && !fix_time.empty() &&
                        (!nmea_number(current_time, current_number) ||
                         !nmea_number(fix_time, fix_number) || current_number != fix_number);
                    if (!accepted || different_time) {
                        merged_sample = parsed_sample;
                        have_rmc = false;
                    }
                    current_time = fix_time;
                    merged_sample.utc_seconds_of_day = parsed_sample.utc_seconds_of_day;
                    const bool valid = merged_sample.valid && parsed_sample.valid;
                    if (type == "RMC") {
                        merged_sample.lat = parsed_sample.lat;
                        merged_sample.lon = parsed_sample.lon;
                        merged_sample.speed_mps = parsed_sample.speed_mps;
                        merged_sample.speed_available = parsed_sample.speed_available;
                        merged_sample.bearing_deg = parsed_sample.bearing_deg;
                        merged_sample.bearing_valid = parsed_sample.bearing_valid;
                        merged_sample.utc_epoch_sec = parsed_sample.utc_epoch_sec;
                        have_rmc = true;
                    } else {
                        if (!have_rmc) {
                            merged_sample.lat = parsed_sample.lat;
                            merged_sample.lon = parsed_sample.lon;
                        }
                        merged_sample.alt_m = parsed_sample.alt_m;
                        merged_sample.altitude_available = parsed_sample.altitude_available;
                        merged_sample.fix_quality = parsed_sample.fix_quality;
                        merged_sample.satellites = parsed_sample.satellites;
                        merged_sample.hdop = parsed_sample.hdop;
                        merged_sample.geoid_sep_m = parsed_sample.geoid_sep_m;
                    }
                    merged_sample.valid = valid;
                    accepted = true;
                } else if (observer) {
                    const auto start = line.find_first_not_of(" \t\r\n");
                    const bool rmc = start != std::string::npos && line.size() >= start + 6 &&
                        line[start] == '$' && line.compare(start + 3, 3, "RMC") == 0;
                    observer(observer_context, line_error.c_str(), rmc, negative_speed);
                }
            }
            if (!accepted && !ignored) {
                error = line_error.empty() ? "Empty NMEA datagram" : line_error;
            } else if (accepted) {
                error.clear();
                result.gps_sample = merged_sample;
                result.has_fix = merged_sample.valid;
            }
            return accepted || ignored;
        }
    }
    error = "Invalid UDP ingress mode";
    return false;
}

} // namespace core
