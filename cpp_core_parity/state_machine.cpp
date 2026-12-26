#include "state_machine.h"

#include <algorithm>
#include <cmath>

namespace core {

const char* system_state_name(SystemState value) {
    switch (value) {
        case SystemState::POWER_ON: return "POWER_ON";
        case SystemState::POWER_OFF: return "POWER_OFF";
        case SystemState::MAIN_MENU: return "MAIN_MENU";
        case SystemState::NAV_RECORDING: return "NAV_RECORDING";
        case SystemState::SETTINGS: return "SETTINGS";
        case SystemState::FIRMWARE_UPDATE: return "FIRMWARE_UPDATE";
        default: return "ERROR";
    }
}
const char* power_level_name(PowerLevel value) {
    return value == PowerLevel::NORMAL ? "NORMAL" : (value == PowerLevel::LOW_POWER ? "LOW_POWER" : "SAFE_MODE");
}
const char* nav_substate_name(NavSubState value) {
    return value == NavSubState::IDLE_NAV ? "IDLE_NAV" : (value == NavSubState::RECORDING ? "RECORDING" : "PAUSED");
}

NavigationStateMachine::NavigationStateMachine(double boot_duration)
    : boot_duration_sec(boot_duration) {}

bool NavigationStateMachine::transition_to(SystemState target, const std::string&) {
    if (target == state) return false;
    if (target == SystemState::POWER_OFF) {
        if (state == SystemState::POWER_ON || state == SystemState::FIRMWARE_UPDATE) return false;
    }
    if (target == SystemState::FIRMWARE_UPDATE) {
        if (state != SystemState::MAIN_MENU && state != SystemState::SETTINGS) return false;
        if (power_level != PowerLevel::NORMAL) return false;
    }
    bool allowed = false;
    switch (state) {
        case SystemState::POWER_ON:
            allowed = target == SystemState::MAIN_MENU || target == SystemState::ERROR; break;
        case SystemState::MAIN_MENU:
            allowed = target == SystemState::NAV_RECORDING || target == SystemState::SETTINGS ||
                      target == SystemState::FIRMWARE_UPDATE || target == SystemState::ERROR ||
                      target == SystemState::POWER_OFF; break;
        case SystemState::NAV_RECORDING:
            allowed = target == SystemState::MAIN_MENU || target == SystemState::SETTINGS ||
                      target == SystemState::ERROR || target == SystemState::POWER_OFF; break;
        case SystemState::SETTINGS:
            allowed = target == SystemState::MAIN_MENU || target == SystemState::NAV_RECORDING ||
                      target == SystemState::FIRMWARE_UPDATE || target == SystemState::ERROR ||
                      target == SystemState::POWER_OFF; break;
        case SystemState::FIRMWARE_UPDATE:
            allowed = target == SystemState::POWER_ON || target == SystemState::MAIN_MENU ||
                      target == SystemState::ERROR; break;
        case SystemState::ERROR:
            allowed = target == SystemState::MAIN_MENU || target == SystemState::POWER_ON ||
                      target == SystemState::POWER_OFF; break;
        case SystemState::POWER_OFF:
            allowed = target == SystemState::POWER_ON; break;
    }
    if (!allowed) return false;
    if (target == SystemState::MAIN_MENU &&
        (state == SystemState::NAV_RECORDING ||
         (state == SystemState::SETTINGS && prev_state == SystemState::NAV_RECORDING)))
        nav_substate_before_menu_ = nav_substate;
    prev_state = state;
    state = target;
    if (target == SystemState::POWER_ON) boot_elapsed_sec = 0.0;
    if (target == SystemState::MAIN_MENU || target == SystemState::POWER_OFF) {
        pan_active = false;
        pan_offset_px = {{0.0, 0.0}};
    }
    if (target == SystemState::NAV_RECORDING && prev_state == SystemState::MAIN_MENU) {
        nav_substate = nav_substate_before_menu_;
    }
    if (target == SystemState::FIRMWARE_UPDATE && nav_substate == NavSubState::RECORDING)
        nav_substate = NavSubState::PAUSED;
    if (target == SystemState::ERROR && nav_substate == NavSubState::RECORDING)
        nav_substate = NavSubState::PAUSED;
    return true;
}

void NavigationStateMachine::update(double dt_sec) {
    if (state == SystemState::NAV_RECORDING && nav_substate == NavSubState::RECORDING &&
        std::isfinite(dt_sec) && dt_sec > 0.0)
        recording_elapsed_sec += dt_sec;
    if (state == SystemState::POWER_ON) {
        boot_elapsed_sec += dt_sec;
        if (boot_elapsed_sec >= boot_duration_sec)
            transition_to(SystemState::MAIN_MENU);
    }
}

bool NavigationStateMachine::handle_event(const std::string& event_type, const std::vector<double>* payload,
                                          int point_idx) {
    if (event_type == "CYCLE_RECORDING") {
        if (state != SystemState::NAV_RECORDING) return false;
        toggle_record_or_pause(point_idx);
        return true;
    }
    if (event_type == "GPS_FIX") {
        on_new_track_sample(point_idx);
        return true;
    }
    if (event_type == "PAN") {
        if (!payload || payload->size() < 2 ||
            !std::isfinite((*payload)[0]) || !std::isfinite((*payload)[1]) ||
            std::abs(pan_offset_px[0] + (*payload)[0]) > 1e7 ||
            std::abs(pan_offset_px[1] + (*payload)[1]) > 1e7) return false;
        apply_touch_pan((*payload)[0], (*payload)[1]);
        return state == SystemState::NAV_RECORDING;
    }
    if (event_type == "RECENTER") { recenter_map(); return true; }
    if (event_type == "SET_ZOOM_LEVEL" && payload && payload->size() == 1) {
        const double value = payload->front();
        if (!std::isfinite(value) || std::floor(value) != value ||
            value < kZoomMinLevel || value > kZoomMaxLevel) return false;
        return set_zoom_level(static_cast<int>(value));
    }
    if (event_type == "SET_MAP_ORIENTATION" && payload && payload->size() == 1) {
        if ((*payload)[0] == 0.0) return set_map_orientation(MapOrientation::NORTH_UP);
        if ((*payload)[0] == 1.0) return set_map_orientation(MapOrientation::HEAD_UP);
        return false;
    }
    if (event_type == "SET_BRIGHTNESS_PCT" && payload && !payload->empty()) {
        static const int levels[] = {5,20,40,60,80,100};
        int raw = static_cast<int>(std::round((*payload)[0]));
        raw = std::max(0, std::min(100, raw));
        int best = levels[0];
        int best_dist = 100;
        for (int level : levels) {
            int dist = std::abs(level - raw);
            if (dist < best_dist || (dist == best_dist && level < best)) {
                best_dist = dist; best = level;
            }
        }
        user_brightness_pct = best;
        brightness_pct = best;
        return true;
    }
    if (event_type == "TRANSITION") return false;
    return false;
}

bool NavigationStateMachine::set_zoom_level(int zoom) {
    if (state != SystemState::NAV_RECORDING ||
        zoom < kZoomMinLevel || zoom > kZoomMaxLevel) return false;
    if (zoom != zoom_level && pan_active) {
        const double ratio = kZoomWidthsM[zoom_level - kZoomMinLevel] /
                             kZoomWidthsM[zoom - kZoomMinLevel];
        const double pan_x = pan_offset_px[0] * ratio;
        const double pan_y = pan_offset_px[1] * ratio;
        if (!std::isfinite(pan_x) || !std::isfinite(pan_y) ||
            std::abs(pan_x) > 1e7 || std::abs(pan_y) > 1e7) return false;
        pan_offset_px = {{pan_x, pan_y}};
        pan_active = std::hypot(pan_x, pan_y) >= 1.0;
    }
    zoom_level = zoom;
    return true;
}

bool NavigationStateMachine::set_map_orientation(MapOrientation orientation) {
    if (state != SystemState::NAV_RECORDING ||
        (orientation != MapOrientation::HEAD_UP && orientation != MapOrientation::NORTH_UP))
        return false;
    map_orientation = orientation;
    return true;
}

void NavigationStateMachine::toggle_record_or_pause(int point_idx) {
    if (state != SystemState::NAV_RECORDING) return;
    if (nav_substate == NavSubState::IDLE_NAV) {
        nav_substate = NavSubState::RECORDING;
        recording_elapsed_sec = 0.0;
        recorded_points.clear();
        if (point_idx >= 0) recorded_points.push_back(point_idx);
    } else if (nav_substate == NavSubState::RECORDING) {
        nav_substate = NavSubState::PAUSED;
    } else {
        nav_substate = NavSubState::RECORDING;
        if (point_idx >= 0 &&
            (recorded_points.empty() || recorded_points.back() != point_idx))
            recorded_points.push_back(point_idx);
    }
}

void NavigationStateMachine::stop_recording() {
    if (nav_substate == NavSubState::RECORDING || nav_substate == NavSubState::PAUSED) {
        ++session_counter;
        nav_substate = NavSubState::IDLE_NAV;
        nav_substate_before_menu_ = NavSubState::IDLE_NAV;
        recording_elapsed_sec = 0.0;
        recorded_points.clear();
    }
}

void NavigationStateMachine::on_new_track_sample(int point_idx) {
    if (state == SystemState::NAV_RECORDING && nav_substate == NavSubState::RECORDING) {
        if (recorded_points.empty() || recorded_points.back() != point_idx)
            recorded_points.push_back(point_idx);
    }
}

void NavigationStateMachine::apply_touch_pan(double dx, double dy) {
    if (state != SystemState::NAV_RECORDING || !std::isfinite(dx) || !std::isfinite(dy) ||
        std::abs(pan_offset_px[0] + dx) > 1e7 ||
        std::abs(pan_offset_px[1] + dy) > 1e7) return;
    pan_active = true;
    pan_offset_px[0] += dx;
    pan_offset_px[1] += dy;
}

void NavigationStateMachine::recenter_map() {
    pan_active = false;
    pan_offset_px = {{0.0, 0.0}};
}

} // namespace core
