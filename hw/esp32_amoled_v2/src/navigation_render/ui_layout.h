#pragma once

#include "state_machine.h"

#include <algorithm>
#include <string>
#include <vector>

namespace nav_ui {

struct Bounds {
    int x0, y0, x1, y1;
    bool contains(int x, int y) const {
        return x >= x0 && x <= x1 && y >= y0 && y <= y1;
    }
};

constexpr Bounds clock{273, 9, 333, 35};
constexpr Bounds page_map{345, 15, 355, 25};
constexpr Bounds page_stats{345, 28, 355, 38};
constexpr Bounds menu_navigation{16, 98, 177, 253};
constexpr Bounds menu_battery{191, 98, 352, 253};
constexpr Bounds menu_brightness{16, 268, 177, 423};
constexpr Bounds menu_settings{191, 268, 352, 423};
constexpr Bounds brightness_down{28, 381, 75, 414};
constexpr Bounds brightness_up{118, 381, 165, 414};
constexpr Bounds recenter{10, 386, 54, 430};
constexpr Bounds recording{310, 387, 352, 429};
constexpr Bounds zoom_in{322, 163, 358, 199};
constexpr Bounds zoom_out{322, 209, 358, 245};
constexpr Bounds settings_control{56, 6, 88, 34};

enum class Action {
    NONE, NAVIGATION, BATTERY, BRIGHTNESS, SETTINGS_NO_OP,
    BRIGHTNESS_DOWN, BRIGHTNESS_UP, PAGE_MAP, PAGE_STATS,
    RECENTER, RECORDING, ZOOM_IN, ZOOM_OUT
};

inline Action menuAction(int x, int y) {
    if (brightness_down.contains(x, y)) return Action::BRIGHTNESS_DOWN;
    if (brightness_up.contains(x, y)) return Action::BRIGHTNESS_UP;
    if (menu_navigation.contains(x, y)) return Action::NAVIGATION;
    if (menu_battery.contains(x, y)) return Action::BATTERY;
    if (menu_brightness.contains(x, y)) return Action::BRIGHTNESS;
    if (menu_settings.contains(x, y)) return Action::SETTINGS_NO_OP;
    return Action::NONE;
}

inline Action navigationAction(int x, int y) {
    if (page_map.contains(x, y)) return Action::PAGE_MAP;
    if (page_stats.contains(x, y)) return Action::PAGE_STATS;
    if (settings_control.contains(x, y)) return Action::SETTINGS_NO_OP;
    if (recenter.contains(x, y)) return Action::RECENTER;
    if (recording.contains(x, y)) return Action::RECORDING;
    if (zoom_in.contains(x, y)) return Action::ZOOM_IN;
    if (zoom_out.contains(x, y)) return Action::ZOOM_OUT;
    return Action::NONE;
}

enum class TapResult { IGNORED, HANDLED, SETTINGS_NO_OP, REJECTED };

inline TapResult handleTap(core::NavigationStateMachine& state, std::string& selection,
                           std::string& page, int x, int y) {
    if (state.state == core::SystemState::MAIN_MENU) {
        const Action action = menuAction(x, y);
        if (action == Action::NAVIGATION) {
            selection = "NAVIGATION";
            return state.transition_to(core::SystemState::NAV_RECORDING)
                ? TapResult::HANDLED : TapResult::REJECTED;
        }
        if (action == Action::BATTERY) selection = "BATTERY";
        else if (action == Action::BRIGHTNESS) selection = "BRIGHTNESS";
        else if (action == Action::BRIGHTNESS_DOWN || action == Action::BRIGHTNESS_UP) {
            selection = "BRIGHTNESS";
            const int levels[] = {5, 20, 40, 60, 80, 100};
            int index = 0;
            while (index < 5 && levels[index] < state.user_brightness_pct) ++index;
            index = std::max(0, std::min(5, index + (action == Action::BRIGHTNESS_UP ? 1 : -1)));
            const std::vector<double> value{static_cast<double>(levels[index])};
            return state.handle_event("SET_BRIGHTNESS_PCT", &value)
                ? TapResult::HANDLED : TapResult::REJECTED;
        } else if (action == Action::SETTINGS_NO_OP) {
            // INTENTIONAL_NO_OP until the settings interaction is specified.
            return TapResult::SETTINGS_NO_OP;
        } else return TapResult::IGNORED;
        return TapResult::HANDLED;
    }
    if (state.state != core::SystemState::NAV_RECORDING) return TapResult::IGNORED;
    const Action action = navigationAction(x, y);
    if (action == Action::PAGE_MAP) page = "MAP";
    else if (action == Action::PAGE_STATS) page = "STATS";
    else if (action == Action::SETTINGS_NO_OP) {
        // INTENTIONAL_NO_OP until the settings interaction is specified.
        return TapResult::SETTINGS_NO_OP;
    } else if (page == "MAP" && action == Action::RECENTER) {
        return state.handle_event("RECENTER") ? TapResult::HANDLED : TapResult::REJECTED;
    } else if (page == "MAP" && action == Action::RECORDING) {
        return state.handle_event("CYCLE_RECORDING") ? TapResult::HANDLED : TapResult::REJECTED;
    } else if (page == "MAP" && (action == Action::ZOOM_IN || action == Action::ZOOM_OUT)) {
        const int delta = action == Action::ZOOM_IN ? 1 : -1;
        return state.set_zoom_level(core::clamp_zoom(state.zoom_level + delta))
            ? TapResult::HANDLED : TapResult::REJECTED;
    } else return TapResult::IGNORED;
    return TapResult::HANDLED;
}

}  // namespace nav_ui
