#pragma once

#include "state_machine.h"

#include <cstdint>
#include <string>
#include <vector>

namespace nav_ui {

enum class Button { TOP, BOTTOM };

class ButtonControls {
public:
    bool update(Button button, bool pressed, uint32_t now,
                core::NavigationStateMachine& state, std::string& selection,
                bool hardwarePowerKey = false) {
        Hold& hold = button == Button::TOP ? top_ : bottom_;
        if (pressed && !hold.pressed) {
            hold = Hold{};
            hold.pressed = true;
            hold.started = now;
            return false;
        }
        if (!hold.pressed) return false;
        const uint32_t elapsed = now - hold.started;
        bool handled = false;
        if (button == Button::TOP && elapsed >= 1000 && !hold.first) {
            hold.first = true;
            if (state.state == core::SystemState::NAV_RECORDING) {
                state.stop_recording();
                handled = true;
            }
        } else if (button == Button::BOTTOM) {
            if (elapsed >= 4000 && !hold.second) {
                hold.second = true;
                if (state.state == core::SystemState::POWER_OFF) {
                    handled = hardwarePowerKey ||
                        state.transition_to(core::SystemState::POWER_ON);
                } else if (state.state != core::SystemState::POWER_ON &&
                           state.state != core::SystemState::FIRMWARE_UPDATE) {
                    if (hardwarePowerKey) {
                        powerOffRequested_ = true;
                        handled = true;
                    } else {
                        state.stop_recording();
                        handled = state.transition_to(core::SystemState::POWER_OFF);
                    }
                }
            } else if (elapsed >= 1500 && !hold.first && !hold.second &&
                       state.state != core::SystemState::POWER_OFF) {
                hold.first = true;
                if (state.state == core::SystemState::NAV_RECORDING)
                    handled = state.transition_to(core::SystemState::MAIN_MENU);
                else if (state.state == core::SystemState::MAIN_MENU)
                    handled = state.transition_to(core::SystemState::NAV_RECORDING);
                else if (state.state == core::SystemState::SETTINGS ||
                         state.state == core::SystemState::ERROR)
                    handled = state.transition_to(core::SystemState::MAIN_MENU);
            }
        }
        if (!pressed) {
            if (!hold.first && !hold.second && elapsed >= 50) {
                if (button == Button::TOP && elapsed <= 499)
                    handled = topShort(state, selection) || handled;
                else if (button == Button::BOTTOM && elapsed < 1500)
                    handled = bottomShort(state, selection) || handled;
            }
            hold = Hold{};
        }
        return handled;
    }

    void cancel(Button button) {
        (button == Button::TOP ? top_ : bottom_) = Hold{};
    }

    bool takePowerOffRequest() {
        const bool requested = powerOffRequested_;
        powerOffRequested_ = false;
        return requested;
    }

private:
    struct Hold {
        bool pressed = false;
        bool first = false;
        bool second = false;
        uint32_t started = 0;
    };

    bool topShort(core::NavigationStateMachine& state, const std::string& selection) {
        if (state.state == core::SystemState::NAV_RECORDING) {
            state.toggle_record_or_pause();
            return true;
        }
        if (state.state != core::SystemState::MAIN_MENU) return false;
        if (selection == "NAVIGATION")
            return state.transition_to(core::SystemState::NAV_RECORDING);
        if (selection == "SETTINGS")
            return state.transition_to(core::SystemState::SETTINGS);
        if (selection == "BATTERY") return true;
        if (selection != "BRIGHTNESS") return false;
        const int levels[] = {5, 20, 40, 60, 80, 100};
        int index = 0;
        while (index < 5 && levels[index] < state.user_brightness_pct) ++index;
        if (index == 0) brightnessDirection_ = 1;
        else if (index == 5) brightnessDirection_ = -1;
        const std::vector<double> value{static_cast<double>(levels[index + brightnessDirection_])};
        return state.handle_event("SET_BRIGHTNESS_PCT", &value);
    }

    static bool bottomShort(core::NavigationStateMachine& state, std::string& selection) {
        if (state.state != core::SystemState::MAIN_MENU)
            return state.state == core::SystemState::NAV_RECORDING;
        const char* cards[] = {"NAVIGATION", "BATTERY", "BRIGHTNESS", "SETTINGS"};
        int index = 0;
        while (index < 3 && selection != cards[index]) ++index;
        selection = cards[(index + 1) % 4];
        return true;
    }

    Hold top_;
    Hold bottom_;
    bool powerOffRequested_ = false;
    int brightnessDirection_ = -1;
};

}  // namespace nav_ui
