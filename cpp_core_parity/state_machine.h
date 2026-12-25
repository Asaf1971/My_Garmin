#pragma once

#include "comm_and_io.h"

#include <string>
#include <vector>

namespace core {

enum class SystemState { POWER_ON, POWER_OFF, MAIN_MENU, NAV_RECORDING, SETTINGS, FIRMWARE_UPDATE, ERROR };
enum class PowerLevel { NORMAL, LOW_POWER, SAFE_MODE };
enum class NavSubState { IDLE_NAV, RECORDING, PAUSED };

const char* system_state_name(SystemState value);
const char* power_level_name(PowerLevel value);
const char* nav_substate_name(NavSubState value);

class NavigationStateMachine {
public:
    explicit NavigationStateMachine(double boot_duration_sec = 1.0);

    bool transition_to(SystemState target, const std::string& reason = "");
    void update(double dt_sec);
    bool handle_event(const std::string& event_type, const std::vector<double>* payload = nullptr,
                      int point_idx = -1);
    bool set_zoom_level(int zoom);
    bool set_map_orientation(MapOrientation orientation);

    void toggle_record_or_pause(int point_idx = -1);
    void stop_recording();
    void on_new_track_sample(int point_idx);
    void apply_touch_pan(double dx, double dy);
    void recenter_map();

    SystemState state = SystemState::POWER_ON;
    SystemState prev_state = SystemState::MAIN_MENU;
    PowerLevel power_level = PowerLevel::NORMAL;
    NavSubState nav_substate = NavSubState::IDLE_NAV;
    bool pan_active = false;
    std::array<double, 2> pan_offset_px{{0.0, 0.0}};
    int zoom_level = kZoomDefaultLevel;
    MapOrientation map_orientation = MapOrientation::HEAD_UP;
    int brightness_pct = 100;
    int user_brightness_pct = 100;
    double boot_elapsed_sec = 0.0;
    double boot_duration_sec = 1.0;
    double recording_elapsed_sec = 0.0;
    std::vector<int> recorded_points;
    int session_counter = 1;
private:
    NavSubState nav_substate_before_menu_ = NavSubState::IDLE_NAV;
};

} // namespace core
