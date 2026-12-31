#include "step_schedular.h"

#include <cmath>
#include <stdexcept>

namespace core {

StepScheduler::StepScheduler()
    : navigation_engine(32.7940, 34.9896, false),
      state_machine(1.0) {}

void StepScheduler::set_map_orientation(MapOrientation orientation) {
    if (orientation != MapOrientation::HEAD_UP && orientation != MapOrientation::NORTH_UP)
        throw std::invalid_argument("Invalid map orientation");
    map_orientation = orientation;
    navigation_engine.map_orientation = orientation;
}

StepResult StepScheduler::run_step(double dt_sec, double sim_time_sec,
                                   bool toggle_orientation, bool cycle_recording,
                                   const std::vector<RoutePoint>& route_points,
                                   int zoom_level) {
    if (!(dt_sec > 0.0) || !std::isfinite(dt_sec) ||
        !std::isfinite(sim_time_sec) || sim_time_sec < 0.0) {
        throw std::invalid_argument("dt_sec and sim_time_sec must be finite");
    }
    if (route_points.empty()) throw std::invalid_argument("route_points must not be empty");

    this->sim_time_sec = sim_time_sec;
    if (toggle_orientation) {
        set_map_orientation(map_orientation == MapOrientation::HEAD_UP
                            ? MapOrientation::NORTH_UP : MapOrientation::HEAD_UP);
    } else {
        set_map_orientation(map_orientation);
    }
    state_machine.update(dt_sec);
    if (cycle_recording)
        state_machine.handle_event("CYCLE_RECORDING", nullptr,
                                   route_index >= 0 ? route_index : 0);

    if (route_index < static_cast<int>(route_points.size()) - 1)
        ++route_index;
    const RoutePoint& point = route_points[route_index];
    GpsSample sample;
    sample.source = "GPX";
    sample.seq = route_index + 1;
    sample.timestamp_sec = sim_time_sec;
    sample.lat = point.lat;
    sample.lon = point.lon;
    sample.alt_m = point.alt_m;
    sample.speed_mps = point.speed_mps;
    sample.bearing_deg = point.bearing_deg;

    NavTickInput tick;
    tick.dt_sec = dt_sec;
    tick.sim_time_sec = sim_time_sec;
    tick.gps_samples.push_back(sample);
    tick.map_orientation = map_orientation;
    tick.zoom_level = clamp_zoom(zoom_level);
    tick.pan_active = state_machine.pan_active;
    tick.pan_offset_px = state_machine.pan_offset_px;

    NavSolution solution = navigation_engine.step(tick);
    if (state_machine.nav_substate == NavSubState::RECORDING)
        state_machine.on_new_track_sample(route_index);

    StepResult result;
    result.sim_time_sec = sim_time_sec;
    result.route_index = route_index;
    result.solution = solution;
    result.snapshot = RenderSnapshot{
        system_state_name(state_machine.state),
        100,
        false,
        solution.gps_status,
        solution.gps_lost_sec,
        solution.pos_uncertainty_m,
        solution.lat,
        solution.lon,
        solution.heading_deg,
        map_orientation_name(map_orientation),
        nav_substate_name(state_machine.nav_substate),
        solution.distance_km,
        solution.speed_kmh,
        solution.elev_gain_m,
        state_machine.brightness_pct,
        clamp_zoom(zoom_level),
        OverlayType::NONE,
        state_machine.pan_active,
        state_machine.pan_offset_px,
        SettingKey::BRIGHTNESS
    };
    result.snapshot.recording_elapsed_sec = state_machine.recording_elapsed_sec;
    result.snapshot.power_level = power_level_name(state_machine.power_level);
    result.snapshot.elevation_m = solution.elevation_m;
    return result;
}

} // namespace core
