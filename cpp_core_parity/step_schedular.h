#pragma once

#include "comm_and_io.h"
#include "nav_core.h"
#include "state_machine.h"

#include <string>
#include <vector>

namespace core {

struct RoutePoint {
    double lat = 0.0;
    double lon = 0.0;
    double alt_m = 0.0;
    double speed_mps = 0.0;
    double bearing_deg = 0.0;
};

struct StepResult {
    double sim_time_sec = 0.0;
    int route_index = -1;
    NavSolution solution;
    RenderSnapshot snapshot;
};

class StepScheduler {
public:
    StepScheduler();
    StepResult run_step(double dt_sec, double sim_time_sec,
                        bool toggle_orientation = false,
                        bool cycle_recording = false,
                        const std::vector<RoutePoint>& route_points = {},
                        int zoom_level = 14);
    void set_map_orientation(MapOrientation orientation);

    NavigationEngine navigation_engine;
    NavigationStateMachine state_machine;
    MapOrientation map_orientation = MapOrientation::HEAD_UP;
    double sim_time_sec = 0.0;
    int route_index = -1;
};

} // namespace core
