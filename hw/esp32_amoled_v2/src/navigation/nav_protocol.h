#pragma once

#include "nav_core.h"
#include "state_machine.h"

#include <cstddef>
#include <cstdint>
#include <string>

struct NavPacket {
    uint32_t boot_id;
    uint64_t seq;
    double sim_time_sec;
    core::NavSolution solution;
    core::SystemState state;
    core::NavSubState rec_state;
    core::MapOrientation orientation;
    int zoom;
    bool pan_active;
    std::array<double, 2> pan_offset_px;
    int brightness_pct;
    int batt_pct;
    bool charger_connected;
    bool has_fix;
    const char* track_status;
};

bool encodeNavPacket(const NavPacket& packet, char* output, size_t capacity,
                     size_t& length, std::string& error);
