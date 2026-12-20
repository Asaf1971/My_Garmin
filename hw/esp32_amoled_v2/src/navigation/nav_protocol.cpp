#include "nav_protocol.h"

#include <cmath>
#include <cstdio>
#include <cstring>

bool encodeNavPacket(const NavPacket& packet, char* output, size_t capacity,
                     size_t& length, std::string& error) {
    length = 0;
    error.clear();
    const auto& solution = packet.solution;
    const double values[] = {solution.lat, solution.lon, solution.speed_kmh,
        solution.heading_deg, solution.distance_km, solution.elev_gain_m,
        solution.gps_lost_sec, solution.pos_uncertainty_m,
        packet.pan_offset_px[0], packet.pan_offset_px[1], packet.sim_time_sec};
    for (double value : values) {
        if (!std::isfinite(value)) {
            error = "non-finite navigation value";
            return false;
        }
    }
    if (!output || capacity == 0 || !packet.track_status ||
        (packet.orientation != core::MapOrientation::HEAD_UP &&
         packet.orientation != core::MapOrientation::NORTH_UP) ||
        (solution.gps_status != core::NavGpsStatus::GPS &&
         solution.gps_status != core::NavGpsStatus::IMU &&
         solution.gps_status != core::NavGpsStatus::NAV_FAIL) ||
        (!packet.has_fix && solution.gps_status == core::NavGpsStatus::GPS) ||
        (packet.rec_state != core::NavSubState::IDLE_NAV &&
         packet.rec_state != core::NavSubState::RECORDING &&
         packet.rec_state != core::NavSubState::PAUSED) ||
        (packet.state != core::SystemState::POWER_ON &&
         packet.state != core::SystemState::POWER_OFF &&
         packet.state != core::SystemState::MAIN_MENU &&
         packet.state != core::SystemState::NAV_RECORDING &&
         packet.state != core::SystemState::SETTINGS &&
         packet.state != core::SystemState::FIRMWARE_UPDATE &&
         packet.state != core::SystemState::ERROR) ||
        (std::strcmp(packet.track_status, "PLAYING") != 0 &&
         std::strcmp(packet.track_status, "SD_ERROR") != 0 &&
         std::strcmp(packet.track_status, "TRACK_ERROR") != 0) ||
        packet.zoom < 11 || packet.zoom > 16 || solution.active_tiles.size() > 5 ||
        packet.brightness_pct < 0 || packet.brightness_pct > 100 ||
        packet.batt_pct < 0 || packet.batt_pct > 100 ||
        solution.lat < -90 || solution.lat > 90 || solution.lon < -180 || solution.lon > 180 ||
        solution.speed_kmh < 0 || solution.speed_kmh > 1e7 ||
        solution.heading_deg < 0 || solution.heading_deg >= 360 ||
        solution.distance_km < 0 || solution.distance_km > 1e12 ||
        solution.elev_gain_m < 0 || solution.elev_gain_m > 1e12 ||
        solution.gps_lost_sec < 0 || solution.gps_lost_sec > 1e15 ||
        solution.pos_uncertainty_m < 0 || solution.pos_uncertainty_m > 1e12 ||
        packet.sim_time_sec < 0 || packet.sim_time_sec > 1e15 ||
        std::abs(packet.pan_offset_px[0]) > 1e7 || std::abs(packet.pan_offset_px[1]) > 1e7) {
        error = "navigation snapshot out of range";
        return false;
    }
    for (size_t i = 0; i < solution.active_tiles.size(); ++i) {
        if (std::get<0>(solution.active_tiles[i]) != packet.zoom - 11) {
            error = "tile zoom does not match snapshot zoom";
            return false;
        }
        for (size_t j = 0; j < i; ++j) {
            if (solution.active_tiles[i] == solution.active_tiles[j]) {
                error = "duplicate active tile";
                return false;
            }
        }
    }
    char tiles[256] = "";
    size_t used = 0;
    for (const auto& tile : solution.active_tiles) {
        int written = std::snprintf(tiles + used, sizeof(tiles) - used, "%s[%d,%d,%d]",
            used ? "," : "", std::get<0>(tile), std::get<1>(tile), std::get<2>(tile));
        if (written < 0 || static_cast<size_t>(written) >= sizeof(tiles) - used) {
            error = "tile serialization overflow";
            return false;
        }
        used += static_cast<size_t>(written);
    }
    int written = std::snprintf(output, capacity,
        "{\"version\":1,\"msg_type\":\"NAV_RENDER_SNAPSHOT\",\"boot_id\":%lu,"
        "\"seq\":%llu,\"sim_time_sec\":%.17g,\"active_tiles\":[%s],"
        "\"lat\":%.17g,\"lon\":%.17g,\"speed_kmh\":%.17g,\"heading_deg\":%.17g,"
        "\"distance_km\":%.17g,\"elev_gain_m\":%.17g,\"gps_status\":\"%s\","
        "\"gps_lost_sec\":%.17g,\"pos_uncertainty_m\":%.17g,\"state\":\"%s\","
        "\"zoom\":%d,\"map_orientation\":\"%s\",\"pan_active\":%s,"
        "\"pan_offset_px\":[%.17g,%.17g],\"rec_state\":\"%s\","
        "\"brightness_pct\":%d,\"active_overlay\":\"NONE\","
        "\"settings_selection\":\"BRIGHTNESS\",\"batt_pct\":%d,"
        "\"charger_connected\":%s,\"has_fix\":%s,\"power_simulated\":true,\"track_status\":\"%s\"}",
        static_cast<unsigned long>(packet.boot_id), static_cast<unsigned long long>(packet.seq),
        packet.sim_time_sec, tiles, solution.lat, solution.lon, solution.speed_kmh,
        solution.heading_deg, solution.distance_km, solution.elev_gain_m,
        core::gps_status_name(solution.gps_status), solution.gps_lost_sec,
        solution.pos_uncertainty_m, core::system_state_name(packet.state), packet.zoom,
        core::map_orientation_name(packet.orientation), packet.pan_active ? "true" : "false",
        packet.pan_offset_px[0], packet.pan_offset_px[1], core::nav_substate_name(packet.rec_state),
        packet.brightness_pct, packet.batt_pct, packet.charger_connected ? "true" : "false",
        packet.has_fix ? "true" : "false",
        packet.track_status);
    if (written < 0 || static_cast<size_t>(written) >= capacity) {
        error = "snapshot serialization overflow";
        return false;
    }
    length = static_cast<size_t>(written);
    return true;
}
