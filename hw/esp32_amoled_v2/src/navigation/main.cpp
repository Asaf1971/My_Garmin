#include <Arduino.h>
#include <Arduino_GFX_Library.h>
#include <HWCDC.h>
#include <SD_MMC.h>
#include <WiFi.h>
#include <Wire.h>
#include <errno.h>
#include <fcntl.h>
#include <lwip/sockets.h>
#include <cmath>
#include <deque>
#include <limits>

#include "gpx_reader.h"
#include "nav_core.h"
#include "nav_protocol.h"
#include "state_machine.h"

#if __has_include("imoled_config.h")
#include "imoled_config.h"
#else
#include "imoled_config.example.h"
#endif

HWCDC USBSerial;
#define Serial USBSerial

namespace {

constexpr uint32_t kTickMs = 250;
constexpr uint32_t kScenarioChangeMs = 30000;
constexpr uint32_t kScenarioRepeatMs = 5000;
constexpr char kTrackPath[] = "/data/track01.gpx";
static_assert(kSimulatedBatteryPct >= 0 && kSimulatedBatteryPct <= 100,
              "simulated battery must be in 0..100");
static_assert(kDesktopPort > 0, "UDP port must be nonzero");

core::NavigationEngine navigation;
core::NavigationStateMachine state(1.0);
GpxReader track;
std::deque<char> events;
Arduino_DataBus* bus = nullptr;
Arduino_CO5300* display = nullptr;
bool sd_ready = false;
bool have_fix = false;
bool track_error_reported = false;
const char* track_status = "SD_ERROR";
int zoom = 14;
uint64_t sequence = 0;
uint32_t boot_id = 0;
uint32_t last_tick_ms = 0;
double sim_time = 0.0;
int udp_socket = -1;
sockaddr_in target = {};
bool target_valid = false;
bool scenario_active = false;
bool scenario_reporting = false;
uint32_t scenario_id = 0;
uint32_t scenario_start_ms = 0;
uint32_t scenario_change_ms = 0;
uint32_t scenario_end_ms = 0;
uint32_t scenario_change_count = 0;
uint64_t scenario_first_seq = 0;
const char* scenario_status = "running";

bool initializeDisplay() {
    Wire.begin(15, 14, 400000);
    Wire.beginTransmission(0x20);
    Wire.write(0x03);
    Wire.write(0x00);
    if (Wire.endTransmission(true) != 0) return false;
    Wire.beginTransmission(0x20);
    Wire.write(0x01);
    Wire.write(0xFF);
    if (Wire.endTransmission(true) != 0) return false;

    bus = new Arduino_ESP32QSPI(12, 11, 4, 5, 6, 7);
    display = new Arduino_CO5300(bus, GFX_NOT_DEFINED, 0, false, 368, 448, 16, 0, 0, 0);
    if (!bus || !display || !display->begin()) return false;
    display->fillScreen(BLACK);
    display->setBrightness(200);
    return true;
}

void initializeNetwork() {
    IPAddress address;
    if (!address.fromString(kDesktopIp)) {
        Serial.println("[UDP] ERROR: invalid desktop IP in imoled_config.h");
        return;
    }
    target.sin_family = AF_INET;
    target.sin_port = htons(kDesktopPort);
    target.sin_addr.s_addr = static_cast<uint32_t>(address);
    target_valid = true;
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    if (!kWifiSsid[0] || strcmp(kWifiSsid, "YOUR_WIFI_SSID") == 0) {
        Serial.println("[UDP] ERROR: configure Wi-Fi in imoled_config.h");
        return;
    }
    WiFi.begin(kWifiSsid, kWifiPassword);
    Serial.println("[UDP] Connecting to Wi-Fi");
}

void pollCommands() {
    for (int count = 0; count < 32 && Serial.available(); ++count) {
        char command = static_cast<char>(Serial.read());
        if (command == '\r' || command == '\n') continue;
        if (command != '+' && command != '-' && command != 'o' && command != 't' && command != 'n' &&
            command != 'r' && command != 'w' && command != 'a' &&
            command != 's' && command != 'd') {
            Serial.printf("[INPUT] Unknown command: %c\n", command);
            continue;
        }
        if (events.size() == 32) {
            Serial.println("[INPUT] Command queue full; command rejected");
            continue;
        }
        events.push_back(command);
    }
}

void applyCommands() {
    while (!events.empty()) {
        char command = events.front();
        events.pop_front();
        if (command == 'n') {
            if (!state.transition_to(core::SystemState::NAV_RECORDING))
                Serial.println("[INPUT] Navigation activation rejected");
            continue;
        }
        if (command == 't') {
            if (scenario_active || scenario_reporting) {
                Serial.println("[TEST] Scenario already active or finishing");
            } else if (!sd_ready || state.state != core::SystemState::NAV_RECORDING) {
                Serial.println("[TEST] Cannot start: SD or navigation unavailable");
            } else if (!track.begin(kTrackPath)) {
                track_status = "TRACK_ERROR";
                Serial.printf("[TEST] Cannot restart track: %s\n", track.error().c_str());
            } else {
                track_error_reported = false;
                track_status = "PLAYING";
                navigation = core::NavigationEngine{};
                state.recenter_map();
                have_fix = false;
                scenario_active = true;
                scenario_reporting = true;
                scenario_status = "running";
                ++scenario_id;
                scenario_start_ms = millis();
                scenario_change_ms = scenario_start_ms;
                scenario_change_count = 0;
                scenario_first_seq = sequence;
                Serial.printf("[TEST] Scenario %lu started\n", static_cast<unsigned long>(scenario_id));
            }
            continue;
        }
        if (scenario_active) {
            Serial.println("[INPUT] Command ignored during scenario");
            continue;
        }
        if (state.state != core::SystemState::NAV_RECORDING) {
            Serial.println("[INPUT] Command ignored outside navigation");
            continue;
        }
        if (command == '+') zoom = core::clamp_zoom(zoom + 1);
        else if (command == '-') zoom = core::clamp_zoom(zoom - 1);
        else if (command == 'o') navigation.toggle_map_orientation();
        else if (command == 'r') state.recenter_map();
        else {
            double dx = command == 'a' ? -20.0 : command == 'd' ? 20.0 : 0.0;
            double dy = command == 'w' ? -20.0 : command == 's' ? 20.0 : 0.0;
            if (std::abs(state.pan_offset_px[0] + dx) > 1e7 ||
                std::abs(state.pan_offset_px[1] + dy) > 1e7) {
                Serial.println("[INPUT] Pan limit reached; command rejected");
                continue;
            }
            state.apply_touch_pan(dx, dy);
        }
    }
}

void changeScenario(uint32_t now) {
    if (esp_random() & 1) navigation.toggle_map_orientation();
    int next_zoom = static_cast<int>(esp_random() % 5) + 11;
    if (next_zoom >= zoom) ++next_zoom;
    zoom = next_zoom;
    if (state.pan_active) {
        state.recenter_map();
    } else {
        const int dx = static_cast<int>(esp_random() % 161) - 80;
        const int dy = static_cast<int>(esp_random() % 161) - 80;
        state.apply_touch_pan(dx == 0 && dy == 0 ? 1 : dx, dy);
    }
    const int levels[] = {20, 40, 60, 80, 100};
    int index = static_cast<int>(esp_random() % 4);
    if (levels[index] >= state.brightness_pct) ++index;
    if (index >= 5) index = 4;
    std::vector<double> value{static_cast<double>(levels[index])};
    state.handle_event("SET_BRIGHTNESS_PCT", &value);
    scenario_change_ms = now;
    ++scenario_change_count;
    Serial.printf("[TEST] change=%lu uptime_ms=%lu zoom=%d brightness=%d pan=%s\n",
                  static_cast<unsigned long>(scenario_change_count),
                  static_cast<unsigned long>(now), zoom, state.brightness_pct,
                  state.pan_active ? "active" : "inactive");
}

void publish(const core::NavSolution& solution, int effective_zoom) {
    if (sequence == std::numeric_limits<uint64_t>::max()) {
        Serial.println("[UDP] ERROR: packet sequence exhausted");
        return;
    }
    NavPacket packet{boot_id, sequence++, sim_time, solution, state.state, state.nav_substate,
        navigation.map_orientation, effective_zoom, state.pan_active, state.pan_offset_px,
        state.brightness_pct, kSimulatedBatteryPct, kSimulatedChargerConnected, have_fix, track_status};
    char message[1536];
    size_t length = 0;
    std::string error;
    if (!encodeNavPacket(packet, message, sizeof(message), length, error)) {
        Serial.printf("[UDP] ERROR: %s\n", error.c_str());
        return;
    }
    if (scenario_reporting) {
        const int written = snprintf(message + length - 1, sizeof(message) - length + 1,
            ",\"scenario\":{\"id\":%lu,\"status\":\"%s\",\"first_seq\":%llu,"
            "\"change\":%lu,\"start_ms\":%lu,\"change_ms\":%lu,\"sent_ms\":%lu}}",
            static_cast<unsigned long>(scenario_id), scenario_status,
            static_cast<unsigned long long>(scenario_first_seq),
            static_cast<unsigned long>(scenario_change_count),
            static_cast<unsigned long>(scenario_start_ms),
            static_cast<unsigned long>(scenario_change_ms),
            static_cast<unsigned long>(millis()));
        if (written < 0 || static_cast<size_t>(written) >= sizeof(message) - length + 1) {
            Serial.println("[TEST] ERROR: scenario metadata overflow");
            return;
        }
        length += static_cast<size_t>(written) - 1;
    }
    if (!target_valid || WiFi.status() != WL_CONNECTED) {
        Serial.println("[UDP] Wi-Fi or target unavailable; packet skipped");
        return;
    }
    if (udp_socket < 0) {
        udp_socket = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (udp_socket < 0 || fcntl(udp_socket, F_SETFL, O_NONBLOCK) < 0) {
            Serial.printf("[UDP] ERROR: socket setup failed errno=%d\n", errno);
            if (udp_socket >= 0) close(udp_socket);
            udp_socket = -1;
            return;
        }
    }
    int sent = sendto(udp_socket, message, length, MSG_DONTWAIT,
                      reinterpret_cast<sockaddr*>(&target), sizeof(target));
    if (sent < 0 || static_cast<size_t>(sent) != length) {
        Serial.printf("[UDP] ERROR: send failed bytes=%d errno=%d\n", sent, errno);
        close(udp_socket);
        udp_socket = -1;
    }
}

void tick() {
    sim_time += kTickMs / 1000.0;
    state.update(kTickMs / 1000.0);
    applyCommands();
    core::NavTickInput input;
    input.dt_sec = kTickMs / 1000.0;
    input.sim_time_sec = sim_time;
    bool invalid_sample = false;
    core::GpsSample sample;
    if (sd_ready && state.state == core::SystemState::NAV_RECORDING && track.next(sim_time, sample)) {
        if (core::validate_gps_sample(sample) && sample.speed_mps <= 1e7 / 3.6) {
            input.gps_samples.push_back(sample);
            have_fix = true;
        } else {
            Serial.println("[GPX] ERROR: invalid GPS sample rejected");
            invalid_sample = true;
        }
    }
    if (scenario_active && have_fix &&
        (scenario_change_count == 0 || millis() - scenario_change_ms >= kScenarioChangeMs))
        changeScenario(millis());
    input.zoom_level = zoom;
    input.map_orientation = navigation.map_orientation;
    input.pan_active = state.pan_active;
    input.pan_offset_px = state.pan_offset_px;
    input.viewport_width = 368;
    core::NavSolution solution = navigation.step(input);
    if (scenario_active && (track.atEnd() || !track.error().empty() || invalid_sample)) {
        scenario_active = false;
        scenario_status = track.error().empty() && have_fix && !invalid_sample ? "complete" : "aborted";
        scenario_end_ms = millis();
        Serial.printf("[TEST] Scenario %s; changes=%lu\n", scenario_status,
                      static_cast<unsigned long>(scenario_change_count));
    }
    if (!have_fix && strcmp(track_status, "PLAYING") != 0)
        solution.gps_status = core::NavGpsStatus::NAV_FAIL;
    if (display) {
        display->fillScreen(BLACK);
        display->setCursor(8, 24);
        display->setTextColor(WHITE);
        display->setTextSize(2);
        display->printf("%s\n%s\n%.6f %.6f\n%s\nPower: simulated",
                        core::system_state_name(state.state), track_status,
                        solution.lat, solution.lon, core::gps_status_name(solution.gps_status));
    }
    publish(solution, have_fix ? zoom : 11);
    if (scenario_reporting && !scenario_active && millis() - scenario_end_ms >= kScenarioRepeatMs)
        scenario_reporting = false;
}

} // namespace

void setup() {
    Serial.begin(115200);
    Serial.setTxTimeoutMs(0);
    boot_id = esp_random();
    Serial.println("[BOOT] IMOLED navigation");
    if (!initializeDisplay()) {
        display = nullptr;
        Serial.println("[BOOT] ERROR: display initialization failed");
        state.transition_to(core::SystemState::ERROR);
    }
    SD_MMC.setPins(2, 1, 3);
    sd_ready = SD_MMC.begin("/sdcard", true, false, SDMMC_FREQ_DEFAULT);
    if (!sd_ready) {
        Serial.println("[SD] ERROR: mount failed");
    } else if (!track.begin(kTrackPath)) {
        track_status = "TRACK_ERROR";
        Serial.printf("[GPX] ERROR: %s\n", track.error().c_str());
        track_error_reported = true;
    } else {
        track_status = "PLAYING";
        Serial.printf("[GPX] Streaming and looping %s\n", kTrackPath);
    }
    initializeNetwork();
    last_tick_ms = millis();
}

void loop() {
    pollCommands();
    if (sd_ready && !track_error_reported) {
        track.pump(512);
        if (!track.error().empty()) {
            track_status = "TRACK_ERROR";
            track_error_reported = true;
            Serial.printf("[GPX] ERROR: %s\n", track.error().c_str());
        }
    }
    uint32_t now = millis();
    if (static_cast<uint32_t>(now - last_tick_ms) >= kTickMs) {
        last_tick_ms += kTickMs;
        tick();
    }
    delay(1);
}
