#include <Arduino.h>
#include <Arduino_GFX_Library.h>
#include <FS.h>
#include <HWCDC.h>
#include <PNGdec.h>
#include <SD_MMC.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include <esp_heap_caps.h>
#include <esp_system.h>
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <limits>
#include <new>
#include <string>
#include <sys/stat.h>
#include <unistd.h>
#include <vector>

#include "comm_and_io.h"
#include "nav_core.h"
#include "state_machine.h"
#include "../hybrid_amoled/geometry.h"
#include "../hybrid_amoled/tile_cache.h"
#include "render_selection.h"
#include "rtc_clock.h"
#include "ui_layout.h"
#include "stats_screen.h"
#include "button_controls.h"
#include "battery_status.h"
#include "power_key_config.h"
#include "recording_track.h"
#include "diagnostic_ring.h"
#include "fault_log.h"
#include "../osm_single_tile.h"
#if __has_include("../navigation/imoled_config.h")
#include "../navigation/imoled_config.h"
#else
#include "../navigation/imoled_config.example.h"
#endif

#ifndef NAV_RTC_UTC_OFFSET_MINUTES
#define NAV_RTC_UTC_OFFSET_MINUTES 120
#endif

HWCDC USBSerial;
#define Serial USBSerial

namespace {
using hybrid_map::CacheKey;
using hybrid_map::kHeight;
using hybrid_map::kTileSize;
using hybrid_map::kWidth;

constexpr uint32_t kNavTickMs = 250;
constexpr uint32_t kTouchPollMs = 10;
constexpr uint32_t kBatteryPollMs = 5000;
constexpr uint32_t kShutdownNoticeMs = 1500;
constexpr int kFlushRows = 32;
constexpr uint32_t kRunIdleMs = 1500;
constexpr bool kRamFaultLogging = true;
constexpr size_t kCacheCap = 32;
constexpr size_t kMaxRenderTiles = 16;
constexpr size_t kTileBytes = kTileSize * kTileSize * sizeof(uint16_t);
constexpr size_t kFramebufferBytes = kWidth * kHeight * sizeof(uint16_t);
constexpr size_t kRequiredPsramBytes = kCacheCap * kTileBytes + kFramebufferBytes;
constexpr size_t kExpectedPsramBytes = 8U * 1024U * 1024U;
constexpr char kTaskLogPath[] = "/navigation_task_log.csv";
constexpr uint8_t kTouchAddress = 0x15;
constexpr uint8_t kDisplayAddress = 0x20;
constexpr uint8_t kRtcAddress = 0x51;
constexpr uint8_t kPowerAddress = 0x34;
constexpr uint8_t kBootButtonPin = 0;
constexpr uint8_t kPowerKeyEdges = 0x03;
static_assert(kCacheCap >= kMaxRenderTiles, "tile cache must hold the render set");
static_assert(core::kZoomMaxLevel - core::kZoomMinLevel == 5,
              "z(0..5) map must match zoom limits");

struct TileBuffer {
    uint16_t* pixels = nullptr;
};

class FrameCanvas : public Arduino_Canvas {
public:
    explicit FrameCanvas(uint16_t* pixels)
        : Arduino_Canvas(kWidth, kHeight, nullptr) {
        _framebuffer = pixels;
    }
};

struct TaskMetric {
    uint64_t total_us = 0;
    uint32_t max_us = 0;
    uint32_t count = 0;

    void add(uint32_t elapsed) {
        total_us += elapsed;
        max_us = std::max(max_us, elapsed);
        ++count;
    }
};

enum TaskIndex { TOUCH_TASK, UDP_TASK, NAV_TASK, RENDER_TASK, TASK_COUNT };
const char* const kTaskNames[TASK_COUNT] = {
    "touch_and_controls", "udp_gps_ingress", "navigation_core", "map_render"
};

core::NavigationEngine navigation(32.7940, 34.9896, false, false);
core::NavigationStateMachine state(1.0);
hybrid_map::TileCache<kCacheCap> tileCache;
TileBuffer tileBuffers[kCacheCap];
std::vector<CacheKey> pinnedTiles;
std::vector<CacheKey> renderTiles;
std::vector<int> renderSlots;
uint16_t* framebuffer = nullptr;
Arduino_DataBus* displayBus = nullptr;
Arduino_CO5300* panel = nullptr;
Arduino_GFX* display = nullptr;
WiFiUDP gpsUdp;
bool udpReady = false;

struct WifiDriver {
    bool startStation(bool keepAp) {
        if (!kWifiSsid[0] || std::strcmp(kWifiSsid, "YOUR_WIFI_SSID") == 0) {
            Serial.println("[WIFI] ERROR configure STA credentials in navigation/imoled_config.h");
            return false;
        }
        if (!WiFi.mode(keepAp ? WIFI_AP_STA : WIFI_STA)) {
            Serial.println("[WIFI] ERROR cannot enable STA");
            return false;
        }
        if (!WiFi.setAutoReconnect(true)) {
            Serial.println("[WIFI] ERROR cannot enable STA reconnect");
            return false;
        }
        if (WiFi.begin(kWifiSsid, kWifiPassword) == WL_CONNECT_FAILED) {
            Serial.println("[WIFI] ERROR cannot start STA connection");
            return false;
        }
        Serial.println("[WIFI] Connecting STA");
        return true;
    }

    bool stationConnected() const { return WiFi.status() == WL_CONNECTED; }

    void reportStation(bool connected) const {
        if (connected)
            Serial.printf("[WIFI] STA connected ip=%s\n", WiFi.localIP().toString().c_str());
        else
            Serial.println("[WIFI] STA disconnected");
    }

    bool startAp(bool keepStation) {
        const size_t ssidLength = std::strlen(kWifiApSsid);
        const size_t passwordLength = std::strlen(kWifiApPassword);
        IPAddress ip;
        if (ssidLength == 0 || ssidLength > 32 || passwordLength < 8 || passwordLength > 63 ||
            kWifiApChannel < 1 || kWifiApChannel > 13 ||
            !ip.fromString(kWifiApIp) || ip[3] == 0 || ip[3] == 255) {
            Serial.println("[WIFI] ERROR configure AP SSID, WPA2 password, channel and IP");
            return false;
        }
        if (!WiFi.mode(keepStation ? WIFI_AP_STA : WIFI_AP)) {
            Serial.println("[WIFI] ERROR cannot enable AP mode");
            return false;
        }
        const IPAddress subnet(255, 255, 255, 0);
        if (!WiFi.softAPConfig(ip, ip, subnet) ||
            !WiFi.softAP(kWifiApSsid, kWifiApPassword, kWifiApChannel)) {
            Serial.println("[WIFI] ERROR cannot start AP");
            WiFi.softAPdisconnect(true);
            return false;
        }
        Serial.printf("[WIFI] AP started ip=%s clients=%u\n",
                      WiFi.softAPIP().toString().c_str(),
                      static_cast<unsigned>(WiFi.softAPgetStationNum()));
        return true;
    }

    bool apAvailable() const {
        const auto mode = WiFi.getMode();
        return (mode == WIFI_AP || mode == WIFI_AP_STA) &&
            WiFi.softAPIP() != IPAddress(0, 0, 0, 0);
    }

    void reportApDown() const { Serial.println("[WIFI] AP stopped"); }

    bool startUdp() {
        udpReady = gpsUdp.begin(kDesktopPort);
        if (udpReady) Serial.printf("[UDP] GPS listening on port %u\n", kDesktopPort);
        else Serial.println("[UDP] ERROR failed to bind GPS port");
        return udpReady;
    }

    void stopUdp() {
        gpsUdp.stop();
        udpReady = false;
    }
};

WifiDriver wifiDriver;
nav_wifi::Network<WifiDriver> wifiNetwork(wifiDriver, kWifiMode, kWifiStaTimeoutMs, 5000);
bool bootFailed = false;
bool sdReady = false;
bool runActive = false;
bool runLogFailed = false;
uint32_t runId = 0;
uint32_t runStartedMs = 0;
uint32_t lastGpsMs = 0;
uint32_t lastNavMs = 0;
uint32_t lastStatusMs = 0;
uint32_t lastTouchPollMs = 0;
uint32_t maxTouchGapMs = 0;
uint64_t simTimeMs = 0;
uint64_t gpsSequence = 0;
uint32_t rejectedGps = 0;
uint32_t uncoveredPixels = 0;
uint16_t previousTouchX = 0;
uint16_t previousTouchY = 0;
bool havePreviousTouch = false;
uint16_t touchStartX = 0;
uint16_t touchStartY = 0;
bool touchMoved = false;
bool touchOnControl = false;
bool touchLongTriggered = false;
bool touchPanStarted = false;
bool diagnosticTouchReported = false;
uint32_t touchStartedMs = 0;
std::array<double, 2> touchStartPan{{0.0, 0.0}};
bool touchStartPanActive = false;
std::string menuSelection = "NAVIGATION";
std::string currentPage = "MAP";
nav_ui::ButtonControls buttons;
bool powerButtonPressed = false;
bool powerButtonReady = false;
bool powerButtonError = false;
uint32_t lastPowerInitMs = 0;
char commandLine[20] = {};
size_t commandLength = 0;
TaskMetric taskMetrics[TASK_COUNT];
core::UdpIngress gpsIngress(core::UdpIngressMode::RAW_GPS_FOR_CORE);
std::vector<core::GpsSample> pendingGps;
battery_status::Reading battery;
bool batteryPolled = false;
uint32_t lastBatteryPollMs = 0;
bool softwareOffActive = false;
uint32_t softwareOffStartedMs = 0;
bool eyesClosed = false;
const char* powerOffRequest = nullptr;
nav_recording::Track recordedTrack(ps_realloc, free);
nav_recording::RmcDateCache rmcDateCache;
nav_recording::GpxWriter gpxWriter([](int descriptor) {
    return fsync(descriptor) == 0;
});
bool recordingActive = false;
bool recordingError = false;
uint32_t nextRecordingNumber = 1;
uint64_t recordingSessionId = 0;
char recordingPath[56] = {};
diagnostic::Ring diagnosticRing;
fault_log::Log faultLog;
fault_log::Event* faultEvents = nullptr;
bool faultLogRetained = false;
bool faultOverflowReported = false;
diagnostic::Sample diagnosticData;
uint32_t diagnosticLastSampleMs = 0;
uint32_t diagnosticLastPacketMs = 0;
uint32_t diagnosticLastFixMs = 0;
uint32_t diagnosticNoFixSinceMs = 0;
diagnostic::RawBearingMonitor diagnosticBearingMonitor;
double diagnosticPreviousHeading = 0;
uint32_t diagnosticPreviousHeadingMs = 0;
bool diagnosticSeenPacket = false;
bool diagnosticSeenFix = false;
bool diagnosticNoFix = false;
bool diagnosticHaveHeading = false;
bool diagnosticGpsStalled = false;
bool diagnosticUdpStalled = false;
bool diagnosticSkipTouchGap = false;
bool diagnosticLastRecordingError = false;
unsigned diagnosticTouchErrors = 0;
unsigned diagnosticFileNumber = 1;
bool diagnosticWriteRetryPending = false;
uint32_t diagnosticLastWriteFailureMs = 0;
bool diagnosticTimestampPending = false;

struct DiagnosticRecoveryNote {
    bool used = false;
    uint32_t rejectedSeq = 0, eventMs = 0, recoveredSeq = 0, lastFailureMs = 0;
    diagnostic::TimestampRecovery state = diagnostic::TimestampRecovery::PENDING;
    diagnostic::TimestampRecovery written = diagnostic::TimestampRecovery::PENDING;
    bool retryPending = false, stopped = false;
    char path[48] = {};
};
DiagnosticRecoveryNote diagnosticRecoveryNotes[diagnostic::kSessionLimit + diagnostic::kMaxCaptures];

PNG* activePng = nullptr;
TileBuffer* activeTile = nullptr;
File pngFile;
bool decodedRows[kTileSize];
unsigned decodedRowCount = 0;

void pollTouchAndSerial();
void syncRecording();
void flushFaultLog();
bool readPowerRegister(uint8_t reg, uint8_t& value);

void diagnosticTrackRecovery(uint32_t rejectedSeq) {
    for (auto& note : diagnosticRecoveryNotes) {
        if (note.used && note.rejectedSeq == rejectedSeq) return;
    }
    for (auto& note : diagnosticRecoveryNotes) {
        if (note.used) continue;
        note = DiagnosticRecoveryNote{};
        note.used = true;
        note.rejectedSeq = rejectedSeq;
        return;
    }
    Serial.println("[DIAG] ERROR recovery tracking capacity exhausted");
}

void diagnosticRecoveryChanged(diagnostic::TimestampRecovery status) {
    diagnosticData.timestamp.recovery = status;
    for (auto& note : diagnosticRecoveryNotes) {
        if (!note.used || note.rejectedSeq != diagnosticData.timestamp.rejected_seq) continue;
        note.state = status;
        note.eventMs = millis();
        note.recoveredSeq = diagnosticData.timestamp.recovered_seq;
    }
}

void diagnosticBindRecovery(const diagnostic::Capture& capture, const char* path) {
    if (capture.trigger != diagnostic::Trigger::GPX_ERROR ||
        std::strcmp(capture.reason, "recording_error_set") != 0 ||
        capture.records[capture.pre].timestamp.recovery != diagnostic::TimestampRecovery::PENDING)
        return;
    const auto& timestamp = capture.records[capture.pre].timestamp;
    for (auto& note : diagnosticRecoveryNotes) {
        if (note.used && note.rejectedSeq == timestamp.rejected_seq && !note.path[0]) {
            std::snprintf(note.path, sizeof(note.path), "%s", path);
            return;
        }
    }
}

diagnostic::Sample diagnosticSnapshot() {
    diagnostic::Sample sample = diagnosticData;
    sample.ms = millis();
    sample.gps_age_ms = diagnosticSeenFix ? sample.ms - diagnosticLastFixMs : UINT32_MAX;
    sample.udp_age_ms = diagnosticSeenPacket ? sample.ms - diagnosticLastPacketMs : UINT32_MAX;
    sample.gps_seq = static_cast<uint32_t>(gpsSequence);
    sample.rejected = rejectedGps;
    sample.backlog = static_cast<uint32_t>(pendingGps.size());
    sample.recording_state = static_cast<int>(state.nav_substate);
    sample.recording_active = recordingActive;
    sample.recording_error = recordingError;
    sample.sd_ready = sdReady;
    sample.battery_status = static_cast<int>(battery.status);
    sample.battery_pct = battery.status == battery_status::Status::OK ? battery.percent : -1;
    sample.charger = battery.charger_known ? static_cast<int>(battery.charger_connected) : -1;
    sample.charging = battery.charger_known ? static_cast<int>(battery.charging) : -1;
    sample.power_level = static_cast<int>(state.power_level);
    sample.map_orientation = static_cast<int>(state.map_orientation);
    sample.raw_heading_delta_deg = std::remainder(sample.raw_bearing_deg - sample.heading_deg, 360.0);
    return sample;
}

fault_log::Snapshot faultSnapshot() {
    const auto& solution = navigation.last_solution;
    fault_log::Snapshot result;
    result.speed = static_cast<float>(solution.speed_kmh);
    result.heading = static_cast<float>(solution.heading_deg);
    result.altitude_available = solution.elevation_m.has_value();
    if (result.altitude_available) result.altitude = static_cast<float>(*solution.elevation_m);
    result.distance = static_cast<float>(recordedTrack.distanceKm());
    result.gps = static_cast<uint8_t>(solution.gps_status);
    result.rec = static_cast<uint8_t>(state.nav_substate);
    return result;
}

void faultObserve(fault_log::Type type, fault_log::Reason reason, uint32_t detail = 0) {
    faultLog.observe(type, reason, millis(), static_cast<uint8_t>(navigation.gps_status),
                     static_cast<uint8_t>(state.nav_substate), detail);
    if (faultLog.dropped() && !faultOverflowReported) {
        faultOverflowReported = true;
        Serial.println("[FAULT] ERROR RAM event buffer full; further events will be dropped");
    }
}

void observeNmeaError(void* context, const char* error, bool rmc, bool negativeSpeed) {
    ++*static_cast<unsigned*>(context);
    const auto reason = negativeSpeed ? fault_log::Reason::NEGATIVE_SPEED :
        (std::strstr(error, "checksum") ? fault_log::Reason::CHECKSUM :
         (rmc ? fault_log::Reason::INVALID_RMC : fault_log::Reason::INVALID_NMEA));
    faultObserve(fault_log::Type::NMEA, reason);
}

void diagnosticTrigger(diagnostic::Trigger trigger, const char* reason) {
    if (kRamFaultLogging && trigger == diagnostic::Trigger::UDP_STALL) {
        if (std::strcmp(reason, "stream_gap") == 0)
            faultObserve(fault_log::Type::UDP, fault_log::Reason::GAP);
        else if (std::strcmp(reason, "oversize_datagram") == 0)
            faultObserve(fault_log::Type::UDP, fault_log::Reason::OVERSIZE);
        else if (std::strcmp(reason, "incomplete_datagram") == 0)
            faultObserve(fault_log::Type::UDP, fault_log::Reason::INCOMPLETE);
        else if (std::strcmp(reason, "gps_backlog") == 0)
            faultObserve(fault_log::Type::UDP, fault_log::Reason::BACKLOG);
    } else if (kRamFaultLogging && trigger == diagnostic::Trigger::GPS_STALL) {
        faultObserve(fault_log::Type::GPS, fault_log::Reason::IMU);
    } else if (kRamFaultLogging && trigger == diagnostic::Trigger::UI_FREEZE &&
               std::strcmp(reason, "render_tick_budget") == 0 &&
               fault_log::renderFreeze(state.nav_substate == core::NavSubState::RECORDING,
                                       diagnosticData.render_ms)) {
        faultObserve(fault_log::Type::FREEZE, fault_log::Reason::RENDER_SLOW,
                     diagnosticData.render_ms);
    }
    if (kRamFaultLogging) return;
    const auto result = diagnosticRing.trigger(trigger, reason, diagnosticSnapshot());
    if (result == diagnostic::TriggerResult::ACCEPTED) {
        Serial.printf("[DIAG] captured %s reason=%s\n", diagnostic::name(trigger), reason);
        if (trigger == diagnostic::Trigger::GPX_ERROR &&
            std::strcmp(reason, "recording_error_set") == 0 &&
            diagnosticTimestampPending)
            diagnosticTrackRecovery(diagnosticData.timestamp.rejected_seq);
    } else if (result == diagnostic::TriggerResult::BUSY)
        Serial.printf("[DIAG] ERROR capture queue full; lost %s reason=%s\n",
                      diagnostic::name(trigger), reason);
    else if (result == diagnostic::TriggerResult::INVALID)
        Serial.println("[DIAG] ERROR invalid trigger");
    else if (result == diagnostic::TriggerResult::LIMIT) {
        static bool reported = false;
        if (!reported) Serial.println("[DIAG] session capture limit reached");
        reported = true;
    }
}

void diagnosticRecordingState() {
    if (recordingError != diagnosticLastRecordingError) {
        diagnosticLastRecordingError = recordingError;
        diagnosticTrigger(diagnostic::Trigger::GPX_ERROR,
                          recordingError ? "recording_error_set" : "recording_error_cleared");
    }
}

bool writeDiagnosticCapture(const diagnostic::Capture& capture) {
    if (!sdReady || (!SD_MMC.exists("/logs") && !SD_MMC.mkdir("/logs"))) {
        Serial.println("[DIAG] ERROR SD unavailable or cannot create /logs");
        return false;
    }
    char path[48];
    char temporaryPath[52];
    char fullTemporaryPath[64];
    int descriptor = -1;
    while (diagnosticFileNumber <= 999999) {
        std::snprintf(path, sizeof(path), "/logs/diag-%06u.jsonl", diagnosticFileNumber++);
        if (SD_MMC.exists(path)) continue;
        std::snprintf(temporaryPath, sizeof(temporaryPath), "%s.tmp", path);
        std::snprintf(fullTemporaryPath, sizeof(fullTemporaryPath), "/sdcard%s", temporaryPath);
        descriptor = open(fullTemporaryPath, O_WRONLY | O_CREAT | O_EXCL, 0666);
        if (descriptor >= 0) break;
        if (errno != EEXIST) {
            Serial.printf("[DIAG] ERROR creating diagnostic file: %s\n", std::strerror(errno));
            return false;
        }
    }
    if (descriptor < 0) {
        Serial.println("[DIAG] ERROR no diagnostic filenames available");
        return false;
    }
    auto write = [descriptor](const char* data, size_t length) -> ssize_t {
        ssize_t result;
        do {
            result = ::write(descriptor, data, length);
        } while (result < 0 && errno == EINTR);
        return result;
    };
    auto sync = [descriptor]() { return fsync(descriptor) == 0; };
    auto fileSize = [descriptor](size_t& size) {
        struct stat info;
        if (fstat(descriptor, &info) != 0 || info.st_size < 0) return false;
        size = static_cast<size_t>(info.st_size);
        return true;
    };
    errno = 0;
    const auto result = diagnostic::writeSyncedCapture(write, sync, fileSize, capture);
    bool ok = result == diagnostic::WriteResult::OK;
    if (!ok)
        Serial.printf("[DIAG] ERROR aborted %s stage=%s errno=%d\n", temporaryPath,
            result == diagnostic::WriteResult::WRITE_FAILED ? "serialize_or_write" :
            result == diagnostic::WriteResult::SYNC_FAILED ? "sync" : "size_verification",
            errno);
    if (close(descriptor) != 0) {
        Serial.printf("[DIAG] ERROR closing %s: %s\n", temporaryPath, std::strerror(errno));
        ok = false;
    }
    if (ok && (SD_MMC.exists(path) || !SD_MMC.rename(temporaryPath, path))) {
        Serial.printf("[DIAG] ERROR finalizing %s\n", path);
        ok = false;
    }
    if (!ok) {
        if (unlink(fullTemporaryPath) != 0)
            Serial.printf("[DIAG] ERROR removing incomplete %s: %s\n",
                          temporaryPath, std::strerror(errno));
    } else {
        diagnosticBindRecovery(capture, path);
        Serial.printf("[DIAG] saved %s\n", path);
    }
    return ok;
}

void diagnosticComplete(diagnostic::Capture& capture) {
    if (!diagnosticRing.complete(capture)) {
        Serial.println("[DIAG] ERROR could not account for saved capture");
        return;
    }
    if (diagnosticRing.limitReached()) {
        while (auto* remaining = diagnosticRing.pending()) {
            Serial.printf("[DIAG] capture discarded at session limit: %s\n",
                          diagnostic::name(remaining->trigger));
            const auto& timestamp = remaining->records[remaining->pre].timestamp;
            if (remaining->trigger == diagnostic::Trigger::GPX_ERROR &&
                std::strcmp(remaining->reason, "recording_error_set") == 0 &&
                timestamp.recovery == diagnostic::TimestampRecovery::PENDING) {
                for (auto& note : diagnosticRecoveryNotes)
                    if (note.used && !note.path[0] && note.rejectedSeq == timestamp.rejected_seq)
                        note.used = false;
            }
            remaining->used = false;
        }
    }
}

enum class DiagnosticAppendStatus { OK, RETRY, STOP };

DiagnosticAppendStatus diagnosticAppendRecovery(const DiagnosticRecoveryNote& note) {
    char fullPath[64], line[192];
    std::snprintf(fullPath, sizeof(fullPath), "/sdcard%s", note.path);
    const int length = diagnostic::formatRecoveryEvent(line, sizeof(line), note.rejectedSeq,
                                                        note.state, note.eventMs, note.recoveredSeq);
    if (length <= 0 || static_cast<size_t>(length) >= sizeof(line)) {
        Serial.println("[DIAG] ERROR formatting recovery event");
        return DiagnosticAppendStatus::STOP;
    }
    const int descriptor = open(fullPath, O_WRONLY | O_APPEND);
    if (descriptor < 0) {
        Serial.printf("[DIAG] ERROR opening recovery log %s: %s\n", note.path, std::strerror(errno));
        return DiagnosticAppendStatus::RETRY;
    }
    auto write = [descriptor](const char* data, size_t count) -> ssize_t {
        ssize_t result;
        do {
            result = ::write(descriptor, data, count);
        } while (result < 0 && errno == EINTR);
        return result;
    };
    auto sync = [descriptor]() { return fsync(descriptor) == 0; };
    auto fileSize = [descriptor](size_t& size) {
        struct stat info;
        if (fstat(descriptor, &info) != 0 || info.st_size < 0) return false;
        size = static_cast<size_t>(info.st_size);
        return true;
    };
    auto rollback = [descriptor](size_t size) {
        return ftruncate(descriptor, static_cast<off_t>(size)) == 0;
    };
    const auto result = diagnostic::appendSynced(write, sync, fileSize, rollback,
                                                  line, static_cast<size_t>(length));
    bool ok = result == diagnostic::AppendResult::OK;
    if (result == diagnostic::AppendResult::ROLLBACK_FAILED)
        Serial.printf("[DIAG] ERROR recovery rollback failed; log may contain a partial line: %s\n", note.path);
    else if (!ok)
        Serial.printf("[DIAG] ERROR appending recovery event to %s stage=%u\n",
                      note.path, static_cast<unsigned>(result));
    if (close(descriptor) != 0) {
        Serial.printf("[DIAG] ERROR closing recovery log %s; retry may duplicate event\n", note.path);
        ok = false;
    }
    if (result == diagnostic::AppendResult::ROLLBACK_FAILED ||
        result == diagnostic::AppendResult::ORIGINAL_INVALID)
        return DiagnosticAppendStatus::STOP;
    return ok ? DiagnosticAppendStatus::OK : DiagnosticAppendStatus::RETRY;
}

bool diagnosticPollRecovery() {
    const uint32_t now = millis();
    for (auto& note : diagnosticRecoveryNotes) {
        if (!note.used || note.stopped || !note.path[0] || note.state == note.written ||
            (note.retryPending && now - note.lastFailureMs < diagnostic::kCooldownMs)) continue;
        const auto result = diagnosticAppendRecovery(note);
        if (result == DiagnosticAppendStatus::OK) {
            note.written = note.state;
            note.retryPending = false;
            if (note.state != diagnostic::TimestampRecovery::BUFFERED) note.used = false;
        } else if (result == DiagnosticAppendStatus::RETRY) {
            note.retryPending = true;
            note.lastFailureMs = millis();
            Serial.println("[DIAG] recovery event retained; retry in 30 seconds");
        } else {
            note.stopped = true;
            Serial.println("[DIAG] ERROR recovery event not written; further retries stopped");
        }
        diagnosticSkipTouchGap = true;
        return true;
    }
    return false;
}

void diagnosticPoll() {
    const uint32_t now = millis();
    diagnosticRecordingState();
    if (diagnosticSeenFix && !diagnosticGpsStalled &&
        now - diagnosticLastFixMs >= diagnostic::kGpsStallMs) {
        diagnosticGpsStalled = true;
        diagnosticTrigger(diagnostic::Trigger::GPS_STALL, "valid_fix_gap");
    } else if (!diagnosticSeenFix && diagnosticNoFix && !diagnosticGpsStalled &&
               now - diagnosticNoFixSinceMs >= diagnostic::kGpsStallMs) {
        diagnosticGpsStalled = true;
        diagnosticTrigger(diagnostic::Trigger::GPS_STALL, "initial_no_fix");
    }
    if (diagnosticSeenPacket && !diagnosticUdpStalled &&
        now - diagnosticLastPacketMs >= diagnostic::kUdpStallMs) {
        diagnosticUdpStalled = true;
        diagnosticTrigger(diagnostic::Trigger::UDP_STALL, "stream_gap");
    }
    if (kRamFaultLogging) {
        faultLog.evaluate(now, faultSnapshot());
        return;
    }
    if (now - diagnosticLastSampleMs >= diagnostic::kSampleMs) {
        diagnosticLastSampleMs = now;
        diagnosticRing.sample(diagnosticSnapshot());
    }
    if (auto* capture = diagnosticRing.ready();
        capture && (!diagnosticWriteRetryPending ||
                    now - diagnosticLastWriteFailureMs >= diagnostic::kCooldownMs)) {
        if (writeDiagnosticCapture(*capture)) {
            diagnosticComplete(*capture);
            diagnosticWriteRetryPending = false;
        } else {
            diagnosticWriteRetryPending = true;
            diagnosticLastWriteFailureMs = millis();
            Serial.println("[DIAG] retaining capture; retry in 30 seconds");
        }
        diagnosticSkipTouchGap = true;
    }
    diagnosticPollRecovery();
}

void reportBootError(const char* message) {
    bootFailed = true;
    Serial.printf("[BOOT] ERROR %s\n", message);
}

bool initializeDisplay() {
    Wire.begin(15, 14, 400000);
    Wire.setTimeOut(50);
    Wire.beginTransmission(kDisplayAddress);
    Wire.write(0x03);
    Wire.write(0x00);
    if (Wire.endTransmission(true) != 0) return false;
    Wire.beginTransmission(kDisplayAddress);
    Wire.write(0x01);
    Wire.write(0xff);
    if (Wire.endTransmission(true) != 0) return false;

    displayBus = new Arduino_ESP32QSPI(12, 11, 4, 5, 6, 7);
    panel = new Arduino_CO5300(
        displayBus, GFX_NOT_DEFINED, 0, false, kWidth, kHeight, 16, 0, 0, 0);
    if (!displayBus || !panel || !panel->begin()) return false;
    display = panel;
    displayBus->writeCommand(0x29);
    displayBus->writeCommand(0x51);
    displayBus->write(0xff);
    display->fillScreen(BLACK);
    return true;
}

void pngDraw(PNGDRAW* draw) {
    if (!activePng || !activeTile || draw->y < 0 || draw->y >= kTileSize ||
        draw->iWidth != kTileSize) return;
    activePng->getLineAsRGB565(
        draw, activeTile->pixels + draw->y * kTileSize, PNG_RGB565_LITTLE_ENDIAN, 0);
    if (!decodedRows[draw->y]) {
        decodedRows[draw->y] = true;
        ++decodedRowCount;
    }
    if (draw->y % 8 == 0) pollTouchAndSerial();
}

bool loadPng(const char* path, TileBuffer& tile) {
    void* memory = ps_malloc(sizeof(PNG));
    if (!memory) return false;
    PNG* png = new (memory) PNG();
    activePng = png;
    activeTile = &tile;
    memset(decodedRows, 0, sizeof(decodedRows));
    decodedRowCount = 0;
    const int result = png->open(path,
        [](const char* name, int32_t* size) -> void* {
            pngFile = SD_MMC.open(name, FILE_READ);
            if (!pngFile || pngFile.isDirectory()) {
                if (pngFile) pngFile.close();
                return nullptr;
            }
            *size = pngFile.size();
            return &pngFile;
        },
        [](void*) { pngFile.close(); },
        [](PNGFILE*, uint8_t* buffer, int32_t length) -> int32_t {
            return pngFile.read(buffer, length);
        },
        [](PNGFILE*, int32_t offset) -> int32_t { return pngFile.seek(offset) ? 1 : 0; },
        pngDraw);
    bool ok = false;
    if (result == PNG_SUCCESS) {
        ok = png->getWidth() == kTileSize && png->getHeight() == kTileSize &&
             png->decode(nullptr, 0) == PNG_SUCCESS && decodedRowCount == kTileSize;
        png->close();
    } else if (pngFile) {
        pngFile.close();
    }
    activePng = nullptr;
    activeTile = nullptr;
    png->~PNG();
    heap_caps_free(png);
    return ok;
}

bool loadTile(TileBuffer& tile, int zoom, int x, int y) {
    const int count = 1 << zoom;
    if (x < 0 || y < 0 || x >= count || y >= count) return false;
    for (const char* root : {"/map_tiles", "/tiles"}) {
        for (const char* extension : {"png", "bin"}) {
            char path[80];
            snprintf(path, sizeof(path), "%s/%d/%d/%d.%s",
                     root, zoom, x, y, extension);
            if (!SD_MMC.exists(path)) continue;
            if (extension[0] == 'p') return loadPng(path, tile);
            File source = SD_MMC.open(path, FILE_READ);
            const bool valid = source && !source.isDirectory() &&
                               source.size() == kTileBytes &&
                               source.read(reinterpret_cast<uint8_t*>(tile.pixels),
                                           kTileBytes) == kTileBytes;
            if (source) source.close();
            return valid;
        }
    }
    Serial.printf("[TILE] missing z=%d x=%d y=%d\n", zoom, x, y);
    return false;
}

bool selectRenderSet(const core::RenderSnapshot& snapshot,
                     const hybrid_map::Geometry& geometry) {
    return nav_render::select_render_tiles(
        snapshot, geometry, renderTiles, kMaxRenderTiles);
}

int acquireTile(const CacheKey& key) {
    bool hit = false;
    const int slot = tileCache.acquire(key, pinnedTiles, hit);
    if (slot < 0) {
        Serial.println("[CACHE] ERROR no unpinned cache slot");
        return -1;
    }
    if (!hit) {
        if (!loadTile(tileBuffers[slot], key.zoom, key.x, key.y)) return -1;
        tileCache.commit(static_cast<size_t>(slot));
    }
    return slot;
}

void renderFrame(const core::RenderSnapshot& snapshot) {
    const hybrid_map::Geometry geometry = hybrid_map::geometry(snapshot);
    if (!selectRenderSet(snapshot, geometry)) {
        Serial.println("[RENDER] ERROR viewport needs more than 16 tiles or invalid bounds");
        display->fillScreen(BLACK);
        uncoveredPixels = kWidth * kHeight;
        return;
    }

    pinnedTiles = renderTiles;
    renderSlots.clear();
    for (const CacheKey& key : renderTiles) {
        renderSlots.push_back(acquireTile(key));
        pollTouchAndSerial();
    }

    int tileGrid[9];
    std::fill_n(tileGrid, 9, -1);
    for (size_t i = 0; i < renderTiles.size(); ++i) {
        const int slot = renderSlots[i];
        if (slot < 0) continue;
        const int dx = renderTiles[i].x - geometry.centerX;
        const int dy = renderTiles[i].y - geometry.centerY;
        if (dx >= -1 && dx <= 1 && dy >= -1 && dy <= 1)
            tileGrid[(dy + 1) * 3 + dx + 1] = slot;
    }

    uncoveredPixels = 0;
    const float centerX = static_cast<float>(
        (geometry.tileX - geometry.centerX) * kTileSize);
    const float centerY = static_cast<float>(
        (geometry.tileY - geometry.centerY) * kTileSize);
    const float dxX = static_cast<float>(geometry.cosine * geometry.scale);
    const float dxY = static_cast<float>(geometry.sine * geometry.scale);
    for (int y = 0; y < kHeight; ++y) {
        if (y % 8 == 0) pollTouchAndSerial();
        const float sy = static_cast<float>(y - kHeight / 2);
        const float rowX = centerX - dxY * sy;
        const float rowY = centerY + dxX * sy;
        for (int x = 0; x < kWidth; ++x) {
            const float sx = static_cast<float>(x - kWidth / 2);
            const auto pixel = hybrid_map::tilePixel(rowX + dxX * sx, rowY + dxY * sx);
            int slot = -1;
            if (pixel.dx >= -1 && pixel.dx <= 1 && pixel.dy >= -1 && pixel.dy <= 1) {
                slot = tileGrid[(pixel.dy + 1) * 3 + pixel.dx + 1];
            } else {
                for (size_t i = 0; i < renderTiles.size(); ++i) {
                    if (renderSlots[i] >= 0 &&
                        renderTiles[i].x - geometry.centerX == pixel.dx &&
                        renderTiles[i].y - geometry.centerY == pixel.dy) {
                        slot = renderSlots[i];
                        break;
                    }
                }
            }
            if (slot < 0) {
                framebuffer[y * kWidth + x] = BLACK;
                ++uncoveredPixels;
            } else {
                framebuffer[y * kWidth + x] =
                    tileBuffers[slot].pixels[pixel.offset];
            }
        }
    }

    for (size_t i = 1; i < recordedTrack.size(); ++i) {
        if (i % 64 == 0) {
            pollTouchAndSerial();
            if (i >= recordedTrack.size()) break;
        }
        auto start = nav_recording::projectPoint(recordedTrack[i - 1], snapshot.zoom, geometry);
        auto end = nav_recording::projectPoint(recordedTrack[i], snapshot.zoom, geometry);
        if (!nav_recording::clipLine(start, end)) continue;
        const int x0 = static_cast<int>(std::lround(start.x));
        const int y0 = static_cast<int>(std::lround(start.y));
        const int x1 = static_cast<int>(std::lround(end.x));
        const int y1 = static_cast<int>(std::lround(end.y));
        display->drawLine(x0, y0, x1, y1, GREEN);
        if (std::abs(x1 - x0) >= std::abs(y1 - y0)) {
            display->drawLine(x0, y0 - 1, x1, y1 - 1, GREEN);
            display->drawLine(x0, y0 + 1, x1, y1 + 1, GREEN);
        } else {
            display->drawLine(x0 - 1, y0, x1 - 1, y1, GREEN);
            display->drawLine(x0 + 1, y0, x1 + 1, y1, GREEN);
        }
    }

    const hybrid_map::Point rider = hybrid_map::positionOnScreen(snapshot, geometry);
    const int riderX = static_cast<int>(std::lround(rider.x));
    const int riderY = static_cast<int>(std::lround(rider.y));
    if (riderX >= -12 && riderX < kWidth + 12 &&
        riderY >= -12 && riderY < kHeight + 12) {
        for (int dy = -12; dy <= 12; ++dy) {
            for (int dx = -12; dx <= 12; ++dx) {
                const int x = riderX + dx;
                const int y = riderY + dy;
                if (x < 0 || y < 0 || x >= kWidth || y >= kHeight) continue;
                const int distanceSquared = dx * dx + dy * dy;
                if (distanceSquared <= 12 * 12)
                    framebuffer[y * kWidth + x] = WHITE;
                if (distanceSquared <= 9 * 9)
                    framebuffer[y * kWidth + x] = GREEN;
            }
        }
    }

}

rtc_clock::Status readRtcClock(char (&label)[6]) {
    std::snprintf(label, sizeof(label), "--:--");
    Wire.beginTransmission(kRtcAddress);
    Wire.write(0x00);
    if (Wire.endTransmission(false) != 0) return rtc_clock::Status::IO_ERROR;
    uint8_t registers[7];
    if (Wire.requestFrom(kRtcAddress, sizeof(registers), true) != sizeof(registers))
        return rtc_clock::Status::IO_ERROR;
    for (uint8_t& value : registers) value = static_cast<uint8_t>(Wire.read());
    return rtc_clock::decode(registers, label);
}

rtc_clock::Status readRtcEpoch(double& utcEpoch, uint8_t (&registers)[11], bool& hasRaw) {
    hasRaw = false;
    Wire.beginTransmission(kRtcAddress);
    Wire.write(0x00);
    if (Wire.endTransmission(false) != 0) return rtc_clock::Status::IO_ERROR;
    if (Wire.requestFrom(kRtcAddress, sizeof(registers), true) != sizeof(registers))
        return rtc_clock::Status::IO_ERROR;
    for (uint8_t& value : registers) value = static_cast<uint8_t>(Wire.read());
    hasRaw = true;
    return rtc_clock::decodeEpoch(registers, NAV_RTC_UTC_OFFSET_MINUTES, utcEpoch);
}

rtc_clock::SyncGuard rtcSyncGuard;

bool writeRtcRegisters(uint8_t first, const uint8_t* values, size_t count) {
    Wire.beginTransmission(kRtcAddress);
    if (Wire.write(first) != 1 || Wire.write(values, count) != count) {
        Wire.endTransmission(true);
        return false;
    }
    return Wire.endTransmission(true) == 0;
}

void syncRtcFromGps(double epoch, uint32_t now) {
    static bool timeRejected = false;
    if (!rtcSyncGuard.accept(epoch)) {
        if (!timeRejected)
            Serial.println("[RTC] GPS time rejected: invalid, out of range, or regressed");
        timeRejected = true;
        return;
    }
    if (timeRejected) Serial.println("[RTC] GPS time accepted again");
    timeRejected = false;
    if (!rtcSyncGuard.due(now)) return;
    rtcSyncGuard.attempted(now);
    double previous = 0;
    uint8_t raw[11];
    bool hasRaw = false;
    const rtc_clock::Status status = readRtcEpoch(previous, raw, hasRaw);
    if (!hasRaw) {
        Serial.println("[RTC] GPS sync failed: RTC read error");
        return;
    }
    if (rtc_clock::wouldRegress(epoch, status, previous)) {
        Serial.println("[RTC] GPS sync rejected: would move valid RTC backwards");
        return;
    }
    uint8_t dateTime[7];
    if (!rtc_clock::encodeEpoch(epoch, NAV_RTC_UTC_OFFSET_MINUTES, (raw[0] & 0x02) != 0, dateTime)) {
        Serial.println("[RTC] GPS sync rejected: local time outside RTC range");
        return;
    }
    if (!rtc_clock::writeTime(raw[0], dateTime, writeRtcRegisters)) {
        Serial.println("[RTC] GPS sync failed: RTC write error");
        return;
    }
    double verified = 0;
    uint8_t verifyRaw[11];
    bool hasVerifyRaw = false;
    const rtc_clock::Status verifyStatus = readRtcEpoch(verified, verifyRaw, hasVerifyRaw);
    const double expected = std::floor(epoch);
    if (verifyStatus != rtc_clock::Status::OK || verified < expected || verified > expected + 2) {
        Serial.println("[RTC] GPS sync failed: RTC verification error");
        return;
    }
    rtcSyncGuard.succeeded();
    Serial.println("[RTC] GPS time synchronized and verified");
}

void syncRtcFromZda(const core::UdpIngressResult& result, uint32_t now) {
    if (result.zda_utc_epoch_sec && rtcSyncGuard.zdaMatchesFix(*result.zda_utc_epoch_sec, now))
        syncRtcFromGps(*result.zda_utc_epoch_sec, now);
}

void pollBattery() {
    const uint32_t now = millis();
    if (batteryPolled && now - lastBatteryPollMs < kBatteryPollMs) return;
    const bool hadBattery = batteryPolled;
    lastBatteryPollMs = now;
    batteryPolled = true;
    uint8_t chip = 0, status1 = 0, status2 = 0, percent = 0;
    battery_status::Reading next;
    if (readPowerRegister(0x03, chip) &&
        (chip != 0x4a || (readPowerRegister(0x00, status1) &&
                          readPowerRegister(0x01, status2) &&
                          (!(status1 & 0x08) || readPowerRegister(0xa4, percent))))) {
        next = battery_status::decode(chip, status1, status2, percent);
    }
    static bool first = true;
    if (first || next.status != battery.status ||
        next.charger_known != battery.charger_known ||
        next.charger_connected != battery.charger_connected ||
        next.charging != battery.charging) {
        char percentLabel[8] = "--";
        if (next.status == battery_status::Status::OK)
            std::snprintf(percentLabel, sizeof(percentLabel), "%d", next.percent);
        Serial.printf("[PMIC] %s battery_pct=%s charger=%s charging=%s\n",
                      battery_status::statusText(next.status), percentLabel,
                      next.charger_known ? (next.charger_connected ? "connected" : "disconnected") : "unknown",
                      next.charger_known ? (next.charging ? "yes" : "no") : "unknown");
        first = false;
    }
    const battery_status::Reading previous = battery;
    const core::PowerLevel previousPower = state.power_level;
    battery = next;
    if (state.power_level != core::PowerLevel::SAFE_MODE)
        state.power_level = battery_status::lowPower(
            state.power_level == core::PowerLevel::LOW_POWER, battery)
            ? core::PowerLevel::LOW_POWER : core::PowerLevel::NORMAL;
    if (hadBattery && previous.status == battery_status::Status::OK &&
        next.status == battery_status::Status::OK &&
        previous.percent - next.percent >= diagnostic::kBatteryDropPct)
        diagnosticTrigger(diagnostic::Trigger::BATT_LOW, "battery_drop_5pct");
    else if (previousPower != state.power_level)
        diagnosticTrigger(diagnostic::Trigger::BATT_LOW, "power_level_change");
    else if (hadBattery && previous.status == battery_status::Status::OK &&
             next.status != previous.status &&
             (!next.charger_known || !previous.charger_known ||
              previous.charger_connected == next.charger_connected))
        diagnosticTrigger(diagnostic::Trigger::BATT_LOW, "battery_status_change");
}

void drawClock(const std::string& label) {
    display->setTextColor(GREEN);
    display->setTextSize(3);
    display->setCursor(25, 10);
    display->print(label.c_str());
    // Draw offset for bold effect
    display->setCursor(26, 10);
    display->print(label.c_str());
}

void drawBox(const nav_ui::Bounds& b, uint16_t fill, uint16_t outline) {
    const int width = b.x1 - b.x0 + 1;
    const int height = b.y1 - b.y0 + 1;
    display->fillRoundRect(b.x0, b.y0, width, height, 14, fill);
    display->drawRoundRect(b.x0, b.y0, width, height, 14, outline);
}

void drawText(int x, int y, const char* text, int size = 1, uint16_t color = WHITE) {
    display->setTextColor(color);
    display->setTextSize(size);
    display->setCursor(x, y);
    display->print(text);
}

void drawPageDots(const std::string& page) {
    nav_stats::drawPageDots(*display, page);
}

void drawBattery(const core::RenderSnapshot& snapshot, int y = 52) {
    const bool valid = battery.status == battery_status::Status::OK;
    char label[32];
    if (valid)
        std::snprintf(label, sizeof(label), "BAT %d%% %s", snapshot.batt_pct,
                      snapshot.charger_connected ? (battery.charging ? "CHG" : "USB") : "");
    else
        std::snprintf(label, sizeof(label), "BAT -- %s",
                      battery.charger_known && battery.charger_connected ? "USB" : "");
    const bool low = valid && snapshot.batt_pct < 20;
    drawText(182, y, label, 1, low ? RED : WHITE);
    if (low) drawText(182, y + 13, "LOW BATTERY", 1, RED);
}

void drawBatteryIcon(int x, int y, uint16_t color, int fillWidth, int scale = 1) {
    display->drawRoundRect(x - 13 * scale, y - 8 * scale, 26 * scale, 17 * scale, 3 * scale, color);
    display->fillRect(x + 13 * scale, y - 3 * scale, 3 * scale, 7 * scale, color);
    if (fillWidth > 0)
        display->fillRect(x - 9 * scale, y - 4 * scale, fillWidth * scale, 9 * scale, color);
}

void drawMapBattery(const core::RenderSnapshot& snapshot) {
    const bool valid = battery.status == battery_status::Status::OK;
    constexpr uint16_t color = 0xfb87;
    drawBatteryIcon(53, 75, color, valid ? snapshot.batt_pct * 14 / 100 : 0, 2);
    char label[8];
    if (valid)
        std::snprintf(label, sizeof(label), "%d%%", snapshot.batt_pct);
    else
        std::snprintf(label, sizeof(label), "--%%");
    drawText(100, 64, label, 3, color);
    if (battery.charger_known && snapshot.charger_connected)
        drawText(190, 69, battery.charging ? "CHG" : "USB", 2, color);
    if (valid && snapshot.batt_pct < 20) drawText(25, 105, "LOW BATTERY", 2, RED);
}

void drawMenuCard(const nav_ui::Bounds& bounds, const char* name, bool selected) {
    drawBox(bounds, selected ? 0x2125 : 0x10e4, selected ? 0xfb87 : 0x4a69);
    const int x = bounds.x0 + 29;
    const int y = bounds.y0 + 29;
    if (std::strcmp(name, "NAVIGATION") == 0) {
        display->drawTriangle(x, y - 15, x - 13, y + 13, x + 13, y + 13, 0xfb87);
        display->drawLine(x, y - 10, x, y + 9, 0xfb87);
    } else if (std::strcmp(name, "BATTERY") == 0) {
        drawBatteryIcon(x, y, 0xfb87, 14);
    } else if (std::strcmp(name, "BRIGHTNESS") == 0) {
        display->drawCircle(x, y, 7, 0xfb87);
        display->drawLine(x - 14, y, x + 14, y, 0xfb87);
        display->drawLine(x, y - 14, x, y + 14, 0xfb87);
    } else {
        display->drawCircle(x, y, 11, 0xfb87);
        display->drawCircle(x, y, 4, 0xfb87);
    }
    drawText(bounds.x0 + 12, bounds.y0 + 54, name, 2);
}

void drawMenu(const core::RenderSnapshot& snapshot) {
    display->fillScreen(0x0863);
    drawText(63, 24, "MAIN MENU", 2);
    display->drawLine(16, 82, 352, 82, 0x4a69);
    drawMenuCard(nav_ui::menu_navigation, "NAVIGATION", menuSelection == "NAVIGATION");
    drawMenuCard(nav_ui::menu_battery, "BATTERY", menuSelection == "BATTERY");
    drawMenuCard(nav_ui::menu_brightness, "BRIGHTNESS", menuSelection == "BRIGHTNESS");
    drawMenuCard(nav_ui::menu_settings, "SETTINGS", menuSelection == "SETTINGS");
    drawText(28, 180, "Map & tracking");
    const char* recording = snapshot.rec_state == "RECORDING" ? "REC" :
                            snapshot.rec_state == "PAUSED" ? "PAUSE" : "IDLE";
    drawText(44, 211, recording, 2);
    char buffer[32];
    if (battery.status == battery_status::Status::OK)
        std::snprintf(buffer, sizeof(buffer), "%d%%  %s", snapshot.batt_pct,
                      snapshot.charger_connected ? "USB" : "BAT");
    else
        std::snprintf(buffer, sizeof(buffer), "--%%  %s",
                      battery.charger_known && snapshot.charger_connected ? "USB" : "BAT");
    drawText(203, 180, buffer, 2);
    drawText(203, 212, battery.status == battery_status::Status::OK
        ? snapshot.power_level.c_str() : "UNKNOWN");
    std::snprintf(buffer, sizeof(buffer), "%d%%", snapshot.brightness_pct);
    drawText(72, 350, buffer, 2);
    drawBox(nav_ui::brightness_down, 0x1967, 0x638d);
    drawBox(nav_ui::brightness_up, 0x1967, 0x638d);
    drawText(46, 390, "-", 2);
    drawText(136, 390, "+", 2);
    drawText(203, 350, "Device options");
}

void drawBoot() {
    display->fillScreen(0x0863);
    drawText(28, 94, "CYCLING COMPUTER", 2);
    drawText(28, 121, "STARTING UP...", 2);
    display->drawRoundRect(24, 178, 321, 173, 14, 0x4a69);
    drawText(42, 196, "BOOTING SYSTEM", 2);
    drawText(42, 226, "LOADING MAP TILES", 2);
    drawText(42, 256, "GPS INITIALIZING", 2);
    display->drawRoundRect(42, 324, 285, 10, 4, 0x8410);
    const double progress = state.boot_duration_sec > 0.0
        ? std::max(0.0, std::min(1.0, state.boot_elapsed_sec / state.boot_duration_sec)) : 1.0;
    display->fillRect(43, 325, static_cast<int>(282 * progress), 8, 0x8410);
}

void drawStats(const core::RenderSnapshot& snapshot) {
    nav_stats::draw(*display, snapshot);
}

void drawZoomInIcon(const nav_ui::Bounds& b) {
    const int cx = (b.x0 + b.x1) / 2;
    const int cy = (b.y0 + b.y1) / 2;
    const int r = 32;
    display->fillCircle(cx, cy, r + 2, 0x7bef);  // gray background
    display->drawLine(cx - 12, cy, cx + 12, cy, 0xfb87);
    display->drawLine(cx, cy - 12, cx, cy + 12, 0xfb87);
    display->drawLine(cx, cy - 12, cx, cy + 12, 0xfb87);
}

void drawZoomOutIcon(const nav_ui::Bounds& b) {
    const int cx = (b.x0 + b.x1) / 2;
    const int cy = (b.y0 + b.y1) / 2;
    const int r = 32;
    display->fillCircle(cx, cy, r + 2, 0x7bef);  // gray background
    display->drawLine(cx - 12, cy, cx + 12, cy, 0xfb87);
}

void drawRecenterIcon(const nav_ui::Bounds& b, bool panActive, const std::string& orientation) {
    const int cx = (b.x0 + b.x1) / 2;
    const int cy = (b.y0 + b.y1) / 2;
    const int r = 36;
    display->fillCircle(cx, cy, r + 2, 0x7bef);  // gray background
    display->drawCircle(cx, cy, 14, 0xe1f7);
    display->fillCircle(cx, cy, 3, panActive ? 0x7dd4 : 0xe1f7);
    display->drawLine(cx, cy - 20, cx, cy - 14, 0xe1f7);
    display->drawLine(cx, cy + 14, cx, cy + 20, 0xe1f7);
    display->drawLine(cx - 20, cy, cx - 14, cy, 0xe1f7);
    display->drawLine(cx + 14, cy, cx + 20, cy, 0xe1f7);
    if (orientation == "NORTH_UP") {
        display->fillCircle(cx + 24, cy - 24, 2, 0x7dd4);
    }
}

void drawRecordIcon(const nav_ui::Bounds& b, const std::string& recState) {
    const int cx = (b.x0 + b.x1) / 2;
    const int cy = (b.y0 + b.y1) / 2;
    const int r = 36;
    uint16_t color;
    if (recState == "RECORDING") {
        color = 0xf800;
    } else if (recState == "PAUSED") {
        color = 0xfd80;
    } else {
        color = 0x0620;  // darker green for idle
    }
    display->fillCircle(cx, cy, r + 2, 0x7bef);  // gray background
    if (recState == "RECORDING") {
        display->fillCircle(cx, cy, 10, color);
    } else if (recState == "PAUSED") {
        display->fillRect(cx - 11, cy - 11, 5, 22, color);
        display->fillRect(cx + 6, cy - 11, 5, 22, color);
    } else {
        display->fillCircle(cx, cy, 10, color);  // darker green circle for idle
    }
}

void drawMapHud(const core::RenderSnapshot& snapshot) {
    drawPageDots("MAP");
    
    // Zoom controls
    drawZoomInIcon(nav_ui::zoom_in);
    drawZoomOutIcon(nav_ui::zoom_out);
    
    // Recenter compass
    drawRecenterIcon(nav_ui::recenter, snapshot.pan_active, snapshot.map_orientation);
    
    // Recording indicator
    drawRecordIcon(nav_ui::recording, snapshot.rec_state);
    if (recordingError) drawText(10, 132, "GPX ERROR", 2, RED);
}

void renderScreen(const core::RenderSnapshot& snapshot) {
    if (state.state == core::SystemState::POWER_OFF) {
        display->fillScreen(BLACK);
        return;
    }
    if (state.state == core::SystemState::POWER_ON) drawBoot();
    else if (state.state == core::SystemState::MAIN_MENU) drawMenu(snapshot);
    else if (state.state == core::SystemState::NAV_RECORDING && currentPage == "STATS")
        drawStats(snapshot);
    else if (state.state == core::SystemState::NAV_RECORDING) {
        renderFrame(snapshot);
        drawMapHud(snapshot);
    } else {
        display->fillScreen(BLACK);
        drawText(20, 100, snapshot.state.c_str(), 2);
    }
    if (!(state.state == core::SystemState::NAV_RECORDING && currentPage == "STATS"))
        drawClock(snapshot.clock_hhmm);
    if (state.state == core::SystemState::NAV_RECORDING && currentPage == "MAP")
        drawMapBattery(snapshot);
    else if (state.state == core::SystemState::MAIN_MENU)
        drawBattery(snapshot);
}

void beginRun() {
    if (runActive) return;
    runActive = true;
    runLogFailed = false;
    ++runId;
    runStartedMs = millis();
    memset(taskMetrics, 0, sizeof(taskMetrics));
    Serial.printf("[RUN] %lu started; awaiting GPS stream\n",
                  static_cast<unsigned long>(runId));
}

void finishRun() {
    if (!runActive) return;
    const uint32_t durationMs = millis() - runStartedMs;
    const size_t freeBytes = ESP.getFreePsram();
    const size_t usedBytes = freeBytes >= kExpectedPsramBytes
        ? 0 : kExpectedPsramBytes - freeBytes;
    const double usedPct = 100.0 * static_cast<double>(usedBytes) /
                           static_cast<double>(kExpectedPsramBytes);
    File log = SD_MMC.open(kTaskLogPath, FILE_APPEND);
    if (!log) {
        Serial.printf("[LOG] ERROR cannot open %s\n", kTaskLogPath);
        runLogFailed = true;
    } else {
        if (log.size() == 0) {
            log.println("run_id,task,count,total_us,avg_us,max_us,run_ms,psram_total_bytes,psram_free_bytes,psram_used_pct_of_8mb");
        }
        for (int i = 0; i < TASK_COUNT; ++i) {
            const TaskMetric& metric = taskMetrics[i];
            const double average = metric.count
                ? static_cast<double>(metric.total_us) / metric.count : 0.0;
            log.printf("%lu,%s,%lu,%llu,%.2f,%lu,%lu,%u,%u,%.3f\n",
                static_cast<unsigned long>(runId), kTaskNames[i],
                static_cast<unsigned long>(metric.count),
                static_cast<unsigned long long>(metric.total_us), average,
                static_cast<unsigned long>(metric.max_us),
                static_cast<unsigned long>(durationMs),
                static_cast<unsigned>(ESP.getPsramSize()),
                static_cast<unsigned>(freeBytes), usedPct);
        }
        log.flush();
        if (log.getWriteError()) {
            Serial.printf("[LOG] ERROR writing %s\n", kTaskLogPath);
            runLogFailed = true;
        }
        log.close();
    }
    Serial.printf("[RUN] %lu ended duration_ms=%lu psram_used=%.3f%% log=%s\n",
        static_cast<unsigned long>(runId), static_cast<unsigned long>(durationMs),
        usedPct, runLogFailed ? "FAIL" : "PASS");
    runActive = false;
}

void flushFaultLog() {
    if (!faultLog.active() && !faultLogRetained) return;
    if (faultLog.active()) {
        faultLog.evaluate(millis(), faultSnapshot(), true);
        faultLog.close();
        faultLogRetained = true;
    }
    if (!faultLog.count() && !faultLog.contextCount() && !faultLog.dropped()) {
        faultLogRetained = false;
        return;
    }
    if (!sdReady || (!SD_MMC.exists("/logs") && !SD_MMC.mkdir("/logs"))) {
        Serial.println("[FAULT] ERROR SD unavailable; fault log retained in RAM");
        return;
    }
    char sessionId[17], path[48], temporaryPath[52], fullPath[64];
    nav_recording::formatSessionId(faultLog.sessionId(), sessionId);
    std::snprintf(path, sizeof(path), "/logs/fault-%s.csv", sessionId);
    if (SD_MMC.exists(path)) {
        Serial.printf("[FAULT] ERROR log already exists: %s; retained in RAM\n", path);
        return;
    }
    std::snprintf(temporaryPath, sizeof(temporaryPath), "%s.tmp", path);
    std::snprintf(fullPath, sizeof(fullPath), "/sdcard%s", temporaryPath);
    const int descriptor = open(fullPath, O_WRONLY | O_CREAT | O_EXCL, 0666);
    if (descriptor < 0) {
        Serial.printf("[FAULT] ERROR creating fault log: %s; retained in RAM\n", std::strerror(errno));
        return;
    }
    auto write = [descriptor](const char* data, size_t length) -> ssize_t {
        ssize_t result;
        do { result = ::write(descriptor, data, length); } while (result < 0 && errno == EINTR);
        return result;
    };
    auto sync = [descriptor]() { return fsync(descriptor) == 0; };
    auto fileSize = [descriptor](size_t& size) {
        struct stat info;
        if (fstat(descriptor, &info) != 0 || info.st_size < 0) return false;
        size = static_cast<size_t>(info.st_size);
        return true;
    };
    const auto result = fault_log::writeSynced(faultLog, write, sync, fileSize);
    bool ok = result == fault_log::WriteResult::OK;
    const char* stage = result == fault_log::WriteResult::WRITE_FAILED ? "write" :
                        result == fault_log::WriteResult::SYNC_FAILED ? "sync" : "size verification";
    if (close(descriptor) != 0) {
        if (ok) stage = "close";
        ok = false;
    }
    if (ok) {
        stage = "rename";
        ok = !SD_MMC.exists(path) && SD_MMC.rename(temporaryPath, path);
    }
    if (!ok) {
        Serial.printf("[FAULT] ERROR %s for %s; retained in RAM\n", stage, path);
        if (unlink(fullPath) != 0)
            Serial.printf("[FAULT] ERROR removing incomplete %s: %s\n", temporaryPath, std::strerror(errno));
        return;
    }
    Serial.printf("[FAULT] saved %s events=%u contexts=%u dropped=%lu\n", path,
                  static_cast<unsigned>(faultLog.count()),
                  static_cast<unsigned>(faultLog.contextCount()),
                  static_cast<unsigned long>(faultLog.dropped()));
    faultLogRetained = false;
}

void failRecording(const char* message, bool sdFailure = false) {
    Serial.printf("[GPX] ERROR %s\n", message);
    if (!gpxWriter.close()) {
        Serial.println("[GPX] ERROR closing file");
        sdFailure = true;
    }
    faultObserve(fault_log::Type::GPX, sdFailure ? fault_log::Reason::SD_FAILURE :
                 fault_log::Reason::RECORDING_FAILURE);
    if (recordingPath[0]) {
        if (!SD_MMC.remove(recordingPath) && SD_MMC.exists(recordingPath))
            Serial.printf("[GPX] ERROR removing incomplete file %s\n", recordingPath);
        recordingPath[0] = '\0';
    }
    recordingActive = false;
    if (diagnosticTimestampPending) {
        diagnosticRecoveryChanged(diagnostic::TimestampRecovery::ENDED);
        diagnosticTimestampPending = false;
    } else if (diagnosticData.timestamp.recovery == diagnostic::TimestampRecovery::BUFFERED)
        diagnosticRecoveryChanged(diagnostic::TimestampRecovery::SAVE_FAILED);
    recordingError = true;
    if (sdFailure) {
        diagnosticData.sd_write_error = true;
        diagnosticData.sd_write_status = 0;
        diagnosticTrigger(diagnostic::Trigger::GPX_ERROR, "sd_write_or_sync_failed");
    }
    diagnosticRecordingState();
    state.stop_recording();
    flushFaultLog();
    recordedTrack.clear();
}

void startRecording() {
    recordingSessionId = (static_cast<uint64_t>(esp_random()) << 32) | esp_random();
    if (faultLogRetained) {
        Serial.println("[FAULT] ERROR previous log retained; this recording is not logged");
    } else {
        if (!faultEvents)
            faultEvents = static_cast<fault_log::Event*>(heap_caps_malloc(
                fault_log::kEventCapacity * sizeof(fault_log::Event), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (!faultEvents)
            Serial.println("[FAULT] ERROR cannot allocate PSRAM; this recording is not logged");
        else {
            faultOverflowReported = false;
            faultLog.start(faultEvents, fault_log::kEventCapacity, millis(), recordingSessionId);
            if (diagnosticNoFix)
                faultObserve(fault_log::Type::GPS, fault_log::Reason::NO_FIX);
            else if (diagnosticSeenFix && millis() - diagnosticLastFixMs >= diagnostic::kGpsStallMs)
                faultObserve(fault_log::Type::GPS, fault_log::Reason::IMU);
            if (diagnosticUdpStalled)
                faultObserve(fault_log::Type::UDP, fault_log::Reason::GAP);
        }
    }
    recordedTrack.clear();
    recordingActive = true;
    recordingError = false;
    diagnosticRecordingState();
    Serial.println("[GPX] Buffering GPS points in PSRAM");
}

void syncRecording() {
    if (state.nav_substate == core::NavSubState::IDLE_NAV) {
        if (recordingActive) {
            recordingActive = false;
            if (recordedTrack.size() == 0) {
                Serial.println("[GPX] No GPS points; nothing to save");
            } else {
                if (!SD_MMC.exists("/recordings") && !SD_MMC.mkdir("/recordings")) {
                    failRecording("cannot create recordings directory", true);
                    return;
                }
                char fullPath[80];
                char candidatePath[48];
                char temporaryPath[56];
                int descriptor = -1;
                while (nextRecordingNumber <= 999999) {
                    std::snprintf(candidatePath, sizeof(candidatePath),
                                  "/recordings/track-%06lu.gpx",
                                  static_cast<unsigned long>(nextRecordingNumber++));
                    if (SD_MMC.exists(candidatePath)) continue;
                    std::snprintf(temporaryPath, sizeof(temporaryPath), "%s.tmp", candidatePath);
                    std::snprintf(fullPath, sizeof(fullPath), "/sdcard%s", temporaryPath);
                    descriptor = open(fullPath, O_WRONLY | O_CREAT | O_EXCL, 0666);
                    if (descriptor >= 0) {
                        std::snprintf(recordingPath, sizeof(recordingPath), "%s", temporaryPath);
                        break;
                    }
                    if (errno != EEXIST) {
                        Serial.printf("[GPX] ERROR opening file: %s\n", std::strerror(errno));
                        failRecording("cannot create GPX file", true);
                        return;
                    }
                }
                if (descriptor < 0) {
                    failRecording("no recording filenames available");
                    return;
                }
                bool writeOk = gpxWriter.begin(descriptor, recordingSessionId);
                for (size_t i = 0; writeOk && i < recordedTrack.size(); ++i)
                    writeOk = gpxWriter.append(recordedTrack[i]);
                if (writeOk) {
                    writeOk = gpxWriter.finish();
                } else {
                    gpxWriter.close();
                }
                if (!writeOk) {
                    failRecording(gpxWriter.errorMessage(), true);
                    return;
                }
                if (SD_MMC.exists(candidatePath) || !SD_MMC.rename(recordingPath, candidatePath)) {
                    failRecording("cannot finalize GPX file", true);
                    return;
                }
                Serial.printf("[GPX] Saved %s (%u points)\n",
                    candidatePath, static_cast<unsigned>(recordedTrack.size()));
                if (diagnosticData.timestamp.recovery == diagnostic::TimestampRecovery::BUFFERED)
                    diagnosticRecoveryChanged(diagnostic::TimestampRecovery::SAVED);
                diagnosticData.sd_write_error = false;
                diagnosticData.sd_write_status = 1;
                recordingPath[0] = '\0';
            }
            recordingError = false;
            diagnosticRecordingState();
            if (diagnosticTimestampPending) {
                diagnosticRecoveryChanged(diagnostic::TimestampRecovery::ENDED);
                diagnosticTimestampPending = false;
            }
            flushFaultLog();
            recordedTrack.clear();
        }
        return;
    }
    if (state.nav_substate == core::NavSubState::RECORDING && !recordingActive) {
        startRecording();
    }
}

void drawSoftwareOffEyes(bool closed) {
    display->fillScreen(BLACK);
    for (int x : {122, 246}) {
        if (closed) {
            display->fillRoundRect(x - 34, 222, 68, 6, 3, WHITE);
        } else {
            display->fillEllipse(x, 225, 34, 44, WHITE);
            display->fillCircle(x, 230, 12, BLACK);
        }
    }
    panel->draw16bitRGBBitmap(0, 0, framebuffer, kWidth, kHeight);
}

void enterSoftwareOff(const char* reason) {
    display->fillScreen(BLACK);
    drawText(45, 170, "POWERING OFF...", 2);
    panel->setBrightness(static_cast<uint8_t>(std::max(40, state.brightness_pct) * 255 / 100));
    panel->draw16bitRGBBitmap(0, 0, framebuffer, kWidth, kHeight);
    Serial.printf("[PWR] shutdown notice reason=%s uptime_ms=%lu\n", reason,
                  static_cast<unsigned long>(millis()));
    delay(kShutdownNoticeMs);
    state.stop_recording();
    syncRecording();
    while (auto* capture = diagnosticRing.pending()) {
        if (!writeDiagnosticCapture(*capture)) {
            Serial.println("[DIAG] ERROR pending captures lost on shutdown");
            break;
        }
        diagnosticComplete(*capture);
        diagnosticSkipTouchGap = true;
    }
    while (diagnosticPollRecovery()) {}
    if (state.state != core::SystemState::POWER_OFF &&
        !state.transition_to(core::SystemState::POWER_OFF, reason)) {
        Serial.println("[PWR] ERROR shutdown transition rejected");
        return;
    }
    finishRun();
    pendingGps.clear();
    softwareOffStartedMs = millis();
    eyesClosed = false;
    drawSoftwareOffEyes(eyesClosed);
    panel->setBrightness(255 * 20 / 100);
    softwareOffActive = true;
    havePreviousTouch = false;
    Serial.printf("[PWR] POWER_OFF reason=%s uptime_ms=%lu software_off=1 panel=eyes; release PWR then hold for hardware-off\n",
                  reason, static_cast<unsigned long>(millis()));
}

void wakeSoftwareOff() {
    lastNavMs = millis();
    panel->setBrightness(0);
    core::RenderSnapshot snapshot;
    snapshot.clock_hhmm = "--:--";
    renderScreen(snapshot);
    panel->draw16bitRGBBitmap(0, 0, framebuffer, kWidth, kHeight);
    panel->setBrightness(static_cast<uint8_t>(state.brightness_pct * 255 / 100));
    softwareOffActive = false;
    Serial.printf("[PWR] WAKE uptime_ms=%lu state=POWER_ON\n",
                  static_cast<unsigned long>(millis()));
}

void diagnosticUdpRejection(diagnostic::UdpReason reason, int length, int received,
                            const char* data) {
    diagnostic::UdpRejection& rejection = diagnosticData.udp_rejection;
    rejection = diagnostic::UdpRejection{};
    rejection.reason = reason;
    rejection.ms = millis();
    rejection.length = length;
    rejection.received = received;
    rejection.local_seq_candidate = static_cast<uint32_t>(gpsSequence + 1);
    if (data && received >= 6 && data[0] == '$') {
        bool valid = true;
        for (int i = 1; i <= 5; ++i)
            if (!((data[i] >= 'A' && data[i] <= 'Z') ||
                  (data[i] >= '0' && data[i] <= '9'))) valid = false;
        if (valid) std::memcpy(rejection.header, data + 1, 5);
    }
}

void acceptGpsPacket() {
    const int packetLength = gpsUdp.parsePacket();
    if (packetLength <= 0) return;
    if (diagnosticSeenPacket && !diagnosticUdpStalled &&
        millis() - diagnosticLastPacketMs >= diagnostic::kUdpStallMs)
        diagnosticTrigger(diagnostic::Trigger::UDP_STALL, "stream_gap");
    diagnosticSeenPacket = true;
    diagnosticLastPacketMs = millis();
    diagnosticUdpStalled = false;
    const uint32_t started = micros();
    char buffer[2049];
    if (packetLength > 2048) {
        while (gpsUdp.available()) gpsUdp.read();
        ++rejectedGps;
        diagnosticUdpRejection(diagnostic::UdpReason::OVERSIZE, packetLength, -1, nullptr);
        diagnosticTrigger(diagnostic::Trigger::UDP_STALL, "oversize_datagram");
        Serial.println("[UDP] ERROR GPS datagram exceeds 2048 bytes");
        if (runActive) taskMetrics[UDP_TASK].add(micros() - started);
        return;
    }
    const int received = gpsUdp.read(buffer, packetLength);
    if (received != packetLength) {
        ++rejectedGps;
        diagnosticUdpRejection(diagnostic::UdpReason::INCOMPLETE, packetLength, received,
                               received > 0 ? buffer : nullptr);
        diagnosticTrigger(diagnostic::Trigger::UDP_STALL, "incomplete_datagram");
        Serial.println("[UDP] ERROR incomplete GPS datagram");
        if (runActive) taskMetrics[UDP_TASK].add(micros() - started);
        return;
    }
    diagnosticData.nmea_type[0] = '\0';
    if (received >= 6 && buffer[0] == '$') {
        bool validType = true;
        for (int i = 1; i <= 5; ++i)
            if (!((buffer[i] >= 'A' && buffer[i] <= 'Z') ||
                  (buffer[i] >= '0' && buffer[i] <= '9'))) validType = false;
        if (validType) {
            std::memcpy(diagnosticData.nmea_type, buffer + 1, 5);
            diagnosticData.nmea_type[5] = '\0';
        }
    }
    std::string error;
    core::UdpIngressResult result;
    unsigned nmeaErrors = 0;
    if (gpsSequence >= static_cast<uint64_t>(std::numeric_limits<int>::max())) {
        diagnosticUdpRejection(diagnostic::UdpReason::SEQUENCE_EXHAUSTED, packetLength,
                               received, buffer);
        Serial.println("[UDP] ERROR GPS sequence exhausted");
        return;
    }
    const double timestamp = static_cast<double>(millis()) / 1000.0;
    if (!gpsIngress.parse(std::string(buffer, received), static_cast<int>(gpsSequence + 1),
                          timestamp, result, error, observeNmeaError, &nmeaErrors)) {
        ++rejectedGps;
        if (!nmeaErrors)
            faultObserve(fault_log::Type::NMEA, fault_log::Reason::INVALID_NMEA);
        diagnosticUdpRejection(diagnostic::udpReason(error.c_str()), packetLength, received, buffer);
        diagnosticTrigger(diagnostic::Trigger::UDP_STALL, "rejected_datagram");
        Serial.printf("[UDP] REJECT GPS: %s\n", error.c_str());
        if (runActive) taskMetrics[UDP_TASK].add(micros() - started);
        return;
    }
    if (!result.gps_sample) {
        syncRtcFromZda(result, millis());
        if (runActive) taskMetrics[UDP_TASK].add(micros() - started);
        return;
    }
    ++gpsSequence;
    if (!result.gps_sample->valid) {
        rtcSyncGuard.noFix();
        if (!diagnosticNoFix)
            faultObserve(fault_log::Type::GPS, fault_log::Reason::NO_FIX);
        if (!diagnosticNoFix) diagnosticNoFixSinceMs = millis();
        diagnosticNoFix = true;
        diagnosticData.have_fix = false;
        pendingGps.clear();
        Serial.println("[UDP] GPS reports no fix");
        if (runActive) taskMetrics[UDP_TASK].add(micros() - started);
        return;
    }
    const uint32_t fixNow = millis();
    if (result.gps_sample->utc_seconds_of_day)
        rtcSyncGuard.fix(*result.gps_sample->utc_seconds_of_day, fixNow);
    else
        rtcSyncGuard.noFix();
    if (result.gps_sample->utc_epoch_sec) {
        rmcDateCache.remember(*result.gps_sample->utc_epoch_sec, fixNow);
        syncRtcFromGps(*result.gps_sample->utc_epoch_sec, fixNow);
    } else
        syncRtcFromZda(result, fixNow);
    if (diagnosticSeenFix && !diagnosticGpsStalled &&
        fixNow - diagnosticLastFixMs >= diagnostic::kGpsStallMs)
        diagnosticTrigger(diagnostic::Trigger::GPS_STALL, "valid_fix_gap");
    else if (!diagnosticSeenFix && diagnosticNoFix && !diagnosticGpsStalled &&
             fixNow - diagnosticNoFixSinceMs >= diagnostic::kGpsStallMs)
        diagnosticTrigger(diagnostic::Trigger::GPS_STALL, "initial_no_fix");
    const auto& fix = *result.gps_sample;
    diagnosticLastFixMs = fixNow;
    diagnosticSeenFix = true;
    diagnosticNoFix = false;
    diagnosticGpsStalled = false;
    diagnosticData.have_fix = true;
    diagnosticData.lat = fix.lat;
    diagnosticData.lon = fix.lon;
    diagnosticData.raw_bearing_deg = fix.bearing_deg;
    diagnosticData.speed_kmh = fix.speed_mps * 3.6;
    static_assert(core::kHeadingMinSpeedKmh == diagnostic::kHeadingMinSpeedKmh,
                  "Heading speed thresholds must match");
    if (diagnosticBearingMonitor.update(fix.bearing_valid, fix.bearing_deg,
                                        fix.speed_mps * 3.6, fixNow))
        diagnosticTrigger(diagnostic::Trigger::HEADING_JUMP, "raw_bearing_delta");
    beginRun();
    lastGpsMs = millis();
    pendingGps.push_back(*result.gps_sample);
    if (pendingGps.size() >= diagnostic::kBacklogLimit)
        diagnosticTrigger(diagnostic::Trigger::UDP_STALL, "gps_backlog");
    if (nav_recording::acceptsFix(state)) {
        if (!recordingActive) startRecording();
        double utcEpoch = 0;
        uint8_t rtcRegisters[11] = {};
        bool hasRtcRaw = false;
        rtc_clock::Status rtcStatus = rtc_clock::Status::IO_ERROR;
        nav_recording::DateOrigin dateOrigin;
        const auto gpsUtc = nav_recording::resolveUtc(*result.gps_sample, rmcDateCache,
                                                      fixNow, dateOrigin);
        const bool hasGpsUtc = gpsUtc.has_value();
        const bool hasUtc = hasGpsUtc
            ? (utcEpoch = *gpsUtc, true)
            : ((rtcStatus = readRtcEpoch(utcEpoch, rtcRegisters, hasRtcRaw)) == rtc_clock::Status::OK);
        const nav_recording::TrackPoint point{
            result.gps_sample->lat, result.gps_sample->lon,
            result.gps_sample->altitude_available ? result.gps_sample->alt_m :
                std::numeric_limits<double>::quiet_NaN(), utcEpoch};
        const auto timestampCheck = diagnostic::timestampCheck(
            hasUtc, utcEpoch, recordedTrack.size() != 0,
            recordedTrack.size() ? recordedTrack[recordedTrack.size() - 1].utc_epoch_sec : 0);
        if (recordedTrack.mergeCompanion(point, dateOrigin)) {
            // Same fix as the last buffered point, split across datagrams.
        } else if (timestampCheck != diagnostic::TimestampCheck::NONE) {
            faultObserve(fault_log::Type::GPX, fault_log::Reason::TIMESTAMP,
                         static_cast<uint32_t>(timestampCheck));
            if (!diagnosticTimestampPending) {
                diagnostic::TimestampInfo info;
                info.source = hasGpsUtc ? diagnostic::TimestampSource::GPS : diagnostic::TimestampSource::RTC;
                info.check = timestampCheck;
                info.recovery = diagnostic::TimestampRecovery::PENDING;
                info.rtc_status = hasGpsUtc ? -1 : static_cast<int>(rtcStatus);
                info.rejected_ms = millis();
                info.rejected_seq = static_cast<uint32_t>(result.gps_sample->seq);
                info.rejection_count = 1;
                info.first_point = recordedTrack.size() == 0;
                info.has_gps = hasGpsUtc;
                if (hasGpsUtc) info.gps_epoch = *gpsUtc;
                info.has_selected = hasUtc;
                info.selected_epoch = utcEpoch;
                info.has_previous = recordedTrack.size() != 0;
                if (info.has_previous) info.previous_epoch = recordedTrack[recordedTrack.size() - 1].utc_epoch_sec;
                if (info.has_previous && hasUtc) info.delta_ms = (utcEpoch - info.previous_epoch) * 1000.0;
                info.ingress_seconds = result.gps_sample->timestamp_sec;
                diagnostic::extractRawTimes(buffer, static_cast<size_t>(received), info);
                info.has_rtc_raw = hasRtcRaw;
                if (hasRtcRaw)
                    diagnostic::hexField(info.rtc_raw_hex, sizeof(info.rtc_raw_hex),
                        reinterpret_cast<const char*>(rtcRegisters), sizeof(rtcRegisters), info.raw_truncated);
                diagnosticData.timestamp = info;
                diagnosticTimestampPending = true;
            } else {
                ++diagnosticData.timestamp.rejection_count;
            }
            recordingError = true;
            diagnosticRecordingState();
            Serial.printf("[GPX] ERROR rejecting point: %s UTC timestamp (source=%s rtc_status=%d)\n",
                          diagnostic::timestampCheckName(timestampCheck),
                          hasGpsUtc ? "GPS" : "RTC",
                          hasGpsUtc ? -1 : static_cast<int>(rtcStatus));
        } else if (!recordedTrack.reservePoint()) {
            failRecording("insufficient PSRAM for recorded trail");
        } else {
            recordedTrack.appendReserved(point, dateOrigin);
            if (diagnosticTimestampPending) {
                diagnosticData.timestamp.recovered_ms = millis();
                diagnosticData.timestamp.recovered_seq = static_cast<uint32_t>(result.gps_sample->seq);
                diagnosticRecoveryChanged(diagnostic::TimestampRecovery::BUFFERED);
                diagnosticTimestampPending = false;
                Serial.println("[DIAG] timestamp rejection recovered; later point buffered");
                recordingError = false;
                diagnosticRecordingState();
            }
        }
    }
    state.handle_event("GPS_FIX", nullptr, result.gps_sample->seq);
    if (runActive) taskMetrics[UDP_TASK].add(micros() - started);
}

bool readTouch(uint16_t& x, uint16_t& y, bool& pressed) {
    Wire.beginTransmission(kTouchAddress);
    Wire.write(0x02);
    if (Wire.endTransmission(false) != 0 ||
        Wire.requestFrom(kTouchAddress, static_cast<uint8_t>(5)) != 5) return false;
    const uint8_t points = Wire.read() & 0x0f;
    const uint8_t xh = Wire.read();
    const uint8_t xl = Wire.read();
    const uint8_t yh = Wire.read();
    const uint8_t yl = Wire.read();
    const uint16_t rawX = static_cast<uint16_t>(((xh & 0x0f) << 8) | xl);
    const uint16_t rawY = static_cast<uint16_t>(((yh & 0x0f) << 8) | yl);
    pressed = points != 0;
    if (rawX > kWidth || rawY > kHeight) {
        x = static_cast<uint16_t>(static_cast<uint32_t>(rawX) * (kWidth - 1) / 4095);
        y = static_cast<uint16_t>(static_cast<uint32_t>(rawY) * (kHeight - 1) / 4095);
    } else {
        x = rawX;
        y = rawY;
    }
    return true;
}

nav_ui::TapResult handleTap(int x, int y) {
    const nav_ui::TapResult result = nav_ui::handleTap(state, menuSelection, currentPage, x, y);
    if (result == nav_ui::TapResult::SETTINGS_NO_OP)
        Serial.println("[INPUT] Settings is not yet available");
    else if (result == nav_ui::TapResult::REJECTED)
        Serial.println("[INPUT] Touch control rejected");
    return result;
}

bool readPowerRegister(uint8_t reg, uint8_t& value) {
    Wire.beginTransmission(kPowerAddress);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0 ||
        Wire.requestFrom(kPowerAddress, static_cast<uint8_t>(1)) != 1) return false;
    const int received = Wire.read();
    if (received < 0) return false;
    value = static_cast<uint8_t>(received);
    return true;
}

bool writePowerRegister(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(kPowerAddress);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission(true) == 0;
}

void pollButtons(uint32_t now) {
    static bool topDown = false;
    static uint32_t topStarted = 0;
    const bool topPressed = digitalRead(kBootButtonPin) == LOW;
    if (topPressed && !topDown) topStarted = now;
    const bool topHandled = buttons.update(nav_ui::Button::TOP, topPressed,
                                           now, state, menuSelection);
    if (!topPressed && topDown && now - topStarted >= 50 && now - topStarted <= 499 &&
        !topHandled && (state.state == core::SystemState::MAIN_MENU ||
                        state.state == core::SystemState::NAV_RECORDING)) {
        diagnosticData.gesture_ms = now - topStarted;
        diagnosticTrigger(diagnostic::Trigger::TOUCH_GESTURE_LATENCY, "top_button_unresponsive");
    }
    topDown = topPressed;
    if (!powerButtonReady) {
        if (now - lastPowerInitMs < 1000) return;
        lastPowerInitMs = now;
        const power_key_config::Status config =
            power_key_config::configure(readPowerRegister, writePowerRegister);
        if (config != power_key_config::Status::OK) {
            if (!powerButtonError)
                Serial.printf("[BUTTON] ERROR configuring hardware power key: %s\n",
                              power_key_config::statusText(config));
            powerButtonError = true;
            return;
        }
        uint8_t enabled;
        if (!readPowerRegister(0x41, enabled) ||
            !writePowerRegister(0x41, enabled | kPowerKeyEdges) ||
            !writePowerRegister(0x49, kPowerKeyEdges)) {
            if (!powerButtonError) Serial.println("[BUTTON] ERROR initializing PWR key");
            powerButtonError = true;
            return;
        }
        powerButtonReady = true;
        powerButtonError = false;
        Serial.println("[BUTTON] PWR key configured: hardware-off=8s power-on=2s (readback OK; hardware unverified)");
    }
    uint8_t status;
    if (!readPowerRegister(0x49, status) ||
        ((status & kPowerKeyEdges) && !writePowerRegister(0x49, status & kPowerKeyEdges))) {
        if (!powerButtonError) Serial.println("[BUTTON] ERROR reading PWR key");
        powerButtonError = true;
        powerButtonReady = false;
        powerButtonPressed = false;
        buttons.cancel(nav_ui::Button::BOTTOM);
        diagnosticTrigger(diagnostic::Trigger::TOUCH_GESTURE_LATENCY, "power_button_io_error");
        return;
    }
    const uint8_t edges = status & kPowerKeyEdges;
    if (edges == kPowerKeyEdges) {
        Serial.println("[BUTTON] PWR edges missed; press discarded");
        powerButtonPressed = false;
        buttons.cancel(nav_ui::Button::BOTTOM);
        diagnosticTrigger(diagnostic::Trigger::TOUCH_GESTURE_LATENCY, "power_button_edges_missed");
        return;
    }
    if (edges & 0x02) powerButtonPressed = true;
    if (edges & 0x01) powerButtonPressed = false;
    const bool handled = buttons.update(
        nav_ui::Button::BOTTOM, powerButtonPressed, now, state, menuSelection, true);
    if (handled && state.state == core::SystemState::POWER_OFF)
        Serial.println("[PWR] Keep holding PWR for hardware-off (8s total)");
    if (buttons.takePowerOffRequest()) powerOffRequest = "PWR button";
}

void pollTouchAndSerial() {
    const uint32_t started = micros();
    if (millis() - lastTouchPollMs >= kTouchPollMs) {
        const uint32_t now = millis();
        if (lastTouchPollMs != 0 && !diagnosticSkipTouchGap) {
            const uint32_t gap = now - lastTouchPollMs;
            maxTouchGapMs = std::max(maxTouchGapMs, gap);
            diagnosticData.touch_gap_ms = maxTouchGapMs;
            if (!softwareOffActive && gap >= diagnostic::kTouchGapMs)
                diagnosticTrigger(diagnostic::Trigger::UI_FREEZE, "touch_poll_gap");
        }
        diagnosticSkipTouchGap = false;
        lastTouchPollMs = now;
        pollButtons(lastTouchPollMs);
        uint16_t x = 0, y = 0;
        bool pressed = false;
        if (!softwareOffActive && state.state != core::SystemState::POWER_OFF &&
            readTouch(x, y, pressed)) {
            diagnosticTouchErrors = 0;
            if (!pressed) {
                if (havePreviousTouch && !touchLongTriggered) {
                    const int dx = static_cast<int>(previousTouchX) - touchStartX;
                    const int dy = static_cast<int>(previousTouchY) - touchStartY;
                    const uint32_t duration = millis() - touchStartedMs;
                    bool action = false;
                    if (state.state == core::SystemState::MAIN_MENU &&
                        std::max(std::abs(dx), std::abs(dy)) >= 40) {
                        const char* cards[] = {"NAVIGATION", "BATTERY", "BRIGHTNESS", "SETTINGS"};
                        int index = 0;
                        while (index < 3 && menuSelection != cards[index]) ++index;
                        int row = index / 2, col = index % 2;
                        if (std::abs(dx) > std::abs(dy))
                            col = std::max(0, std::min(1, col + (dx > 0 ? 1 : -1)));
                        else row = std::max(0, std::min(1, row + (dy > 0 ? 1 : -1)));
                        menuSelection = cards[row * 2 + col];
                        action = true;
                    } else if (state.state == core::SystemState::NAV_RECORDING &&
                               !touchOnControl && duration <= 600 && std::abs(dy) >= 60 &&
                               std::abs(dy) * 5 > std::abs(dx) * 6 &&
                               ((currentPage == "MAP" && dy > 0) ||
                                (currentPage == "STATS" && dy < 0))) {
                        if (currentPage == "MAP") {
                            state.pan_offset_px = touchStartPan;
                            state.pan_active = touchStartPanActive;
                            currentPage = "STATS";
                        } else currentPage = "MAP";
                        action = true;
                    } else if (!touchMoved) {
                        const nav_ui::TapResult result = handleTap(touchStartX, touchStartY);
                        action = result == nav_ui::TapResult::HANDLED;
                        diagnosticData.gesture_ms = duration;
                        if (result == nav_ui::TapResult::REJECTED ||
                            (touchOnControl && result == nav_ui::TapResult::IGNORED))
                            diagnosticTrigger(diagnostic::Trigger::TOUCH_GESTURE_LATENCY,
                                              "touch_control_unresponsive");
                    }
                    diagnosticData.gesture_ms = duration;
                    if (action && duration > diagnostic::kSlowTapMs && !diagnosticTouchReported)
                        diagnosticTrigger(diagnostic::Trigger::TOUCH_GESTURE_LATENCY, "slow_touch_action");
                }
                havePreviousTouch = false;
            } else if (!havePreviousTouch) {
                touchStartX = x;
                touchStartY = y;
                touchMoved = false;
                touchLongTriggered = false;
                touchPanStarted = false;
                diagnosticTouchReported = false;
                touchStartedMs = millis();
                touchStartPan = state.pan_offset_px;
                touchStartPanActive = state.pan_active;
                touchOnControl = state.state == core::SystemState::MAIN_MENU
                    ? nav_ui::menuAction(x, y) != nav_ui::Action::NONE
                    : nav_ui::navigationAction(x, y) != nav_ui::Action::NONE;
            } else {
                if (std::abs(static_cast<int>(x) - touchStartX) > 8 ||
                    std::abs(static_cast<int>(y) - touchStartY) > 8) touchMoved = true;
                if (!touchMoved && !touchLongTriggered &&
                    state.state == core::SystemState::NAV_RECORDING && currentPage == "MAP" &&
                    nav_ui::recording.contains(touchStartX, touchStartY) &&
                    millis() - touchStartedMs >= 1000) {
                    state.stop_recording();
                    touchLongTriggered = true;
                    diagnosticData.gesture_ms = millis() - touchStartedMs;
                    if (diagnosticData.gesture_ms > diagnostic::kSlowLongPressMs)
                        diagnosticTrigger(diagnostic::Trigger::TOUCH_GESTURE_LATENCY, "slow_long_press");
                }
                std::vector<double> delta{
                    static_cast<double>(x) - (touchPanStarted ? previousTouchX : touchStartX),
                    static_cast<double>(y) - (touchPanStarted ? previousTouchY : touchStartY)};
                if (touchMoved && !touchOnControl && currentPage == "MAP" &&
                    state.state == core::SystemState::NAV_RECORDING &&
                    (delta[0] != 0.0 || delta[1] != 0.0)) {
                    if (state.handle_event("PAN", &delta)) {
                        if (!touchPanStarted) {
                            diagnosticData.gesture_ms = millis() - touchStartedMs;
                            if (diagnosticData.gesture_ms > diagnostic::kSlowPanMs)
                                diagnosticTrigger(diagnostic::Trigger::TOUCH_GESTURE_LATENCY, "slow_pan");
                        }
                        touchPanStarted = true;
                    }
                    else Serial.println("[TOUCH] Pan rejected");
                }
                if (touchOnControl && !touchLongTriggered && !diagnosticTouchReported &&
                    millis() - touchStartedMs >= diagnostic::kHeldControlMs) {
                    diagnosticTouchReported = true;
                    diagnosticData.gesture_ms = millis() - touchStartedMs;
                    diagnosticTrigger(diagnostic::Trigger::TOUCH_GESTURE_LATENCY, "touch_control_held");
                }
            }
            if (pressed) {
                previousTouchX = x;
                previousTouchY = y;
                havePreviousTouch = true;
            }
        } else if (!softwareOffActive && state.state != core::SystemState::POWER_OFF) {
            if (++diagnosticTouchErrors == 3)
                diagnosticTrigger(diagnostic::Trigger::TOUCH_GESTURE_LATENCY, "touch_read_failed");
        }
    }

    while (Serial.available()) {
        const char value = static_cast<char>(Serial.read());
        if (value == '\r' || value == '\n') {
            if (commandLength) {
                commandLine[commandLength] = '\0';
                const std::string command(commandLine);
                commandLength = 0;
                if (command == "WAKE") {
                    Serial.println("[PWR] WAKE disabled; use hardware power-off and power-on");
                } else if (command == "PWROFF") {
                    if (state.state == core::SystemState::POWER_ON ||
                        state.state == core::SystemState::POWER_OFF ||
                        state.state == core::SystemState::FIRMWARE_UPDATE)
                        Serial.println("[PWR] PWROFF rejected in current state");
                    else
                        powerOffRequest = "serial PWROFF";
                } else if (state.state == core::SystemState::POWER_OFF || softwareOffActive) {
                    Serial.println("[PWR] POWER_OFF: hold PWR for hardware-off");
                } else if (command == "c") {
                    if (!state.handle_event("RECENTER"))
                        Serial.println("[INPUT] c rejected outside navigation");
                    else Serial.println("[INPUT] Pan cleared");
                } else if (command == "H" || command == "N") {
                    const std::vector<double> orientation{command == "H" ? 1.0 : 0.0};
                    if (!state.handle_event("SET_MAP_ORIENTATION", &orientation))
                        Serial.println("[INPUT] Orientation rejected outside navigation");
                    else Serial.printf("[INPUT] Orientation %s\n", command == "H" ? "HU" : "NU");
                } else if (command.size() == 4 && command[0] == 'z' &&
                           command[1] == '(' && command[3] == ')') {
                    if (command[2] < '0' || command[2] > '9') {
                        Serial.println("[INPUT] Zoom command must be z(0) through z(5)");
                        continue;
                    }
                    const int index = command[2] - '0';
                    int level = core::kZoomMinLevel;
                    if (!core::zoom_level_from_test_index(index, level)) {
                        Serial.println("[INPUT] Zoom index must be in 0..5");
                        continue;
                    }
                    const std::vector<double> zoomValue{static_cast<double>(level)};
                    if (!state.handle_event("SET_ZOOM_LEVEL", &zoomValue))
                        Serial.println("[INPUT] Zoom rejected outside navigation");
                    else Serial.printf("[INPUT] z(%d) -> zoom %d\n", index, level);
                } else if (command == "q") {
                    finishRun();
                } else if (command == "m") {
                    if (!state.transition_to(core::SystemState::MAIN_MENU))
                        Serial.println("[INPUT] Main menu transition rejected");
                    else currentPage = "MAP";
                } else {
                    Serial.printf("[INPUT] Unknown command: %s\n", command.c_str());
                }
            }
        } else if (commandLength < sizeof(commandLine) - 1) {
            commandLine[commandLength++] = value;
        } else {
            commandLength = 0;
            Serial.println("[INPUT] Command too long; discarded");
        }
    }
    syncRecording();
    if (runActive) taskMetrics[TOUCH_TASK].add(micros() - started);
}

core::RenderSnapshot makeSnapshot(const core::NavSolution& solution) {
    core::RenderSnapshot snapshot;
    snapshot.state = core::system_state_name(state.state);
    snapshot.lat = solution.lat;
    snapshot.lon = solution.lon;
    snapshot.speed_kmh = solution.speed_kmh;
    snapshot.elevation_m = solution.elevation_m;
    snapshot.heading_deg = solution.heading_deg;
    snapshot.distance_km = recordedTrack.distanceKm();
    snapshot.elev_gain_m = recordedTrack.elevationGainM();
    snapshot.gps_status = solution.gps_status;
    snapshot.gps_lost_sec = solution.gps_lost_sec;
    snapshot.pos_uncertainty_m = solution.pos_uncertainty_m;
    snapshot.map_orientation =
        core::map_orientation_name(state.map_orientation);
    snapshot.zoom = state.zoom_level;
    snapshot.pan_active = state.pan_active;
    snapshot.pan_offset_px = state.pan_offset_px;
    snapshot.brightness_pct = state.brightness_pct;
    snapshot.batt_pct = battery.percent;
    snapshot.charger_connected = battery.charger_connected;
    snapshot.rec_state = core::nav_substate_name(state.nav_substate);
    snapshot.power_level = core::power_level_name(state.power_level);
    snapshot.recording_elapsed_sec = state.recording_elapsed_sec;
    snapshot.main_menu_selection = menuSelection;
    snapshot.page = currentPage;
    return snapshot;
}

void runNavigationTick() {
    const uint32_t started = micros();
    const uint32_t now = millis();
    uint32_t elapsed = now - lastNavMs;
    const uint32_t speedElapsed = elapsed;
    if (fault_log::tickFreeze(faultLog.active() && state.nav_substate == core::NavSubState::RECORDING,
                              elapsed))
        faultObserve(fault_log::Type::FREEZE, fault_log::Reason::TICK_GAP, elapsed);
    if (elapsed == 0 || elapsed > 2000) elapsed = kNavTickMs;
    lastNavMs = now;
    const double dt = static_cast<double>(elapsed) / 1000.0;
    simTimeMs += elapsed;
    state.update(dt);

    core::NavTickInput input;
    input.dt_sec = dt;
    input.sim_time_sec = static_cast<double>(simTimeMs) / 1000.0;
    input.gps_samples.swap(pendingGps);
    input.map_orientation = state.map_orientation;
    input.zoom_level = state.zoom_level;
    input.pan_active = state.pan_active;
    input.pan_offset_px = state.pan_offset_px;
    input.viewport_width = kWidth;
    input.gps_fix_lost = diagnosticNoFix;
    input.speed_elapsed_sec = static_cast<double>(speedElapsed) / 1000.0;
    const auto previousGpsStatus = navigation.gps_status;
    const core::NavSolution solution = navigation.step(input);
    if (solution.gps_status == core::NavGpsStatus::NAV_FAIL &&
        solution.gps_status != previousGpsStatus && diagnosticSeenFix)
        faultObserve(fault_log::Type::GPS, fault_log::Reason::NAV_FAIL);
    diagnosticData.gps_status = static_cast<int>(solution.gps_status);
    diagnosticData.heading_deg = solution.heading_deg;
    diagnosticData.speed_kmh = solution.speed_kmh;
    if (!input.gps_samples.empty()) {
        if (diagnosticHaveHeading && diagnostic::headingJump(
                solution.heading_deg - diagnosticPreviousHeading, solution.speed_kmh,
                now - diagnosticPreviousHeadingMs, diagnostic::kDisplayedJumpDeg))
            diagnosticTrigger(diagnostic::Trigger::HEADING_JUMP, "displayed_heading_delta");
        diagnosticPreviousHeading = solution.heading_deg;
        diagnosticPreviousHeadingMs = now;
        diagnosticHaveHeading = true;
    }
    const uint32_t navElapsed = micros() - started;
    if (runActive) taskMetrics[NAV_TASK].add(navElapsed);

    core::RenderSnapshot snapshot = makeSnapshot(solution);
    char clockLabel[6];
    const rtc_clock::Status clockStatus = readRtcClock(clockLabel);
    if (clockStatus != rtc_clock::Status::OK) rtcSyncGuard.clockInvalid();
    static bool firstClockRead = true;
    static rtc_clock::Status previousClockStatus = rtc_clock::Status::IO_ERROR;
    if (firstClockRead || clockStatus != previousClockStatus) {
        Serial.printf("[RTC] %s\n", rtc_clock::statusText(clockStatus));
        firstClockRead = false;
        previousClockStatus = clockStatus;
    }
    snapshot.clock_hhmm = clockLabel;
    const uint32_t renderStarted = micros();
    panel->setBrightness(state.state == core::SystemState::POWER_OFF
        ? 0 : static_cast<uint8_t>(state.brightness_pct * 255 / 100));
    renderScreen(snapshot);
    for (int y = 0; y < kHeight; y += kFlushRows) {
        const int rows = std::min(kFlushRows, kHeight - y);
        panel->draw16bitRGBBitmap(0, y, framebuffer + y * kWidth, kWidth, rows);
        pollTouchAndSerial();
    }
    const uint32_t renderElapsed = micros() - renderStarted;
    diagnosticData.render_ms = renderElapsed / 1000;
    if (diagnosticData.render_ms >= kNavTickMs)
        diagnosticTrigger(diagnostic::Trigger::UI_FREEZE, "render_tick_budget");
    if (runActive) taskMetrics[RENDER_TASK].add(renderElapsed);
    if (state.state == core::SystemState::NAV_RECORDING &&
        currentPage == "MAP" && uncoveredPixels)
        Serial.printf("[RENDER] uncovered_pixels=%lu\n",
                      static_cast<unsigned long>(uncoveredPixels));
}

void connectWifi() {
    Serial.printf("[WIFI] Port: %u\n", kDesktopPort);
    wifiNetwork.begin(millis());
}
}  // namespace

void setup() {
    Serial.begin(115200);
    Serial.setTxTimeoutMs(0);
    pinMode(kBootButtonPin, INPUT_PULLUP);
    Serial.println("[BOOT] Navigation core + map renderer");
    if (!initializeDisplay()) {
        reportBootError("display initialization failed");
        return;
    }

    osm_tile::OsmSingleTileRenderer sd(*display);
    sdReady = sd.beginSd();
    if (!sdReady) {
        reportBootError("SD mount failed");
        return;
    }
    if (ESP.getPsramSize() < kRequiredPsramBytes) {
        reportBootError("insufficient PSRAM for 32-tile cache and framebuffer");
        return;
    }
    framebuffer = static_cast<uint16_t*>(heap_caps_malloc(
        kFramebufferBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    for (TileBuffer& tile : tileBuffers) {
        tile.pixels = static_cast<uint16_t*>(heap_caps_malloc(
            kTileBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (!tile.pixels) {
            reportBootError("tile cache allocation failed");
            return;
        }
    }
    if (!framebuffer) {
        reportBootError("framebuffer allocation failed");
        return;
    }
    FrameCanvas* canvas = new (std::nothrow) FrameCanvas(framebuffer);
    if (!canvas || !canvas->begin(GFX_SKIP_OUTPUT_BEGIN)) {
        reportBootError("frame canvas initialization failed");
        return;
    }
    display = canvas;
    Serial.printf("[PSRAM] total=%u free=%u required=%u cache_tiles=%u\n",
        static_cast<unsigned>(ESP.getPsramSize()),
        static_cast<unsigned>(ESP.getFreePsram()),
        static_cast<unsigned>(kRequiredPsramBytes),
        static_cast<unsigned>(kCacheCap));
    connectWifi();
    lastNavMs = millis();
    
    // Auto-start navigation on power-on
    delay(2000);  // Wait 2 seconds for initialization
    state.transition_to(core::SystemState::NAV_RECORDING);
    Serial.println("[BOOT] Auto-started NAV_RECORDING");
}

void loop() {
    if (bootFailed) {
        delay(100);
        return;
    }
    static bool serialConnected = false;
    const bool connected = Serial.isConnected();
    if (connected && !serialConnected) {
        Serial.printf("[SERIAL] attached uptime_ms=%lu state=%s panel=%s%s\n",
                      static_cast<unsigned long>(millis()), core::system_state_name(state.state),
                      softwareOffActive ? "eyes" : "on",
                      softwareOffActive ? "; hold PWR for hardware-off" : "");
    }
    serialConnected = connected;
    pollTouchAndSerial();
    if (powerOffRequest) {
        const char* reason = powerOffRequest;
        powerOffRequest = nullptr;
        if (powerButtonReady) enterSoftwareOff(reason);
        else Serial.println("[PWR] ERROR software-off rejected: hardware key is not configured");
    }
    if (state.state == core::SystemState::POWER_OFF) {
        if (!softwareOffActive) enterSoftwareOff("state transition");
        const bool closed = nav_ui::powerOffEyesClosed(millis() - softwareOffStartedMs);
        if (closed != eyesClosed) {
            eyesClosed = closed;
            drawSoftwareOffEyes(eyesClosed);
        }
        if (udpReady && gpsUdp.parsePacket() > 0) {
            while (gpsUdp.available()) gpsUdp.read();
        }
        delay(10);
        return;
    }
    if (softwareOffActive) {
        if (state.state != core::SystemState::POWER_ON) {
            Serial.println("[PWR] ERROR unexpected state in software-off display");
            delay(100);
            return;
        }
        wakeSoftwareOff();
    }
    pollBattery();
    wifiNetwork.poll(millis());
    if (udpReady) acceptGpsPacket();

    const uint32_t now = millis();
    if (now - lastNavMs >= kNavTickMs) runNavigationTick();
    diagnosticPoll();
    if (runActive && static_cast<uint32_t>(now - lastGpsMs) >= kRunIdleMs)
        finishRun();
    if (now - lastStatusMs >= 5000) {
        lastStatusMs = now;
        const bool sta = wifiNetwork.stationConnected();
        const bool ap = wifiNetwork.apStarted();
        const char* mode = sta ? (ap ? "STA+AP" : "STA") : (ap ? "AP" : "OFF");
        const String staIp = sta ? WiFi.localIP().toString() : String("-");
        const String apIp = ap ? WiFi.softAPIP().toString() : String("-");
        Serial.printf("[STATUS] wifi=%d net=%s sta_ip=%s ap_ip=%s ap_clients=%u udp=%d "
                      "state=%s zoom=%d orientation=%s pan=%d "
                      "gps_rejected=%lu touch_gap_max_ms=%lu cache_hits=%llu cache_misses=%llu "
                      "evictions=%llu uncovered=%lu\n",
            sta, mode, staIp.c_str(), apIp.c_str(),
            ap ? static_cast<unsigned>(WiFi.softAPgetStationNum()) : 0U, udpReady,
            core::system_state_name(state.state),
            state.zoom_level, core::map_orientation_name(state.map_orientation),
            state.pan_active, static_cast<unsigned long>(rejectedGps),
            static_cast<unsigned long>(maxTouchGapMs),
            static_cast<unsigned long long>(tileCache.hits),
            static_cast<unsigned long long>(tileCache.misses),
            static_cast<unsigned long long>(tileCache.evictions),
            static_cast<unsigned long>(uncoveredPixels));
        maxTouchGapMs = 0;
        diagnosticData.touch_gap_ms = 0;
    }
    delay(1);
}
