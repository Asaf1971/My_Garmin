#include "../hw/esp32_amoled_v2/src/navigation_render/fault_log.h"
#include "../hw/esp32_amoled_v2/src/navigation_render/recording_track.h"
#include "../cpp_core_parity/comm_and_io.h"

#include <algorithm>
#include <iostream>
#include <string>
#include <vector>

#define CHECK(expr) do { if (!(expr)) { std::cerr << __LINE__ << ": " #expr "\n"; return 1; } } while (false)

using namespace fault_log;

struct Errors {
    int count = 0;
    bool rmc = false, negative = false;
    std::string reason;
};

void onError(void* context, const char* reason, bool rmc, bool negative) {
    auto& errors = *static_cast<Errors*>(context);
    ++errors.count;
    errors.rmc = rmc;
    errors.negative = negative;
    errors.reason = reason;
}

int main() {
    Event events[64];
    Log log;
    Snapshot snapshot;
    snapshot.speed = 12.5f;
    snapshot.altitude_available = true;
    snapshot.altitude = -10;
    snapshot.distance = 2.5f;
    snapshot.gps = 1;
    snapshot.rec = 2;
    constexpr uint64_t sessionId = 0x0123456789abcdefULL;
    log.start(events, 64, 0, sessionId);
    for (uint32_t i = 0; i < 20; ++i)
        log.observe(Type::NMEA, Reason::NEGATIVE_SPEED, i * 10, 1, 2);
    log.evaluate(500, snapshot);
    CHECK(log.count() == 20 && log.contextCount() == 0);
    log.observe(Type::NMEA, Reason::NEGATIVE_SPEED, 600, 1, 2);
    log.evaluate(999, snapshot);
    CHECK(log.contextCount() == 0);
    log.evaluate(1000, snapshot);
    CHECK(log.contextCount() == 1 && log.count() == 21);
    log.observe(Type::NMEA, Reason::INVALID_RMC, 3000, 1, 2);
    log.evaluate(3000, snapshot);
    CHECK(log.count() == 21 && log.contextCount() == 1);
    log.observe(Type::FREEZE, Reason::TICK_GAP, 3001, 1, 2, 1200);
    CHECK(log.count() == 22);
    std::string output;
    auto writer = [&output](const char* data, size_t length) {
        const auto n = std::min<size_t>(length, 7);
        output.append(data, n);
        return static_cast<int>(n);
    };
    CHECK(log.writeCsv(writer));
    CHECK(output.find("kind,ms,type,gps,rec,reason,detail,speed_kmh,heading_deg,alt_m,dist_km\n") == 0);
    CHECK(output.find("E,3001,FREEZE,1,2,tick_gap,1200,,,,\n") != std::string::npos);
    CHECK(output.find("C,1000,NMEA,1,2,negative_speed,0,12.5,0.0,-10.0,2.500\n") != std::string::npos);
    CHECK(output.find("C,1000,NMEA") < output.find("E,3001,FREEZE"));
    CHECK(output.find("invalid_rmc") == std::string::npos);
    auto failure = [](const char*, size_t) { return -1; };
    CHECK(!log.writeCsv(failure));
    CHECK(log.count() == 22 && log.contextCount() == 1);
    output.clear();
    CHECK(log.writeCsv(writer));
    CHECK(output.find("C,1000,NMEA") < output.find("E,3001,FREEZE"));
    auto syncOk = []() { return true; };
    auto syncFailed = []() { return false; };
    auto fileSize = [&output](size_t& size) { size = output.size(); return true; };
    auto badSize = [](size_t& size) { size = 0; return true; };
    output.clear();
    CHECK(writeSynced(log, writer, syncOk, fileSize) == WriteResult::OK);
    output.clear();
    CHECK(writeSynced(log, writer, syncFailed, fileSize) == WriteResult::SYNC_FAILED);
    output.clear();
    CHECK(writeSynced(log, writer, syncOk, badSize) == WriteResult::VERIFY_FAILED);
    CHECK(writeSynced(log, failure, syncOk, fileSize) == WriteResult::WRITE_FAILED);
    log.close();
    CHECK(log.sessionId() == sessionId);
    char sessionText[17];
    nav_recording::formatSessionId(log.sessionId(), sessionText);
    CHECK(std::string(sessionText) == "0123456789abcdef");
    std::FILE* gpxFile = std::tmpfile();
    CHECK(gpxFile != nullptr);
#ifdef _WIN32
    const int gpxDescriptor = _dup(_fileno(gpxFile));
#else
    const int gpxDescriptor = dup(fileno(gpxFile));
#endif
    nav_recording::GpxWriter gpx([](int) { return true; });
    CHECK(gpx.begin(gpxDescriptor, sessionId));
    CHECK(gpx.append({32, 35, 100, 1797770096}));
    CHECK(gpx.finish());
    CHECK(std::fseek(gpxFile, 0, SEEK_SET) == 0);
    std::string xml;
    char buffer[512];
    size_t readCount;
    while ((readCount = std::fread(buffer, 1, sizeof(buffer), gpxFile)) != 0)
        xml.append(buffer, readCount);
    CHECK(std::fclose(gpxFile) == 0);
    CHECK(xml.find(std::string("<desc>session_id=") + sessionText + "</desc>") != std::string::npos);

    log.start(events, 64, 0, 2);
    CHECK(log.sessionId() == 2);
    for (uint32_t i = 0; i < 20; ++i)
        log.observe(Type::UDP, Reason::GAP, i, 0, 0);
    log.observe(Type::UDP, Reason::GAP, 60000, 0, 0);
    log.evaluate(60000, snapshot);
    CHECK(log.contextCount() == 1);
    log.start(events, 64, 0, 2);
    for (uint32_t i = 0; i < 20; ++i)
        log.observe(Type::UDP, Reason::GAP, i, 0, 0);
    log.observe(Type::UDP, Reason::GAP, 60020, 0, 0);
    log.evaluate(60020, snapshot);
    CHECK(log.contextCount() == 0);
    log.observe(Type::UDP, Reason::GAP, 60021, 0, 0);
    log.evaluate(60520, snapshot);
    CHECK(log.contextCount() == 0);
    for (uint32_t i = 0; i < 19; ++i)
        log.observe(Type::UDP, Reason::GAP, 60521 + i, 0, 0);
    log.evaluate(61020, snapshot);
    CHECK(log.contextCount() == 1);

    log.start(events, 2, 0, 2);
    for (int i = 0; i < 21; ++i)
        log.observe(Type::GPX, Reason::TIMESTAMP, 100, 1, 2);
    log.evaluate(500, snapshot);
    CHECK(log.count() == 2 && log.dropped() == 19 && log.contextCount() == 1);
    log.observe(Type::GPX, Reason::TIMESTAMP, 501, 1, 2);
    CHECK(log.dropped() == 19);
    output.clear();
    CHECK(log.writeCsv(writer));
    CHECK(output.find("D,0,OVERFLOW,0,0,dropped,19") != std::string::npos);
    CHECK(output.find("C,500,GPX") != std::string::npos);
    log.close();
    log.start(events, 64, 0, 2);
    log.observe(Type::GPX, Reason::TIMESTAMP, 1, 1, 2);
    CHECK(log.count() == 1 && log.dropped() == 0 && log.contextCount() == 0);
    CHECK(!tickFreeze(false, 5000) && !tickFreeze(true, 999) && tickFreeze(true, 1000));
    CHECK(!renderFreeze(false, 500) && !renderFreeze(true, 249) && renderFreeze(true, 250));
    log.start(events, 64, UINT32_MAX - 1000, 2);
    for (uint32_t i = 0; i < 21; ++i)
        log.observe(Type::FREEZE, Reason::TICK_GAP, UINT32_MAX - 1000 + i * 100, 1, 2);
    log.evaluate(1000, snapshot);
    CHECK(log.contextCount() == 1);
    log.observe(Type::FREEZE, Reason::TICK_GAP, 1001, 1, 2);
    CHECK(log.count() == 21);
    log.observe(Type::GPS, Reason::NO_FIX, 1002, 1, 2);
    CHECK(log.count() == 22);
    log.start(events, 64, 0, 2);
    for (unsigned type = 0; type < kTypes; ++type)
        for (int i = 0; i < 21; ++i)
            log.observe(static_cast<Type>(type), Reason::GAP, 100, 1, 2);
    log.evaluate(500, snapshot);
    CHECK(log.contextCount() == 5 && log.count() == 64 && log.dropped() == 41);
    for (unsigned type = 0; type < kTypes; ++type)
        log.observe(static_cast<Type>(type), Reason::GAP, 501, 1, 2);
    CHECK(log.dropped() == 41);
    log.close();
    log.observe(Type::UDP, Reason::GAP, 502, 1, 2);
    CHECK(log.dropped() == 41);

    core::UdpIngress ingress(core::UdpIngressMode::RAW_GPS_FOR_CORE);
    core::UdpIngressResult result;
    std::string error;
    Errors errors;
    const std::string rmc = "$GPRMC,123456,A,3245.0000,N,03514.4000,E,-1,90,201226,,,";
    const std::string gga = "$GPGGA,123456,3245.0000,N,03514.4000,E,1,08,0.9,100,M,0,M,,";
    CHECK(ingress.parse(rmc + "\n" + gga, 1, 1, result, error, onError, &errors));
    CHECK(result.gps_sample && result.gps_sample->altitude_available);
    CHECK(errors.count == 1 && errors.rmc && errors.negative);
    errors = Errors{};
    CHECK(!ingress.parse(rmc, 1, 1, result, error, onError, &errors));
    CHECK(errors.count == 1 && errors.negative && error == "Invalid GPS sample");
    errors = Errors{};
    CHECK(ingress.parse(gga, 1, 1, result, error, onError, &errors));
    CHECK(errors.count == 0);
    errors = Errors{};
    CHECK(ingress.parse("$GPRMC,123456,V,,,,,,,*00\n" + gga, 1, 1, result, error, onError, &errors));
    CHECK(errors.count == 1 && errors.rmc && !errors.negative &&
          errors.reason.find("checksum") != std::string::npos);
    std::cout << "fault log tests passed\n";
    return 0;
}
