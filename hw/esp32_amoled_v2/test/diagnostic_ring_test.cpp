#include "../src/navigation_render/diagnostic_ring.h"

#include <cassert>
#include <algorithm>
#include <limits>
#include <string>
#include <sys/stat.h>
#ifdef _WIN32
#include <io.h>
#else
#include <unistd.h>
#endif

int main(int argc, char** argv) {
    using namespace diagnostic;
    assert(headingJump(90.0, 3.0, 1500, kRawJumpDeg));
    assert(!headingJump(89.99, 3.0, 1500, kRawJumpDeg));
    assert(!headingJump(90.0, 2.99, 1500, kRawJumpDeg));
    assert(!headingJump(90.0, 3.0, 1501, kRawJumpDeg));
    assert(!headingJump(358.0, 10.0, 100, kDisplayedJumpDeg));
    assert(headingJump(-300.0, 3.0, 1500, kDisplayedJumpDeg));
    RawBearingMonitor bearing;
    assert(!bearing.update(true, 90.0, 3.0, 0));
    assert(!bearing.update(false, 0.0, 0.0, 100));
    assert(!bearing.update(true, 90.0, 3.0, 1000));
    assert(!bearing.update(false, 0.0, 0.0, 1100));
    assert(bearing.update(true, 270.0, 3.0, 2000));
    assert(!bearing.update(true, 0.0, 2.99, 2100));
    assert(!bearing.update(true, 180.0, 3.0, 2200));
    assert(!bearing.update(true, 0.0, 3.0, 3701));
    assert(timestampCheck(false, 0, false, 0) == TimestampCheck::MISSING);
    assert(timestampCheck(true, std::numeric_limits<double>::quiet_NaN(), false, 0) ==
           TimestampCheck::NONFINITE);
    assert(timestampCheck(true, -1, false, 0) == TimestampCheck::EPOCH_RANGE);
    assert(timestampCheck(true, 4102444800.0, false, 0) == TimestampCheck::EPOCH_RANGE);
    assert(timestampCheck(true, 10.0009, true, 10.0001) == TimestampCheck::NON_MONOTONIC);
    assert(timestampCheck(true, 10.001, true, 10.0001) == TimestampCheck::NONE);
    assert(std::strcmp(timestampCheckName(TimestampCheck::MISSING), "missing") == 0);
    assert(std::strcmp(timestampCheckName(TimestampCheck::NONFINITE), "nonfinite") == 0);
    assert(std::strcmp(timestampCheckName(TimestampCheck::EPOCH_RANGE), "out of range") == 0);
    assert(std::strcmp(timestampCheckName(TimestampCheck::NON_MONOTONIC), "non-monotonic") == 0);
    assert(udpReason("NMEA checksum mismatch") == UdpReason::CHECKSUM_MISMATCH);
    assert(udpReason("Invalid RMC date") == UdpReason::INVALID_DATE);
    assert(udpReason("Invalid GGA fields") == UdpReason::INVALID_FIELDS);
    assert(udpReason("Unsupported or invalid NMEA sentence") == UdpReason::UNSUPPORTED);
    TimestampInfo raw;
    const std::string nmea = "$GPRMC,092750.000,A,1,N,1,E,0,0,280511,,,A*00\r\n"
                             "$GPGGA,092751.500,1,N,1,E,1,1,1,1,M,,M,,*00\r\n";
    extractRawTimes(nmea.data(), nmea.size(), raw);
    assert(std::string(raw.rmc_time_hex) == "3039323735302E303030");
    assert(std::string(raw.rmc_date_hex) == "323830353131");
    assert(std::string(raw.gga_time_hex) == "3039323735312E353030");
    const std::string longNmea = "$GPGGA,123456789012345678901234,1,N,1,E,1\n";
    extractRawTimes(longNmea.data(), longNmea.size(), raw);
    assert(raw.raw_truncated && std::strlen(raw.gga_time_hex) == 40);
    Ring ring;
    Sample sample;
    for (unsigned i = 0; i < 22; ++i) {
        sample.ms = i * 250;
        ring.sample(sample);
    }
    sample.ms = 5501;
    assert(ring.trigger(Trigger::GPS_STALL, "fix", sample) == TriggerResult::ACCEPTED);
    assert(ring.trigger(Trigger::GPS_STALL, "cooldown", sample) == TriggerResult::COOLDOWN);
    assert(ring.trigger(Trigger::UDP_STALL, "udp", sample) == TriggerResult::ACCEPTED);
    auto* first = ring.pending();
    assert(first && first->pre == 18 && first->post == 0);
    assert(first->records[0].ms == 1000);
    assert(first->records[17].ms == 5250);
    assert(first->records[18].ms == 5501);
    for (unsigned i = 0; i < 9; ++i) {
        sample.ms += 250;
        ring.sample(sample);
    }
    assert(!ring.ready());
    sample.ms += 250;
    ring.sample(sample);
    assert(ring.ready() == first && first->post == 10);
    assert(first->records[19].ms == 5751);
    assert(first->records[28].ms == 8001);
    auto& event = first->records[first->pre];
    event.timestamp = raw;
    event.timestamp.source = TimestampSource::RTC;
    event.timestamp.check = TimestampCheck::MISSING;
    event.timestamp.recovery = TimestampRecovery::PENDING;
    event.timestamp.rejected_seq = 7;
    event.timestamp.rejection_count = 1;
    event.timestamp.has_previous = true;
    event.timestamp.previous_epoch = 100;
    event.timestamp.has_selected = true;
    event.timestamp.selected_epoch = 99;
    event.timestamp.delta_ms = -1000;
    event.udp_rejection.reason = UdpReason::CHECKSUM_MISMATCH;
    event.udp_rejection.length = 67;
    std::strcpy(event.udp_rejection.header, "GPRMC");
    std::string json;
    auto shortWrite = [&json](const char* data, size_t length) -> std::ptrdiff_t {
        const size_t count = std::min(length, size_t{7});
        json.append(data, count);
        return static_cast<std::ptrdiff_t>(count);
    };
    assert(writeJsonLines(shortWrite, *first));
    size_t written = 0;
    auto failingWrite = [&written](const char*, size_t length) -> std::ptrdiff_t {
        if (written >= 14) return -1;
        const size_t count = std::min(length, size_t{7});
        written += count;
        return static_cast<std::ptrdiff_t>(count);
    };
    assert(!writeJsonLines(failingWrite, *first));
    auto zeroWrite = [](const char*, size_t) -> std::ptrdiff_t { return 0; };
    assert(!writeJsonLines(zeroWrite, *first));
    const std::string oversizedReason(1100, 'x');
    Capture oversized = *first;
    oversized.reason = oversizedReason.c_str();
    assert(!writeJsonLines(shortWrite, oversized));
    std::string syncedBytes;
    auto syncedWrite = [&syncedBytes](const char* data, size_t length) -> std::ptrdiff_t {
        syncedBytes.append(data, length);
        return static_cast<std::ptrdiff_t>(length);
    };
    auto syncOk = [] { return true; };
    auto syncFail = [] { return false; };
    auto sizeOk = [&syncedBytes](size_t& size) { size = syncedBytes.size(); return true; };
    auto sizeZero = [](size_t& size) { size = 0; return true; };
    assert(writeSyncedCapture(zeroWrite, syncOk, sizeOk, *first) == WriteResult::WRITE_FAILED);
    assert(writeSyncedCapture(syncedWrite, syncFail, sizeOk, *first) == WriteResult::SYNC_FAILED);
    syncedBytes.clear();
    assert(writeSyncedCapture(syncedWrite, syncOk, sizeZero, *first) == WriteResult::VERIFY_FAILED);
    syncedBytes.clear();
    assert(writeSyncedCapture(syncedWrite, syncOk, sizeOk, *first) == WriteResult::OK);
    std::string file = "existing\n";
    auto appendWrite = [&file](const char* data, size_t length) -> std::ptrdiff_t {
        const size_t count = std::min(length, size_t{3});
        file.append(data, count);
        return static_cast<std::ptrdiff_t>(count);
    };
    auto fileSize = [&file](size_t& size) { size = file.size(); return true; };
    auto rollback = [&file](size_t size) { file.resize(size); return true; };
    assert(appendSynced(appendWrite, syncOk, fileSize, rollback, "event\n", 6) == AppendResult::OK);
    assert(file == "existing\nevent\n");
    const std::string before = file;
    int calls = 0;
    auto partialFail = [&file, &calls](const char* data, size_t length) -> std::ptrdiff_t {
        if (++calls == 2) return -1;
        const size_t count = std::min(length, size_t{2});
        file.append(data, count);
        return static_cast<std::ptrdiff_t>(count);
    };
    assert(appendSynced(partialFail, syncOk, fileSize, rollback, "broken\n", 7) ==
           AppendResult::WRITE_FAILED);
    assert(file == before);
    int syncCalls = 0;
    auto syncOnceFailed = [&syncCalls] { return ++syncCalls > 1; };
    assert(appendSynced(appendWrite, syncOnceFailed, fileSize, rollback, "event\n", 6) ==
           AppendResult::SYNC_FAILED);
    assert(file == before && syncCalls == 2);
    calls = 0;
    auto rollbackFail = [](size_t) { return false; };
    assert(appendSynced(partialFail, syncOk, fileSize, rollbackFail, "broken\n", 7) ==
           AppendResult::ROLLBACK_FAILED);
    file.clear();
    assert(appendSynced(appendWrite, syncOk, fileSize, rollback, "event\n", 6) ==
           AppendResult::ORIGINAL_INVALID);
    if (argc > 1) {
        std::FILE* output = std::fopen(argv[1], "wb");
        assert(output);
        auto descriptorWrite = [output](const char* data, size_t length) -> std::ptrdiff_t {
#ifdef _WIN32
            return _write(_fileno(output), data, static_cast<unsigned>(length));
#else
            return ::write(fileno(output), data, length);
#endif
        };
        auto descriptorSync = [output]() {
#ifdef _WIN32
            return _commit(_fileno(output)) == 0;
#else
            return fsync(fileno(output)) == 0;
#endif
        };
        auto descriptorSize = [output](size_t& size) {
#ifdef _WIN32
            struct _stat64 info;
            if (_fstat64(_fileno(output), &info) != 0 || info.st_size < 0) return false;
#else
            struct stat info;
            if (fstat(fileno(output), &info) != 0 || info.st_size < 0) return false;
#endif
            size = static_cast<size_t>(info.st_size);
            return true;
        };
        assert(writeSyncedCapture(descriptorWrite, descriptorSync, descriptorSize, *first) ==
               WriteResult::OK);
        char recovery[192];
        const int length = formatRecoveryEvent(recovery, sizeof(recovery), 7,
                                                TimestampRecovery::BUFFERED, 13000, 8);
        assert(length > 0 && static_cast<size_t>(length) < sizeof(recovery));
        auto descriptorRollback = [output](size_t size) {
#ifdef _WIN32
            return _chsize_s(_fileno(output), size) == 0;
#else
            return ftruncate(fileno(output), static_cast<off_t>(size)) == 0;
#endif
        };
        assert(appendSynced(descriptorWrite, descriptorSync, descriptorSize, descriptorRollback,
                            recovery, static_cast<size_t>(length)) == AppendResult::OK);
        assert(std::fclose(output) == 0);
    }
    assert(ring.complete(*first));
    assert(ring.ready() && ring.ready()->trigger == Trigger::UDP_STALL);
    assert(ring.complete(*ring.ready()));
    sample.ms = 35500;
    assert(ring.trigger(Trigger::GPS_STALL, "before_boundary", sample) == TriggerResult::COOLDOWN);
    sample.ms = 35501;
    assert(ring.trigger(Trigger::GPS_STALL, "boundary", sample) == TriggerResult::ACCEPTED);

    Ring capacity;
    sample.ms = 0;
    assert(capacity.trigger(Trigger::GPX_ERROR, "one", sample) == TriggerResult::ACCEPTED);
    assert(capacity.trigger(Trigger::GPS_STALL, "two", sample) == TriggerResult::ACCEPTED);
    assert(capacity.trigger(Trigger::UDP_STALL, "three", sample) == TriggerResult::ACCEPTED);
    assert(capacity.trigger(Trigger::UI_FREEZE, "full", sample) == TriggerResult::BUSY);
    capacity.pending()->used = false;
    assert(capacity.trigger(Trigger::UI_FREEZE, "available", sample) == TriggerResult::ACCEPTED);

    Ring limit;
    for (unsigned i = 0; i < kSessionLimit; ++i) {
        sample.ms = i * kCooldownMs;
        assert(limit.trigger(Trigger::BATT_LOW, "limit", sample) == TriggerResult::ACCEPTED);
        assert(limit.complete(*limit.pending()));
    }
    sample.ms += kCooldownMs;
    assert(limit.trigger(Trigger::BATT_LOW, "over_limit", sample) == TriggerResult::LIMIT);
    Ring failedWrites;
    sample.ms = 0;
    assert(failedWrites.trigger(Trigger::GPX_ERROR, "write", sample) == TriggerResult::ACCEPTED);
    for (unsigned i = 0; i < kSessionLimit + 1; ++i) {
        assert(writeSyncedCapture(zeroWrite, syncOk, sizeOk, *failedWrites.pending()) ==
               WriteResult::WRITE_FAILED);
        assert(!failedWrites.limitReached() && failedWrites.pending());
    }
    syncedBytes.clear();
    assert(writeSyncedCapture(syncedWrite, syncOk, sizeOk, *failedWrites.pending()) == WriteResult::OK);
    assert(failedWrites.complete(*failedWrites.pending()));
    Ring overlapping;
    for (unsigned i = 0; i < kSessionLimit - 1; ++i) {
        sample.ms = i * kCooldownMs;
        assert(overlapping.trigger(Trigger::BATT_LOW, "limit", sample) == TriggerResult::ACCEPTED);
        assert(overlapping.complete(*overlapping.pending()));
    }
    sample.ms += kCooldownMs;
    assert(overlapping.trigger(Trigger::GPX_ERROR, "a", sample) == TriggerResult::ACCEPTED);
    assert(overlapping.trigger(Trigger::GPS_STALL, "b", sample) == TriggerResult::ACCEPTED);
    assert(overlapping.complete(*overlapping.pending()));
    assert(overlapping.limitReached() && overlapping.pending());
    assert(!overlapping.complete(*overlapping.pending()));

    Ring wrap;
    sample.ms = UINT32_MAX - 10000;
    assert(wrap.trigger(Trigger::UI_FREEZE, "wrap", sample) == TriggerResult::ACCEPTED);
    wrap.pending()->used = false;
    sample.ms += kCooldownMs - 1;
    assert(wrap.trigger(Trigger::UI_FREEZE, "wrap_early", sample) == TriggerResult::COOLDOWN);
    ++sample.ms;
    assert(wrap.trigger(Trigger::UI_FREEZE, "wrap_boundary", sample) == TriggerResult::ACCEPTED);
}
