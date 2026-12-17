#include "comm_and_io.h"

#include <cmath>
#include <algorithm>

namespace core {

bool validate_gps_sample(const GpsSample& sample) {
    if (sample.source != "UDP" && sample.source != "GPX") return false;
    if (sample.seq < 0 || !sample.valid) return false;
    const double nums[] = {
        sample.timestamp_sec, sample.lat, sample.lon, sample.alt_m,
        sample.speed_mps, sample.bearing_deg
    };
    for (double value : nums) if (!std::isfinite(value)) return false;
    return sample.timestamp_sec >= 0.0 &&
           sample.lat >= -90.0 && sample.lat <= 90.0 &&
           sample.lon >= -180.0 && sample.lon <= 180.0 &&
           sample.speed_mps >= 0.0;
}

int clamp_zoom(int zoom) {
    return std::max(11, std::min(16, zoom));
}

} // namespace core
