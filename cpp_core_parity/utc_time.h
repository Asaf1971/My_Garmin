#pragma once

#include <cmath>
#include <cstdint>

namespace utc_time {

inline bool epoch(int year, int month, int day, int hour, int minute,
                  double second, double& result) {
    if (year < 1970 || year > 2099 || month < 1 || month > 12 ||
        hour < 0 || hour > 23 || minute < 0 || minute > 59 ||
        !std::isfinite(second) || second < 0 || second >= 60) return false;
    const bool leap = year % 4 == 0 && (year % 100 != 0 || year % 400 == 0);
    const int days[] = {31, leap ? 29 : 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    if (day < 1 || day > days[month - 1]) return false;
    int total = 0;
    for (int y = 1970; y < year; ++y)
        total += 365 + (y % 4 == 0 && (y % 100 != 0 || y % 400 == 0));
    for (int m = 1; m < month; ++m) total += days[m - 1];
    total += day - 1;
    result = static_cast<double>(total) * 86400 + hour * 3600 + minute * 60 + second;
    return true;
}

}  // namespace utc_time
