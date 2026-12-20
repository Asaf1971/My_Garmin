#include "gpx_reader.h"

#include <SD_MMC.h>
#include <cmath>
#include <cctype>
#include <cstdlib>
#include <cstring>
#include <limits>

#include "nav_core.h"

namespace {

const char* localName(const char* name) {
    const char* separator = std::strrchr(name, '|');
    return separator ? separator + 1 : name;
}

bool parseNumber(const char* text, double& value) {
    char* end = nullptr;
    value = std::strtod(text, &end);
    if (end == text || !std::isfinite(value)) return false;
    while (*end && std::isspace(static_cast<unsigned char>(*end))) ++end;
    return *end == '\0';
}

bool parseTime(const char* text, double& result) {
    int year, month, day, hour, minute, second, consumed = 0;
    if (std::sscanf(text, "%4d-%2d-%2dT%2d:%2d:%2d%n",
                    &year, &month, &day, &hour, &minute, &second, &consumed) != 6 ||
        year < 1 || year > 9999 || month < 1 || month > 12 || day < 1 || day > 31 || hour < 0 || hour > 23 ||
        minute < 0 || minute > 59 || second < 0 || second > 59) return false;
    const char* cursor = text + consumed;
    double fraction = 0.0;
    if (*cursor == '.') {
        ++cursor;
        if (!std::isdigit(static_cast<unsigned char>(*cursor))) return false;
        double place = 0.1;
        while (std::isdigit(static_cast<unsigned char>(*cursor))) {
            fraction += (*cursor++ - '0') * place;
            place *= 0.1;
        }
    }
    int offset = 0;
    if (*cursor == 'Z') {
        ++cursor;
    } else if (*cursor == '+' || *cursor == '-') {
        const int sign = *cursor++ == '+' ? 1 : -1;
        if (std::strlen(cursor) < 5 ||
            !std::isdigit(static_cast<unsigned char>(cursor[0])) ||
            !std::isdigit(static_cast<unsigned char>(cursor[1])) ||
            cursor[2] != ':' ||
            !std::isdigit(static_cast<unsigned char>(cursor[3])) ||
            !std::isdigit(static_cast<unsigned char>(cursor[4]))) return false;
        int hours = (cursor[0] - '0') * 10 + cursor[1] - '0';
        int minutes = (cursor[3] - '0') * 10 + cursor[4] - '0';
        if (hours > 23 || minutes > 59) return false;
        offset = sign * (hours * 3600 + minutes * 60);
        cursor += 5;
    } else {
        return false;
    }
    while (*cursor && std::isspace(static_cast<unsigned char>(*cursor))) ++cursor;
    if (*cursor) return false;
    const bool leap = year % 4 == 0 && (year % 100 != 0 || year % 400 == 0);
    const int month_days[] = {31, leap ? 29 : 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    if (day > month_days[month - 1]) return false;
    int previous_year = year - 1;
    int days = previous_year * 365 + previous_year / 4 - previous_year / 100 + previous_year / 400;
    for (int i = 0; i < month - 1; ++i) days += month_days[i];
    days += day - 1 - 719162;
    result = static_cast<double>(days) * 86400.0 + hour * 3600 + minute * 60 + second - offset + fraction;
    return true;
}

} // namespace

GpxReader::~GpxReader() { close(); }

void GpxReader::close() {
    if (file_) file_.close();
    if (parser_) XML_ParserFree(parser_);
    parser_ = nullptr;
}

void GpxReader::fail(const std::string& message) {
    if (error_.empty()) error_ = message;
    if (parser_) XML_StopParser(parser_, XML_FALSE);
}

bool GpxReader::begin(const char* path) {
    path_ = path;
    error_.clear();
    queue_.clear();
    seq_ = 0;
    return open();
}

bool GpxReader::open() {
    close();
    file_ = SD_MMC.open(path_.c_str(), FILE_READ);
    if (!file_ || file_.isDirectory()) {
        error_ = "cannot open GPX file: " + path_;
        return false;
    }
    parser_ = XML_ParserCreateNS(nullptr, '|');
    if (!parser_) {
        error_ = "cannot allocate GPX XML parser";
        close();
        return false;
    }
    XML_SetUserData(parser_, this);
    XML_SetElementHandler(parser_, startElement, endElement);
    XML_SetCharacterDataHandler(parser_, characters);
    XML_SetParamEntityParsing(parser_, XML_PARAM_ENTITY_PARSING_NEVER);
    depth_ = 0;
    track_depth_ = -1;
    segment_depth_ = -1;
    point_depth_ = -1;
    text_depth_ = -1;
    points_in_file_ = 0;
    have_previous_ = false;
    finished_ = false;
    return true;
}

void XMLCALL GpxReader::startElement(void* context, const char* name, const char** attributes) {
    auto& self = *static_cast<GpxReader*>(context);
    ++self.depth_;
    const char* local = localName(name);
    if (self.depth_ == 1 && std::strcmp(local, "gpx") != 0) {
        self.fail("GPX root element is missing");
        return;
    }
    if (self.depth_ == 2 && std::strcmp(local, "trk") == 0) {
        self.track_depth_ = self.depth_;
    } else if (self.track_depth_ >= 0 && self.depth_ == self.track_depth_ + 1 &&
               std::strcmp(local, "trkseg") == 0) {
        self.segment_depth_ = self.depth_;
    } else if (std::strcmp(local, "trkpt") == 0) {
        if (self.segment_depth_ < 0 || self.depth_ != self.segment_depth_ + 1) {
            self.fail("GPX track point is outside a track segment");
            return;
        }
        self.current_ = Point{};
        bool have_lat = false, have_lon = false;
        for (const char** attr = attributes; *attr; attr += 2) {
            if (std::strcmp(localName(attr[0]), "lat") == 0)
                have_lat = parseNumber(attr[1], self.current_.lat);
            else if (std::strcmp(localName(attr[0]), "lon") == 0)
                have_lon = parseNumber(attr[1], self.current_.lon);
        }
        if (!have_lat || !have_lon || self.current_.lat < -90.0 || self.current_.lat > 90.0 ||
            self.current_.lon < -180.0 || self.current_.lon > 180.0) {
            self.fail("invalid GPX track point coordinates");
            return;
        }
        self.point_depth_ = self.depth_;
    } else if (self.point_depth_ >= 0 && self.depth_ == self.point_depth_ + 1 &&
               (std::strcmp(local, "ele") == 0 || std::strcmp(local, "time") == 0)) {
        self.text_.clear();
        self.text_depth_ = self.depth_;
    }
}

void XMLCALL GpxReader::characters(void* context, const char* text, int length) {
    auto& self = *static_cast<GpxReader*>(context);
    if (self.text_depth_ == self.depth_) {
        if (self.text_.size() + static_cast<size_t>(length) > 128) {
            self.fail("GPX point field is too long");
            return;
        }
        self.text_.append(text, length);
    }
}

void XMLCALL GpxReader::endElement(void* context, const char* name) {
    auto& self = *static_cast<GpxReader*>(context);
    const char* local = localName(name);
    if (self.text_depth_ == self.depth_) {
        if (std::strcmp(local, "ele") == 0 && !parseNumber(self.text_.c_str(), self.current_.ele)) {
            self.fail("invalid GPX elevation");
        } else if (std::strcmp(local, "time") == 0) {
            if (!parseTime(self.text_.c_str(), self.current_.timestamp))
                self.fail("invalid GPX timestamp");
            else
                self.current_.has_time = true;
        }
        self.text_depth_ = -1;
    }
    if (self.point_depth_ == self.depth_ && std::strcmp(local, "trkpt") == 0) {
        self.queue_.push_back(self.current_);
        ++self.points_in_file_;
        self.point_depth_ = -1;
    }
    if (self.segment_depth_ == self.depth_) self.segment_depth_ = -1;
    if (self.track_depth_ == self.depth_) self.track_depth_ = -1;
    --self.depth_;
}

void GpxReader::pump(size_t byte_budget) {
    if (!error_.empty()) return;
    if (finished_) {
        if (!queue_.empty()) return;
        if (!open()) return;
    }
    while (byte_budget-- && queue_.size() < 2) {
        int byte = file_.read();
        if (byte < 0) {
            if (file_.position() < file_.size()) {
                error_ = "GPX file read failed";
            } else if (XML_Parse(parser_, nullptr, 0, XML_TRUE) == XML_STATUS_ERROR) {
                if (error_.empty()) error_ = XML_ErrorString(XML_GetErrorCode(parser_));
            } else if (!points_in_file_) {
                error_ = "GPX contains no track points";
            } else {
                finished_ = true;
            }
            return;
        }
        char character = static_cast<char>(byte);
        if (XML_Parse(parser_, &character, 1, XML_FALSE) == XML_STATUS_ERROR) {
            if (error_.empty()) error_ = XML_ErrorString(XML_GetErrorCode(parser_));
            return;
        }
    }
}

bool GpxReader::next(double sim_time_sec, core::GpsSample& sample) {
    if (!error_.empty() || queue_.empty() || (queue_.size() < 2 && !finished_)) return false;
    if (seq_ == std::numeric_limits<int>::max()) {
        error_ = "GPX sample sequence exhausted";
        return false;
    }
    Point point = queue_.front();
    queue_.pop_front();
    sample = core::GpsSample{};
    sample.seq = ++seq_;
    sample.timestamp_sec = sim_time_sec;
    sample.lat = point.lat;
    sample.lon = point.lon;
    sample.alt_m = point.ele;
    if (have_previous_) {
        sample.bearing_deg = core::calc_bearing_deg(previous_.lat, previous_.lon, point.lat, point.lon);
        if (point.has_time && previous_.has_time && point.timestamp > previous_.timestamp)
            sample.speed_mps = core::haversine_distance_m(
                previous_.lat, previous_.lon, point.lat, point.lon) /
                (point.timestamp - previous_.timestamp);
    } else if (!queue_.empty()) {
        sample.bearing_deg = core::calc_bearing_deg(
            point.lat, point.lon, queue_.front().lat, queue_.front().lon);
    }
    previous_ = point;
    have_previous_ = true;
    return true;
}
