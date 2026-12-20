#pragma once

#include <Arduino.h>
#include <FS.h>
#include <expat.h>
#include <deque>
#include <string>

#include "comm_and_io.h"

class GpxReader {
public:
    ~GpxReader();
    bool begin(const char* path);
    void pump(size_t byte_budget);
    bool next(double sim_time_sec, core::GpsSample& sample);
    const std::string& error() const { return error_; }
    bool atEnd() const { return finished_ && queue_.empty(); }

private:
    struct Point {
        double lat = 0.0;
        double lon = 0.0;
        double ele = 0.0;
        double timestamp = 0.0;
        bool has_time = false;
    };

    static void XMLCALL startElement(void* context, const char* name, const char** attributes);
    static void XMLCALL endElement(void* context, const char* name);
    static void XMLCALL characters(void* context, const char* text, int length);
    bool open();
    void close();
    void fail(const std::string& message);

    File file_;
    XML_Parser parser_ = nullptr;
    std::string path_;
    std::string error_;
    std::deque<Point> queue_;
    Point current_;
    Point previous_;
    std::string text_;
    int depth_ = 0;
    int track_depth_ = -1;
    int segment_depth_ = -1;
    int point_depth_ = -1;
    int text_depth_ = -1;
    int seq_ = 0;
    size_t points_in_file_ = 0;
    bool have_previous_ = false;
    bool finished_ = false;
};
