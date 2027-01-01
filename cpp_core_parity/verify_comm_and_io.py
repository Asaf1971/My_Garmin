"""Build and compare desktop C++ contracts with Python.

Run from the repository root with its Python dependencies and CMake installed:
    .venv\\Scripts\\python.exe cpp_core_parity\\verify_comm_and_io.py

UdpIngress consumes already-received datagrams; it does not own a socket.
Snapshot tile z values are zoom indices (zoom - 11). NMEA uses caller-supplied
sequence/monotonic time and merges RMC/GGA fixes within each datagram.
Tick zooms round ties to even and clamp to 11..16. Snapshot headings must be
below 360, while NavSolution headings are normalized modulo 360. C++ solution
validation additionally rejects duplicate or more than five tiles; Python's
NavSolution validator currently accepts those lists.
"""

import json
import math
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from datetime import datetime, timedelta, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from amoled_Pysim.comm_and_io import (
    GpsSample, MapOrientation, NavSolution, NavSolutionGuard, NavTickInput,
    validate_gps_sample, validate_nav_solution, validate_nav_tick_input,
)
from amoled_Pysim.gps_udp_receiver import parse_nmea_sentence
from amoled_Pysim.nav_core import NavigationEngine
from amoled_Pysim import nav_core
from amoled_Pysim.nav_udp_protocol import parse_nav_datagram
from amoled_Pysim.hybrid_udp import snapshot_payload
from amoled_Pysim.step_schedular import StepScheduler


HARNESS = r"""
#include "comm_and_io.h"
#include "nav_core.h"
#include "step_schedular.h"
#include "geometry.h"
#include "render_selection.h"
#include "tile_cache.h"
#include "rtc_clock.h"
#include "ui_layout.h"
#include "button_controls.h"
#include "recording_track.h"
#include "diagnostic_ring.h"
#include "stats_screen.h"
#include "wifi_network.h"
#include <algorithm>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>
using namespace core;
double num(const std::string& s) { return std::strtod(s.c_str(), nullptr); }
void* noMemory(void*, size_t) { return nullptr; }
bool syncOk(int) { return true; }
bool syncFailure(int) { return false; }
struct StatsCanvas {
    struct Text { int x,y,size; uint16_t color; std::string value; };
    struct Rectangle { int x,y,w,h; uint16_t color; };
    struct Circle { int x,y,r; uint16_t color; };
    std::vector<Text> texts;
    std::vector<Rectangle> rectangles;
    std::vector<Rectangle> outlines;
    std::vector<Circle> circles;
    int x=0,y=0,size=1;
    uint16_t color=0;
    void fillScreen(uint16_t) {}
    void setTextColor(uint16_t c) { color=c; }
    void setTextSize(int s) { size=s; }
    void setCursor(int a,int b) { x=a; y=b; }
    void print(const char* s) { texts.push_back({x,y,size,color,s}); }
    void fillRoundRect(int a,int b,int w,int h,int,uint16_t c) { rectangles.push_back({a,b,w,h,c}); }
    void drawRoundRect(int a,int b,int w,int h,int,uint16_t c) { outlines.push_back({a,b,w,h,c}); }
    void drawCircle(int,int,int,uint16_t) {}
    void fillCircle(int a,int b,int r,uint16_t c) { circles.push_back({a,b,r,c}); }
    void drawLine(int,int,int,int,uint16_t) {}
};
struct FakeWifi {
    bool station_ok=true, station=false, ap_ok=true, ap_up=false, udp_ok=true;
    bool concurrent=false, kept_ap=false;
    int station_calls=0, ap_calls=0, udp_calls=0, stops=0, ap_down=0;
    bool startStation(bool keep) { ++station_calls; kept_ap=keep; return station_ok; }
    bool stationConnected() const { return station; }
    void reportStation(bool) {}
    bool startAp(bool keep) { ++ap_calls; concurrent=keep; ap_up=ap_ok; return ap_ok; }
    bool apAvailable() const { return ap_up; }
    void reportApDown() { ++ap_down; }
    bool startUdp() { ++udp_calls; return udp_ok; }
    void stopUdp() { ++stops; }
};
int duplicateFile(std::FILE* file) {
    if (!file) return -1;
#ifdef _WIN32
    return _dup(_fileno(file));
#else
    return dup(fileno(file));
#endif
}
int main() {
    std::cout << std::setprecision(17);
    std::string line;
    while (std::getline(std::cin, line)) {
        std::istringstream input(line);
        std::vector<std::string> p;
        std::string s;
        while (std::getline(input, s, '|')) p.push_back(s);
        if (p[0] == "WIFI_LIFECYCLE") {
            using nav_wifi::Mode;
            FakeWifi sta;
            nav_wifi::Network<FakeWifi> station(sta,Mode::STA_ONLY,1000,500);
            station.begin(0);
            station.poll(2000);
            bool sta_only=sta.station_calls==1 && sta.ap_calls==0 && sta.udp_calls==0;
            sta.station=true; station.poll(2001);
            bool sta_connected=station.stationConnected() && sta.udp_calls==1;
            sta.station=false; station.poll(2002);
            bool sta_disconnected=!station.stationConnected() && sta.stops==2;
            sta.station=true; station.poll(2003);
            bool sta_rebound=sta.udp_calls==2;

            FakeWifi ap;
            nav_wifi::Network<FakeWifi> access(ap,Mode::AP_ONLY,1000,500);
            access.begin(0);
            bool ap_only=ap.station_calls==0 && ap.ap_calls==1 && !ap.concurrent &&
                access.apStarted() && ap.udp_calls==1;
            ap.ap_up=false; ap.ap_ok=false; access.poll(1);
            bool ap_failed=!access.apStarted() && ap.ap_down==1 && ap.ap_calls==2;
            access.poll(500);
            bool ap_wait=ap.ap_calls==2;
            ap.ap_ok=true; access.poll(501);
            bool ap_recovered=access.apStarted() && ap.ap_calls==3 && ap.udp_calls==2;

            FakeWifi fallback;
            nav_wifi::Network<FakeWifi> both(fallback,Mode::STA_WITH_AP_FALLBACK,1000,500);
            const uint32_t start=UINT32_MAX-499;
            both.begin(start);
            both.poll(start+999);
            bool fallback_wait=fallback.ap_calls==0;
            both.poll(start+1000);
            bool fallback_started=both.apStarted() && fallback.concurrent && fallback.udp_calls==1;
            fallback.station=true; both.poll(start+1001);
            bool both_online=both.apStarted() && both.stationConnected() && fallback.udp_calls==2;
            fallback.ap_up=false; both.poll(start+1002);
            bool ap_restarts_with_sta=both.apStarted() && fallback.ap_calls==2 && fallback.udp_calls==3;

            FakeWifi failure;
            failure.station_ok=false; failure.udp_ok=false;
            nav_wifi::Network<FakeWifi> retry(failure,Mode::STA_WITH_AP_FALLBACK,1000,500);
            retry.begin(0);
            bool immediate_ap=retry.apStarted() && failure.udp_calls==1;
            retry.poll(499);
            bool udp_wait=failure.udp_calls==1 && failure.station_calls==1;
            failure.station_ok=true; failure.udp_ok=true; retry.poll(500);
            bool retried=failure.kept_ap && failure.station_calls==2 && failure.udp_calls==2;

            FakeWifi recovered;
            nav_wifi::Network<FakeWifi> reconnect(recovered,Mode::STA_WITH_AP_FALLBACK,1000,500);
            reconnect.begin(0);
            recovered.station=true; reconnect.poll(500);
            recovered.station=false; reconnect.poll(1000);
            reconnect.poll(1999);
            bool disconnect_wait=recovered.ap_calls==0;
            reconnect.poll(2000);
            bool disconnect_fallback=reconnect.apStarted() && recovered.ap_calls==1;

            FakeWifi delayed;
            delayed.station_ok=false;
            nav_wifi::Network<FakeWifi> late(delayed,Mode::STA_WITH_AP_FALLBACK,1000,500);
            late.begin(0);
            delayed.station=true; late.poll(500);
            bool late_connect=late.stationConnected() && late.apStarted() && delayed.station_calls==1;

            std::cout << sta_only << '|' << sta_connected << '|' << sta_disconnected << '|'
                      << sta_rebound << '|' << ap_only << '|' << ap_failed << '|' << ap_wait << '|'
                      << ap_recovered << '|' << fallback_wait << '|' << fallback_started << '|'
                      << both_online << '|' << ap_restarts_with_sta << '|' << immediate_ap << '|'
                      << udp_wait << '|' << retried << '|' << disconnect_wait << '|'
                      << disconnect_fallback << '|' << late_connect;
        } else if (p[0] == "ZOOM_ANCHOR") {
            NavigationStateMachine fsm;
            fsm.update(1);
            fsm.transition_to(SystemState::NAV_RECORDING);
            fsm.set_zoom_level(std::stoi(p[1]));
            fsm.set_map_orientation(p[3] == "HEAD_UP" ? MapOrientation::HEAD_UP : MapOrientation::NORTH_UP);
            fsm.apply_touch_pan(num(p[4]), num(p[5]));
            RenderSnapshot snap;
            snap.lat=32.75; snap.lon=35.24; snap.zoom=fsm.zoom_level;
            snap.map_orientation=p[3]; snap.heading_deg=num(p[6]);
            snap.pan_active=fsm.pan_active; snap.pan_offset_px=fsm.pan_offset_px;
            auto before=hybrid_map::geometry(snap);
            const std::vector<double> zoom{num(p[2])};
            bool accepted=fsm.handle_event("SET_ZOOM_LEVEL", &zoom);
            snap.zoom=fsm.zoom_level; snap.pan_active=fsm.pan_active; snap.pan_offset_px=fsm.pan_offset_px;
            auto after=hybrid_map::geometry(snap);
            std::cout << accepted << '|' << fsm.zoom_level << '|' << fsm.pan_active
                      << '|' << fsm.pan_offset_px[0] << '|' << fsm.pan_offset_px[1]
                      << '|' << before.tileX / (1 << std::stoi(p[1]))
                      << '|' << before.tileY / (1 << std::stoi(p[1]))
                      << '|' << after.tileX / (1 << snap.zoom)
                      << '|' << after.tileY / (1 << snap.zoom);
        } else if (p[0] == "ZOOM_UI") {
            NavigationStateMachine fsm;
            fsm.update(1);
            fsm.transition_to(SystemState::NAV_RECORDING);
            std::string selection="NAVIGATION", page="MAP";
            bool idle=nav_ui::handleTap(fsm,selection,page,320,180)==nav_ui::TapResult::HANDLED &&
                      !fsm.pan_active && fsm.zoom_level==15;
            fsm.apply_touch_pan(80,-60);
            bool touch=nav_ui::handleTap(fsm,selection,page,320,250)==nav_ui::TapResult::HANDLED &&
                       fsm.zoom_level==14 && fsm.pan_active &&
                       std::abs(fsm.pan_offset_px[0]-19.2)<1e-9 &&
                       std::abs(fsm.pan_offset_px[1]+14.4)<1e-9;
            fsm.recenter_map();
            fsm.set_zoom_level(16);
            fsm.apply_touch_pan(0.5,0);
            bool tiny=fsm.set_zoom_level(11) && !fsm.pan_active;
            fsm.recenter_map();
            fsm.apply_touch_pan(1e7,0);
            bool rejected=!fsm.set_zoom_level(16) && fsm.zoom_level==11 &&
                          fsm.pan_offset_px[0]==1e7;
            std::cout << idle << '|' << touch << '|' << tiny << '|' << rejected;
        } else if (p[0] == "GPS_HOLD") {
            NavigationEngine engine(32.794, 34.9896, false, false);
            NavTickInput tick;
            GpsSample sample;
            sample.lat=32.75; sample.lon=35.24; sample.speed_mps=10; sample.bearing_deg=90;
            tick.gps_samples.push_back(sample);
            auto initial=engine.step(tick);
            tick.gps_samples.clear();
            tick.dt_sec=0.25;
            auto gap=engine.step(tick);
            tick.dt_sec=301;
            auto lost=engine.step(tick);
            sample.lat=32.751; sample.lon=35.241;
            tick.gps_samples.push_back(sample);
            auto resumed=engine.step(tick);
            std::cout << (gap.lat==initial.lat && gap.lon==initial.lon &&
                          gap.distance_km==initial.distance_km)
                      << '|' << (lost.lat==initial.lat && lost.lon==initial.lon &&
                                 lost.distance_km==initial.distance_km)
                      << '|' << (lost.gps_status==NavGpsStatus::NAV_FAIL)
                      << '|' << (resumed.lat==sample.lat && resumed.lon==sample.lon &&
                                 resumed.gps_status==NavGpsStatus::GPS && resumed.distance_km>0.0);
        } else if (p[0] == "RTC") {
            uint8_t r[7]={0,0,0,0,0,0,0};
            char label[6];
            bool midnight=rtc_clock::decode(r,label)==rtc_clock::Status::OK && std::string(label)=="00:00";
            r[5]=0x59; r[6]=0x23;
            bool evening=rtc_clock::decode(r,label)==rtc_clock::Status::OK && std::string(label)=="23:59";
            r[0]=0x02; r[6]=0x32;
            bool noon=rtc_clock::decode(r,label)==rtc_clock::Status::OK && std::string(label)=="12:59";
            r[5]=0x60;
            bool invalid=rtc_clock::decode(r,label)==rtc_clock::Status::INVALID_DATA && std::string(label)=="--:--";
            r[0]=0x20;
            bool stopped=rtc_clock::decode(r,label)==rtc_clock::Status::STOPPED && std::string(label)=="--:--";
            r[0]=0; r[4]=0x80;
            bool oscillator=rtc_clock::decode(r,label)==rtc_clock::Status::OSCILLATOR_STOPPED;
            std::cout << midnight << '|' << evening << '|' << noon << '|' << invalid << '|'
                      << stopped << '|' << oscillator;
        } else if (p[0] == "UI") {
            using namespace nav_ui;
            std::cout << (menuAction(16,98)==Action::NAVIGATION)
                      << '|' << (menuAction(191,98)==Action::BATTERY)
                      << '|' << (menuAction(28,381)==Action::BRIGHTNESS_DOWN)
                      << '|' << (menuAction(165,414)==Action::BRIGHTNESS_UP)
                      << '|' << (menuAction(191,268)==Action::SETTINGS_NO_OP)
                      << '|' << (menuAction(0,0)==Action::NONE)
                      << '|' << (navigationAction(345,28)==Action::PAGE_STATS)
                      << '|' << (navigationAction(54,430)==Action::RECENTER)
                      << '|' << (navigationAction(358,245)==Action::ZOOM_OUT)
                      << '|' << (navigationAction(56,6)==Action::SETTINGS_NO_OP);
        } else if (p[0] == "RTC_EPOCH") {
            uint8_t r[11]={0,0,0,0,0x56,0x34,0x12,0x20,0,0x12,0x26};
            double epoch=0;
            bool ok=rtc_clock::decodeEpoch(r,120,epoch)==rtc_clock::Status::OK;
            r[7]=0x32;
            bool bad=rtc_clock::decodeEpoch(r,120,epoch)==rtc_clock::Status::INVALID_DATA;
            std::cout << ok << '|' << epoch << '|' << bad;
        } else if (p[0] == "RTC_SYNC") {
            double epoch=0; utc_time::epoch(2026,12,31,23,59,59,epoch);
            uint8_t encoded[7];
            bool encoded_ok=rtc_clock::encodeEpoch(epoch,120,false,encoded);
            uint8_t rtc[11]={0,0,0,0,0,0,0,0,0,0,0};
            auto write=[&](uint8_t start, const uint8_t* bytes, size_t count) {
                for (size_t i=0; i<count; ++i) rtc[start+i]=bytes[i];
                return true;
            };
            rtc[4]=0x80;
            bool os=rtc_clock::decodeEpoch(rtc,120,epoch)==rtc_clock::Status::OSCILLATOR_STOPPED;
            double target=0; utc_time::epoch(2026,12,31,23,59,59,target);
            bool written=rtc_clock::writeTime(rtc[0],encoded,write);
            double decoded=0;
            bool roundtrip=rtc_clock::decodeEpoch(rtc,120,decoded)==rtc_clock::Status::OK && decoded==target;
            bool rollover=rtc[6]==0x01 && rtc[7]==0x01 && rtc[9]==0x01 && rtc[10]==0x27;
            bool twelve=rtc_clock::encodeEpoch(target,120,true,encoded) &&
                rtc_clock::writeTime(0x02,encoded,write) &&
                rtc_clock::decodeEpoch(rtc,120,decoded)==rtc_clock::Status::OK && decoded==target;
            uint8_t failed[11]={0,0,0,0,0,0,0,0,0,0,0};
            int calls=0;
            auto failData=[&](uint8_t start, const uint8_t* bytes, size_t count) {
                ++calls;
                if (start==0x04) return false;
                for (size_t i=0; i<count; ++i) failed[start+i]=bytes[i];
                return true;
            };
            bool stopped_on_failure=!rtc_clock::writeTime(0,encoded,failData) &&
                calls==2 && (failed[0]&0x20)!=0;
            rtc_clock::SyncGuard g;
            bool initial=g.accept(target) && g.due(0);
            g.attempted(0);
            bool retry=!g.due(29999) && g.due(30000);
            g.attempted(30000); g.succeeded();
            bool limit=!g.due(329999) && g.due(330000);
            g.clockInvalid();
            bool invalid_retry=!g.due(59999) && g.due(60000);
            bool rejects=!g.accept(target-1) && !g.accept(NAN) && !g.accept(0) &&
                rtc_clock::wouldRegress(target,rtc_clock::Status::OK,target+1) &&
                !rtc_clock::wouldRegress(target,rtc_clock::Status::OSCILLATOR_STOPPED,target+1);
            g.fix(86399,1000);
            bool matches=g.zdaMatchesFix(target,1000) && g.zdaMatchesFix(target+2,3000) &&
                !g.zdaMatchesFix(target+10,1000) && !g.zdaMatchesFix(target+4,5001);
            g.noFix(); matches=matches && !g.zdaMatchesFix(target,1000);
            uint8_t retained[11];
            for (int i=0; i<11; ++i) retained[i]=rtc[i];
            rtc_clock::SyncGuard rebooted;
            bool retained_ok=rtc_clock::decodeEpoch(retained,120,decoded)==rtc_clock::Status::OK &&
                decoded==target && rebooted.accept(target-10) &&
                rtc_clock::wouldRegress(target-10,rtc_clock::Status::OK,decoded);
            retained[4] |= 0x80;
            bool drained=rtc_clock::decodeEpoch(retained,120,decoded)==rtc_clock::Status::OSCILLATOR_STOPPED;
            auto restore=[&](uint8_t start, const uint8_t* bytes, size_t count) {
                for (size_t i=0; i<count; ++i) retained[start+i]=bytes[i];
                return true;
            };
            drained=drained && rtc_clock::writeTime(retained[0],encoded,restore) &&
                rtc_clock::decodeEpoch(retained,120,decoded)==rtc_clock::Status::OK && decoded==target;
            std::cout << encoded_ok << '|' << os << '|' << written << '|' << roundtrip << '|'
                      << rollover << '|' << twelve << '|' << stopped_on_failure << '|'
                      << initial << '|' << retry << '|' << limit << '|' << rejects << '|' << matches
                      << '|' << retained_ok << '|' << drained << '|' << invalid_retry;
        } else if (p[0] == "NMEA_TIME") {
            std::string packet;
            for (size_t i=1; i<p.size(); ++i) packet += p[i] + "\r\n";
            UdpIngress ingress(UdpIngressMode::RAW_GPS_FOR_CORE);
            UdpIngressResult result; std::string error;
            bool ok=ingress.parse(packet,7,42,result,error);
            std::cout << ok << '|' << bool(result.gps_sample) << '|'
                      << (result.gps_sample && result.gps_sample->valid) << '|'
                      << (result.gps_sample ? result.gps_sample->utc_seconds_of_day.value_or(-1) : -1) << '|'
                      << (result.gps_sample ? result.gps_sample->utc_epoch_sec.value_or(-1) : -1) << '|'
                      << result.zda_utc_epoch_sec.value_or(-1) << '|' << error;
        } else if (p[0] == "NMEA_EXT") {
            std::string packet;
            for (size_t i=1; i<p.size(); ++i) packet += p[i] + "\r\n";
            UdpIngress ingress(UdpIngressMode::RAW_GPS_FOR_CORE);
            UdpIngressResult result; std::string error;
            bool ok=ingress.parse(packet,7,42,result,error);
            std::cout << ok << '|' << bool(result.gps_sample);
            if (result.gps_sample) {
                const auto& g=*result.gps_sample;
                std::cout << '|' << g.valid << '|' << g.lat << '|' << g.lon
                          << '|' << g.alt_m << '|' << g.altitude_available
                          << '|' << g.fix_quality.value_or(-1) << '|' << g.satellites.value_or(-1)
                          << '|' << g.hdop.value_or(-1) << '|' << g.geoid_sep_m.value_or(-999)
                          << '|' << g.utc_epoch_sec.value_or(-1) << '|' << result.has_fix;
            }
        } else if (p[0] == "STATS_RENDER") {
            core::RenderSnapshot snapshot;
            snapshot.distance_km=6.4; snapshot.speed_kmh=num(p[1]); snapshot.elev_gain_m=288;
            if (p[2]!="none") snapshot.elevation_m=num(p[2]);
            snapshot.clock_hhmm="05:47"; snapshot.rec_state="RECORDING";
            snapshot.recording_elapsed_sec=694;
            StatsCanvas canvas; nav_stats::draw(canvas,snapshot);
            for (const auto& r:canvas.rectangles)
                std::cout << "R," << r.x << ',' << r.y << ',' << r.w << ',' << r.h << ',' << r.color << '|';
            for (const auto& r:canvas.outlines)
                std::cout << "O," << r.x << ',' << r.y << ',' << r.w << ',' << r.h << ',' << r.color << '|';
            for (const auto& c:canvas.circles)
                std::cout << "C," << c.x << ',' << c.y << ',' << c.r << ',' << c.color << '|';
            for (const auto& t:canvas.texts)
                std::cout << "T," << t.x << ',' << t.y << ',' << t.size << ',' << t.color << ',' << t.value << '|';
        } else if (p[0] == "PAGE_DOTS") {
            StatsCanvas canvas; nav_stats::drawPageDots(canvas,p[1]);
            for (const auto& c:canvas.circles)
                std::cout << "C," << c.x << ',' << c.y << ',' << c.r << ',' << c.color << '|';
        } else if (p[0] == "HYBRID_ELEVATION") {
            UdpIngress ingress(UdpIngressMode::HYBRID_SNAPSHOT);
            UdpIngressResult result; std::string error;
            const bool ok=ingress.parse(p[1],0,0,result,error);
            std::cout << ok;
            if (ok) {
                std::cout << '|';
                if (result.snapshot->elevation_m) std::cout << *result.snapshot->elevation_m;
                else std::cout << "none";
            }
        } else if (p[0] == "ELEVATION_VALIDATE") {
            NavSolution sample,clean; std::string error;
            const bool missing=validate_nav_solution(sample,clean,error) && !clean.elevation_m;
            sample.elevation_m=-12.5;
            const bool negative=validate_nav_solution(sample,clean,error) && clean.elevation_m==sample.elevation_m;
            sample.elevation_m=std::numeric_limits<double>::quiet_NaN();
            const bool nan=!validate_nav_solution(sample,clean,error);
            sample.elevation_m=std::numeric_limits<double>::infinity();
            const bool inf=!validate_nav_solution(sample,clean,error);
            NavigationEngine engine;
            const bool initial=!engine.last_solution.elevation_m;
            const bool saved=engine.set_last_known_pos(32,35,123.5).elevation_m==123.5;
            StepScheduler scheduler;
            RoutePoint point; point.lat=32; point.lon=35; point.alt_m=-12.5;
            const auto scheduled=scheduler.run_step(1,1,false,false,{point});
            const bool snapshot=scheduled.solution.elevation_m==point.alt_m &&
                                scheduled.snapshot.elevation_m==point.alt_m;
            std::cout << missing << '|' << negative << '|' << nan << '|' << inf << '|' << initial
                      << '|' << saved << '|' << snapshot;
        } else if (p[0] == "METRICS_SEQUENCE") {
            UdpIngress ingress(UdpIngressMode::RAW_GPS_FOR_CORE);
            UdpIngressResult result; std::string error;
            NavigationEngine engine(32.794,34.9896,false,false);
            NavTickInput tick;
            for (size_t i=1; i+1<p.size(); i+=2) {
                tick.dt_sec=num(p[i]);
                tick.sim_time_sec+=tick.dt_sec;
                tick.gps_samples.clear();
                tick.gps_fix_lost=p[i+1]=="NOFIX";
                tick.speed_elapsed_sec = p[i+1]=="STALL" ? std::optional<double>(3.1) : std::nullopt;
                int speedAvailable=-1;
                if (p[i+1]!="EMPTY" && p[i+1]!="NOFIX" && p[i+1]!="STALL") {
                    std::string datagram=p[i+1];
                    std::replace(datagram.begin(),datagram.end(),'~','\n');
                    if (!ingress.parse(datagram,static_cast<int>(i),tick.sim_time_sec,result,error) ||
                        !result.gps_sample || !result.gps_sample->valid) {
                        std::cout << "ERROR";
                        break;
                    }
                    tick.gps_samples.push_back(*result.gps_sample);
                    speedAvailable=result.gps_sample->speed_available;
                }
                const auto solution=engine.step(tick);
                if (i>1) std::cout << '|';
                std::cout << solution.speed_kmh << ',';
                if (solution.elevation_m) std::cout << *solution.elevation_m;
                else std::cout << "none";
                std::cout << ',' << solution.elev_gain_m << ',' << speedAvailable;
            }
        } else if (p[0] == "NMEA_BEARING") {
            std::string packet;
            for (size_t i=1; i<p.size(); ++i) packet += p[i] + "\r\n";
            UdpIngress ingress(UdpIngressMode::RAW_GPS_FOR_CORE);
            UdpIngressResult result; std::string error;
            const bool ok=ingress.parse(packet,1,1,result,error);
            std::cout << ok << '|' << bool(result.gps_sample) << '|'
                      << (result.gps_sample && result.gps_sample->bearing_valid);
        } else if (p[0] == "HEADING_BOUNDARY") {
            NavigationEngine engine;
            NavTickInput tick;
            tick.map_orientation=p[1]=="HEAD_UP" ? MapOrientation::HEAD_UP : MapOrientation::NORTH_UP;
            GpsSample sample;
            sample.speed_mps=1; sample.bearing_deg=90;
            tick.gps_samples={sample};
            const auto first=engine.step(tick).heading_deg;
            sample.bearing_deg=0; sample.speed_mps=0;
            tick.gps_samples={sample};
            const auto stopped=engine.step(tick).heading_deg;
            sample.speed_mps=2.99/3.6;
            tick.gps_samples={sample};
            const auto slow=engine.step(tick).heading_deg;
            sample.speed_mps=3.0/3.6; sample.bearing_valid=false;
            tick.gps_samples={sample};
            const auto missing=engine.step(tick).heading_deg;
            sample.bearing_valid=true;
            tick.gps_samples={sample};
            const auto boundary=engine.step(tick).heading_deg;
            std::cout << first << '|' << stopped << '|' << slow << '|'
                      << missing << '|' << boundary;
        } else if (p[0] == "HEADING_SEQUENCE") {
            UdpIngress ingress(UdpIngressMode::RAW_GPS_FOR_CORE);
            UdpIngressResult result; std::string error;
            NavigationEngine engine;
            diagnostic::RawBearingMonitor monitor;
            NavTickInput tick;
            for (size_t i=1; i<p.size(); ++i) {
                if (!ingress.parse(p[i],static_cast<int>(i),static_cast<double>(i),result,error) ||
                    !result.gps_sample || !result.gps_sample->valid) {
                    std::cout << "ERROR";
                    break;
                }
                const auto& sample=*result.gps_sample;
                const bool jump=monitor.update(sample.bearing_valid,sample.bearing_deg,
                                               sample.speed_mps*3.6,static_cast<uint32_t>(i*500));
                tick.gps_samples={sample};
                const auto solution=engine.step(tick);
                if (i>1) std::cout << '|';
                std::cout << sample.bearing_valid << ',' << solution.heading_deg << ',' << jump;
            }
        } else if (p[0] == "NMEA_GAIN") {
            UdpIngress ingress(UdpIngressMode::RAW_GPS_FOR_CORE);
            UdpIngressResult result; std::string error;
            NavigationEngine engine;
            NavTickInput tick;
            bool ok=true;
            for (size_t i=1; i<p.size(); ++i) {
                if (!ingress.parse(p[i],static_cast<int>(i),static_cast<double>(i),result,error) ||
                    !result.gps_sample || !result.gps_sample->valid) {
                    ok=false;
                    break;
                }
                tick.gps_samples={*result.gps_sample};
                engine.step(tick);
            }
            std::cout << ok << '|' << engine.last_solution.elev_gain_m;
        } else if (p[0] == "GPX_GUARD") {
            std::FILE* file=std::tmpfile();
            nav_recording::GpxWriter writer(syncOk);
            bool begin=file && writer.begin(duplicateFile(file), 0x0123456789abcdefULL);
            bool first=writer.append({32,35,100,1797770096.25});
            bool duplicate=!writer.append({32,35,101,1797770096.25});
            bool backwards=!writer.append({32,35,101,1797770095});
            bool invalid=!writer.append({NAN,35,101,1797770097});
            bool next=writer.append({32,35,101,1797770096.75});
            bool finished=writer.finish();
            if (file) std::fclose(file);
            std::cout << begin << '|' << first << '|' << duplicate << '|' << backwards
                      << '|' << invalid << '|' << next << '|' << finished;
        } else if (p[0] == "GPX_HEX") {
            std::FILE* file=std::tmpfile();
            nav_recording::GpxWriter writer(syncOk);
            if (!file || !writer.begin(duplicateFile(file), 0x0123456789abcdefULL) || !writer.append({32.75,35.24,100,1797770096}) ||
                !writer.append({-32.5,-35.5,102,1797770096.5}) || !writer.finish() ||
                std::fseek(file,0,SEEK_SET)!=0) {
                std::cout << "ERROR";
            } else {
                int ch;
                while ((ch=std::fgetc(file))!=EOF)
                    std::cout << std::hex << std::setw(2) << std::setfill('0') << ch;
                std::cout << std::dec;
            }
            writer.close();
            if (file) std::fclose(file);
        } else if (p[0] == "GPX_ERRORS") {
            std::FILE* file=std::tmpfile();
            nav_recording::GpxWriter writer(syncFailure);
            bool opened=file && writer.begin(duplicateFile(file), 0x0123456789abcdefULL);
            bool first=opened && writer.append({32,35,100,100});
            bool duplicate=first && !writer.append({32,35,100,100}) &&
                std::string(writer.errorMessage())=="non-monotonic GPX timestamp";
            bool synced=first && !writer.finish() &&
                std::string(writer.errorMessage())=="GPX sync failed";
            if (file) std::fclose(file);
            bool invalid=!writer.begin(-1, 0x0123456789abcdefULL) &&
                std::string(writer.errorMessage())=="invalid GPX file descriptor";
            std::cout << opened << '|' << duplicate << '|' << synced << '|' << invalid;
        } else if (p[0] == "ORPHAN") {
            // ORPHAN|rtc_epoch_at_0ms|now_ms|datagram|... mirrors the firmware recording order.
            using namespace nav_recording;
            UdpIngress ingress(UdpIngressMode::RAW_GPS_FOR_CORE);
            RmcDateCache cache;
            Track track(std::realloc,std::free);
            for (size_t i=2; i+1<p.size(); i+=2) {
                const uint32_t now=static_cast<uint32_t>(num(p[i]));
                UdpIngressResult r; std::string error;
                if (!ingress.parse(p[i+1],1,0,r,error) || !r.gps_sample) { std::cout << "X|"; continue; }
                const auto& fix=*r.gps_sample;
                if (fix.utc_epoch_sec) cache.remember(*fix.utc_epoch_sec,now);
                DateOrigin origin;
                const auto utc=resolveUtc(fix,cache,now,origin);
                const double epoch=utc ? *utc : std::floor(num(p[1])+now/1000.0);
                const TrackPoint point{fix.lat,fix.lon,
                    fix.altitude_available ? fix.alt_m : std::numeric_limits<double>::quiet_NaN(), epoch};
                const auto verdict=diagnostic::timestampCheck(true,epoch,track.size()!=0,
                    track.size() ? track[track.size()-1].utc_epoch_sec : 0);
                char result='E';
                if (track.mergeCompanion(point,origin)) result='M';
                else if (verdict==diagnostic::TimestampCheck::NONE && track.reservePoint()) {
                    track.appendReserved(point,origin); result='A';
                }
                std::cout << result << static_cast<int>(origin) << ':' << std::llround(epoch*1000) << '|';
            }
            std::cout << track.size() << '|' << std::llround(track.elevationGainM());
        } else if (p[0] == "TRACK_STATS") {
            nav_recording::Track path(std::realloc,std::free);
            auto add = [&path](double lat, double alt) {
                if (!path.reservePoint()) return false;
                path.appendReserved({lat, 35, alt, 100});
                return true;
            };
            bool added=add(32,100) && add(32.001,NAN) && add(32.002,110) && add(32.003,105);
            const double expected=core::haversine_distance_m(32,35,32.003,35)/1000.0;
            bool totals=std::abs(path.distanceKm()-expected)<1e-9 && path.elevationGainM()==10;
            path.clear();
            bool stopped=path.size()==0 && path.distanceKm()==0 && path.elevationGainM()==0;
            bool restarted=add(33,200) && path.distanceKm()==0 && path.elevationGainM()==0;
            restarted=restarted && add(33.001,201) && path.elevationGainM()==1;
            path.clear();
            restarted=restarted && add(34,300) && path.distanceKm()==0 && path.elevationGainM()==0;
            std::cout << added << '|' << totals << '|' << stopped << '|' << restarted;
        } else if (p[0] == "TRACK") {
            using namespace nav_recording;
            Track path(std::realloc,std::free);
            bool storage=true;
            for (int i=0; i<130; ++i) {
                if (!path.reservePoint()) { storage=false; break; }
                path.appendReserved({32.75,35.24+i*0.00001});
            }
            storage=storage && path.size()==130 && path[0].lat==32.75 &&
                std::abs(path[129].lon-35.24129)<1e-10;
            path.clear();
            bool cleared=path.size()==0 && path.reservePoint();
            Track failed(noMemory,std::free);
            bool allocation=!failed.reservePoint() && failed.size()==0;
            NavigationStateMachine recording;
            recording.update(1);
            recording.transition_to(SystemState::NAV_RECORDING);
            bool idle=!acceptsFix(recording);
            recording.toggle_record_or_pause();
            bool active=acceptsFix(recording);
            recording.toggle_record_or_pause();
            bool paused=!acceptsFix(recording);
            recording.toggle_record_or_pause();
            bool resumed=acceptsFix(recording);
            recording.transition_to(SystemState::MAIN_MENU);
            bool menu=!acceptsFix(recording);
            RenderSnapshot s;
            s.lat=32.75; s.lon=35.24; s.zoom=14; s.map_orientation="HEAD_UP"; s.heading_deg=90;
            auto g=hybrid_map::geometry(s);
            auto rider=hybrid_map::positionOnScreen(s,g);
            auto track=projectPoint({s.lat,s.lon},s.zoom,g);
            bool projection=std::abs(rider.x-track.x)<1e-8 && std::abs(rider.y-track.y)<1e-8;
            auto east=projectPoint({s.lat,s.lon+0.001},s.zoom,g);
            bool rotation=east.y<track.y;
            hybrid_map::Point a{-20,100}, b{400,100};
            bool crossing=clipLine(a,b) && std::abs(a.x)<1e-9 &&
                std::abs(b.x-367)<1e-9;
            a={-20,-10}; b={-10,-20};
            bool outside=!clipLine(a,b);
            std::FILE* file=std::tmpfile();
            GpxWriter writer(syncOk);
            bool gpx=file && writer.begin(duplicateFile(file), 0x0123456789abcdefULL) && writer.append({32.75,35.24,100,1797770096}) &&
                writer.append({-32.5,-35.5,102,1797770096.5}) && writer.finish();
            std::string xml;
            if (gpx && std::fseek(file,0,SEEK_SET)==0) {
                char buffer[512];
                size_t n;
                while ((n=std::fread(buffer,1,sizeof(buffer),file))!=0) xml.append(buffer,n);
            }
            bool contents=xml.find("<trkpt lat=\"32.7500000\" lon=\"35.2400000\"><ele>100.0</ele>")!=std::string::npos &&
                xml.find("<trkpt lat=\"-32.5000000\" lon=\"-35.5000000\"><ele>102.0</ele>")!=std::string::npos &&
                xml.find("</trkseg></trk>")!=std::string::npos &&
                xml.find("</gpx>")!=std::string::npos;
            bool closed=writer.close();
            if (file) std::fclose(file);
            std::FILE* bad=std::tmpfile();
            GpxWriter broken(syncFailure);
            bool failure=bad && broken.begin(duplicateFile(bad), 0x0123456789abcdefULL) &&
                broken.append({32.75,35.24,100,1797770096}) && !broken.finish();
            broken.close();
            if (bad) std::fclose(bad);
            std::cout << storage << '|' << cleared << '|' << allocation << '|' << projection
                      << '|' << rotation << '|' << crossing << '|' << outside << '|'
                      << gpx << '|' << contents << '|' << closed << '|' << failure
                      << '|' << idle << '|' << active << '|' << paused << '|'
                      << resumed << '|' << menu;
        } else if (p[0] == "BUTTON") {
            using namespace nav_ui;
            NavigationStateMachine fsm;
            fsm.update(1);
            ButtonControls controls;
            std::string selection="NAVIGATION";
            controls.update(Button::BOTTOM,true,0,fsm,selection);
            controls.update(Button::BOTTOM,false,100,fsm,selection);
            bool select=selection=="BATTERY" && fsm.state==SystemState::MAIN_MENU;
            selection="NAVIGATION";
            controls.update(Button::TOP,true,200,fsm,selection);
            controls.update(Button::TOP,false,300,fsm,selection);
            bool activate=fsm.state==SystemState::NAV_RECORDING;
            controls.update(Button::TOP,true,400,fsm,selection);
            controls.update(Button::TOP,false,500,fsm,selection);
            bool record=fsm.nav_substate==NavSubState::RECORDING;
            controls.update(Button::TOP,true,600,fsm,selection);
            controls.update(Button::TOP,false,700,fsm,selection);
            bool pause=fsm.nav_substate==NavSubState::PAUSED;
            controls.update(Button::TOP,true,800,fsm,selection);
            controls.update(Button::TOP,true,1800,fsm,selection);
            controls.update(Button::TOP,false,1850,fsm,selection);
            bool stop=fsm.nav_substate==NavSubState::IDLE_NAV && fsm.session_counter==2;
            controls.update(Button::BOTTOM,true,2000,fsm,selection);
            controls.update(Button::BOTTOM,true,3500,fsm,selection);
            bool menu=fsm.state==SystemState::MAIN_MENU;
            controls.update(Button::BOTTOM,true,6000,fsm,selection);
            controls.update(Button::BOTTOM,false,6100,fsm,selection);
            bool off=fsm.state==SystemState::POWER_OFF;
            controls.update(Button::BOTTOM,true,7000,fsm,selection);
            controls.update(Button::BOTTOM,true,11000,fsm,selection);
            controls.update(Button::BOTTOM,false,11100,fsm,selection);
            bool wake=fsm.state==SystemState::POWER_ON && fsm.boot_elapsed_sec==0;
            fsm.update(1);
            fsm.transition_to(SystemState::NAV_RECORDING);
            controls.update(Button::TOP,true,12000,fsm,selection);
            controls.update(Button::TOP,false,12049,fsm,selection);
            bool too_short=fsm.nav_substate==NavSubState::IDLE_NAV;
            controls.update(Button::TOP,true,12100,fsm,selection);
            controls.update(Button::TOP,false,12600,fsm,selection);
            bool gap=fsm.nav_substate==NavSubState::IDLE_NAV;
            controls.update(Button::BOTTOM,true,13000,fsm,selection);
            controls.update(Button::BOTTOM,true,17000,fsm,selection);
            bool skipped_stage=fsm.state==SystemState::POWER_OFF &&
                fsm.prev_state==SystemState::NAV_RECORDING;
            std::cout << select << '|' << activate << '|' << record << '|' << pause << '|'
                      << stop << '|' << menu << '|' << off << '|' << wake << '|'
                      << too_short << '|' << gap << '|' << skipped_stage;
        } else if (p[0] == "CENTER") {
            using namespace nav_ui;
            NavigationStateMachine fsm;
            fsm.update(1);
            fsm.transition_to(SystemState::NAV_RECORDING);
            std::string selection="NAVIGATION", page="MAP";
            bool north=handleTap(fsm,selection,page,50,390)==TapResult::HANDLED &&
                fsm.map_orientation==MapOrientation::NORTH_UP;
            const std::vector<double> pan{20,-10};
            fsm.handle_event("PAN",&pan);
            bool centered=handleTap(fsm,selection,page,50,390)==TapResult::HANDLED &&
                !fsm.pan_active && fsm.pan_offset_px[0]==0 && fsm.pan_offset_px[1]==0 &&
                fsm.map_orientation==MapOrientation::NORTH_UP;
            bool head=handleTap(fsm,selection,page,50,390)==TapResult::HANDLED &&
                fsm.map_orientation==MapOrientation::HEAD_UP;
            std::cout << north << '|' << centered << '|' << head;
        } else if (p[0] == "BOOT") {
            StepScheduler scheduler;
            std::vector<RoutePoint> route(1);
            auto a=scheduler.run_step(1,1,false,false,route);
            bool menu=scheduler.state_machine.state==SystemState::MAIN_MENU && a.snapshot.state=="MAIN_MENU";
            bool start=scheduler.state_machine.transition_to(SystemState::NAV_RECORDING);
            scheduler.state_machine.handle_event("CYCLE_RECORDING");
            auto b=scheduler.run_step(2,3,false,false,route);
            bool to_menu=scheduler.state_machine.transition_to(SystemState::MAIN_MENU);
            scheduler.state_machine.update(10);
            bool resume=scheduler.state_machine.transition_to(SystemState::NAV_RECORDING) &&
                scheduler.state_machine.nav_substate==NavSubState::RECORDING &&
                scheduler.state_machine.recording_elapsed_sec==2;
            scheduler.state_machine.handle_event("CYCLE_RECORDING");
            auto c=scheduler.run_step(1,4,false,false,route);
            std::cout << menu << '|' << start << '|' << (b.snapshot.recording_elapsed_sec==2)
                      << '|' << (c.snapshot.recording_elapsed_sec==2) << '|' << to_menu << '|' << resume;
        } else if (p[0] == "FLOW") {
            using namespace nav_ui;
            NavigationStateMachine fsm;
            fsm.update(1);
            std::string selection="NAVIGATION", page="MAP";
            bool settings=handleTap(fsm,selection,page,200,300)==TapResult::SETTINGS_NO_OP &&
                fsm.state==SystemState::MAIN_MENU && selection=="NAVIGATION";
            bool brightness=handleTap(fsm,selection,page,28,381)==TapResult::HANDLED &&
                fsm.brightness_pct==80 && selection=="BRIGHTNESS";
            bool start=handleTap(fsm,selection,page,16,98)==TapResult::HANDLED &&
                fsm.state==SystemState::NAV_RECORDING;
            bool map_settings=handleTap(fsm,selection,page,56,6)==TapResult::SETTINGS_NO_OP &&
                fsm.state==SystemState::NAV_RECORDING && page=="MAP";
            bool stats=handleTap(fsm,selection,page,345,28)==TapResult::HANDLED && page=="STATS";
            bool map=handleTap(fsm,selection,page,345,15)==TapResult::HANDLED && page=="MAP";
            bool recording=handleTap(fsm,selection,page,310,387)==TapResult::HANDLED &&
                fsm.nav_substate==NavSubState::RECORDING;
            std::cout << settings << '|' << brightness << '|' << start << '|' << map_settings
                      << '|' << stats << '|' << map << '|' << recording;
        } else if (p[0] == "NEW") {
            UdpIngress ingress(UdpIngressMode::HYBRID_SNAPSHOT);
            UdpIngressResult result; std::string error;
            bool ok=ingress.parse(p[1],0,0,result,error);
            std::cout << ok;
            if (ok) {
                const auto& a=*result.snapshot;
                std::cout << '|' << a.page << '|' << a.recording_elapsed_sec << '|' << a.clock_hhmm
                          << '|' << a.power_level << '|' << a.main_menu_selection << '|'
                          << result.sim_time_sec << '|' << bool(result.scenario);
                if (result.scenario) std::cout << '|' << result.scenario->id << '|'
                                               << result.scenario->status << '|'
                                               << result.scenario->first_seq << '|'
                                               << result.scenario->change << '|'
                                               << result.scenario->start_ms << '|'
                                               << result.scenario->change_ms << '|'
                                               << result.scenario->sent_ms;
            }
        } else if (p[0] == "T") {
            NavTickInput t, clean;
            t.dt_sec=num(p[1]); t.sim_time_sec=num(p[2]); t.zoom_level=num(p[3]);
            t.pan_offset_px={{num(p[4]),num(p[5])}};
            t.map_orientation=p[6]=="HEAD_UP" ? MapOrientation::HEAD_UP :
                p[6]=="NORTH_UP" ? MapOrientation::NORTH_UP : static_cast<MapOrientation>(9);
            t.pan_active=p[7]=="1";
            GpsSample good; good.source="UDP"; good.bearing_deg=-15;
            t.gps_samples={good, good}; t.gps_samples[1].valid=false;
            std::size_t rejected=0; std::string error;
            bool ok=validate_nav_tick_input(t,clean,rejected,error);
            std::cout << ok;
            if (ok) std::cout << '|' << clean.zoom_level << '|' << rejected << '|'
                              << clean.gps_samples[0].bearing_deg;
        } else if (p[0] == "S") {
            NavSolution t, clean; std::string error;
            t.heading_deg=num(p[1]); t.lat=num(p[2]); t.gps_lost_sec=num(p[3]);
            t.gps_status=p[4]=="GPS" ? NavGpsStatus::GPS : p[4]=="IMU" ?
                NavGpsStatus::IMU : p[4]=="NAV_FAIL" ? NavGpsStatus::NAV_FAIL : static_cast<NavGpsStatus>(9);
            bool ok=validate_nav_solution(t,clean,error);
            std::cout << ok;
            if (ok) std::cout << '|' << clean.heading_deg;
        } else if (p[0] == "Z") {
            int zoom = -1;
            bool ok = clamp_zoom(num(p[1]), zoom);
            std::cout << ok;
            if (ok) std::cout << '|' << zoom << '|' << clamp_zoom(zoom);
        } else if (p[0] == "K") {
            NavSolution t, clean; std::string error;
            for (int i=0; i<std::stoi(p[1]); ++i) t.active_tiles.emplace_back(3,i,0);
            if (p[2]=="1" && t.active_tiles.size()>1) t.active_tiles.back()=t.active_tiles.front();
            NavSolutionGuard guard;
            auto first=guard.accept_or_fallback(NavSolution{});
            bool ok=validate_nav_solution(t,clean,error);
            auto result=guard.accept_or_fallback(t);
            std::cout << ok << '|' << (ok || !error.empty()) << '|' << bool(first)
                      << '|' << bool(result) << '|' << guard.fault_count;
        } else if (p[0] == "Q") {
            StepScheduler scheduler;
            scheduler.set_map_orientation(MapOrientation::NORTH_UP);
            bool immediate=scheduler.navigation_engine.map_orientation==MapOrientation::NORTH_UP;
            scheduler.state_machine.update(1);
            scheduler.state_machine.transition_to(SystemState::NAV_RECORDING);
            scheduler.state_machine.apply_touch_pan(12,-7);
            std::vector<RoutePoint> route(1);
            auto a=scheduler.run_step(1,5,true,false,route);
            bool first=scheduler.map_orientation==MapOrientation::HEAD_UP &&
                scheduler.navigation_engine.map_orientation==MapOrientation::HEAD_UP &&
                a.snapshot.map_orientation=="HEAD_UP";
            bool fields=a.snapshot.pan_active && a.snapshot.pan_offset_px[0]==12 &&
                a.snapshot.pan_offset_px[1]==-7 && a.snapshot.active_overlay==OverlayType::NONE &&
                a.snapshot.settings_selection==SettingKey::BRIGHTNESS && scheduler.sim_time_sec==5;
            auto b=scheduler.run_step(1,6,true,false,route);
            bool second=scheduler.map_orientation==MapOrientation::NORTH_UP &&
                scheduler.navigation_engine.map_orientation==MapOrientation::NORTH_UP &&
                b.snapshot.map_orientation=="NORTH_UP";
            std::cout << immediate << '|' << first << '|' << fields << '|' << second;
        } else if (p[0] == "G") {
            GpsSample t, clean;
            t.source="UDP"; t.bearing_deg=num(p[1]); t.lat=num(p[2]); t.valid=p[3]=="1";
            bool ok=normalize_gps_sample(t,clean); std::cout << ok;
            if (ok) std::cout << '|' << clean.bearing_deg;
        } else if (p[0] == "F") {
            NavSolution t; t.heading_deg=370;
            NavSolutionGuard guard;
            auto a=guard.accept_or_fallback(t); t.lat=100;
            auto b=guard.accept_or_fallback(t);
            std::cout << bool(a) << '|' << bool(b) << '|' << b->heading_deg << '|' << guard.fault_count;
        } else if (p[0] == "E") {
            NavigationEngine engine;
            NavTickInput t; t.zoom_level=num(p[1]); t.map_orientation=p[2]=="HEAD_UP" ?
                MapOrientation::HEAD_UP : MapOrientation::NORTH_UP;
            t.pan_active=p[3]=="1"; t.pan_offset_px={{num(p[4]),num(p[5])}};
            GpsSample g; g.seq=1; g.lat=32.794; g.lon=34.9896; g.bearing_deg=num(p[6]);
            t.gps_samples={g};
            auto result=engine.step(t);
            std::cout << result.heading_deg;
            for (auto k : result.active_tiles)
                std::cout << '|' << std::get<0>(k) << ',' << std::get<1>(k) << ',' << std::get<2>(k);
        } else if (p[0] == "U") {
            UdpIngress ingress(p[1]=="H" ? UdpIngressMode::HYBRID_SNAPSHOT : UdpIngressMode::RAW_GPS_FOR_CORE);
            UdpIngressResult result; std::string error;
            bool ok=ingress.parse(p[2], 7, 42, result, error);
            std::cout << ok;
            if (ok && result.snapshot) {
                const auto& a=*result.snapshot;
                std::cout << '|' << a.zoom << '|' << a.map_orientation << '|' << a.heading_deg
                          << '|' << a.pan_active << '|' << a.pan_offset_px[0] << '|' << a.pan_offset_px[1]
                          << '|' << int(a.active_overlay) << '|' << int(a.settings_selection)
                          << '|' << a.state << '|' << a.batt_pct << '|' << a.charger_connected
                          << '|' << gps_status_name(a.gps_status) << '|' << a.gps_lost_sec
                          << '|' << a.pos_uncertainty_m << '|' << a.lat << '|' << a.lon
                          << '|' << a.rec_state << '|' << a.distance_km << '|' << a.speed_kmh
                          << '|' << a.elev_gain_m << '|' << a.brightness_pct;
                for (auto k : result.active_tiles)
                    std::cout << '|' << std::get<0>(k) << ',' << std::get<1>(k) << ',' << std::get<2>(k);
            } else if (ok && result.gps_sample) {
                const auto& g=*result.gps_sample;
                std::cout << '|' << g.seq << '|' << g.timestamp_sec << '|' << g.lat << '|' << g.lon
                          << '|' << g.alt_m << '|' << g.speed_mps << '|' << g.bearing_deg
                          << '|' << validate_gps_sample(g);
            }
        } else if (p[0] == "X") {
            auto pixel=hybrid_map::tilePixel(static_cast<float>(num(p[1])),
                                             static_cast<float>(num(p[2])));
            std::cout << pixel.dx << '|' << pixel.dy << '|' << pixel.offset;
        } else if (p[0] == "Y") {
            TileKey center{3,int(num(p[1])),int(num(p[2]))};
            TileKey key{3,int(num(p[3])),int(num(p[4]))};
            auto tile=hybrid_map::resolveTile(key,center,int(num(p[5])),int(num(p[6])),14);
            std::cout << tile.valid << '|' << tile.x << '|' << tile.y;
        } else if (p[0] == "R") {
            RenderSnapshot s;
            s.lat=num(p[1]); s.lon=num(p[2]); s.zoom=int(num(p[3]));
            s.heading_deg=num(p[4]); s.map_orientation=p[5];
            s.pan_active=p[6]=="1"; s.pan_offset_px={{num(p[7]),num(p[8])}};
            auto g=hybrid_map::geometry(s);
            auto point=hybrid_map::positionOnScreen(s,g);
            std::cout << std::lround(point.x) << '|' << std::lround(point.y);
        } else if (p[0] == "P") {
            RenderSnapshot s;
            s.lat=num(p[1]); s.lon=num(p[2]); s.zoom=int(num(p[3]));
            s.heading_deg=num(p[4]); s.map_orientation=p[5];
            s.pan_active=p[6]=="1"; s.pan_offset_px={{num(p[7]),num(p[8])}};
            auto g=hybrid_map::geometry(s);
            std::cout << g.centerX << '|' << g.centerY;
        } else if (p[0] == "V") {
            RenderSnapshot s;
            s.lat=num(p[1]); s.lon=num(p[2]); s.zoom=int(num(p[3]));
            s.heading_deg=num(p[4]); s.map_orientation=p[5];
            s.pan_active=p[6]=="1"; s.pan_offset_px={{num(p[7]),num(p[8])}};
            auto g=hybrid_map::geometry(s);
            std::vector<hybrid_map::CacheKey> selected;
            bool ok=nav_render::select_render_tiles(s,g,selected,16);
            unsigned gaps=0;
            float centerX=static_cast<float>((g.tileX-g.centerX)*hybrid_map::kTileSize);
            float centerY=static_cast<float>((g.tileY-g.centerY)*hybrid_map::kTileSize);
            float dxX=static_cast<float>(g.cosine*g.scale);
            float dxY=static_cast<float>(g.sine*g.scale);
            for (int y=0;y<hybrid_map::kHeight;++y) {
                float sy=static_cast<float>(y-hybrid_map::kHeight/2);
                float rowX=centerX-dxY*sy;
                float rowY=centerY+dxX*sy;
                for (int x=0;x<hybrid_map::kWidth;++x) {
                    float sx=static_cast<float>(x-hybrid_map::kWidth/2);
                    auto pixel=hybrid_map::tilePixel(rowX+dxX*sx,rowY+dxY*sx);
                    int tx=g.centerX+pixel.dx, ty=g.centerY+pixel.dy;
                    if (tx>=0 && ty>=0 && tx<(1<<s.zoom) && ty<(1<<s.zoom) &&
                        std::find(selected.begin(),selected.end(),
                                  hybrid_map::CacheKey{s.zoom,tx,ty})==selected.end()) ++gaps;
                }
            }
            std::cout << ok << '|' << (selected.size()<=16) << '|' << gaps;
        } else if (p[0] == "J") {
            hybrid_map::TileCache<32> cache;
            bool hit=false;
            std::vector<hybrid_map::CacheKey> pinned;
            for (int i=0;i<32;++i) {
                int slot=cache.acquire({14,i,0},pinned,hit);
                if (slot>=0) cache.commit(slot);
            }
            pinned={{14,0,0},{14,32,0}};
            int slot=cache.acquire({14,32,0},pinned,hit);
            std::cout << (slot==1) << '|' << cache.evictions << '|'
                      << cache.pinned_eviction_attempts;
        } else if (p[0] == "I") {
            hybrid_map::TileCache<2> cache;
            bool hit=false;
            std::vector<hybrid_map::CacheKey> pinned;
            int a=cache.acquire({14,0,0},pinned,hit); cache.commit(a);
            int b=cache.acquire({14,1,0},pinned,hit); cache.commit(b);
            cache.acquire({14,0,0},pinned,hit);
            bool hit_promoted=hit;
            pinned={{14,0,0},{14,1,0}};
            int blocked=cache.acquire({14,2,0},pinned,hit);
            pinned.clear();
            int evicted=cache.acquire({14,2,0},pinned,hit);
            std::cout << hit_promoted << '|' << (blocked==-1) << '|'
                      << (evicted==b) << '|' << cache.evictions;
        } else if (p[0] == "C") {
            NavigationStateMachine machine;
            machine.update(1.0);
            bool entered=machine.transition_to(SystemState::NAV_RECORDING);
            std::vector<double> pan={12.0,-8.0};
            bool panned=machine.handle_event("PAN",&pan);
            std::vector<double> zoom={16.0}, bad_zoom={17.0};
            bool zoomed=machine.handle_event("SET_ZOOM_LEVEL",&zoom);
            bool rejected_zoom=!machine.handle_event("SET_ZOOM_LEVEL",&bad_zoom);
            std::vector<double> orientation={0.0};
            bool oriented=machine.handle_event("SET_MAP_ORIENTATION",&orientation);
            bool recentered=machine.handle_event("RECENTER") && !machine.pan_active;
            std::cout << entered << '|' << panned << '|' << zoomed << '|'
                      << rejected_zoom << '|' << oriented << '|' << recentered << '|'
                      << machine.zoom_level << '|'
                      << static_cast<int>(machine.map_orientation);
        } else if (p[0] == "A") {
            int zoom=-1;
            bool accepted=zoom_level_from_test_index(int(num(p[1])),zoom);
            std::cout << accepted << '|' << zoom;
        } else if (p[0] == "N") {
            UdpIngress ingress(UdpIngressMode::HYBRID_SNAPSHOT);
            UdpIngressResult result; std::string error;
            bool ok=ingress.parse(p[1],0,0,result,error);
            std::cout << ok;
            if (ok) {
                std::cout << '|' << bool(result.render_tiles);
                if (result.render_tiles) for (auto key : *result.render_tiles)
                    std::cout << '|' << std::get<0>(key) << ',' << std::get<1>(key) << ',' << std::get<2>(key);
            }
        } else if (p[0] == "M") {
            UdpIngress ingress(UdpIngressMode::HYBRID_SNAPSHOT);
            UdpIngressResult result; std::string error;
            bool ok=ingress.parse(p[1],0,0,result,error);
            std::cout << ok;
            if (ok) std::cout << '|' << result.boot_id << '|' << result.seq
                              << '|' << result.has_fix << '|' << result.active_tiles.size();
        } else if (p[0] == "B") {
            UdpIngress ingress(UdpIngressMode::RAW_GPS_FOR_CORE);
            UdpIngressResult result; std::string error;
            bool ok=ingress.parse(p[1] + "\r\n" + p[2] + "\r\n", 7, 42, result, error);
            std::cout << ok;
            if (ok) std::cout << '|' << result.gps_sample->seq
                << '|' << result.gps_sample->lat << '|' << result.gps_sample->lon
                << '|' << result.gps_sample->alt_m << '|' << result.gps_sample->speed_mps
                << '|' << result.gps_sample->bearing_deg;
        } else if (p[0] == "W") {
            UdpIngress ingress(UdpIngressMode::HYBRID_SNAPSHOT);
            UdpIngressResult r; std::string e;
            bool first=ingress.parse(p[1], 7, 42, r, e) && bool(r.snapshot);
            ingress.set_mode(UdpIngressMode::RAW_GPS_FOR_CORE);
            bool second=ingress.parse(p[2], 7, 42, r, e) && bool(r.gps_sample) && !r.snapshot;
            ingress.set_mode(UdpIngressMode::HYBRID_SNAPSHOT);
            bool rejected=!ingress.parse(p[2], 7, 42, r, e) && !r.snapshot && !r.gps_sample && !e.empty();
            std::cout << first << '|' << second << '|' << rejected;
        }
        std::cout << std::endl;
    }
}
"""


def build_harness(directory):
    source = directory / "harness.cpp"
    source.write_text(HARNESS, encoding="utf-8")
    root = str(ROOT / "cpp_core_parity")
    (directory / "CMakeLists.txt").write_text(
        'cmake_minimum_required(VERSION 3.16)\nproject(check LANGUAGES CXX)\n'
        'set(CMAKE_CXX_STANDARD 17)\n'
        f'file(TO_CMAKE_PATH [[{root}]] CORE)\n'
        'add_executable(check harness.cpp "${CORE}/comm_and_io.cpp" "${CORE}/nav_core.cpp" '
        '"${CORE}/state_machine.cpp" "${CORE}/step_schedular.cpp")\n'
        'target_include_directories(check PRIVATE "${CORE}")\n',
        encoding="utf-8",
    )
    with (directory / "CMakeLists.txt").open("a", encoding="utf-8") as cmake:
        cmake.write(f'target_include_directories(check PRIVATE [[{ROOT / "hw" / "esp32_amoled_v2" / "src" / "hybrid_amoled"}]])\n')
        cmake.write(f'target_include_directories(check PRIVATE [[{ROOT / "hw" / "esp32_amoled_v2" / "src" / "navigation_render"}]])\n')
    subprocess.run(["cmake", "-S", str(directory), "-B", str(directory / "build")],
                   check=True, stdout=subprocess.DEVNULL)
    subprocess.run(["cmake", "--build", str(directory / "build"), "--config", "Release"],
                   check=True, stdout=subprocess.DEVNULL)
    for candidate in (directory / "build" / "Release" / "check.exe",
                      directory / "build" / "check", directory / "build" / "check.exe"):
        if candidate.exists():
            return candidate
    raise RuntimeError("C++ test executable not found")


def run():
    failures = 0
    count = 0
    with tempfile.TemporaryDirectory(prefix="comm_parity_") as tmp:
        exe = build_harness(Path(tmp))
        with subprocess.Popen([str(exe)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              text=True, bufsize=1) as proc:
            def check(label, request, expected):
                nonlocal failures, count
                proc.stdin.write(request + "\n")
                proc.stdin.flush()
                line = proc.stdout.readline()
                if not line:
                    raise RuntimeError(f"C++ harness terminated during {label}")
                actual = line.strip().split("|")
                count += 1
                if actual != [str(item) for item in expected]:
                    failures += 1
                    print(f"FAIL {label}: Python={expected!r}, C++={actual!r}")

            sample = GpsSample("UDP", 0, 0, 0, 0, bearing_deg=-15)
            for dt, sim, zoom, pan, orient, active in [
                (1, 0, 14, (0, 0), "HEAD_UP", False),
                (1, 0, 10, (3, -4), "NORTH_UP", True),
                (1, 0, 17, (0, 0), "HEAD_UP", True),
                (1, 0, 12.5, (0, 0), "HEAD_UP", False),
                (1, 0, 13.5, (0, 0), "NORTH_UP", False),
                (1, 0, 14.5, (0, 0), "HEAD_UP", False),
                (1, 0, 14.4999, (0, 0), "HEAD_UP", False),
                (1, 0, 14.5001, (0, 0), "NORTH_UP", False),
                (0, 0, 14, (0, 0), "HEAD_UP", False),
                (math.nan, 0, 14, (0, 0), "HEAD_UP", False),
                (1, math.inf, 14, (0, 0), "HEAD_UP", False),
                (1, 0, math.nan, (0, 0), "HEAD_UP", False),
                (1, 0, 14, (math.inf, 0), "HEAD_UP", False),
                (1, 0, 14, (0, math.nan), "NORTH_UP", True),
                (1, 0, 14, (0, 0), "BAD", False),
            ]:
                tick = NavTickInput(dt, sim, (sample, GpsSample("UDP", 0, 0, 0, 0, valid=False)),
                                    orient, zoom, pan, active)
                py = validate_nav_tick_input(tick)
                expected = [int(py.valid)]
                if py.valid:
                    expected += [py.tick_input.zoom_level, py.rejected_samples,
                                 int(py.tick_input.gps_samples[0].bearing_deg)]
                request = f"T|{dt}|{sim}|{zoom}|{pan[0]}|{pan[1]}|{orient}|{int(active)}"
                check(request, request, expected)

            for zoom in (10, 11, 12.5, 13.5, 14.4999, 14.5, 14.5001, 15.5, 16, 17,
                         math.inf, math.nan):
                result = validate_nav_tick_input(NavTickInput(1, 0, zoom_level=zoom))
                expected = ([1, result.tick_input.zoom_level, result.tick_input.zoom_level]
                            if result.valid else [0])
                check(f"clamp zoom {zoom}", f"Z|{zoom}", expected)

            for heading, lat, lost, status in [
                (375, 90, 0, "GPS"), (-15, -90, 1, "IMU"),
                (math.inf, 0, 0, "GPS"), (0, math.nan, 0, "GPS"),
                (0, 91, 0, "GPS"), (0, 0, -1, "GPS"), (0, 0, 0, "BAD"),
            ]:
                py = validate_nav_solution(NavSolution(lat, 0, 0, heading, gps_status=status, gps_lost_sec=lost))
                expected = [int(py[0])] + ([int(py[1].heading_deg)] if py[0] else [])
                req = f"S|{heading}|{lat}|{lost}|{status}"
                check(req, req, expected)
            for bearing, lat, valid in [(375, 90, True), (-15, -90, True),
                                        (math.nan, 0, True), (0, 91, True), (0, 0, False)]:
                py = validate_gps_sample(GpsSample("UDP", 0, 0, lat, 0, bearing_deg=bearing, valid=valid))
                expected = [int(py.accepted)] + ([int(py.sample.bearing_deg)] if py.accepted else [])
                req = f"G|{bearing}|{lat}|{int(valid)}"
                check(req, req, expected)
            guard = NavSolutionGuard()
            first = guard.accept_or_fallback(NavSolution(0, 0, 0, 370))
            second = guard.accept_or_fallback(NavSolution(100, 0, 0, 0))
            check("solution fallback", "F", [int(first is not None), int(second is not None),
                                            int(second.heading_deg), guard.fault_count])
            for size, duplicate, accepted in [(0, 0, 1), (5, 0, 1), (6, 0, 0), (2, 1, 0)]:
                check("solution tiles", f"K|{size}|{duplicate}",
                      [accepted, 1, 1, 1, 1 - accepted])
            check("scheduler orientation and snapshot", "Q", [1, 1, 1, 1])
            check("RTC decode and fallback", "RTC", [1, 1, 1, 1, 1, 1])
            check("menu and HUD touch bounds", "UI", [1, 1, 1, 1, 1, 1, 1, 1, 1, 1])
            check("center control orientation and recenter", "CENTER", [1, 1, 1])
            check("button routing and power holds", "BUTTON", [1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1])
            check("recorded trail geometry and GPX", "TRACK", [1] * 16)
            check("recording track totals and reset", "TRACK_STATS", [1] * 4)
            check("GPX failure reasons", "GPX_ERRORS", [1] * 4)

            def sentence(body):
                checksum = 0
                for character in body:
                    checksum ^= ord(character)
                return f"${body}*{checksum:02X}"

            def rmc(when):
                return sentence(f"GPRMC,{when:%H%M%S}.{when.microsecond // 1000:03d},A,"
                                f"3249.3770,N,03509.0660,E,0.00,0.00,{when:%d%m%y},,,A")

            def gga(when, altitude=10):
                return sentence(f"GPGGA,{when:%H%M%S}.{when.microsecond // 1000:03d},"
                                f"3249.3770,N,03509.0660,E,1,08,0.9,{altitude},M,0.0,M,,")

            def ms(when):
                return round(when.timestamp() * 1000)

            def orphan(label, rtc, steps, size, gain):
                request = f"ORPHAN|{rtc.timestamp()}|" + "|".join(
                    f"{now}|{datagram}" for now, datagram, _ in steps)
                check(label, request, [result for *_, result in steps] + [size, gain])

            t0 = datetime(2026, 12, 30, 6, 21, 6, 18000, tzinfo=timezone.utc)
            t1, t2 = t0 + timedelta(milliseconds=999), t0 + timedelta(milliseconds=1982)
            orphan("split RMC/GGA shares one point", t0 + timedelta(hours=15), [
                (0, rmc(t0), f"A1:{ms(t0)}"),
                (4, gga(t0, 10), f"M2:{ms(t0)}"),
                (1000, rmc(t1), f"A1:{ms(t1)}"),
                (1004, gga(t1, 13), f"M2:{ms(t1)}"),
                (2000, gga(t2, 15), f"A2:{ms(t2)}"),
                (2004, rmc(t2), f"M1:{ms(t2)}"),
                (2008, gga(t2, 15), f"E2:{ms(t2)}"),
            ], 3, 5)

            before = datetime(2026, 12, 30, 23, 59, 59, tzinfo=timezone.utc)
            after = before + timedelta(seconds=2)
            orphan("midnight rollover across split datagrams", before + timedelta(hours=15), [
                (0, rmc(before), f"A1:{ms(before)}"),
                (4, gga(before), f"M2:{ms(before)}"),
                (2000, gga(after), f"A2:{ms(after)}"),
                (2004, rmc(after), f"M1:{ms(after)}"),
            ], 2, 0)

            start = datetime(2026, 12, 30, 6, 21, tzinfo=timezone.utc)
            late = start + timedelta(seconds=6)
            orphan("expired RMC cache falls back to RTC", start, [
                (0, rmc(start), f"A1:{ms(start)}"),
                (6000, gga(late), f"A0:{ms(late)}"),
                (6004, rmc(late + timedelta(milliseconds=4)), f"A1:{ms(late) + 4}"),
            ], 3, 0)
            behind = start - timedelta(seconds=100)
            orphan("stale or skewed cache never appends regressed time", behind, [
                (0, rmc(start), f"A1:{ms(start)}"),
                (100, gga(start - timedelta(seconds=60)), f"E0:{ms(behind)}"),
                (6000, gga(late), f"E0:{ms(behind) + 6000}"),
                (7000, rmc(start + timedelta(seconds=7)), f"A1:{ms(start) + 7000}"),
            ], 2, 0)
            proc.stdin.write("GPX_HEX\n")
            proc.stdin.flush()
            xml = ET.fromstring(bytes.fromhex(proc.stdout.readline().strip()))
            points = xml.findall(".//{http://www.topografix.com/GPX/1/1}trkpt")
            count += 1
            if [(p.get("lat"), p.get("lon")) for p in points] != [
                ("32.7500000", "35.2400000"), ("-32.5000000", "-35.5000000")
            ]:
                failures += 1
                print("FAIL GPX document: incorrect recorded points")
            check("boot flow and recording elapsed", "BOOT", [1, 1, 1, 1, 1, 1])
            check("touch actions and settings no-op", "FLOW", [1, 1, 1, 1, 1, 1, 1])
            check("cache skips pinned LRU", "J", [1, 1, 0])
            check("cache all pinned and LRU promotion", "I", [1, 1, 1, 1])
            check("hardware state-machine controls", "C",
                  [1, 1, 1, 1, 1, 1, 16, 1])
            for index in range(-1, 7):
                zoom = 11 + index if 0 <= index <= 5 else -1
                check("hardware zoom index", f"A|{index}",
                      [int(0 <= index <= 5), zoom])
            for lat, lon, zoom, heading, orientation, pan, px, py in [
                (32.750578, 35.243729, 14, 0, "NORTH_UP", 0, 0, 0),
                (32.750578, 35.243729, 14, 73, "HEAD_UP", 0, 0, 0),
                (32.750578, 35.243729, 14, 212, "HEAD_UP", 1, 320, -270),
                (32.750578, 35.243729, 16, 315, "HEAD_UP", 1, -190, 310),
            ]:
                check("firmware viewport tile set",
                      f"V|{lat}|{lon}|{zoom}|{heading}|{orientation}|{pan}|{px}|{py}",
                      [1, 1, 0])
            for x, y, dx, dy, offset in [
                (0, 0, 0, 0, 0), (255, 255, 0, 0, 65535),
                (0, -1, 0, -1, 65280), (0, 256, 0, 1, 0),
                (256, 0, 1, 0, 0), (-1, 0, -1, 0, 255),
                (-1, -1, -1, -1, 65535), (512, 0, 2, 0, 0),
                (0, -257, 0, -2, 65280), (-0.000001, 0, -1, 0, 255),
            ]:
                check("tile pixel lookup", f"X|{x}|{y}", [dx, dy, offset])
            for center, key, osm_center, expected in [
                ((0, 0), (0, 0), (500, 600), (1, 500, 600)),
                ((0, 0), (-1, 0), (500, 600), (1, 499, 600)),
                ((0, 0), (0, -1), (500, 600), (1, 500, 601)),
                ((0, 0), (-1, -1), (500, 600), (1, 499, 601)),
                ((0, 0), (0, 1), (500, 600), (1, 500, 599)),
                ((-2, 3), (-3, 2), (500, 600), (1, 499, 601)),
                ((0, 0), (-1, 0), (0, 600), (0, -1, -1)),
                ((-2147483648, 0), (2147483647, 0), (500, 600), (0, -1, -1)),
            ]:
                check("local to OSM tile", f"Y|{center[0]}|{center[1]}|{key[0]}|{key[1]}|{osm_center[0]}|{osm_center[1]}",
                      list(expected))
            for heading, orient, active, px, py, expected in [
                (0, "NORTH_UP", 0, 100, -50, (184, 224)),
                (45, "HEAD_UP", 0, 100, -50, (184, 224)),
                (0, "NORTH_UP", 1, 100, -50, (284, 174)),
                (90, "HEAD_UP", 1, 100, -50, (84, 274)),
                (45, "HEAD_UP", 1, -70, 30, (214, 294)),
            ]:
                check("GPS position on screen",
                      f"R|32.794|34.9896|14|{heading}|{orient}|{active}|{px}|{py}", list(expected))
            for zoom, heading, orient, active, px, py in [
                (11, 0, "NORTH_UP", False, 0, 0),
                (14, 45, "HEAD_UP", True, 80, -60),
                (14, 45, "NORTH_UP", True, 80, -60),
                (16, 359, "HEAD_UP", True, -190, 125),
            ]:
                lat, lon, _ = nav_core.compute_look_point_from_pan(
                    32.794, 34.9896, (px, py) if active else (0, 0), zoom - 11,
                    368, orient == "HEAD_UP", heading)
                x, y, _, _ = nav_core.resolve_center_tile_and_anchor(lat, lon, zoom)
                check("OSM geometry", f"P|32.794|34.9896|{zoom}|{heading}|{orient}|{int(active)}|{px}|{py}", [x, y])

            for zoom, orient, active, px, py, bearing in [
                (10, "HEAD_UP", True, 220, -140, 90),
                (17, "NORTH_UP", True, -190, 125, 270),
                (14, "HEAD_UP", False, 80, -60, 45),
                (14, "HEAD_UP", True, 80, -60, 45),
                (14, "NORTH_UP", True, 80, -60, 45),
            ]:
                engine = NavigationEngine()
                result = engine.step(NavTickInput(1, 0, (GpsSample("GPX", 1, 0, 32.794, 34.9896,
                                                                 bearing_deg=bearing),),
                                                  MapOrientation(orient), zoom, (px, py), active))
                req = f"E|{zoom}|{orient}|{int(active)}|{px}|{py}|{bearing}"
                proc.stdin.write(req + "\n")
                proc.stdin.flush()
                actual = proc.stdout.readline().strip().split("|")
                count += 1
                expected_tiles = [",".join(map(str, key)) for key in result.active_tiles]
                if not math.isclose(float(actual[0]), result.heading_deg, abs_tol=1e-10) or actual[1:] != expected_tiles:
                    failures += 1
                    print(f"FAIL tiles {req}: Python={result.heading_deg, expected_tiles}, C++={actual}")

            snapshot = dict(version=1, msg_type="NAV_RENDER_SNAPSHOT", boot_id=1, seq=7,
                            sim_time_sec=42, active_tiles=[[3, 0, 0], [3, 1, -1]],
                            lat=32, lon=34, speed_kmh=5, heading_deg=359,
                            distance_km=1, elev_gain_m=2, gps_status="GPS", gps_lost_sec=0,
                            pos_uncertainty_m=2, state="NAV_RECORDING", zoom=14,
                            map_orientation="HEAD_UP", pan_active=True, pan_offset_px=[80, -60],
                            rec_state="RECORDING", brightness_pct=80, active_overlay="ZOOM",
                            settings_selection="MAP_ORIENTATION", batt_pct=90, charger_connected=False,
                            has_fix=True, power_simulated=True, track_status="PLAYING")
            check("snapshot optional defaults",
                  "NEW|" + json.dumps(snapshot, separators=(",", ":")),
                  [1, "MAP", 0, "00:00", "NORMAL", "NAVIGATION", 42, 0])
            enriched = dict(snapshot, page="STATS", recording_elapsed_sec=72,
                            clock_hhmm="12:34", power_level="LOW_POWER",
                            main_menu_selection="BATTERY",
                            scenario=dict(id=4, status="running", first_seq=2,
                                          change=3, start_ms=4, change_ms=5, sent_ms=6))
            check("snapshot optional fields and scenario",
                  "NEW|" + json.dumps(enriched, separators=(",", ":")),
                  [1, "STATS", 72, "12:34", "LOW_POWER", "BATTERY", 42, 1,
                   4, "running", 2, 3, 4, 5, 6])
            midnight = dict(snapshot, sim_time_sec=86461, clock_hhmm=None)
            check("snapshot clock fallback wraps days",
                  "NEW|" + json.dumps(midnight, separators=(",", ":")),
                  [1, "MAP", 0, "00:01", "NORMAL", "NAVIGATION", 86461, 0])
            for name, value in [("page", "OTHER"), ("recording_elapsed_sec", -1),
                                ("recording_elapsed_sec", True), ("clock_hhmm", 42),
                                ("power_level", "OTHER"), ("main_menu_selection", "OTHER")]:
                check("invalid optional snapshot " + name,
                      "NEW|" + json.dumps(dict(snapshot, **{name: value}), separators=(",", ":")), [0])
            render_snapshot = dict(snapshot, render_tiles=[[14, 9795, 6612], [14, 9796, 6612]])
            check("shared render tiles", "N|" + json.dumps(render_snapshot, separators=(",", ":")),
                  [1, 1, "14,9795,6612", "14,9796,6612"])
            for bad_tiles in ([], [[14, 0, 0]] * 2, [[13, 0, 0]], [[14, -1, 0]],
                              [[14, i, 0] for i in range(17)]):
                bad = dict(snapshot, render_tiles=bad_tiles)
                check("invalid render tiles", "N|" + json.dumps(bad, separators=(",", ":")), [0])
            nmea = "$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A"
            for orientation in ("HEAD_UP", "NORTH_UP"):
                snapshot["map_orientation"] = orientation
                raw = json.dumps(snapshot, separators=(",", ":"))
                parsed = parse_nav_datagram(raw.encode())
                snap = parsed.snapshot
                expected = [1, snap.zoom, snap.map_orientation, int(snap.heading_deg), int(snap.pan_active),
                            int(snap.pan_offset_px[0]), int(snap.pan_offset_px[1]), 2, 2,
                            snap.state, snap.batt_pct, int(snap.charger_connected), snap.gps_status.value,
                            int(snap.gps_lost_sec), int(snap.pos_uncertainty_m), int(snap.lat),
                            int(snap.lon), snap.rec_state, int(snap.distance_km), int(snap.speed_kmh),
                            int(snap.elev_gain_m), snap.brightness_pct]
                expected += [",".join(map(str, key)) for key in parsed.active_tiles]
                check("hybrid " + orientation, "U|H|" + raw, expected)
            extra = dict(snapshot, note="\U0001f30d")
            check("escaped Unicode", "U|H|" + json.dumps(extra, separators=(",", ":")), expected)
            real = StepScheduler(route_points=[{"lat": 32, "lon": 34}]).run_step(dt_sec=0.25)
            hybrid_payload = snapshot_payload(real, 123, 7)
            check("live sender to C++ ingress",
                  "M|" + json.dumps(hybrid_payload, separators=(",", ":")),
                  [1, 123, 7, 1, len(real.solution.active_tiles)])
            for name, value in [("zoom", 10), ("zoom", 17), ("heading_deg", 360),
                                ("heading_deg", math.nan), ("pan_offset_px", [1]),
                                ("pan_offset_px", [1, math.inf]), ("map_orientation", "BAD"),
                                ("pan_offset_px", [True, 0]), ("settings_selection", "BAD"),
                                ("scenario", {"id": 0}),
                                ("active_tiles", [[3, 0, 0]] * 2),
                                ("active_tiles", [[3, i, 0] for i in range(6)])]:
                bad = dict(snapshot, **{name: value})
                raw = json.dumps(bad, separators=(",", ":"))
                try:
                    parse_nav_datagram(raw.encode())
                    accepted = 1
                except ValueError:
                    accepted = 0
                check("invalid snapshot " + name, "U|H|" + raw, [accepted])
            point = parse_nmea_sentence(nmea)
            gps = validate_gps_sample(GpsSample("UDP", 7, 42, point["lat"], point["lon"],
                                                speed_mps=point["speed_mps"], bearing_deg=point["bearing_deg"]))
            def compare_nmea_bundle(label, first, second):
                nonlocal count, failures
                proc.stdin.write("B|" + first + "|" + second + "\n")
                proc.stdin.flush()
                actual = proc.stdout.readline().strip().split("|")
                count += 1
                expected = [1, 7, gps.sample.lat, gps.sample.lon, 100.0,
                            gps.sample.speed_mps, gps.sample.bearing_deg]
                if len(actual) != len(expected) or any(
                    not math.isclose(float(a), float(b), rel_tol=1e-12, abs_tol=1e-12)
                    for a, b in zip(actual, expected)
                ):
                    failures += 1
                    print(f"FAIL {label}: Python={expected}, C++={actual}")
            check("invalid NMEA checksum", "U|R|" + nmea[:-2] + "00", [0])
            check("invalid NMEA fix", "U|R|$GPRMC,123519,V,4807.038,N,01131.000,E,1,1",
                  [1, 7, 42, 0, 0, 0, 0, 0, 0])
            gga = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,100.0,M,46.9,M,,"
            compare_nmea_bundle("RMC then GGA bundle", nmea, gga)
            compare_nmea_bundle("GGA then RMC bundle", gga, nmea)
            check("invalid snapshot JSON", 'U|H|{"version":1', [0])
            check("mode switch", "W|" + json.dumps(snapshot, separators=(",", ":")) + "|" + nmea, [1, 1, 1])
            proc.stdin.close()
        if proc.returncode:
            raise RuntimeError(f"C++ harness exited with {proc.returncode}")
    print(f"{'FAIL' if failures else 'PASS'} comm_and_io parity: {count} checks, {failures} failures")
    return 1 if failures else 0


if __name__ == "__main__":
    try:
        sys.exit(run())
    except (OSError, RuntimeError, subprocess.CalledProcessError) as exc:
        print(f"FAIL verification: {exc}", file=sys.stderr)
        sys.exit(1)
