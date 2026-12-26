#pragma once

#include "../navigation_render/wifi_network.h"

// Copy to imoled_config.h and keep the configured file and firmware private.
constexpr char kWifiSsid[] = "YOUR_WIFI_SSID";
constexpr char kWifiPassword[] = "YOUR_WIFI_PASSWORD";
constexpr nav_wifi::Mode kWifiMode = nav_wifi::Mode::STA_WITH_AP_FALLBACK;
constexpr char kWifiApSsid[] = "Garmin-AMOLED";
// Set a private WPA2 passphrase of 8-63 characters; empty disables the AP.
constexpr char kWifiApPassword[] = "";
constexpr int kWifiApChannel = 1;
constexpr char kWifiApIp[] = "192.168.4.1";
constexpr unsigned long kWifiStaTimeoutMs = 15000;
constexpr char kDesktopIp[] = "192.168.1.89";
constexpr unsigned short kDesktopPort = 5005;
constexpr int kSimulatedBatteryPct = 100;
constexpr bool kSimulatedChargerConnected = false;
