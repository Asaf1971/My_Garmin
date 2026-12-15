#include <Arduino.h>
#include <WiFi.h>
#include <HWCDC.h>
#include <errno.h>
#include <fcntl.h>
#include <lwip/sockets.h>

#include "udp_test_wifi.h"

HWCDC USBSerial;
#define Serial USBSerial

namespace {
constexpr uint16_t kTargetPort = 5005;
constexpr uint32_t kSendIntervalMs = 1000;
const IPAddress kTargetIp(192, 168, 1, 89);
uint32_t s_sequence = 0;
uint32_t s_lastSendMs = 0;
int s_socket = -1;

void sendTestMessage(uint32_t now) {
    const uint32_t seq = s_sequence++;
    if (WiFi.status() != WL_CONNECTED) {
        Serial.printf("[UDP] seq=%lu status=skipped Wi-Fi disconnected\n",
                      static_cast<unsigned long>(seq));
        return;
    }

    if (s_socket < 0) {
        s_socket = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (s_socket < 0) {
            Serial.printf("[UDP] seq=%lu status=socket_error errno=%d\n",
                          static_cast<unsigned long>(seq), errno);
            return;
        }
        if (fcntl(s_socket, F_SETFL, O_NONBLOCK) < 0) {
            const int error = errno;
            close(s_socket);
            s_socket = -1;
            Serial.printf("[UDP] seq=%lu status=nonblocking_error errno=%d\n",
                          static_cast<unsigned long>(seq), error);
            return;
        }
    }

    char message[160];
    const int length = snprintf(message, sizeof(message),
        "{\"seq\":%lu,\"timestamp_ms\":%lu,\"source\":\"AMOLED_UDP_TEST\","
        "\"dummy\":{\"value\":42}}",
        static_cast<unsigned long>(seq), static_cast<unsigned long>(now));
    if (length < 0 || static_cast<size_t>(length) >= sizeof(message)) {
        Serial.printf("[UDP] seq=%lu status=encoding_error\n",
                      static_cast<unsigned long>(seq));
        return;
    }

    sockaddr_in target = {};
    target.sin_family = AF_INET;
    target.sin_port = htons(kTargetPort);
    target.sin_addr.s_addr = static_cast<uint32_t>(kTargetIp);
    const int sent = sendto(s_socket, message, length, MSG_DONTWAIT,
                            reinterpret_cast<sockaddr *>(&target), sizeof(target));
    if (sent != length) {
        const int error = sent < 0 ? errno : 0;
        Serial.printf("[UDP] seq=%lu status=send_error bytes=%d errno=%d\n",
                      static_cast<unsigned long>(seq), sent, error);
        close(s_socket);
        s_socket = -1;
        return;
    }
    Serial.printf("[UDP] seq=%lu status=sent bytes=%d\n",
                  static_cast<unsigned long>(seq), sent);
}
}  // namespace

void setup() {
    Serial.begin(115200);
    Serial.setTxTimeoutMs(0);
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    if (kWifiSsid[0] == '\0' || strcmp(kWifiSsid, "YOUR_WIFI_SSID") == 0) {
        Serial.println("[UDP] ERROR: configure Wi-Fi credentials in udp_test_wifi.h");
    } else {
        WiFi.begin(kWifiSsid, kWifiPassword);
        Serial.println("[UDP] Connecting to Wi-Fi");
    }
}

void loop() {
    const uint32_t now = millis();
    if (now - s_lastSendMs >= kSendIntervalMs) {
        s_lastSendMs = now;
        sendTestMessage(now);
    }
    delay(1);
}
