#pragma once
#include <Arduino.h>
#include <IPAddress.h>

namespace agronet {
struct Settings {
    char ssid[33];
    char password[64];
    char hostIp[16];
    uint16_t rxPort;
    uint16_t txPort;
    bool configured;
};

void begin();
bool save(const char *ssid, const char *password, const char *hostIp);
bool connect();
const Settings &settings();
IPAddress remoteIp();
bool wifiConnected();
const char *wifiStatusText();
}
