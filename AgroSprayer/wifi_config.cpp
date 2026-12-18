#include "wifi_config.h"
#include "board_config.h"
#include <Preferences.h>
#include <WiFi.h>
#include <string.h>

namespace agronet {
static Settings current = {};
static char statusText[40] = "NIE SKONFIGUROWANO";

static bool validHost(const char *value, IPAddress &parsed) {
    if (!value || !*value || !parsed.fromString(value)) return false;
    return parsed[0] != 0 && parsed[0] != 255;
}

static void load() {
    memset(&current, 0, sizeof(current));
    current.rxPort = AOG_RX_PORT;
    current.txPort = AOG_TX_PORT;
    Preferences prefs;
    if (!prefs.begin("agronet", true)) {
        snprintf(statusText, sizeof(statusText), "BLAD ODCZYTU NVS");
        return;
    }
    prefs.getString("ssid", current.ssid, sizeof(current.ssid));
    prefs.getString("pass", current.password, sizeof(current.password));
    prefs.getString("host", current.hostIp, sizeof(current.hostIp));
    prefs.end();
    IPAddress parsed;
    current.configured = current.ssid[0] != '\0' && validHost(current.hostIp, parsed);
    snprintf(statusText, sizeof(statusText), "%s",
             current.configured ? "GOTOWE DO POLACZENIA" : "USTAW WI-FI I IP AOG");
}

void begin() {
    load();
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    if (current.configured) connect();
}

bool save(const char *ssid, const char *password, const char *hostIp) {
    if (!ssid || !password || !hostIp) return false;
    const size_t ssidLen = strlen(ssid);
    const size_t passLen = strlen(password);
    IPAddress parsed;
    if (ssidLen == 0 || ssidLen > 32 || passLen > 63 ||
        (passLen != 0 && passLen < 8) || !validHost(hostIp, parsed)) return false;

    Preferences prefs;
    if (!prefs.begin("agronet", false)) return false;
    const bool ok = prefs.putString("ssid", ssid) == ssidLen &&
                    prefs.putString("pass", password) == passLen &&
                    prefs.putString("host", hostIp) > 0;
    prefs.end();
    if (!ok) return false;

    memset(&current, 0, sizeof(current));
    memcpy(current.ssid, ssid, ssidLen);
    memcpy(current.password, password, passLen);
    strlcpy(current.hostIp, hostIp, sizeof(current.hostIp));
    current.rxPort = AOG_RX_PORT;
    current.txPort = AOG_TX_PORT;
    current.configured = true;
    snprintf(statusText, sizeof(statusText), "ZAPISANO - LACZENIE");
    return true;
}

bool connect() {
    if (!current.configured) {
        snprintf(statusText, sizeof(statusText), "BRAK KONFIGURACJI");
        return false;
    }
    WiFi.disconnect(false, false);
    WiFi.mode(WIFI_STA);
    WiFi.begin(current.ssid, current.password);
    snprintf(statusText, sizeof(statusText), "LACZENIE WI-FI");
    return true;
}

const Settings &settings() { return current; }

IPAddress remoteIp() {
    IPAddress parsed;
    if (validHost(current.hostIp, parsed)) return parsed;
    return IPAddress(0, 0, 0, 0);
}

bool wifiConnected() { return WiFi.status() == WL_CONNECTED; }

const char *wifiStatusText() {
    if (wifiConnected()) return "WI-FI POLACZONE";
    if (!current.configured) return "USTAW WI-FI I IP AOG";
    return statusText;
}
}
