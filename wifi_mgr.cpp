#include "wifi_mgr.h"
#include "config.h"
#include "secrets.h"
#include <WiFi.h>
#include <time.h>
#include <esp_wifi.h>
#include <esp_event.h>

static uint32_t sBackoffMs   = 1000;
static uint32_t sNextAttempt = 0;
static uint32_t sDownSince   = 0;

// -----------------------------------------------------------------------------
// Wi-Fi transmit power cap, ported 1:1 from the working Xiaozhi-Gemini build
// (gemini_app.cc / gemini_config.h):
//
//   GEMINI_WIFI_TX_POWER_QDBM 58   // esp_wifi_set_max_tx_power unit is 0.25 dBm:
//                                  // 58 = 14.5 dBm (72 = 18 dBm browned out the
//                                  // 3.3 V rail)
//
// There it is applied (a) from an event handler on WIFI_EVENT STA_START and
// STA_CONNECTED, registered BEFORE the radio starts, and (b) once more after the
// network is up. The same is done here, plus once right after WiFi.mode() and
// once right after WiFi.begin(), so the radio is never allowed to associate at
// the 20 dBm default. The value is fixed here on purpose and does not follow
// BUNDUQ_WIFI_TX_QDBM from config.
// -----------------------------------------------------------------------------
#define WIFI_TX_POWER_QDBM 58

static bool sTxHooked    = false;
static bool sIpHooked    = false;

static void wifiTxEventHandler(void*, esp_event_base_t, int32_t id, void*) {
    if (id == WIFI_EVENT_STA_START || id == WIFI_EVENT_STA_CONNECTED) {
        esp_wifi_set_max_tx_power(WIFI_TX_POWER_QDBM);
    }
}

// Call BEFORE the radio starts.
static void installTxCap() {
    if (sTxHooked) {
        return;
    }
    esp_event_loop_create_default();   // returns an error if it already exists: harmless
    esp_err_t e = esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                             &wifiTxEventHandler, nullptr);
    if (e == ESP_OK) {
        sTxHooked = true;
    } else {
        Serial.printf("[WIFI] tx-power handler not installed (0x%x)\n", (unsigned)e);
    }

    // Arduino-level hook for the moment an IP address arrives (runs after the
    // core's own handling of the connection).
    if (!sIpHooked) {
        WiFi.onEvent([](WiFiEvent_t, WiFiEventInfo_t) {
            esp_wifi_set_max_tx_power(WIFI_TX_POWER_QDBM);
        }, ARDUINO_EVENT_WIFI_STA_GOT_IP);
        sIpHooked = true;
    }
}

static void applyTxCap(const char* when) {
    esp_wifi_set_max_tx_power(WIFI_TX_POWER_QDBM);
    int8_t p = 0;
    if (esp_wifi_get_max_tx_power(&p) == ESP_OK) {
        Serial.printf("[WIFI] max TX power = %.2f dBm (%s)\n", (double)p * 0.25, when);
    }
}

bool wifiIsConnected() {
    return WiFi.status() == WL_CONNECTED;
}

int wifiRssi() {
    return wifiIsConnected() ? WiFi.RSSI() : 0;
}

bool wifiBegin(uint32_t timeoutMs) {
    installTxCap();                // handler in place before the radio comes up

    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    applyTxCap("after mode");      // cap is enforced AFTER WiFi.mode(WIFI_STA) ...
    WiFi.setSleep(false);          // keep latency low for realtime audio
    WiFi.setAutoReconnect(true);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    applyTxCap("after begin");     // ... and AFTER WiFi.begin()

    Serial.printf("[WIFI] connecting to \"%s\" (MAC %s)",
                  WIFI_SSID, WiFi.macAddress().c_str());
    uint32_t start = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - start < timeoutMs) {
        delay(300);
        Serial.print(".");
    }
    Serial.println();

    if (WiFi.status() != WL_CONNECTED) {
        Serial.printf("[WIFI] initial connect failed (status=%d) — will retry in the background\n",
                      (int)WiFi.status());
        return false;
    }

    applyTxCap("connected");       // ... and once more after association

    Serial.printf("[WIFI] connected, IP %s, gateway %s, RSSI %d dBm\n",
                  WiFi.localIP().toString().c_str(),
                  WiFi.gatewayIP().toString().c_str(), WiFi.RSSI());
    sBackoffMs = 1000;
    return true;
}

void wifiEnsure() {
    if (wifiIsConnected()) {
        if (sDownSince != 0) {
            applyTxCap("reconnected");
            Serial.printf("[WIFI] reconnected, IP %s\n", WiFi.localIP().toString().c_str());
            sDownSince = 0;
            sBackoffMs = 1000;
        }
        return;
    }

    uint32_t now = millis();
    if (sDownSince == 0) {
        sDownSince   = now;
        sNextAttempt = now + 5000;   // give the built-in auto-reconnect a chance first
        Serial.println("[WIFI] link down");
        return;
    }

    if ((int32_t)(now - sNextAttempt) < 0) {
        return;
    }

    Serial.printf("[WIFI] retrying (backoff %u ms)\n", (unsigned)sBackoffMs);
    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    applyTxCap("retry");

    sNextAttempt = now + sBackoffMs;
    sBackoffMs   = (sBackoffMs * 2 > 30000) ? 30000 : sBackoffMs * 2;
}

// -----------------------------------------------------------------------------
// Clock
//
// configTzTime rather than configTime: it sets TZ as well as the servers, so
// localtime_r below returns IST directly and no offset arithmetic is done by
// hand anywhere in the firmware.
// -----------------------------------------------------------------------------
void timeSyncBegin() {
    configTzTime(NTP_TZ, NTP_SERVER_1, NTP_SERVER_2);
    Serial.println("[TIME] SNTP started (" NTP_SERVER_1 ", TZ " NTP_TZ ")");
}

bool timeIsSynced() {
    return time(nullptr) > (time_t)NTP_VALID_EPOCH;
}

bool timeWaitSync(uint32_t timeoutMs) {
    if (!wifiIsConnected()) {
        Serial.println("[TIME] no link — starting without a clock");
        return false;
    }

    const uint32_t start = millis();
    while (!timeIsSynced()) {
        if (millis() - start >= timeoutMs) {
            Serial.printf("[TIME] no answer in %u ms — starting without a clock\n",
                          (unsigned)timeoutMs);
            return false;
        }
        delay(50);
    }

    char stamp[64];
    timeNowLocal(stamp, sizeof(stamp));
    Serial.printf("[TIME] synced in %u ms: %s\n",
                  (unsigned)(millis() - start), stamp);
    return true;
}

bool timeNowLocal(char* out, size_t n) {
    if (out == nullptr || n == 0) {
        return false;
    }
    out[0] = '\0';

    const time_t now = time(nullptr);
    if (now <= (time_t)NTP_VALID_EPOCH) {
        return false;
    }

    struct tm local;
    if (localtime_r(&now, &local) == nullptr) {
        return false;
    }
    return strftime(out, n, TIME_PROMPT_FORMAT, &local) > 0;
}
