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
// Applied (a) from an event handler on WIFI_EVENT STA_START and STA_CONNECTED,
// registered BEFORE the radio starts, and (b) via applyTxCap(), which calls
// WiFi.setTxPower(WIFI_POWER_15dBm) followed by esp_wifi_set_max_tx_power(58),
// right after WiFi.mode(), right after every WiFi.begin(), and once connected.
// The value is fixed here on purpose and does not follow BUNDUQ_WIFI_TX_QDBM.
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
    WiFi.setTxPower(WIFI_POWER_15dBm);           // 15 dBm
    esp_wifi_set_max_tx_power(WIFI_TX_POWER_QDBM); // 58 qdBm = 14.5 dBm
    int8_t p = 0;
    if (esp_wifi_get_max_tx_power(&p) == ESP_OK) {
        Serial.printf("[WIFI] max TX power = %.2f dBm (%s)\n", (double)p * 0.25, when);
    }
}

// -----------------------------------------------------------------------------
// Optional second network. Active only if WIFI_SSID_2 is defined (secrets.h)
// and non-empty; single-network builds behave exactly as before.
// -----------------------------------------------------------------------------
#if defined(WIFI_SSID_2)
static const char* const kSsid2 = WIFI_SSID_2;
#  if defined(WIFI_PASSWORD_2)
static const char* const kPass2 = WIFI_PASSWORD_2;
#  else
static const char* const kPass2 = "";
#  endif
#else
static const char* const kSsid2 = nullptr;
static const char* const kPass2 = nullptr;
#endif

#define WIFI_SECOND_TRY_MS 12000

static int      sActive  = 0;   // 0 = primary, 1 = secondary
static uint8_t  sRetries = 0;   // retries since the link went down

static inline bool hasSecond() {
    return kSsid2 != nullptr && kSsid2[0] != '\0';
}

static const char* ssidOf(int idx) {
    return (idx == 1 && hasSecond()) ? kSsid2 : WIFI_SSID;
}

static void beginNetwork(int idx, const char* when) {
    sActive = (idx == 1 && hasSecond()) ? 1 : 0;
    WiFi.begin(ssidOf(sActive), sActive == 1 ? kPass2 : WIFI_PASSWORD);
    applyTxCap(when);
}

bool wifiIsConnected() {
    return WiFi.status() == WL_CONNECTED;
}

int wifiRssi() {
    return wifiIsConnected() ? WiFi.RSSI() : 0;
}

// Blocks until connected or timeoutMs elapses. Returns true if connected.
static bool connectBlocking(int idx, uint32_t timeoutMs) {
    beginNetwork(idx, idx == 1 ? "after begin (2nd)" : "after begin");

    Serial.printf("[WIFI] connecting to \"%s\" (MAC %s)",
                  ssidOf(sActive), WiFi.macAddress().c_str());
    uint32_t start = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - start < timeoutMs) {
        delay(300);
        Serial.print(".");
    }
    Serial.println();
    return WiFi.status() == WL_CONNECTED;
}

bool wifiBegin(uint32_t timeoutMs) {
    installTxCap();                // handler in place before the radio comes up

    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    applyTxCap("after mode");      // cap is enforced AFTER WiFi.mode(WIFI_STA) ...
    WiFi.setSleep(false);          // keep latency low for realtime audio
    WiFi.setAutoReconnect(true);

    bool ok = connectBlocking(0, timeoutMs);

    if (!ok && hasSecond()) {
        Serial.printf("[WIFI] primary timed out — trying \"%s\" for %d ms\n",
                      kSsid2, WIFI_SECOND_TRY_MS);
        WiFi.disconnect();
        ok = connectBlocking(1, WIFI_SECOND_TRY_MS);
    }

    if (!ok) {
        Serial.printf("[WIFI] initial connect failed (status=%d) — will retry in the background\n",
                      (int)WiFi.status());
        return false;
    }

    applyTxCap("connected");       // ... and once more after association

    Serial.printf("[WIFI] connected to \"%s\", IP %s, gateway %s, RSSI %d dBm\n",
                  ssidOf(sActive),
                  WiFi.localIP().toString().c_str(),
                  WiFi.gatewayIP().toString().c_str(), WiFi.RSSI());
    sBackoffMs = 1000;
    return true;
}

void wifiEnsure() {
    if (wifiIsConnected()) {
        if (sDownSince != 0) {
            applyTxCap("reconnected");
            Serial.printf("[WIFI] reconnected to \"%s\", IP %s\n",
                          ssidOf(sActive), WiFi.localIP().toString().c_str());
            sDownSince = 0;
            sBackoffMs = 1000;
        }
        sRetries = 0;
        return;
    }

    uint32_t now = millis();
    if (sDownSince == 0) {
        sDownSince   = now;
        sNextAttempt = now + 5000;   // give the built-in auto-reconnect a chance first
        sRetries     = 0;
        Serial.println("[WIFI] link down");
        return;
    }

    if ((int32_t)(now - sNextAttempt) < 0) {
        return;
    }

    // First retry stays on the current network; later retries alternate.
    int next = sActive;
    if (hasSecond() && sRetries > 0) {
        next = (sActive == 0) ? 1 : 0;
    }
    if (sRetries < 255) {
        sRetries++;
    }

    Serial.printf("[WIFI] retrying \"%s\" (backoff %u ms)\n",
                  ssidOf(next), (unsigned)sBackoffMs);
    WiFi.disconnect();
    beginNetwork(next, "retry");

    // With two networks, give each one ~12 s before switching.
    uint32_t wait = sBackoffMs;
    if (hasSecond() && wait < WIFI_SECOND_TRY_MS) {
        wait = WIFI_SECOND_TRY_MS;
    }
    sNextAttempt = now + wait;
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
