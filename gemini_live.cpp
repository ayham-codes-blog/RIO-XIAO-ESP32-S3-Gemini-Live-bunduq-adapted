#include "gemini_live.h"
#include "ws_client.h"
#include "app_state.h"
#include "b64.h"
#include "music.h"
#include "news.h"
#include "holiday.h"
#include "wifi_mgr.h"
#include "config.h"
#include "secrets.h"
#include "oled_display.h"

#include <ArduinoJson.h>
#include <esp_heap_caps.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <stdarg.h>
#include <ctype.h>
#include <strings.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#if !defined(BUNDUQ_WORKER_URL) || !defined(BUNDUQ_DEVICE_TOKEN)
#error "Define BUNDUQ_WORKER_URL and BUNDUQ_DEVICE_TOKEN in secrets.h"
#endif

#define STR_HELPER(x) #x
#define TOSTR(x)      STR_HELPER(x)

#define BUNDUQ_LIVE_MODEL "gemini-live-1"   // the only accepted model

// On-screen progress caption (defined in tft_display.cpp).
// holdMs = 0 keeps it until the next call.
void tftStatus(const char* text, uint32_t holdMs);
void tftSetEmotion(const char* name);   // also in tft_display.cpp

// bunduqRadioPlayUrl() is declared in gemini_live.h and DEFINED in music.cpp
// (it copies the URL, queues it for musicTask and returns without blocking).
// The weak stub that used to live here is gone, so a build without music.cpp
// now fails at link time instead of silently refusing every radio request.

static WsClient ws;

static const size_t SCRATCH_BYTES = 32 * 1024;   // outgoing setup message
static const size_t HTTP_BYTES    = 32 * 1024;   // /token reply
static const size_t TOOL_BYTES    = 16 * 1024;   // /tool reply
static char*  scratch   = nullptr;
static char*  sHttpBuf  = nullptr;
static size_t sSetupLen = 0;

static volatile bool sSetupComplete = false;
static volatile bool sGoAway        = false;
static String        sResumeHandle;

// Values from set_voice / set_language, sent back as *_now so that KV
// propagation delay on the Worker cannot hand us the old ones.
static String sVoiceNow;
static String sLangNow;
static String sAnnounce;              // spoken after a voice-change reconnect
static bool   sRadioShown = false;

// -----------------------------------------------------------------------------
// Tool calls and jobs
// -----------------------------------------------------------------------------
struct ToolCall {
    char id[80];
    char name[32];
    char args[1024];
};

struct ToolJob {
    ToolCall call;
    uint32_t gen;      // session that asked
    char*    reply;    // PSRAM, TOOL_BYTES
    int      status;
};

static const int     MAX_CALLS = 6;
static ToolCall*     sCalls    = nullptr;   // netTask only
static int           sCallCount = 0;
static uint32_t      sGen      = 0;
static QueueHandle_t sJobs     = nullptr;
static QueueHandle_t sDone     = nullptr;

struct PsramAllocator : ArduinoJson::Allocator {
    void* allocate(size_t n) override {
        return heap_caps_malloc(n, MALLOC_CAP_SPIRAM);
    }
    void deallocate(void* p) override {
        heap_caps_free(p);
    }
    void* reallocate(void* p, size_t n) override {
        return heap_caps_realloc(p, n, MALLOC_CAP_SPIRAM);
    }
};
static PsramAllocator sJsonAlloc;

// -----------------------------------------------------------------------------
// Live-connection failure caption
//
// Shows a short reason on the TFT ("Token HTTP 401", "WS connect fail", ...).
// The caller of geminiConnect() paints its own generic "Live failed" caption
// right after we return, so the reason is painted a second time ~600 ms later
// by a one-shot task, which leaves it on screen until the next caption.
// -----------------------------------------------------------------------------
static char          sCaption[48];
static volatile bool sCaptionBusy = false;

static void captionTask(void*) {
    vTaskDelay(pdMS_TO_TICKS(600));
    tftStatus(sCaption, 0);
    sCaptionBusy = false;
    vTaskDelete(NULL);
}

static void liveFail(const char* fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(sCaption, sizeof(sCaption), fmt, ap);
    va_end(ap);

    Serial.printf("[LIVE] FAIL: %s\n", sCaption);
    tftStatus(sCaption, 0);

    if (!sCaptionBusy) {
        sCaptionBusy = true;
        if (xTaskCreate(captionTask, "cap", 4096, NULL, 2, NULL) != pdPASS) {
            sCaptionBusy = false;
        }
    }
}

// -----------------------------------------------------------------------------
// HTTPS POST to the Worker.
//
// Certificate verification is OFF (setInsecure): the device token in the
// X-Device-Token header is the authentication, and skipping the CA check means
// this call cannot fail on a missing CA bundle entry or on a clock that has
// not been synced yet.
//
// *status > 0   : HTTP status code from the Worker
// *status <= 0  : HTTPClient error (-1 = connect / TLS failed, -11 = timeout ...)
// Returns true only when the whole body was received into `out`.
// -----------------------------------------------------------------------------
class BufStream : public Stream {
public:
    BufStream(char* b, size_t c) : buf(b), cap(c), n(0), over(false) {
        buf[0] = '\0';
    }
    int available() override { return 0; }
    int read() override      { return -1; }
    int peek() override      { return -1; }
    size_t write(uint8_t c) override { return write(&c, 1); }
    size_t write(const uint8_t* p, size_t len) override {
        const size_t room = (cap - 1) - n;
        const size_t take = len < room ? len : room;
        memcpy(buf + n, p, take);
        n += take;
        buf[n] = '\0';
        if (take < len) over = true;
        return len;                    // keep HTTPClient from aborting; we flag overflow
    }
    bool overflowed() const { return over; }
private:
    char*  buf;
    size_t cap;
    size_t n;
    bool   over;
};

static bool workerPost(const char* route, const String& body, char* out,
                       size_t cap, int* status) {
    *status = 0;
    out[0]  = '\0';

    String url = BUNDUQ_WORKER_URL;
    while (url.endsWith("/")) url.remove(url.length() - 1);
    url += route;

    WiFiClientSecure client;
    client.setInsecure();

    HTTPClient http;
    http.setReuse(false);
    http.setConnectTimeout(10000);
    http.setTimeout(20000);
    if (!http.begin(client, url)) {
        *status = -100;
        return false;
    }
    http.addHeader("Content-Type", "application/json");
    http.addHeader("X-Device-Token", BUNDUQ_DEVICE_TOKEN);
    http.useHTTP10(true);          // plain, unchunked body (must precede POST)

    bool ok = false;
    const int code = http.POST((uint8_t*)body.c_str(), body.length());
    *status = code;
    if (code > 0) {
        BufStream bs(out, cap);
        const int n = http.writeToStream(&bs);
        ok = (n >= 0) && !bs.overflowed();
    }

    http.end();
    return ok;
}

// Runs /tool requests so netTask keeps pumping the socket meanwhile.
static void toolTask(void* arg) {
    (void)arg;
    ToolJob* job = nullptr;
    for (;;) {
        if (xQueueReceive(sJobs, &job, portMAX_DELAY) != pdTRUE) continue;

        JsonDocument req(&sJsonAlloc);
        req["name"] = job->call.name;
        req["args"] = serialized(job->call.args);
        String body;
        serializeJson(req, body);

        bool got = workerPost("/tool", body, job->reply, TOOL_BYTES, &job->status);
        if (!got && job->status == -1) {          // connect/TLS failed: nothing was sent
            vTaskDelay(pdMS_TO_TICKS(600));
            got = workerPost("/tool", body, job->reply, TOOL_BYTES, &job->status);
        }
        if (!got && job->status == 200) job->status = -101;   // body cut off or too big
        if (job->status != 200) {
            char cap[28];
            snprintf(cap, sizeof(cap), "Tool err %d h=%uK", job->status,
                     (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024));
            Serial.printf("[TOOL] %s\n", cap);
            tftStatus(cap, 2500);
        }
        xQueueSend(sDone, &job, portMAX_DELAY);
    }
}

// -----------------------------------------------------------------------------
// Outgoing messages
// -----------------------------------------------------------------------------
static bool sendDoc(JsonDocument& doc) {
    String out;
    serializeJson(doc, out);
    return ws.sendText(out.c_str(), out.length());
}

static bool sendToolResponse(const char* id, const char* name, bool ok,
                             const char* result) {
    JsonDocument doc(&sJsonAlloc);
    JsonObject r = doc["toolResponse"]["functionResponses"].to<JsonArray>().add<JsonObject>();
    r["id"]   = id;
    r["name"] = name;
    r["response"]["ok"]     = ok;
    r["response"]["result"] = result;
    Serial.printf("[GEMINI] --> toolResponse %s ok=%d\n", name, (int)ok);
    return sendDoc(doc);
}

static bool sendUserText(const String& text) {
    JsonDocument doc(&sJsonAlloc);
    JsonObject turn = doc["clientContent"]["turns"].to<JsonArray>().add<JsonObject>();
    turn["role"] = "user";
    turn["parts"].to<JsonArray>().add<JsonObject>()["text"] = text;
    doc["clientContent"]["turnComplete"] = true;
    return sendDoc(doc);
}

static bool sendModelNote(const char* text) {
    String note = "[system note, not spoken by the user] ";
    note += text;
    note += " Tell the user briefly.";
    return sendUserText(note);
}

// -----------------------------------------------------------------------------
// Audio extraction: raw scan, no JSON DOM (base64 has no '"' or '\')
// -----------------------------------------------------------------------------
static int findToken(const uint8_t* buf, size_t len, size_t from, const char* needle) {
    const size_t nlen = strlen(needle);
    if (nlen == 0 || len < nlen || from > len - nlen) {
        return -1;
    }
    for (size_t i = from; i + nlen <= len; i++) {
        if (memcmp(buf + i, needle, nlen) == 0) {
            return (int)i;
        }
    }
    return -1;
}

static void radioHide() {
    if (sRadioShown) {
        sRadioShown = false;
        oledMusicStop();
    }
}

static void extractAudio(const uint8_t* buf, size_t len) {
    size_t pos = 0;
    uint8_t out[B64_DECODE_OUT];

    while (pos < len) {
        int anchor = findToken(buf, len, pos, "\"inlineData\"");
        if (anchor < 0) break;

        int d = findToken(buf, len, (size_t)anchor + 12, "\"data\"");
        if (d < 0) break;

        size_t i = (size_t)d + 6;
        while (i < len && isspace((int)buf[i])) i++;
        if (i >= len || buf[i] != ':') { pos = (size_t)d + 6; continue; }
        i++;
        while (i < len && isspace((int)buf[i])) i++;
        if (i >= len || buf[i] != '"') { pos = (size_t)d + 6; continue; }
        i++;

        const size_t spanStart = i;
        while (i < len && buf[i] != '"') i++;
        if (i >= len) break;   // truncated message
        const size_t spanEnd = i;
        const size_t spanLen = spanEnd - spanStart;

        // First audio of a turn: LISTENING -> SPEAKING
        if (spanLen > 0) {
            uint8_t expect = CONV_LISTENING;
            if (gConv.compare_exchange_strong(expect, CONV_SPEAKING)) {
                // musicIsPlaying(), not musicIsActive(): the spoken
                // confirmation must not cancel a song still being fetched.
                if (musicIsPlaying()) {
                    Serial.println("[MUSIC] stopping — RIO is answering");
                    musicStop();
                    radioHide();
                    gFlushPlayback.store(true);
                }
                gTurnComplete.store(false);
                Serial.println("[STATE] speaking");
                oledSetMode(OLED_MODE_SPEAKING);
                oledSubtitleClear();
            }
        }

        size_t off = 0;
        while (off < spanLen) {
            size_t take = spanLen - off;
            if (take > B64_DECODE_CHUNK) take = B64_DECODE_CHUNK;

            size_t decoded = 0;
            if (!b64Decode((const char*)(buf + spanStart + off), take,
                           out, sizeof(out), &decoded)) {
                break;
            }
            if (decoded > 0) {
                size_t sent = xStreamBufferSend(gPcmOut, out, decoded, pdMS_TO_TICKS(2000));
                if (sent < decoded) {
                    gDroppedChunks.fetch_add(1);
                }
            }
            off += take;
        }

        pos = spanEnd + 1;
    }
}

// -----------------------------------------------------------------------------
// Control fields (serverContent.modelTurn is deliberately filtered out)
// -----------------------------------------------------------------------------
static void queueCall(JsonObject call) {
    const char* id   = call["id"];
    const char* name = call["name"];
    if (id == nullptr || name == nullptr) return;

    // Every call must be answered or the model stalls.
    if (sCallCount >= MAX_CALLS
        || strlen(id) >= sizeof(ToolCall::id)
        || strlen(name) >= sizeof(ToolCall::name)
        || measureJson(call["args"]) >= sizeof(ToolCall::args)) {
        sendToolResponse(id, name, false, "busy or arguments too long");
        return;
    }

    ToolCall& c = sCalls[sCallCount++];
    strlcpy(c.id, id, sizeof(c.id));
    strlcpy(c.name, name, sizeof(c.name));
    if (call["args"].isNull()) {
        strlcpy(c.args, "{}", sizeof(c.args));
    } else {
        serializeJson(call["args"], c.args, sizeof(c.args));
    }
    Serial.printf("[GEMINI] <-- toolCall %s\n", c.name);
}

static void parseControl(const uint8_t* buf, size_t len) {
    JsonDocument filter(&sJsonAlloc);
    filter["setupComplete"]           = true;
    filter["goAway"]                  = true;
    filter["sessionResumptionUpdate"] = true;
    filter["toolCall"]                = true;
      filter["bunduqToolRes"]           = true;
    JsonObject sc = filter["serverContent"].to<JsonObject>();
    sc["turnComplete"]        = true;
    sc["interrupted"]         = true;
    sc["inputTranscription"]  = true;
    sc["outputTranscription"] = true;

    JsonDocument doc(&sJsonAlloc);
    DeserializationError err = deserializeJson(doc, (const char*)buf, len,
                                               DeserializationOption::Filter(filter));
    if (err) {
        Serial.printf("[GEMINI] control parse failed: %s\n", err.c_str());
        return;
    }

  JsonObject btr = doc["bunduqToolRes"];
if (!btr.isNull()) {
    ToolJob* job = (ToolJob*)heap_caps_malloc(sizeof(ToolJob), MALLOC_CAP_SPIRAM);
    char* reply  = (char*)heap_caps_malloc(TOOL_BYTES, MALLOC_CAP_SPIRAM);
    if (job && reply) {
        memset(job, 0, sizeof(ToolJob));
        strlcpy(job->call.id,   btr["id"]   | "", sizeof(job->call.id));
        strlcpy(job->call.name, btr["name"] | "", sizeof(job->call.name));
        job->gen    = sGen;
        job->reply  = reply;
        job->status = 200;
        serializeJson(btr["result"], reply, TOOL_BYTES);
        if (xQueueSend(sDone, &job, 0) != pdTRUE) {
            heap_caps_free(reply);
            heap_caps_free(job);
        }
    } else {
        heap_caps_free(reply);
        heap_caps_free(job);
    }
    return;
}
  
    if (!doc["setupComplete"].isNull()) {
        sSetupComplete = true;
        Serial.println("[GEMINI] setupComplete");
    }
    if (!doc["goAway"].isNull()) {
        sGoAway = true;
        Serial.println("[GEMINI] goAway — will recycle at the next turn boundary");
    }

    JsonVariant sru = doc["sessionResumptionUpdate"];
    if (!sru.isNull() && sru["resumable"].as<bool>()) {
        const char* h = sru["newHandle"];
        if (h != nullptr) sResumeHandle = h;
    }

    for (JsonObject call : doc["toolCall"]["functionCalls"].as<JsonArray>()) {
        queueCall(call);
    }

    JsonVariant content = doc["serverContent"];
    if (content.isNull()) return;

    const char* inTxt = content["inputTranscription"]["text"];
    if (inTxt != nullptr && *inTxt) {
#if LOG_TRANSCRIPTS
        Serial.printf("[YOU] %s\n", inTxt);
#endif
        oledSubtitleUser(inTxt);
    }

    const char* outTxt = content["outputTranscription"]["text"];
    if (outTxt != nullptr && *outTxt) {
#if LOG_TRANSCRIPTS
        Serial.printf("[RIO] %s\n", outTxt);
#endif
        oledSubtitleRio(outTxt);
    }

    if (content["interrupted"].as<bool>()) {
        gFlushPlayback.store(true);   // spkTask performs the reset
        Serial.println("[GEMINI] interrupted");
    }

    if (content["turnComplete"].as<bool>() && gConv.load() == CONV_SPEAKING) {
        gTurnComplete.store(true);
    }
}

static void dropSession() {
    sSetupComplete = false;
    sCallCount     = 0;
    sGen++;                 // in-flight /tool replies are now stale
}

static void onWsEvent(WsEvent ev, const uint8_t* payload, size_t len, void* user) {
    (void)user;
    switch (ev) {
        case WS_MESSAGE:
            extractAudio(payload, len);
            parseControl(payload, len);
            break;
        case WS_OVERFLOW:
            gOverflows.fetch_add(1);
            break;
        case WS_DISCONNECTED:
            dropSession();
            break;
        default:
            break;
    }
}

bool geminiBegin() {
    scratch  = (char*)heap_caps_malloc(SCRATCH_BYTES, MALLOC_CAP_SPIRAM);
    sHttpBuf = (char*)heap_caps_malloc(HTTP_BYTES, MALLOC_CAP_SPIRAM);
    sCalls   = (ToolCall*)heap_caps_malloc(MAX_CALLS * sizeof(ToolCall), MALLOC_CAP_SPIRAM);
    sJobs    = xQueueCreate(MAX_CALLS, sizeof(ToolJob*));
    sDone    = xQueueCreate(MAX_CALLS, sizeof(ToolJob*));
    if (!scratch || !sHttpBuf || !sCalls || !sJobs || !sDone) {
        Serial.println("[GEMINI] allocation failed");
        return false;
    }
    return xTaskCreatePinnedToCore(toolTask, "tool", 10240, NULL, 3, NULL, 0) == pdPASS;
}

// -----------------------------------------------------------------------------
// Session: /token -> setup message + WebSocket address
// -----------------------------------------------------------------------------
static void addPlaySongTools(JsonArray decls) {
    JsonObject play = decls.add<JsonObject>();
    play["name"]        = MUSIC_TOOL_NAME;
    play["description"] = "Play one specific song on the speaker. Returns 'searching' "
                          "immediately; you are told later if it cannot be played.";
    JsonObject p = play["parameters"].to<JsonObject>();
    p["type"] = "OBJECT";
    p["properties"]["query"]["type"]        = "STRING";
    p["properties"]["query"]["description"] = "Song name, optionally with the artist, plain words";
    p["required"].to<JsonArray>().add("query");

    JsonObject stop = decls.add<JsonObject>();
    stop["name"]        = MUSIC_STOP_TOOL_NAME;
    stop["description"] = "Stop the song or radio that is playing, when the user asks.";
}

static bool fetchSession(String& host, String& path) {
    JsonDocument req(&sJsonAlloc);
    req.to<JsonObject>();
    if (sVoiceNow.length()) req["voice_now"]    = sVoiceNow;
    if (sLangNow.length())  req["language_now"] = sLangNow;
    String body;
    serializeJson(req, body);

    int status = 0;
    const bool got = workerPost("/token", body, sHttpBuf, HTTP_BYTES, &status);
    if (status != 200) {
        Serial.printf("[TOKEN] request failed, status=%d\n", status);
        if (status <= 0) {
            liveFail("Token TLS/net %d", status);
        } else {
            // The Worker's error body: {"error","message","detail":{"upstream_status"}}
            int up = 0;
            if (got) {
                JsonDocument ed(&sJsonAlloc);
                if (!deserializeJson(ed, (const char*)sHttpBuf)) {
                    up = ed["detail"]["upstream_status"] | 0;
                    Serial.printf("[TOKEN] worker: %s - %s\n",
                                  (const char*)(ed["error"] | "?"),
                                  (const char*)(ed["message"] | ""));
                }
            }
            if (up > 0) liveFail("Token HTTP %d/%d", status, up);
            else        liveFail("Token HTTP %d", status);
        }
        return false;
    }
    if (!got) {
        liveFail("Token read err");
        return false;
    }

    // Trim to the outermost { ... } (drops whitespace, a BOM, or stray chunk
    // framing). The setup nests deeper than ArduinoJson v7's default limit of
    // 10 (tools > functionDeclarations > parameters > properties > emotion >
    // enum), which fails with TooDeep, so the limit is raised to 32.
    char* json = nullptr;
    {
        char* s = strchr(sHttpBuf, '{');
        char* e = strrchr(sHttpBuf, '}');
        if (s && e && e >= s) {
            e[1] = '\0';
            json = s;
        }
    }

    JsonDocument doc(&sJsonAlloc);
    DeserializationError jerr = DeserializationError::EmptyInput;
    if (json) {
        jerr = deserializeJson(doc, (const char*)json,
                               DeserializationOption::NestingLimit(32));
    }
    if (jerr) {
        const char* src = json ? json : sHttpBuf;
        char head[20];
        size_t n = 0;
        for (; n < 18 && src[n]; n++) {
            head[n] = (src[n] >= 32 && src[n] < 127) ? src[n] : '.';
        }
        head[n] = '\0';
        Serial.printf("[TOKEN] JSON error %s, body starts: %.60s\n", jerr.c_str(), src);
        if (jerr == DeserializationError::InvalidInput
            || jerr == DeserializationError::IncompleteInput
            || jerr == DeserializationError::EmptyInput) {
            liveFail("Token JSON: %s", head);      // first ~18 chars of the body
        } else {
            liveFail("Token JSON: %s", jerr.c_str());   // e.g. TooDeep, NoMemory
        }
        return false;
    }

    const char* token = doc["token"];
    const char* wsUrl = doc["ws_url"];
    const char* model = doc["model"] | "";
    JsonObject setup  = doc["setup"]["setup"];
    if (!token || !wsUrl || setup.isNull() || strncmp(wsUrl, "wss://", 6) != 0) {
        Serial.println("[TOKEN] reply is missing fields");
        liveFail("Token fields missing");
        return false;
    }
    if (strcmp(model, BUNDUQ_LIVE_MODEL) != 0) {
        Serial.printf("[TOKEN] refused model '%s': only " BUNDUQ_LIVE_MODEL "\n", model);
        liveFail("Token model refused");
        return false;
    }

    String workerBase = BUNDUQ_WORKER_URL;
    while (workerBase.endsWith("/")) workerBase.remove(workerBase.length() - 1);
    if (workerBase.startsWith("https://")) workerBase.remove(0, 8);
    else if (workerBase.startsWith("http://")) workerBase.remove(0, 7);
    const int baseSlash = workerBase.indexOf('/');
    host = (baseSlash >= 0) ? workerBase.substring(0, baseSlash) : workerBase;
    path = "/live?device_token=";
    path += BUNDUQ_DEVICE_TOKEN;
    path += "&access_token=";
    path += token;

    // Keep RIO's echo-tuned VAD, context compression and resumption
    // to<JsonObject>() clears the object, so read the Worker's value first
    const int silenceMs =
        setup["realtimeInputConfig"]["automaticActivityDetection"]["silenceDurationMs"] | 380;
    JsonObject vad = setup["realtimeInputConfig"]["automaticActivityDetection"].to<JsonObject>();
 vad["startOfSpeechSensitivity"] = VAD_START_SENSITIVITY;
 vad["endOfSpeechSensitivity"]   = VAD_END_SENSITIVITY;
 vad["prefixPaddingMs"]          = VAD_PREFIX_PADDING_MS;
 vad["silenceDurationMs"]        = VAD_SILENCE_DURATION_MS;

    setup["contextWindowCompression"]["triggerTokens"] = 104857;
    setup["contextWindowCompression"]["slidingWindow"]["targetTokens"] = 52428;

    JsonObject resume = setup["sessionResumption"].to<JsonObject>();
    if (sResumeHandle.length()) resume["handle"] = sResumeHandle;

    setup["inputAudioTranscription"].to<JsonObject>();    // captions
    setup["outputAudioTranscription"].to<JsonObject>();

    JsonArray decls = setup["tools"][0]["functionDeclarations"];
    if (decls.isNull()) {
        Serial.println("[TOKEN] setup has no tool list");
        liveFail("Token no tool list");
        return false;
    }
    addPlaySongTools(decls);

    String system = setup["systemInstruction"]["parts"][0]["text"] | "";
    system += "\n\nFor one specific song use " MUSIC_TOOL_NAME
              "; for radio, genres or Quran use play_radio.";
    char stamp[64];
    if (timeNowLocal(stamp, sizeof(stamp))) {
        system += "\nCurrent local time: ";
        system += stamp;
    }
    setup["systemInstruction"]["parts"][0]["text"] = system;

    if (doc.overflowed() || measureJson(doc["setup"]) >= SCRATCH_BYTES) {
        Serial.println("[TOKEN] setup message too large");
        liveFail("Token setup too big");
        return false;
    }
    sSetupLen = serializeJson(doc["setup"], scratch, SCRATCH_BYTES);
    Serial.printf("[TOKEN] ok, model=%s voice=%s setup=%u B\n",
                  model, doc["voice"] | "?", (unsigned)sSetupLen);
    return true;
}

bool geminiConnect() {
    sSetupComplete = false;
    sGoAway        = false;

    // WsClient::begin() stores host/path as raw pointers (it does not copy
    // them), and they point into the two static Strings below, which
    // fetchSession() is about to rewrite. Close any socket still open FIRST so
    // no live connection can ever hold a pointer into freed String storage and
    // the old TLS session is released before a new one is built.
    if (ws.isConnected()) {
        ws.disconnect();
        dropSession();
    }

    static String host;
    static String path;
    if (!fetchSession(host, path)) return false;

    // begin() again each time: every token gives a new path. It only re-points
    // the client at the new strings and the same caller-owned rx buffer
    // (gWsRxBuf, allocated once), so nothing is allocated here.
    // TLS to Google stays verified against GTS Root R1.
     ws.begin(host.c_str(), 443, path.c_str(), nullptr,
             gWsRxBuf, WS_RX_ASSEMBLY_BYTES);
    ws.onEvent(onWsEvent, nullptr);

    if (!ws.connect()) {
        liveFail("WS connect fail");
        return false;
    }

    if (!ws.sendText(scratch, sSetupLen)) {
        Serial.println("[GEMINI] failed to send setup");
        liveFail("WS setup send fail");
        ws.disconnect();
        return false;
    }

    uint32_t start = millis();
    while (!sSetupComplete && millis() - start < 10000) {
        if (!ws.poll(50)) {
            Serial.println("[GEMINI] disconnected while waiting for setupComplete");
            liveFail("WS closed in setup");
            sResumeHandle = "";   // in case the handle was the problem
            return false;
        }
        delay(5);
    }

    if (!sSetupComplete) {
        Serial.println("[GEMINI] timed out waiting for setupComplete");
        liveFail("WS setup timeout");
        sResumeHandle = "";
        ws.disconnect();
        return false;
    }

    if (sAnnounce.length() && sendUserText(sAnnounce)) {
        sAnnounce = "";
    }
    return true;
}

void geminiDisconnect() {
    ws.disconnect();
    dropSession();
}

bool geminiIsConnected() {
    return ws.isConnected() && sSetupComplete;
}

bool geminiPoll(uint32_t maxMs) {
    return ws.poll(maxMs);
}

bool geminiSendRaw(const char* json, size_t len) {
    return ws.sendText(json, len);
}

bool geminiBuildAudioMessage(const int16_t* pcm, size_t samples,
                             char* dst, size_t cap, size_t* outLen) {
    static const char PRE[]  = "{\"realtimeInput\":{\"audio\":{\"data\":\"";
    static const char POST[] = "\",\"mimeType\":\"audio/pcm;rate=" TOSTR(MIC_SAMPLE_RATE) "\"}}}";

    const size_t preLen   = sizeof(PRE) - 1;
    const size_t postLen  = sizeof(POST) - 1;
    const size_t rawBytes = samples * sizeof(int16_t);

    if (preLen + b64EncodedLen(rawBytes) + postLen > cap) return false;

    memcpy(dst, PRE, preLen);
    size_t enc = 0;
    if (!b64Encode((const uint8_t*)pcm, rawBytes, dst + preLen, cap - preLen, &enc)) {
        return false;
    }
    memcpy(dst + preLen + enc, POST, postLen);
    *outLen = preLen + enc + postLen;
    return true;
}

// -----------------------------------------------------------------------------
// Tool handling
// -----------------------------------------------------------------------------
static void handleLocalOrQueue(const ToolCall& c) {
    JsonDocument args(&sJsonAlloc);
    deserializeJson(args, (const char*)c.args);

    if (strcmp(c.name, MUSIC_TOOL_NAME) == 0) {
        const char* q = args["query"] | "";
        const bool ok = *q && musicRequest(q);
        if (ok) {
            radioHide();
            oledTriggerTool(OLED_TOOL_MUSIC);
            oledSetMode(OLED_MODE_PROCESSING);
        }
        sendToolResponse(c.id, c.name, ok, ok ? "searching" : "unavailable");
        return;
    }

    if (strcmp(c.name, MUSIC_STOP_TOOL_NAME) == 0) {
        const bool was = musicIsActive();
        musicStop();
        radioHide();
        sendToolResponse(c.id, c.name, true, was ? "stopped" : "nothing_playing");
        return;
    }

    // Device-only tools: no round trip (set_emotion precedes every reply)
    if (strcmp(c.name, "set_emotion") == 0) {
        const char* e = args["emotion"] | "neutral";
        tftSetEmotion(e);
        sendToolResponse(c.id, c.name, true, "ok");
        return;
    }

    if (strcmp(c.name, "show_help") == 0) {
        oledLog("Tap: stop or sleep. Hold 5s: restart");
        sendToolResponse(c.id, c.name, true,
                         "Tap the button to interrupt or to sleep and wake. "
                         "Hold it five seconds to restart.");
        return;
    }

    if (strcmp(c.name, "start_pomodoro") == 0) {
        if (strcmp(args["action"] | "", "stop") == 0) {
            tftPomodoroStop();
            sendToolResponse(c.id, c.name, true, "timer stopped");
            return;
        }
        long secs = (long)((args["minutes"] | 0.0f) * 60.0f) + (args["seconds"] | 0L);
        if (secs <= 0) secs = 25 * 60;
        if (secs > 99 * 60) secs = 99 * 60;
        tftPomodoroStart((uint32_t)secs, args["label"] | "Focus");
        char msg[48];
        snprintf(msg, sizeof(msg), "timer started: %ld seconds", secs);
        sendToolResponse(c.id, c.name, true, msg);
        return;
    }

    static const char* const REMOTE[] = {
        "save_memory", "recall_memory", "web_search", "play_radio",
        "set_language", "set_voice", "get_time_prayers"
    };
    bool remote = false;
    for (const char* n : REMOTE) {
        if (strcmp(c.name, n) == 0) remote = true;
    }
    if (!remote) {
        sendToolResponse(c.id, c.name, false, "unknown_tool");
        return;
    }

    JsonDocument wrap(&sJsonAlloc);
    JsonObject req = wrap["bunduqToolReq"].to<JsonObject>();
    req["id"]   = c.id;
    req["name"] = c.name;
    req["args"] = serialized(c.args);
    if (sendDoc(wrap)) {
        oledSetMode(OLED_MODE_PROCESSING);
    } else {
        sendToolResponse(c.id, c.name, false, "ws_send_failed");
    }
}


// Hand the first usable radio_candidates entry to music.cpp's URL player.
//
// bunduqRadioPlayUrl() does its own musicStop() and playback flush and only
// QUEUES the stream, so this loop must not call musicStop() itself (that would
// cancel the stream just queued by an earlier iteration) and a true return
// means "queued", not "audio is flowing". If the station later fails to open,
// musicTask retries it, then reports through musicTakeNotice().
static bool startRadio(JsonArray candidates) {
    for (JsonObject c : candidates) {
        const char* url   = c["url"];
        const char* codec = c["codec"] | "";

        if (url == nullptr || *url == '\0') continue;
        if (*codec && strcasecmp(codec, "MP3") != 0) continue;   // MP3 decoder only
        if (strncmp(url, "http://", 7) != 0 && strncmp(url, "https://", 8) != 0) continue;

        if (bunduqRadioPlayUrl(url)) {
            oledMusicStart(c["name"] | "Radio");
            sRadioShown = true;
            return true;
        }
        // Refused: URL too long for the player, or its request queue is full
        Serial.printf("[RADIO] candidate not accepted: %s\n", url);
    }
    radioHide();
    return false;
}

static void handleReply(ToolJob* job) {
    const char* id    = job->call.id;
    const char* name  = job->call.name;
    const bool  stale = job->gen != sGen;

    JsonDocument r(&sJsonAlloc);
    const bool parsed = job->status == 200
                        && !deserializeJson(r, (const char*)job->reply);
    const bool ok     = parsed && (r["ok"] | false);
    const char* text  = parsed ? (r["text"] | "") : "The service is not available right now.";

    // Settings are already saved on the Worker, so apply them even if stale
    if (ok && strcmp(name, "set_language") == 0) {
        sLangNow = r["language"] | "";
    }
    if (ok && strcmp(name, "set_voice") == 0 && (r["reconnect"] | false)) {
        sVoiceNow = r["voice"] | "";
        sAnnounce = r["announce_prompt"] | "";
        // A resumption handle belongs to a session created with the OLD voice;
        // reusing it could bring that voice back. Start a fresh session.
        sResumeHandle = "";
        Serial.println("[GEMINI] voice changed — reconnecting");
        gFlushPlayback.store(true);
        geminiDisconnect();           // netTask reconnects at once
        return;
    }

    if (stale) return;

    if (ok && strcmp(name, "play_radio") == 0) {
        const bool started = startRadio(r["candidates"]);
        sendToolResponse(id, name, started,
                         started ? text : "The radio could not be started on this device.");
        return;
    }

    sendToolResponse(id, name, ok, *text ? text : (ok ? "done" : "failed"));
}

bool geminiServicePendingToolCall() {
    bool did = false;

    if (sRadioShown && !musicIsActive()) radioHide();

    const int count = sCallCount;
    for (int i = 0; i < count && i < sCallCount; i++) {
        handleLocalOrQueue(sCalls[i]);
        did = true;
    }
    sCallCount = 0;

    ToolJob* job = nullptr;
    while (xQueueReceive(sDone, &job, 0) == pdTRUE) {
        handleReply(job);
        heap_caps_free(job->reply);
        heap_caps_free(job);
        did = true;
    }
    return did;
}

bool geminiPumpMusicNotices() {
    char notice[160];
    if (!musicTakeNotice(notice, sizeof(notice))) return false;
    radioHide();
    Serial.printf("[MUSIC] --> notifying model: %s\n", notice);
    return sendModelNote(notice);
}

bool geminiPumpNewsNotices() {
    char notice[NEWS_HEADLINES_MAX + 96];
    if (!newsTakeNotice(notice, sizeof(notice))) return false;
    return sendModelNote(notice);
}

bool geminiPumpHolidayNotices() {
    char notice[HOLIDAYS_TEXT_MAX + 96];
    if (!holidayTakeNotice(notice, sizeof(notice))) return false;
    return sendModelNote(notice);
}

bool geminiShouldRecycle() {
    return sGoAway || ws.connectedForMs() > SESSION_RECYCLE_MS;
}
