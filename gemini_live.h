#ifndef GEMINI_LIVE_H
#define GEMINI_LIVE_H

#include <Arduino.h>

// Gemini Live through the Bunduq Cloudflare Worker.
// secrets.h must define BUNDUQ_WORKER_URL ("https://name.account.workers.dev")
// and BUNDUQ_DEVICE_TOKEN. The Gemini API key stays on the Worker.

/** One-time init: buffers and the /tool worker task. */
bool geminiBegin();

/** POST /token, WebSocket connect, send setup, wait for setupComplete. */
bool geminiConnect();

void geminiDisconnect();
bool geminiIsConnected();

/** Pump the socket; fires the internal message handler. */
bool geminiPoll(uint32_t maxMs);

/** Send a pre-built JSON frame (produced by geminiBuildAudioMessage). */
bool geminiSendRaw(const char* json, size_t len);

bool geminiBuildAudioMessage(const int16_t* pcm, size_t samples,
                             char* dst, size_t cap, size_t* outLen);

/**
 * Service queued tool calls and finished /tool requests. netTask only, between
 * polls. May disconnect (set_voice); netTask then reconnects.
 */
bool geminiServicePendingToolCall();

/** Notice pumps: netTask only, between polls. */
bool geminiPumpMusicNotices();
bool geminiPumpNewsNotices();
bool geminiPumpHolidayNotices();

/** True once the server has asked us to reconnect, or the session is stale. */
bool geminiShouldRecycle();

/**
 * Start streaming an MP3 URL. gemini_live.cpp has a weak stub returning false;
 * music.cpp must provide the real one. It has to copy `url`, return without
 * blocking, and be covered by musicIsActive()/musicIsPlaying()/musicStop().
 */
bool bunduqRadioPlayUrl(const char* url);

#endif  // GEMINI_LIVE_H
