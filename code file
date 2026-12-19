/*
  Meeting Recorder - ESP32-C3 SuperMini + INMP441 I2S microphone
  - Own WiFi "MeetingRecorder-Setup" (password 12345678) is always on: open http://192.168.4.1
  - Also joins your home WiFi: the address is shown at the bottom of every page (or http://meetingrec.local)
  - Records in 15 s parts to the board's flash -> ElevenLabs Speech-to-Text -> transcript -> Google Gemini summary
  - Physical button on GPIO7 (to GND) also starts/stops recording

  Libraries: ArduinoJson 7.x (Library Manager). Board package: esp32 by Espressif 3.x
  Tools menu: Board "ESP32C3 Dev Module", USB CDC On Boot "Enabled",
              Partition Scheme "No OTA (2MB APP/2MB SPIFFS)", Flash Size 4MB

  Wiring (INMP441 -> C3 SuperMini): VDD-3V3, GND-GND, SCK-GPIO4, WS-GPIO5, SD-GPIO6, L/R-GND
  Record button: GPIO7 -> button -> GND
  Recovery: hold the BOOT button while powering on to skip the home WiFi.
*/
#include <WiFi.h>
#include <esp_http_server.h>
#include <vector>
#include <algorithm>
#include <time.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <LittleFS.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <ArduinoJson.h>
#include <ESP_I2S.h>
#include <freertos/stream_buffer.h>

// ---------- Pins and constants ----------
#define PIN_BCLK 4
#define PIN_WS 5
#define PIN_DIN 6
#define PIN_BOOT 9
#define PIN_LED 8                // SuperMini LED is on GPIO8 and lights when the pin is LOW
#define PIN_BTN 7                // Record toggle button (to GND, internal pull-up)
#define SAMPLE_RATE 16000
#define CHUNK_SEC 15
#define CHUNK_SAMPLES (outRate * CHUNK_SEC)
#define CHUNK_BYTES (outRate * 2 * CHUNK_SEC)
#define MIN_FREE_FLASH (CHUNK_BYTES + 120000)    // free storage needed to start a meeting
#define CHUNK_MIN_FREE (CHUNK_BYTES + 40000)     // free storage needed to start a new 15 s part
#define AP_SSID "MeetingRecorder-Setup"
#define AP_PASS "12345678"
#define HOSTNAME "meetingrec"
#define BOUNDARY "----ESP32MeetingRec"

// ---------- Types and globals ----------
struct Settings { String ssid, pass, elKey, aiKey, model, lang, theme, sumLang; int gain, rate; float tz, txp; } cfg;
struct Chunk { uint32_t id, part, samples, startSec; bool silent; };
enum State { IDLE, RECORDING, FINISHING };

Preferences prefs;
I2SClass i2s;
StreamBufferHandle_t sb;
QueueHandle_t readyQ;

bool netReady = false;
bool online() { return WiFi.status() == WL_CONNECTED; }
volatile State state = IDLE;
volatile bool stopReq = false, recorderActive = false, writerActive = false, summarizing = false;
volatile uint32_t recStartMs = 0, chunksTotal = 0, chunksDone = 0, dropped = 0, summaryJob = 0;
volatile uint32_t chunksSilent = 0, chunksEmpty = 0, micPeakMax = 0, micTimeouts = 0, micMaxL = 0, micMaxR = 0;
volatile uint32_t meetingId = 0;
volatile uint32_t outRate = 8000;       // sample rate of the saved audio: 8000 (light) or 16000 (best)
volatile bool testBusy = false;
volatile int32_t micRawL[6] = {0, 0, 0, 0, 0, 0};   // first raw left-channel words of the last read (for diagnosis)
uint32_t testSamples = 0;
String lastError, toolMsg;
String pendingSumLang;                 // language chosen for the current summary job

// Button debounce
uint32_t btnLastChange = 0;
bool btnLastState = true;              // true = released (pull-up)
bool btnStable = true;

// SoftAP keep-alive
uint32_t lastApCheck = 0;

// ---------- Small helpers ----------
String path(uint32_t id, const char* ext) { return "/m/" + String(id) + ext; }
String chunkPath(uint32_t id, uint32_t part) { return "/c/" + String(id) + "_" + String(part) + ".pcm"; }

String readFile(const String& p) {
  File f = LittleFS.open(p, "r");
  if (!f) return "";
  String s = f.readString();
  f.close();
  return s;
}

size_t fileSize(const String& p) {
  File f = LittleFS.open(p, "r");
  if (!f) return 0;
  size_t n = f.size();
  f.close();
  return n;
}

String readTail(const String& p, size_t maxLen) {          // last part of a (possibly large) text file
  File f = LittleFS.open(p, "r");
  if (!f) return "";
  size_t sz = f.size(), start = sz > maxLen ? sz - maxLen : 0;
  f.seek(start);
  String s = f.readString();
  f.close();
  size_t i = 0;
  if (start) while (i < s.length() && (((uint8_t)s[i]) & 0xC0) == 0x80) i++;   // do not cut a UTF-8 character
  return i ? s.substring(i) : s;
}

void appendFile(const String& p, const String& s) {
  File f = LittleFS.open(p, "a");
  if (f) { f.print(s); f.close(); }
}

bool fileHasRealText(const String& p) {                    // true if at least one part was really converted to text
  File f = LittleFS.open(p, "r");
  if (!f) return false;
  bool ok = false;
  while (f.available() && !ok) {
    String line = f.readStringUntil('\n');
    if (line.length() > 9 && line[0] == '[' && line[8] != '(') ok = true;
  }
  f.close();
  return ok;
}

String hint(const String& k) { return k.length() > 4 ? k.substring(k.length() - 4) : ""; }

void put16(uint8_t* p, uint16_t v) { memcpy(p, &v, 2); }
void put32(uint8_t* p, uint32_t v) { memcpy(p, &v, 4); }

void wavHeader(uint8_t* h, uint32_t dataLen) {
  memcpy(h, "RIFF", 4); put32(h + 4, 36 + dataLen); memcpy(h + 8, "WAVEfmt ", 8);
  put32(h + 16, 16); put16(h + 20, 1); put16(h + 22, 1);
  put32(h + 24, outRate); put32(h + 28, outRate * 2); put16(h + 32, 2); put16(h + 34, 16);
  memcpy(h + 36, "data", 4); put32(h + 40, dataLen);
}

void loadCfg() {
  prefs.begin("rec", true);
  cfg.ssid = prefs.getString("ssid", "");
  cfg.pass = prefs.getString("pass", "");
  cfg.elKey = prefs.getString("elk", "");
  cfg.aiKey = prefs.getString("gk", "");
  cfg.model = prefs.getString("gmodel", "gemini-3.5-flash");
  cfg.lang = prefs.getString("lang", "");
  cfg.theme = prefs.getString("theme", "light");
  cfg.sumLang = prefs.getString("sumlang", "");          // empty = same as transcript
  cfg.gain = prefs.getInt("gain", 8);
  cfg.rate = prefs.getInt("rate", 8000);
  outRate = cfg.rate;
  cfg.tz = prefs.getFloat("tz", 5.5);
  cfg.txp = prefs.getFloat("txp", 5.0);   // WiFi power in dBm: 5 works on many SuperMini boards
  prefs.end();
}

// ---------- Microphone (INMP441) ----------
static int64_t dcL = 0, dcR = 0;                         // slow average of each channel = the microphone's DC offset
static bool dcInit = false;

size_t readMic(int16_t* out, size_t maxN) {              // reads up to 500 samples, 16-bit mono, DC offset removed
  bool half = (outRate == 8000);                          // 8 kHz mode: read twice the frames, average pairs
  size_t want = half ? maxN * 2 : maxN;
  if (want > 500) want = 500;
  static int32_t raw[1000];
  size_t got = i2s.readBytes((char*)raw, want * 8) / 8;  // stereo frames: 24-bit sample in a 32-bit slot
  for (int k = 0; k < 6 && k < (int)got; k++) micRawL[k] = raw[2 * k];
  long long el = 0, er = 0;
  for (size_t i = 0; i < got; i++) {
    int32_t xl = raw[2 * i] >> 8, xr = raw[2 * i + 1] >> 8;       // 24-bit samples
    if (!dcInit) { dcL = (int64_t)xl << 10; dcR = (int64_t)xr << 10; dcInit = true; }
    dcL += (((int64_t)xl << 10) - dcL) >> 10;                     // follow the DC offset (time constant about 64 ms)
    dcR += (((int64_t)xr << 10) - dcR) >> 10;
    raw[2 * i] = xl - (int32_t)(dcL >> 10);                       // keep only the changing part: the sound
    raw[2 * i + 1] = xr - (int32_t)(dcR >> 10);
    el += llabs((long long)raw[2 * i]);
    er += llabs((long long)raw[2 * i + 1]);
  }
  if (got) { uint32_t la = (uint32_t)(el / (long long)got), ra = (uint32_t)(er / (long long)got); if (la > micMaxL) micMaxL = la; if (ra > micMaxR) micMaxR = ra; }
  int ch = er > el ? 1 : 0;                               // use whichever channel carries the sound (L/R pin wiring)
  int32_t pk = 0;
  for (size_t i = 0; i < got; i++) {
    int32_t v = (int32_t)(((int64_t)raw[2 * i + ch] * cfg.gain) >> 7);
    v = constrain(v, -32768, 32767);
    out[i] = (int16_t)v;
    int32_t a = abs(v);
    if (a > pk) pk = a;
  }
  if ((uint32_t)pk > micPeakMax) micPeakMax = pk;
  if (!got) micTimeouts++;
  if (half) {
    size_t m = got / 2;
    for (size_t j = 0; j < m; j++) out[j] = (int16_t)(((int32_t)out[2 * j] + out[2 * j + 1]) / 2);
    return m;
  }
  return got;
}

String rawHex() {
  char b[64];
  snprintf(b, sizeof b, "%08X %08X %08X %08X", (unsigned)micRawL[0], (unsigned)micRawL[1], (unsigned)micRawL[2], (unsigned)micRawL[3]);
  return String(b);
}

bool startMic() {
  i2s.setPins(PIN_BCLK, PIN_WS, -1, PIN_DIN);
  return i2s.begin(I2S_MODE_STD, SAMPLE_RATE, I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO, I2S_STD_SLOT_BOTH);
}

void restartMic() {                                      // fresh I2S start: clears any stuck state
  i2s.end();
  dcInit = false;
  delay(30);
  if (!startMic()) Serial.println("Microphone (I2S) failed to restart.");
}

void micSelfCheck() {                                    // printed in the Serial Monitor at boot
  static int16_t b[500];
  micMaxL = micMaxR = micTimeouts = 0;
  for (int i = 0; i < 8; i++) readMic(b, 500);
  Serial.printf("Mic check: left signal %u, right signal %u, read timeouts %u (0 and 0 = silent; a working mic in a quiet room shows a few hundred or more)\n",
                (unsigned)micMaxL, (unsigned)micMaxR, (unsigned)micTimeouts);
  Serial.println("Raw left samples (hex): " + rawHex());
  micPeakMax = 0;
}

// ---------- Streams: send big bodies from flash without needing RAM for them ----------
class UploadStream : public Stream {                     // multipart body: form fields + WAV header + PCM file
 public:
  explicit UploadStream(const String& fp) {
    f_ = LittleFS.open(fp, "r");
    opened_ = (bool)f_;
    dataLen_ = opened_ ? (f_.size() & ~1U) : 0;
    pre_ = String("--") + BOUNDARY + "\r\nContent-Disposition: form-data; name=\"model_id\"\r\n\r\nscribe_v1\r\n";
    if (cfg.lang.length())
      pre_ += String("--") + BOUNDARY + "\r\nContent-Disposition: form-data; name=\"language_code\"\r\n\r\n" + cfg.lang + "\r\n";
    pre_ += String("--") + BOUNDARY + "\r\nContent-Disposition: form-data; name=\"file\"; filename=\"chunk.wav\"\r\nContent-Type: audio/wav\r\n\r\n";
    post_ = String("\r\n--") + BOUNDARY + "--\r\n";
    wavHeader(wav_, dataLen_);
    total_ = pre_.length() + 44 + dataLen_ + post_.length();
  }
  ~UploadStream() { if (opened_) f_.close(); }
  bool ok() const { return opened_ && dataLen_ > 0; }
  size_t total() const { return total_; }
  int available() override { return (int)(total_ - pos_); }
  int read() override { uint8_t c; return fill(&c, 1) ? c : -1; }
  int peek() override { return -1; }
  size_t write(uint8_t) override { return 0; }
  size_t readBytes(char* b, size_t n) override { return fill((uint8_t*)b, n); }
 private:
  size_t fill(uint8_t* dst, size_t n) {
    size_t out = 0, preLen = pre_.length(), fileEnd = preLen + 44 + dataLen_;
    while (out < n && pos_ < total_) {
      size_t take, room = n - out;
      if (pos_ < preLen) { take = preLen - pos_; if (take > room) take = room; memcpy(dst + out, pre_.c_str() + pos_, take); }
      else if (pos_ < preLen + 44) { size_t off = pos_ - preLen; take = 44 - off; if (take > room) take = room; memcpy(dst + out, wav_ + off, take); }
      else if (pos_ < fileEnd) { take = fileEnd - pos_; if (take > room) take = room; take = f_.read(dst + out, take); if (!take) { pos_ = total_; break; } }
      else { size_t off = pos_ - fileEnd; take = post_.length() - off; if (take > room) take = room; memcpy(dst + out, post_.c_str() + off, take); }
      pos_ += take;
      out += take;
    }
    return out;
  }
  File f_;
  bool opened_ = false;
  String pre_, post_;
  uint8_t wav_[44];
  size_t dataLen_ = 0, total_ = 0, pos_ = 0;
};

class JsonBodyStream : public Stream {                   // Gemini request: JSON prefix + transcript file (JSON-escaped) + suffix
 public:
  explicit JsonBodyStream(const String& fp, const String& sumLang) {
    f_ = LittleFS.open(fp, "r");
    opened_ = (bool)f_;
    String langInstr;
    if (sumLang == "en") langInstr = "Write the entire notes in English. ";
    else if (sumLang == "pa") langInstr = "Write the entire notes in Punjabi (Gurmukhi script). ";
    else if (sumLang == "hi") langInstr = "Write the entire notes in Hindi (Devanagari script). ";
    else if (sumLang == "hinglish") langInstr = "Write the entire notes in Hinglish (Hindi mixed with English words, Roman script is fine). ";
    else langInstr = "Write meeting notes in the same language as the transcript. ";

    pre_ = "{\"contents\":[{\"parts\":[{\"text\":\""
           "Below is a machine-made transcript of a meeting. It has [mm:ss] timestamps, no speaker names, and may contain recognition errors. "
           + langInstr +
           "Use these plain-text sections: "
           "Summary (3-5 sentences), Key points, Decisions, Action items (add owner and deadline only if stated), Open questions. "
           "Skip a section if there is nothing for it. Use '## ' for section titles and '- ' for bullets, nothing else. "
           "Do not invent facts.\\n\\nTRANSCRIPT:\\n";
    post_ = "\"}]}],\"generationConfig\":{\"maxOutputTokens\":4000}}";
    if (opened_) {                                       // first pass: length of the escaped text
      uint8_t b[256];
      int n;
      while ((n = f_.read(b, sizeof b)) > 0)
        for (int i = 0; i < n; i++) escLen_ += escSize(b[i]);
      f_.seek(0);
    }
    total_ = pre_.length() + escLen_ + post_.length();
  }
  ~JsonBodyStream() { if (opened_) f_.close(); }
  bool ok() const { return opened_ && escLen_ > 0; }
  size_t total() const { return total_; }
  int available() override { return (int)(total_ - pos_); }
  int read() override { uint8_t c; return fill(&c, 1) ? c : -1; }
  int peek() override { return -1; }
  size_t write(uint8_t) override { return 0; }
  size_t readBytes(char* b, size_t n) override { return fill((uint8_t*)b, n); }
 private:
  static size_t escSize(uint8_t c) { return (c == '"' || c == '\\' || c == '\n' || c == '\r' || c == '\t') ? 2 : (c < 0x20 ? 6 : 1); }
  int nextEsc() {
    if (pendPos_ < pendLen_) return pend_[pendPos_++];
    if (rbPos_ >= rbLen_) { rbLen_ = f_.read(rb_, sizeof rb_); rbPos_ = 0; if (rbLen_ <= 0) return -1; }
    uint8_t c = rb_[rbPos_++];
    pendLen_ = 0; pendPos_ = 0;
    if (c == '"' || c == '\\') { pend_[0] = '\\'; pend_[1] = c; pendLen_ = 2; }
    else if (c == '\n') { pend_[0] = '\\'; pend_[1] = 'n'; pendLen_ = 2; }
    else if (c == '\r') { pend_[0] = '\\'; pend_[1] = 'r'; pendLen_ = 2; }
    else if (c == '\t') { pend_[0] = '\\'; pend_[1] = 't'; pendLen_ = 2; }
    else if (c < 0x20) { snprintf((char*)pend_, sizeof pend_, "\\u%04x", c); pendLen_ = 6; }
    else return c;
    return pend_[pendPos_++];
  }
  size_t fill(uint8_t* dst, size_t n) {
    size_t out = 0, preLen = pre_.length(), midEnd = preLen + escLen_;
    while (out < n && pos_ < total_) {
      if (pos_ < preLen) { size_t take = preLen - pos_; if (take > n - out) take = n - out; memcpy(dst + out, pre_.c_str() + pos_, take); pos_ += take; out += take; }
      else if (pos_ < midEnd) { int c = nextEsc(); if (c < 0) { pos_ = total_; break; } dst[out++] = (uint8_t)c; pos_++; }
      else { size_t off = pos_ - midEnd, take = post_.length() - off; if (take > n - out) take = n - out; memcpy(dst + out, post_.c_str() + off, take); pos_ += take; out += take; }
    }
    return out;
  }
  File f_;
  bool opened_ = false;
  String pre_, post_;
  uint8_t rb_[256], pend_[8];
  int rbLen_ = 0, rbPos_ = 0, pendLen_ = 0, pendPos_ = 0;
  size_t escLen_ = 0, total_ = 0, pos_ = 0;
};

// ---------- ElevenLabs speech-to-text ----------
bool transcribeFile(const String& fp, String& out, String& err) {
  for (int attempt = 0; attempt < 3; attempt++) {
    UploadStream us(fp);
    if (!us.ok()) { err = "the audio file is missing"; return false; }
    WiFiClientSecure cl;
    cl.setInsecure();                       // prototype: skips certificate check
    HTTPClient http;
    http.setTimeout(65000);
    http.setConnectTimeout(20000);
    http.begin(cl, "https://api.elevenlabs.io/v1/speech-to-text");
    http.addHeader("xi-api-key", cfg.elKey);
    http.addHeader("Content-Type", String("multipart/form-data; boundary=") + BOUNDARY);
    int code = http.sendRequest("POST", &us, us.total());
    String body = http.getString();
    http.end();

    JsonDocument d;
    deserializeJson(d, body);
    if (code == 200) { out = d["text"].as<String>(); out.trim(); return true; }
    err = code > 0 ? "ElevenLabs HTTP " + String(code) : "could not reach ElevenLabs (" + HTTPClient::errorToString(code) + ")";
    const char* m = d["detail"]["message"];
    if (m) err += ": " + String(m);
    if (code >= 400 && code < 500 && code != 429) return false;   // bad key etc: do not retry
    delay(2000);
  }
  return false;
}

String stamp(uint32_t sec) {
  char b[16];
  snprintf(b, sizeof b, "[%02u:%02u] ", (unsigned)(sec / 60), (unsigned)(sec % 60));
  return String(b);
}

void handleChunk(const Chunk& c) {
  String f = path(c.id, ".txt"), cp = chunkPath(c.id, c.part);
  if (c.silent) {
    chunksSilent++;
    LittleFS.remove(cp);
    appendFile(f, stamp(c.startSec) + "(no sound from the microphone: run the Microphone test in Settings)\n\n");
    return;
  }
  String text, err;
  if (transcribeFile(cp, text, err)) {
    lastError = "";
    if (text.length()) appendFile(f, stamp(c.startSec) + text + "\n\n");
    else { chunksEmpty++; appendFile(f, stamp(c.startSec) + "(no speech heard in this part)\n\n"); }
  } else {
    lastError = err;
    appendFile(f, stamp(c.startSec) + "(could not convert this part to text: " + err + ")\n\n");
  }
  LittleFS.remove(cp);
}

// ---------- Google Gemini ----------
bool parseGemini(int code, const String& body, String& out, String& err) {
  JsonDocument r;
  deserializeJson(r, body);
  if (code != 200) {
    err = code > 0 ? "Gemini HTTP " + String(code) : "could not reach Google (" + HTTPClient::errorToString(code) + ")";
    const char* m = r["error"]["message"];
    if (m) err += ": " + String(m);
    return false;
  }
  out = "";
  for (JsonObject part : r["candidates"][0]["content"]["parts"].as<JsonArray>())
    if (!part["thought"].as<bool>()) out += part["text"].as<String>();
  out.trim();
  if (!out.length()) { err = "Gemini sent an empty answer (try another model name in Settings)"; return false; }
  return true;
}

bool gemini(const String& prompt, String& out, String& err) {       // small questions (used by the AI key test)
  JsonDocument d;
  d["contents"][0]["parts"][0]["text"] = prompt;
  d["generationConfig"]["maxOutputTokens"] = 4000;
  String payload;
  serializeJson(d, payload);
  WiFiClientSecure cl;
  cl.setInsecure();
  HTTPClient http;
  http.setTimeout(65000);
  http.setConnectTimeout(20000);
  http.begin(cl, "https://generativelanguage.googleapis.com/v1beta/models/" + cfg.model + ":generateContent");
  http.addHeader("x-goog-api-key", cfg.aiKey);
  http.addHeader("Content-Type", "application/json");
  int code = http.POST(payload);
  String body = http.getString();
  http.end();
  return parseGemini(code, body, out, err);
}

bool summarize(uint32_t id, String& err) {
  String fp = path(id, ".txt");
  if (!fileHasRealText(fp)) { err = "there is no transcript text to summarize (see the Microphone test in Settings)"; return false; }
  String resp, s;
  int code = 0;
  String useLang = pendingSumLang.length() ? pendingSumLang : cfg.sumLang;
  for (int attempt = 0; attempt < 3; attempt++) {       // retry when the network is slow or Google is busy
    JsonBodyStream bodyStream(fp, useLang);
    if (!bodyStream.ok()) { err = "could not read the transcript"; return false; }
    WiFiClientSecure cl;
    cl.setInsecure();
    HTTPClient http;
    http.setTimeout(65000);
    http.setConnectTimeout(20000);
    http.begin(cl, "https://generativelanguage.googleapis.com/v1beta/models/" + cfg.model + ":generateContent");
    http.addHeader("x-goog-api-key", cfg.aiKey);
    http.addHeader("Content-Type", "application/json");
    code = http.sendRequest("POST", &bodyStream, bodyStream.total());
    resp = http.getString();
    http.end();
    if (code > 0 && code != 429 && code < 500) break;   // a real answer (success or a clear error)
    delay(3000);
  }
  pendingSumLang = "";
  if (!parseGemini(code, resp, s, err)) return false;
  File f = LittleFS.open(path(id, ".sum"), "w");
  if (f) { f.print(s); f.close(); }
  return true;
}

// ---------- Tasks: microphone reader -> flash writer -> uploader ----------
void pushChunk(uint32_t id, uint32_t part, uint32_t n, uint64_t acc) {
  Chunk c = { id, part, n, part * CHUNK_SEC, (n == 0) || (sqrt((double)acc / n) < 3.0) };
  chunksTotal++;
  xQueueSend(readyQ, &c, portMAX_DELAY);
}

void recorderTask(void*) {                               // highest priority: only reads the microphone
  static int16_t blk[500];
  for (;;) {
    if (state != RECORDING) { vTaskDelay(pdMS_TO_TICKS(50)); continue; }
    for (int i = 0; i < 6; i++) readMic(blk, 500);       // drop stale audio
    while (!stopReq) {
      size_t got = readMic(blk, 500);
      if (!got) { vTaskDelay(pdMS_TO_TICKS(10)); continue; }
      size_t bytes = got * 2;
      if (xStreamBufferSpacesAvailable(sb) >= bytes) xStreamBufferSend(sb, blk, bytes, 0);
      else dropped += got;
    }
    recorderActive = false;
  }
}

void writerTask(void*) {                                 // writes audio to flash in 15 s files
  static int16_t wbuf[1024];
  for (;;) {
    if (!writerActive) { vTaskDelay(pdMS_TO_TICKS(50)); continue; }
    uint32_t id = meetingId, part = 0, n = 0;
    uint64_t acc = 0;
    File f;
    for (;;) {
      size_t got = xStreamBufferReceive(sb, wbuf, sizeof wbuf, pdMS_TO_TICKS(100)) / 2;
      if (got) {
        if (!f) {
          if (LittleFS.totalBytes() - LittleFS.usedBytes() < CHUNK_MIN_FREE) { dropped += got; continue; }
          f = LittleFS.open(chunkPath(id, part), "w");
          if (!f) { dropped += got; continue; }
          n = 0; acc = 0;
        }
        f.write((uint8_t*)wbuf, got * 2);
        for (size_t i = 0; i < got; i++) acc += (int64_t)wbuf[i] * wbuf[i];
        n += got;
        if (n >= CHUNK_SAMPLES) { f.close(); pushChunk(id, part, n, acc); part++; n = 0; acc = 0; }
      } else if (!recorderActive && xStreamBufferIsEmpty(sb)) {
        break;
      }
    }
    if (f) {                                             // last partial part
      f.close();
      if (n >= outRate) pushChunk(id, part, n, acc);
      else LittleFS.remove(chunkPath(id, part));
    }
    writerActive = false;
  }
}

void workerTask(void*) {                                 // uploads parts, writes summaries
  for (;;) {
    Chunk c;
    if (xQueueReceive(readyQ, &c, pdMS_TO_TICKS(300)) == pdTRUE) {
      handleChunk(c);
      chunksDone++;
      continue;
    }
    if (state == FINISHING && !recorderActive && !writerActive && uxQueueMessagesWaiting(readyQ) == 0) {
      if (cfg.aiKey.length() && !summaryJob && fileHasRealText(path(meetingId, ".txt"))) summaryJob = meetingId;
      state = IDLE;
    }
    uint32_t j = summaryJob;
    if (j) {
      summarizing = true;
      String e;
      if (summarize(j, e)) lastError = ""; else lastError = "Summary failed: " + e;
      summaryJob = 0;
      summarizing = false;
    }
  }
}

// ---------- Web pages: plain HTML forms, no JavaScript needed ----------
httpd_handle_t httpd = NULL;

// Light theme CSS
const char CSS_LIGHT[] PROGMEM = R"css(
*{box-sizing:border-box}
body{margin:0;background:#eef1f1;color:#17232a;font:17px/1.5 system-ui,-apple-system,Roboto,sans-serif}
.w{max-width:600px;margin:0 auto;padding:14px}
h1{font-size:21px;margin:6px 0 12px}
h3{margin:0 0 8px;font-size:17px}
nav{display:flex;gap:8px;margin-bottom:14px}
nav a{flex:1;text-align:center;padding:12px 4px;border-radius:10px;background:#fff;color:#17232a;text-decoration:none;font-weight:600;border:1px solid #d5dcdc}
nav a.on{background:#0f5c55;color:#fff;border-color:#0f5c55}
.c{background:#fff;border:1px solid #d5dcdc;border-radius:12px;padding:16px;margin-bottom:14px}
.t{font-size:46px;font-weight:300;text-align:center;font-variant-numeric:tabular-nums}
.s{text-align:center;color:#55666a;margin-bottom:12px}
button,a.b{display:block;width:100%;padding:16px;border:0;border-radius:12px;background:#0f5c55;color:#fff;font:inherit;font-weight:700;text-align:center;text-decoration:none;margin-top:10px}
button.r{background:#d62f2f}button.k{background:#17232a}button.g,a.g{background:#e3e9e9;color:#17232a}
button:disabled{opacity:.45}
input,select{width:100%;padding:13px;border:1px solid #c5cece;border-radius:10px;font:inherit;background:#fff;color:#17232a}
label{display:block;font-weight:600;margin:14px 0 4px}
.x{white-space:pre-wrap;word-wrap:break-word;font-size:15.5px;max-height:340px;overflow:auto}
.e{color:#c0201f;margin:8px 0}
.m{color:#55666a;font-size:14px}
.row{display:block;padding:13px 2px;border-bottom:1px solid #e1e6e6;color:inherit;text-decoration:none}
)css";

// Dark theme CSS
const char CSS_DARK[] PROGMEM = R"css(
*{box-sizing:border-box}
body{margin:0;background:#12181c;color:#e6edf0;font:17px/1.5 system-ui,-apple-system,Roboto,sans-serif}
.w{max-width:600px;margin:0 auto;padding:14px}
h1{font-size:21px;margin:6px 0 12px;color:#f0f6f8}
h3{margin:0 0 8px;font-size:17px;color:#f0f6f8}
nav{display:flex;gap:8px;margin-bottom:14px}
nav a{flex:1;text-align:center;padding:12px 4px;border-radius:10px;background:#1e2a30;color:#e6edf0;text-decoration:none;font-weight:600;border:1px solid #2d3c44}
nav a.on{background:#1a9b8e;color:#fff;border-color:#1a9b8e}
.c{background:#1a2329;border:1px solid #2d3c44;border-radius:12px;padding:16px;margin-bottom:14px}
.t{font-size:46px;font-weight:300;text-align:center;font-variant-numeric:tabular-nums;color:#f0f6f8}
.s{text-align:center;color:#8aa0a8;margin-bottom:12px}
button,a.b{display:block;width:100%;padding:16px;border:0;border-radius:12px;background:#1a9b8e;color:#fff;font:inherit;font-weight:700;text-align:center;text-decoration:none;margin-top:10px}
button.r{background:#d62f2f}button.k{background:#3a4a52}button.g,a.g{background:#2a363d;color:#e6edf0}
button:disabled{opacity:.45}
input,select{width:100%;padding:13px;border:1px solid #3a4a52;border-radius:10px;font:inherit;background:#12181c;color:#e6edf0}
label{display:block;font-weight:600;margin:14px 0 4px;color:#c5d4da}
.x{white-space:pre-wrap;word-wrap:break-word;font-size:15.5px;max-height:340px;overflow:auto;color:#d0dde2}
.e{color:#ff6b6b;margin:8px 0}
.m{color:#8aa0a8;font-size:14px}
.row{display:block;padding:13px 2px;border-bottom:1px solid #2d3c44;color:inherit;text-decoration:none}
)css";

String esc(const String& s) {
  String o;
  o.reserve(s.length() + 16);
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '&') o += "&amp;"; else if (c == '<') o += "&lt;"; else if (c == '>') o += "&gt;"; else if (c == '"') o += "&quot;"; else o += c;
  }
  return o;
}

String urlDecode(const String& s) {
  String o;
  o.reserve(s.length());
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '+') o += ' ';
    else if (c == '%' && i + 2 < s.length()) { o += (char)strtol(s.substring(i + 1, i + 3).c_str(), NULL, 16); i += 2; }
    else o += c;
  }
  return o;
}

String formArg(const String& body, const char* key) {      // value from a form body: a=1&b=2
  String k = String(key) + "=";
  int p = 0, n = body.length();
  while (p <= n) {
    int e = body.indexOf('&', p);
    if (e < 0) e = n;
    String pair = body.substring(p, e);
    if (pair.startsWith(k)) return urlDecode(pair.substring(k.length()));
    p = e + 1;
  }
  return "";
}

String qarg(httpd_req_t* r, const char* key) {            // value from ?key=value
  char q[96], v[48];
  if (httpd_req_get_url_query_str(r, q, sizeof q) != ESP_OK) return "";
  if (httpd_query_key_value(q, key, v, sizeof v) != ESP_OK) return "";
  return String(v);
}

String bodyOf(httpd_req_t* r) {                            // POST body as text
  String b;
  int left = r->content_len, tries = 0;
  if (left <= 0 || left > 4096) return b;
  char buf[256];
  while (left > 0 && tries < 20) {
    int n = httpd_req_recv(r, buf, left < (int)sizeof buf ? left : (int)sizeof buf);
    if (n == HTTPD_SOCK_ERR_TIMEOUT) { tries++; continue; }
    if (n <= 0) break;
    b.concat(buf, n);
    left -= n;
  }
  return b;
}

String fmtDur(uint32_t s) {
  char b[16];
  snprintf(b, sizeof b, "%02u:%02u:%02u", (unsigned)(s / 3600), (unsigned)((s / 60) % 60), (unsigned)(s % 60));
  return String(b);
}

String title(uint32_t id) {
  if (id < 1700000000UL) return "Meeting #" + String(id);
  time_t t = id;
  struct tm tm;
  localtime_r(&t, &tm);
  char b[32];
  strftime(b, sizeof b, "%d %b %Y, %H:%M", &tm);
  return String(b);
}

String fmtText(String t) {                                 // summary text -> simple HTML
  t.replace("**", "");
  String o;
  int p = 0, n = t.length();
  while (p <= n) {
    int e = t.indexOf('\n', p);
    if (e < 0) e = n;
    String line = t.substring(p, e);
    p = e + 1;
    if (line.startsWith("## ")) o += "<b>" + esc(line.substring(3)) + "</b><br>";
    else if (line.startsWith("- ") || line.startsWith("* ")) o += "&bull; " + esc(line.substring(2)) + "<br>";
    else o += esc(line) + "<br>";
  }
  return o;
}

String wifiInfo() {
  if (online()) {
    int q = WiFi.RSSI();
    String qs = q > -60 ? "good" : (q > -70 ? "ok" : (q > -80 ? "weak, move the board closer to the router" : "very weak, move the board closer to the router"));
    return "WiFi: connected to " + esc(WiFi.SSID()) + " (signal " + String(q) + " dBm: " + qs + ").<br>Open this page at <b>http://" + WiFi.localIP().toString() + "</b> or http://" HOSTNAME ".local";
  }
  if (!cfg.ssid.length()) return "WiFi: not set up yet.";
  wl_status_t w = WiFi.status();
  String why = w == WL_NO_SSID_AVAIL ? "network not found (it must be a 2.4 GHz network)" :
               (w == WL_CONNECT_FAILED ? "could not connect (check the password)" : "still trying to connect");
  return "WiFi: not connected to " + esc(cfg.ssid) + ": " + why + ".";
}

esp_err_t sendPage(httpd_req_t* r, const char* active, const String& body, int refresh) {
  bool dark = (cfg.theme == "dark");
  String h = "<!DOCTYPE html><html><head><meta charset=\"utf-8\"><meta name=\"viewport\" content=\"width=device-width,initial-scale=1\"><title>Meeting Recorder</title>";
  if (refresh) h += "<meta http-equiv=\"refresh\" content=\"" + String(refresh) + "\">";
  h += "<style>";
  h += dark ? CSS_DARK : CSS_LIGHT;
  h += "</style></head><body><div class=\"w\"><h1>Meeting Recorder</h1>";
  {
    const char* names[3][2] = { {"home", "/"}, {"meetings", "/meetings"}, {"settings", "/settings"} };
    const char* labels[3] = { "Record", "Meetings", "Settings" };
    h += "<nav>";
    for (int i = 0; i < 3; i++) {
      h += String("<a href=\"") + names[i][1] + "\"" + (strcmp(active, names[i][0]) == 0 ? " class=\"on\"" : "") + ">" + labels[i] + "</a>";
    }
    h += "</nav>";
  }
  h += body;
  h += "<p class=\"m\">" + wifiInfo() + "<br>Backup access: join the WiFi <b>" AP_SSID "</b> (password " AP_PASS ") and open <b>http://192.168.4.1</b>";
  h += "<br><a href=\"/theme\">Switch to " + String(dark ? "Light" : "Dark") + " mode</a></p>";
  h += "</div></body></html>";
  httpd_resp_set_type(r, "text/html; charset=utf-8");
  httpd_resp_set_hdr(r, "Cache-Control", "no-store");
  return httpd_resp_send(r, h.c_str(), h.length());
}

esp_err_t redirect(httpd_req_t* r, const char* to) {
  httpd_resp_set_status(r, "303 See Other");
  httpd_resp_set_hdr(r, "Location", to);
  return httpd_resp_send(r, NULL, 0);
}

esp_err_t hFavicon(httpd_req_t* r) {
  httpd_resp_set_status(r, "204 No Content");
  return httpd_resp_send(r, NULL, 0);
}

// Theme toggle (simple GET that flips and redirects back)
esp_err_t hTheme(httpd_req_t* r) {
  cfg.theme = (cfg.theme == "dark") ? "light" : "dark";
  prefs.begin("rec", false);
  prefs.putString("theme", cfg.theme);
  prefs.end();
  // Prefer going back to the page the user was on, but simple redirect to home is fine
  const char* ref = "/";
  // Try Referer if present
  size_t len = httpd_req_get_hdr_value_len(r, "Referer");
  if (len > 0 && len < 120) {
    char buf[128];
    if (httpd_req_get_hdr_value_str(r, "Referer", buf, sizeof buf) == ESP_OK) {
      // Extract path after host
      char* p = strstr(buf, "://");
      if (p) {
        p = strchr(p + 3, '/');
        if (p) ref = p;
      }
    }
  }
  return redirect(r, ref);
}

// ----- Settings -----
esp_err_t hSettings(httpd_req_t* r) {
  String b;
  if (toolMsg.length()) { b += "<div class=\"c\">" + esc(toolMsg) + "</div>"; toolMsg = ""; }
  if (!cfg.ssid.length())
    b += "<div class=\"c\"><b>First setup</b><br>Enter your WiFi (2.4 GHz) and your API keys, then press <b>Save and restart</b>. After the restart, the address to open is shown at the bottom of every page.</div>";
  if (qarg(r, "saved") == "1")
    b += "<div class=\"c\"><b>Saved.</b> Restart the device to apply WiFi or time zone changes.<form method=\"post\" action=\"/restart\"><button class=\"g\">Restart now</button></form></div>";

  String opts;
  bool scanned = qarg(r, "scan") == "1";
  if (scanned) {
    int n = WiFi.scanNetworks();
    std::vector<String> seen;
    for (int i = 0; i < n; i++) {
      String s = WiFi.SSID(i);
      if (!s.length() || std::find(seen.begin(), seen.end(), s) != seen.end()) continue;
      seen.push_back(s);
      opts += "<option>" + esc(s) + "</option>";
    }
    WiFi.scanDelete();
  }

  b += "<form method=\"post\" action=\"/save\" class=\"c\" autocomplete=\"off\"><h3>WiFi</h3>";
  if (opts.length()) b += "<label>Choose your network</label><select name=\"pick\"><option value=\"\">- choose -</option>" + opts + "</select>";
  else b += "<a class=\"b g\" href=\"/settings?scan=1\">Scan for WiFi networks</a>";
  b += "<label>Network name (type it if not listed)</label><input name=\"ssid\" value=\"" + esc(cfg.ssid) + "\" autocapitalize=\"none\" autocorrect=\"off\">";
  b += "<label>Password</label><input name=\"pass\" type=\"password\" placeholder=\"" + String(cfg.pass.length() ? "Saved. Leave empty to keep it" : "WiFi password") + "\">";

  b += "<h3 style=\"margin-top:24px\">Speech to text (ElevenLabs)</h3><label>API key</label><input name=\"elkey\" type=\"password\" placeholder=\"" +
       String(cfg.elKey.length() ? "Saved (ends " + hint(cfg.elKey) + "). Leave empty to keep it" : "Paste your ElevenLabs key") + "\">";
  b += "<label>Language code (optional)</label><input name=\"lang\" value=\"" + esc(cfg.lang) + "\" placeholder=\"Empty = detect automatically. Examples: en, hi, pa\" autocapitalize=\"none\">";

  b += "<h3 style=\"margin-top:24px\">AI summary (Google Gemini)</h3><label>API key</label><input name=\"aikey\" type=\"password\" placeholder=\"" +
       String(cfg.aiKey.length() ? "Saved (ends " + hint(cfg.aiKey) + "). Leave empty to keep it" : "Paste your Google AI key") + "\">";
  b += "<label>Model</label><input name=\"model\" value=\"" + esc(cfg.model) + "\" autocapitalize=\"none\">";
  b += "<label>Default summary language</label><select name=\"sumlang\">";
  struct { const char* v; const char* l; } langs[] = {
    {"", "Same as transcript"}, {"en", "English"}, {"pa", "Punjabi"}, {"hi", "Hindi"}, {"hinglish", "Hinglish"}
  };
  for (auto& L : langs) b += String("<option value=\"") + L.v + "\"" + (cfg.sumLang == L.v ? " selected" : "") + ">" + L.l + "</option>";
  b += "</select>";

  b += "<h3 style=\"margin-top:24px\">Microphone volume boost</h3><select name=\"gain\">";
  int gains[] = {2, 4, 8, 16, 32};
  for (int g : gains) b += "<option" + String(g == cfg.gain ? " selected" : "") + ">" + String(g) + "</option>";
  b += "</select><p class=\"m\">Raise it if quiet voices are missed. Lower it if the sound is distorted.</p>";

  b += "<h3 style=\"margin-top:24px\">Audio quality</h3><select name=\"rate\"><option value=\"8000\"" + String(cfg.rate == 8000 ? " selected" : "") + ">Light (8 kHz): best for weak WiFi</option><option value=\"16000\"" + String(cfg.rate == 16000 ? " selected" : "") + ">Best (16 kHz): needs strong WiFi</option></select><p class=\"m\">Light sends half the data, so uploads keep up and less audio is lost.</p>";
  b += "<h3 style=\"margin-top:24px\">Time zone</h3><label>Hours from UTC (India is 5.5)</label><input name=\"tz\" type=\"number\" step=\"0.5\" value=\"" + String(cfg.tz, 1) + "\">";
  b += "<h3 style=\"margin-top:24px\">WiFi power</h3><label>Transmit power in dBm (needs a restart)</label><select name=\"txp\">";
  float pw[] = {2, 5, 8.5, 11, 13, 15, 19.5};
  for (float v : pw) b += "<option" + String(fabs(v - cfg.txp) < 0.01 ? " selected" : "") + ">" + String(v, 1) + "</option>";
  b += "</select><p class=\"m\">Lower is more reliable on many SuperMini boards (5 works for yours). Raise it if the board cannot reach your router.</p>";

  b += "<h3 style=\"margin-top:24px\">Theme</h3><select name=\"theme\"><option value=\"light\"" + String(cfg.theme != "dark" ? " selected" : "") + ">Light</option><option value=\"dark\"" + String(cfg.theme == "dark" ? " selected" : "") + ">Dark</option></select>";

  b += "<button name=\"act\" value=\"save\">Save</button><button name=\"act\" value=\"restart\" class=\"r\">Save and restart</button></form>";
  b += "<div class=\"c\"><h3>Tests</h3><a class=\"b g\" href=\"/mictest\">Microphone test</a><form method=\"post\" action=\"/testai\"><button class=\"g\">Test the Google AI key</button></form></div>";
  b += "<div class=\"c\"><h3>Physical button</h3><p class=\"m\">A push button on GPIO7 (to GND) also starts and stops recording. Short press = toggle.</p></div>";
  return sendPage(r, "settings", b, 0);
}

esp_err_t hRestart(httpd_req_t* r) {
  sendPage(r, "", "<div class=\"c\"><h3>Restarting...</h3>Wait about 20 seconds. Then join the WiFi <b>" AP_SSID "</b> (password " AP_PASS ") and open <b>http://192.168.4.1</b>. The bottom of the page shows whether the device joined your WiFi and the address to use on that network.</div>", 0);
  delay(600);
  ESP.restart();
  return ESP_OK;
}

esp_err_t hSave(httpd_req_t* r) {
  String body = bodyOf(r);
  prefs.begin("rec", false);
  String v = formArg(body, "pick");
  if (!v.length()) v = formArg(body, "ssid");
  v.trim();
  if (v.length()) { cfg.ssid = v; prefs.putString("ssid", v); }
  struct { const char* arg; const char* key; String* dst; } secrets[] = {
    {"pass", "pass", &cfg.pass}, {"elkey", "elk", &cfg.elKey}, {"aikey", "gk", &cfg.aiKey}
  };
  for (auto& sc : secrets) {            // empty field = keep the saved value
    String x = formArg(body, sc.arg);
    x.trim();
    if (x.length()) { *sc.dst = x; prefs.putString(sc.key, x); }
  }
  v = formArg(body, "model"); v.trim();
  if (v.length()) { cfg.model = v; prefs.putString("gmodel", v); }
  v = formArg(body, "lang"); v.trim();
  cfg.lang = v; prefs.putString("lang", v);
  v = formArg(body, "sumlang");
  cfg.sumLang = v; prefs.putString("sumlang", v);
  v = formArg(body, "theme");
  if (v == "dark" || v == "light") { cfg.theme = v; prefs.putString("theme", v); }
  v = formArg(body, "gain");
  if (v.length()) { cfg.gain = constrain(v.toInt(), 1, 64); prefs.putInt("gain", cfg.gain); }
  v = formArg(body, "tz"); v.trim();
  if (v.length()) { cfg.tz = constrain(v.toFloat(), -12.0f, 14.0f); prefs.putFloat("tz", cfg.tz); }
  v = formArg(body, "txp");
  if (v.length()) { cfg.txp = constrain(v.toFloat(), 2.0f, 20.0f); prefs.putFloat("txp", cfg.txp); }
  v = formArg(body, "rate");
  if (v.length()) { cfg.rate = v.toInt() == 16000 ? 16000 : 8000; prefs.putInt("rate", cfg.rate); if (state == IDLE) outRate = cfg.rate; }
  prefs.end();
  if (formArg(body, "act") == "restart") return hRestart(r);
  return redirect(r, "/settings?saved=1");
}

// ----- Record page -----
String tailOf(const String& t, int maxLen) {
  if (t.length() <= (size_t)maxLen) return t;
  int i = t.length() - maxLen;
  while (i < (int)t.length() && (((uint8_t)t[i]) & 0xC0) == 0x80) i++;   // do not cut a UTF-8 character
  return "..." + t.substring(i);
}

esp_err_t hHome(httpd_req_t* r) {
  if (!cfg.ssid.length()) return hSettings(r);
  bool rec = state == RECORDING, fin = state == FINISHING, sum = summarizing || summaryJob != 0;
  String b = "<div class=\"c\"><div class=\"t\">" + fmtDur(rec ? (millis() - recStartMs) / 1000 : 0) + "</div><div class=\"s\">";
  if (rec) b += "Recording. " + String((uint32_t)chunksDone) + " of " + String((uint32_t)chunksTotal) + " parts written to text";
  else if (fin) b += "Finishing. Converting the last audio to text (" + String(uxQueueMessagesWaiting(readyQ)) + " left)";
  else if (sum) b += "Writing the AI summary...";
  else b += "Ready to record";
  if (dropped > outRate) b += "<br>Warning: " + String((uint32_t)(dropped / outRate)) + " s of audio was lost (storage full or WiFi too slow)";
  if (chunksSilent) b += "<br>Warning: " + String((uint32_t)chunksSilent) + " part(s) had no sound from the microphone. Run the <a href=\"/mictest\">microphone test</a>.";
  b += "</div>";
  if (rec) {
    uint32_t pk = micPeakMax;
    micPeakMax = 0;
    uint32_t pct = pk * 100 / 8000;
    if (pct > 100) pct = 100;
    b += "<div class=\"m\">Sound level (last few seconds)</div><div style=\"height:12px;background:#e3e9e9;border-radius:6px;margin:4px 0 12px\"><div style=\"height:12px;width:" + String(pct) + "%;background:#0f5c55;border-radius:6px\"></div></div>";
    if (pk < 20 && millis() - recStartMs > 6000) b += "<div class=\"e\">No sound is reaching the microphone. Stop and run the <a href=\"/mictest\">microphone test</a>.</div>";
  }
  if (lastError.length()) b += "<div class=\"e\">" + esc(lastError) + "</div>";
  if (!online()) b += "<div class=\"e\">Not connected to your WiFi, so recording cannot be converted to text. See the WiFi line at the bottom, then check Settings.</div>";
  if (!cfg.elKey.length()) b += "<div class=\"e\">Add your ElevenLabs key in Settings first.</div>";
  if (rec) b += "<form method=\"post\" action=\"/stop\"><button class=\"k\">Stop meeting</button></form>";
  else if (fin) b += "<button disabled>Please wait...</button>";
  else b += "<form method=\"post\" action=\"/start\"><button class=\"r\"" + String((cfg.elKey.length() && online()) ? "" : " disabled") + ">Start meeting</button></form>";
  b += "<p class=\"m\" style=\"text-align:center;margin:12px 0 0\">Put the device in the middle of the table, within about 2 m of everyone.<br>Physical button on GPIO7 also works.</p></div>";

  uint32_t id = meetingId;
  if (id) {
    String t = readTail(path(id, ".txt"), 1800), sm = readFile(path(id, ".sum"));
    b += "<div class=\"c\"><h3>Live transcript</h3><div class=\"x\">" + (t.length() ? esc(t) : String("Listening... the first text appears after about 20 seconds.")) + "</div>";
    b += "<a class=\"b g\" href=\"/m?id=" + String(id) + "\">Open full meeting</a></div>";
    if (sm.length()) b += "<div class=\"c\"><h3>AI summary</h3>" + fmtText(sm) + "</div>";
  }
  // Always refresh the Record page so a recording started by the physical button
  // appears within a few seconds (timer + live transcript).
  return sendPage(r, "home", b, 5);
}

void doStartMeeting() {
  if (state != IDLE) return;
  if (!cfg.elKey.length()) { lastError = "Add your ElevenLabs key in Settings."; return; }
  if (!online()) { lastError = "Not connected to your WiFi. Check Settings."; return; }
  if (testBusy) { lastError = "The microphone test is running. Try again in a few seconds."; return; }
  if (LittleFS.totalBytes() - LittleFS.usedBytes() < MIN_FREE_FLASH) { lastError = "Not enough free storage. Delete old meetings."; return; }

  uint32_t id = (uint32_t)time(nullptr);
  if (id < 1700000000UL) id = 1 + (esp_random() % 1000000);   // clock not synced yet
  while (LittleFS.exists(path(id, ".txt"))) id++;
  File f = LittleFS.open(path(id, ".txt"), "w");
  if (f) f.close();
  chunksTotal = chunksDone = dropped = 0;
  chunksSilent = chunksEmpty = 0;
  micPeakMax = 0;
  testSamples = 0;
  lastError = "";
  stopReq = false;
  outRate = cfg.rate;
  restartMic();
  meetingId = id;
  recStartMs = millis();
  writerActive = true;
  recorderActive = true;
  state = RECORDING;
  Serial.println("Meeting started (button or web)");
}

void doStopMeeting() {
  if (state == RECORDING) {
    stopReq = true;
    state = FINISHING;
    Serial.println("Meeting stop requested");
  }
}

esp_err_t hStart(httpd_req_t* r) {
  doStartMeeting();
  return redirect(r, "/");
}

esp_err_t hStop(httpd_req_t* r) {
  doStopMeeting();
  return redirect(r, "/");
}

// ----- Meetings -----
esp_err_t hMeetings(httpd_req_t* r) {
  std::vector<uint32_t> ids;
  File dir = LittleFS.open("/m"), f;
  while ((f = dir.openNextFile())) {
    String n = f.name();
    if (n.endsWith(".txt")) ids.push_back((uint32_t)n.toInt());
    f.close();
  }
  dir.close();
  std::sort(ids.begin(), ids.end(), [](uint32_t a, uint32_t b) { return a > b; });
  String b = "<div class=\"c\"><h3>Saved meetings</h3>";
  if (ids.empty()) b += "<p class=\"m\">No meetings yet. Record one on the Record tab.</p>";
  for (uint32_t id : ids) {
    File t = LittleFS.open(path(id, ".txt"), "r");
    size_t sz = t ? t.size() : 0;
    if (t) t.close();
    b += "<a class=\"row\" href=\"/m?id=" + String(id) + "\"><b>" + title(id) + "</b><br><span class=\"m\">" + String(sz / 1024.0, 1) + " KB" +
         (LittleFS.exists(path(id, ".sum")) ? " | summary ready" : "") + "</span></a>";
  }
  b += "</div>";
  return sendPage(r, "meetings", b, 0);
}

esp_err_t hMeeting(httpd_req_t* r) {
  uint32_t id = qarg(r, "id").toInt();
  if (!LittleFS.exists(path(id, ".txt"))) return redirect(r, "/meetings");
  String t = readTail(path(id, ".txt"), 6000), sm = readFile(path(id, ".sum"));
  size_t tsz = fileSize(path(id, ".txt"));
  bool sum = (summarizing || summaryJob != 0);
  String idq = String(id);
  String b = "<div class=\"c\"><h3>" + title(id) + "</h3>";
  if (lastError.length()) b += "<div class=\"e\">" + esc(lastError) + "</div>";
  if (cfg.aiKey.length()) {
    b += "<form method=\"post\" action=\"/summarize?id=" + idq + "\">";
    b += "<label>Summary language</label><select name=\"sumlang\">";
    struct { const char* v; const char* l; } langs[] = {
      {"", "Same as transcript / default"}, {"en", "English"}, {"pa", "Punjabi"}, {"hi", "Hindi"}, {"hinglish", "Hinglish"}
    };
    for (auto& L : langs) b += String("<option value=\"") + L.v + "\"" + ((cfg.sumLang == L.v) ? " selected" : "") + ">" + L.l + "</option>";
    b += "</select>";
    b += "<button" + String(sum ? " disabled" : "") + ">" +
         (sum ? "Writing summary..." : (sm.length() ? "Write summary again" : "Write AI summary")) + "</button></form>";
  }
  b += "<a class=\"b g\" href=\"/download?id=" + idq + "\">Download as text file</a>";
  b += "<form method=\"post\" action=\"/delete?id=" + idq + "\" onsubmit=\"return confirm('Delete this meeting?')\"><button class=\"g\">Delete meeting</button></form></div>";
  b += "<div class=\"c\"><h3>Summary</h3>" + (sm.length() ? fmtText(sm) : String("<span class=\"m\">No summary yet.</span>")) + "</div>";
  b += "<div class=\"c\"><h3>Transcript</h3>" + String(tsz > 6000 ? "<p class=\"m\">Showing the last part. Download the file for the full text.</p>" : "") + "<div class=\"x\">" + (t.length() ? esc(t) : String("(empty)")) + "</div></div>";
  return sendPage(r, "meetings", b, sum ? 5 : 0);
}

esp_err_t hSummarize(httpd_req_t* r) {
  uint32_t id = qarg(r, "id").toInt();
  String body = bodyOf(r);
  String chosen = formArg(body, "sumlang");
  if (!cfg.aiKey.length()) lastError = "Add your Google AI key in Settings.";
  else if (summarizing || summaryJob) lastError = "";
  else if (LittleFS.exists(path(id, ".txt"))) {
    lastError = "";
    pendingSumLang = chosen;
    summaryJob = id;
  }
  char to[40];
  snprintf(to, sizeof to, "/m?id=%u", (unsigned)id);
  return redirect(r, to);
}

esp_err_t hDelete(httpd_req_t* r) {
  uint32_t id = qarg(r, "id").toInt();
  if (!(state != IDLE && id == meetingId)) {
    LittleFS.remove(path(id, ".txt"));
    LittleFS.remove(path(id, ".sum"));
    if (id == meetingId) meetingId = 0;
  }
  return redirect(r, "/meetings");
}

esp_err_t hDownload(httpd_req_t* r) {
  uint32_t id = qarg(r, "id").toInt();
  char cd[64];
  snprintf(cd, sizeof cd, "attachment; filename=meeting-%u.txt", (unsigned)id);
  httpd_resp_set_hdr(r, "Content-Disposition", cd);
  httpd_resp_set_type(r, "text/plain; charset=utf-8");
  String s = readFile(path(id, ".sum"));
  String head = "MEETING NOTES: " + title(id) + "\n\n" + (s.length() ? s : String("(no summary)")) + "\n\nTRANSCRIPT\n\n";
  httpd_resp_send_chunk(r, head.c_str(), head.length());
  File f = LittleFS.open(path(id, ".txt"), "r");
  if (f) {
    uint8_t buf[1024];
    int n;
    while ((n = f.read(buf, sizeof buf)) > 0)
      if (httpd_resp_send_chunk(r, (const char*)buf, n) != ESP_OK) break;
    f.close();
  }
  return httpd_resp_send_chunk(r, NULL, 0);
}

// ----- Tests -----
esp_err_t hMicTest(httpd_req_t* r) {
  String b = "<div class=\"c\"><h3>Microphone test</h3><p>Press the button, then speak normally for 4 seconds, at the distance you will use in meetings. The result takes about 10 seconds.</p><form method=\"post\" action=\"/mictest\"><button>Record 4 seconds and test</button></form></div>";
  if (r->method == HTTP_POST) {
    if (state != IDLE) {
      b += "<div class=\"c e\">The test cannot run while a meeting is being recorded or processed.</div>";
    } else if (LittleFS.totalBytes() - LittleFS.usedBytes() < 250000) {
      b += "<div class=\"c e\">Not enough free storage. Delete old meetings first.</div>";
    } else {
      testBusy = true;
      testSamples = 0;
      outRate = cfg.rate;
      restartMic();
      micTimeouts = 0;
      micMaxL = micMaxR = 0;
      static int16_t blk[500];
      for (int i = 0; i < 4; i++) readMic(blk, 500);        // drop stale audio
      File f = LittleFS.open("/test.pcm", "w");
      size_t n = 0, want = outRate * 4;
      uint64_t acc = 0;
      int32_t peak = 0;
      while (f && n < want) {
        size_t g = readMic(blk, want - n > 500 ? 500 : want - n);
        if (!g) break;
        for (size_t i = 0; i < g; i++) { int32_t v = blk[i]; acc += (int64_t)v * v; if (abs(v) > peak) peak = abs(v); }
        f.write((uint8_t*)blk, g * 2);
        n += g;
      }
      if (f) f.close();
      testSamples = n;
      int rms = n ? (int)sqrt((double)acc / n) : 0;
      String verdict;
      bool good = false;
      if (n < want / 2 || micTimeouts > 3) verdict = "The microphone is not delivering data. Check SCK (GPIO4) and WS (GPIO5), and make sure every pin makes firm contact (solder the header pins if they are loose).";
      else if (micMaxL == 0 && micMaxR == 0) verdict = "The microphone sends only zeros. The SD wire (GPIO6), VDD (3V3) or GND is not making contact, or the module is faulty. Press the pins in firmly or solder them, keep the wires short, then test again.";
      // Only treat as "stuck" when BOTH channels show extreme residual energy.
      // One channel near zero + one high is normal when L/R is tied to GND.
      else if (micMaxL > 5000000 && micMaxR > 5000000) verdict = "The microphone signal is stuck near its maximum on both channels, which is not real sound. Check that SCK and WS are not swapped, SD goes only to the data pin, VDD is on 3V3 (never 5V) and GND is firm. If it stays like this the module may be faulty.";
      else if (peak < 30) verdict = "Almost no sound. Speak closer. If it stays silent, check the SD wire (GPIO6) and connect the L/R pin to GND.";
      else if (rms < 80) verdict = "Very quiet. Speak closer, or raise the volume boost in Settings.";
      else if (peak > 30000) verdict = "Too loud or distorted. Lower the volume boost in Settings (try 4 or 2).";
      else { verdict = "Good level."; good = true; }
      String diag = "Samples read: " + String((uint32_t)n) + " of " + String((uint32_t)want) + ". Read timeouts: " + String((uint32_t)micTimeouts) +
                    ". Left signal: " + String((uint32_t)micMaxL) + ", right signal: " + String((uint32_t)micMaxR) + ".";
      diag += " First raw samples (hex): " + rawHex() + ".";
      if (peak > 32767) peak = 32767;
      b += "<div class=\"c\"><h3>Result</h3><p>Loudest point: <b>" + String(peak) + "</b> of 32767. Average level: <b>" + String(rms) + "</b>.</p><p class=\"" + String(good ? "" : "e") + "\">" + verdict +
           "</p><p class=\"m\">" + diag + "</p><audio controls style=\"width:100%\" src=\"/test.wav?t=" + String(millis()) + "\"></audio>";
      if (!cfg.elKey.length()) b += "<p class=\"m\">Add your ElevenLabs key in Settings to also test speech to text.</p>";
      else if (!online()) b += "<p class=\"e\">Not connected to WiFi, so speech to text was not tested.</p>";
      else if (peak >= 30) {
        String text, err;
        if (transcribeFile("/test.pcm", text, err)) b += "<p><b>Text heard:</b><br>" + (text.length() ? esc(text) : String("(no words recognised)")) + "</p>";
        else b += "<p class=\"e\">Speech to text failed: " + esc(err) + "</p>";
      }
      b += "</div>";
      testBusy = false;
    }
  }
  return sendPage(r, "settings", b, 0);
}

esp_err_t hTestWav(httpd_req_t* r) {
  File f = LittleFS.open("/test.pcm", "r");
  if (!f || !testSamples) return redirect(r, "/mictest");
  uint8_t hdr[44];
  wavHeader(hdr, f.size() & ~1U);
  httpd_resp_set_type(r, "audio/wav");
  httpd_resp_send_chunk(r, (const char*)hdr, 44);
  uint8_t buf[1024];
  int n;
  while ((n = f.read(buf, sizeof buf)) > 0)
    if (httpd_resp_send_chunk(r, (const char*)buf, n) != ESP_OK) break;
  f.close();
  return httpd_resp_send_chunk(r, NULL, 0);
}

esp_err_t hTestAi(httpd_req_t* r) {
  String out, err;
  if (!cfg.aiKey.length()) toolMsg = "No Google AI key saved yet.";
  else if (gemini("Reply with the single word OK.", out, err)) toolMsg = "AI test passed. Gemini answered: " + out;
  else toolMsg = "AI test failed: " + err;
  return redirect(r, "/settings");
}

void route(const char* uri, httpd_method_t m, esp_err_t (*fn)(httpd_req_t*)) {
  httpd_uri_t u = {};
  u.uri = uri;
  u.method = m;
  u.handler = fn;
  u.user_ctx = NULL;
  httpd_register_uri_handler(httpd, &u);
}

void startServer() {
  httpd_config_t c = HTTPD_DEFAULT_CONFIG();
  c.server_port = 80;
  c.stack_size = 8192;
  c.task_priority = 4;
  c.max_uri_handlers = 26;
  c.lru_purge_enable = true;            // drop idle connections instead of refusing new ones
  c.recv_wait_timeout = 10;
  c.send_wait_timeout = 10;
  if (httpd_start(&httpd, &c) != ESP_OK) { Serial.println("HTTP server failed to start"); return; }
  route("/", HTTP_GET, hHome);
  route("/favicon.ico", HTTP_GET, hFavicon);
  route("/start", HTTP_POST, hStart);
  route("/stop", HTTP_POST, hStop);
  route("/meetings", HTTP_GET, hMeetings);
  route("/m", HTTP_GET, hMeeting);
  route("/summarize", HTTP_POST, hSummarize);
  route("/delete", HTTP_POST, hDelete);
  route("/download", HTTP_GET, hDownload);
  route("/settings", HTTP_GET, hSettings);
  route("/save", HTTP_POST, hSave);
  route("/restart", HTTP_POST, hRestart);
  route("/mictest", HTTP_GET, hMicTest);
  route("/mictest", HTTP_POST, hMicTest);
  route("/test.wav", HTTP_GET, hTestWav);
  route("/testai", HTTP_POST, hTestAi);
  route("/theme", HTTP_GET, hTheme);
  Serial.println("Web server started on port 80");
}

// ---------- WiFi ----------
void applyTxPower() { WiFi.setTxPower((wifi_power_t)(int)(cfg.txp * 4)); }   // units of 0.25 dBm

void ensureSoftAP() {
  // Restart SoftAP if it has disappeared (common long-term issue on some C3 boards)
  if (WiFi.getMode() & WIFI_AP) {
    // SoftAP is still in the mode mask; check if the IP is still valid
    if (WiFi.softAPIP() == IPAddress(0, 0, 0, 0)) {
      Serial.println("SoftAP IP lost – restarting access point");
      WiFi.softAP(AP_SSID, AP_PASS, 1);
      applyTxPower();
    }
  } else {
    Serial.println("SoftAP mode lost – restoring AP+STA");
    WiFi.mode(WIFI_AP_STA);
    WiFi.softAP(AP_SSID, AP_PASS, 1);
    applyTxPower();
  }
}

void startWiFi(bool tryHome) {
  WiFi.mode(WIFI_AP_STA);                  // the device's own WiFi stays on as a backup way in
  WiFi.setSleep(false);                    // critical: prevent modem sleep that can kill SoftAP after long idle
  applyTxPower();
  WiFi.setHostname(HOSTNAME);
  bool ok = WiFi.softAP(AP_SSID, AP_PASS, 1);
  applyTxPower();
  Serial.printf("\nDevice WiFi '%s' (password %s) %s on channel 1: open http://192.168.4.1\n", AP_SSID, AP_PASS, ok ? "started" : "FAILED TO START");
  Serial.printf("WiFi TX power: %.1f dBm (change it in Settings, or test live by typing  tx 8.5  here and pressing Enter).\n", (int)WiFi.getTxPower() / 4.0);
  if (tryHome) {
    WiFi.setAutoReconnect(true);
    WiFi.begin(cfg.ssid.c_str(), cfg.pass.c_str());
    applyTxPower();
    uint32_t t = millis();
    while (!online() && millis() - t < 15000) { delay(250); Serial.print('.'); }
  }
  WiFi.setSleep(false);                    // apply again after begin
}

void serialCommands() {                    // type  tx 8.5  in the Serial Monitor to change WiFi power while running
  if (!Serial.available()) return;
  String l = Serial.readStringUntil('\n');
  l.trim();
  if (!l.startsWith("tx")) return;
  float v = l.substring(2).toFloat();
  if (v >= 2 && v <= 20) {
    WiFi.setTxPower((wifi_power_t)(int)(v * 4));
    Serial.printf("WiFi TX power set to %.1f dBm\n", v);
  } else {
    Serial.println("Type for example:  tx 8.5   (allowed 2 to 20)");
  }
}

void netTasks() {                          // called from loop(): start clock and mDNS once home WiFi is up
  if (online() && !netReady) {
    netReady = true;
    Serial.printf("\nConnected to '%s'. Open http://%s or http://%s.local\n", cfg.ssid.c_str(), WiFi.localIP().toString().c_str(), HOSTNAME);
    configTime((long)(cfg.tz * 3600), 0, "pool.ntp.org", "time.google.com");
    MDNS.end();
    MDNS.begin(HOSTNAME);
    MDNS.addService("http", "tcp", 80);
    WiFi.setSleep(false);
  } else if (!online()) {
    netReady = false;
  }

  // Keep SoftAP alive (check every 60 s)
  if (millis() - lastApCheck > 60000) {
    lastApCheck = millis();
    ensureSoftAP();
    applyTxPower();
    WiFi.setSleep(false);
  }
}

// ---------- Button handling ----------
void handleButton() {
  bool raw = digitalRead(PIN_BTN);         // HIGH = released, LOW = pressed
  if (raw != btnLastState) {
    btnLastChange = millis();
    btnLastState = raw;
  }
  if (millis() - btnLastChange > 40) {     // 40 ms debounce
    if (raw != btnStable) {
      btnStable = raw;
      if (!btnStable) {                    // falling edge = button pressed
        if (state == IDLE) {
          doStartMeeting();
        } else if (state == RECORDING) {
          doStopMeeting();
        }
        // ignore while FINISHING or summarizing
      }
    }
  }
}

// ---------- Setup / loop ----------
void setup() {
  Serial.begin(115200);
  Serial.setTimeout(300);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, HIGH);
  pinMode(PIN_BOOT, INPUT_PULLUP);
  pinMode(PIN_BTN, INPUT_PULLUP);
  LittleFS.begin(true);
  LittleFS.mkdir("/m");
  LittleFS.mkdir("/c");
  {                                          // remove audio parts left over from an interrupted meeting
    File dir = LittleFS.open("/c"), f;
    std::vector<String> old;
    while ((f = dir.openNextFile())) { old.push_back(String("/c/") + f.name()); f.close(); }
    dir.close();
    for (auto& p : old) LittleFS.remove(p);
  }
  loadCfg();

  sb = xStreamBufferCreate(24000, 1);
  readyQ = xQueueCreate(8, sizeof(Chunk));
  if (!sb || !readyQ) { lastError = "Out of memory at start."; Serial.println(lastError); }

  if (!startMic()) Serial.println("Microphone (I2S) failed to start. Check the wiring.");
  micSelfCheck();

  xTaskCreate(recorderTask, "rec", 4096, NULL, 6, NULL);
  xTaskCreate(writerTask, "writer", 5120, NULL, 3, NULL);
  xTaskCreate(workerTask, "worker", 10240, NULL, 2, NULL);

  // WiFi: own network always on; also join the saved home WiFi (hold BOOT at power-on to skip it)
  bool forceAP = digitalRead(PIN_BOOT) == LOW;
  startWiFi(!forceAP && cfg.ssid.length());
  startServer();

  Serial.println("Physical record button: GPIO7 to GND (short press toggles recording)");
}

void loop() {
  netTasks();
  serialCommands();
  handleButton();
  // LED: blinking = not connected to home WiFi, solid = recording
  bool on = !online() ? ((millis() / 500) % 2) : (state == RECORDING);
  digitalWrite(PIN_LED, on ? LOW : HIGH);
  delay(20);
}
