// NORVI X1 soak test with outage log. Serves its counters and the log at http://<plc address>/
// Bus: checks relay registers every 100 ms and repairs them, reads inputs, reads RTDs every second.
// Network: W5500 at 8 MHz, pings the router every second. Screen redraws every second on the same SPI bus.
// One relay on each module changes every 10 minutes. NOTHING MAY BE WIRED TO THE RELAYS.
// Outage log (added 2026-12-31): for each outage, saves its start, its length, the SDA and SCL levels and
// which devices still answered. The log survives resets, not power loss. Send "log" over serial to print it.
#include <Wire.h>
#include <SPI.h>
#include <ETH.h>
#include <WebServer.h>
// Part of the ESP32 board package (lwIP), not a library. Included through a macro because the
// Studio dependency check does not recognise this header and stops the build.
#define PING_HEADER <ping/ping_sock.h>
#include PING_HEADER
#include <esp_system.h>
#include <esp_task_wdt.h>
#define SDA_PIN 8
#define SCL_PIN 9
#define EXP_RST 21
#define TFT_CS 45
#define TFT_DC 46
#define TFT_RST 47

struct Stats { // survives resets, not power loss
  uint32_t magic, boots, lastReset;
  uint32_t checks, checkErr, relayWrong, relayWrongOn, repairs, repairFail, longestWrongMs;
  uint32_t rtdReads, rtdErr, rtdCrc, diReads, diErr, diWrong;
  uint32_t busRestarts, outages, longestOutageMs;
  uint32_t pingOk, pingLost, linkUp, linkDown, buttons;
};
RTC_NOINIT_ATTR Stats st;
#define MAGIC 0x50AC0005 // new value, so this version starts with empty counters

// Line levels are counted in five classes at every bus restart
enum { BOTH_HIGH, SDA_LOW, SCL_LOW, BOTH_LOW, CHANGING, LEVELS };
struct Lines {
  uint32_t driverOn[LEVELS]; // while the ESP32 I2C driver still owns the pins
  uint32_t released[LEVELS]; // after the ESP32 let go of both lines
  uint32_t sdaStuck;         // SDA still low after the 9 recovery clocks
};
struct Outage {
  uint32_t boot, startS, durMs, ongoing, answered;
  Lines lines;
};
#define LOG_SIZE 20
struct OutageLog { uint32_t count; Outage e[LOG_SIZE]; };
RTC_NOINIT_ATTR OutageLog olog;
Lines cur; uint32_t outageStart = 0; bool outageOpen = false;
const uint8_t PROBE[] = {0x27, 0x3E, 0x3F, 0x41, 0x68, 0x72, 0x73, 0x75};

uint8_t want[4]; bool have[4]; uint32_t wrongSince[4];
bool haveRtd[2]; bool ethOk = false; WebServer web(80); esp_ping_handle_t ping = nullptr;
uint8_t lastBtn = 0; int mhz = 8;

bool wr(uint8_t a, uint8_t r, uint8_t v) {
  Wire.beginTransmission(a); Wire.write(r); Wire.write(v);
  return !Wire.endTransmission();
}

int rd(uint8_t a, uint8_t r) {
  Wire.beginTransmission(a); Wire.write(r);
  if (Wire.endTransmission()) return -1;
  if (Wire.requestFrom(a, (uint8_t)1) != 1) return -1;
  return Wire.read();
}

bool present(uint8_t a) {
  for (int i = 0; i < 5; i++) {
    Wire.beginTransmission(a);
    if (!Wire.endTransmission()) return true;
    delay(2);
  }
  return false;
}

// ---------- outage log ----------

// Sample both lines 20 times over about 200 us
int lineLevels() {
  int sdaLow = 0, sclLow = 0;
  for (int i = 0; i < 20; i++) {
    if (!gpio_get_level((gpio_num_t)SDA_PIN)) sdaLow++;
    if (!gpio_get_level((gpio_num_t)SCL_PIN)) sclLow++;
    delayMicroseconds(10);
  }
  if ((sdaLow && sdaLow < 20) || (sclLow && sclLow < 20)) return CHANGING;
  return (sdaLow ? 1 : 0) + (sclLow ? 2 : 0);
}

// One bit per PROBE address. Two answers in a row are needed, so one false reply does not count
uint32_t whoAnswers() {
  uint32_t m = 0;
  for (unsigned i = 0; i < sizeof PROBE; i++) {
    int ok = 0;
    for (int n = 0; n < 2; n++) { Wire.beginTransmission(PROBE[i]); if (!Wire.endTransmission()) ok++; }
    if (ok == 2) m |= 1u << i;
  }
  return m;
}

Outage &lastOutage() { return olog.e[(olog.count - 1) % LOG_SIZE]; }

// Called after a failed repair and its bus restart
void noteOutage(uint32_t since) {
  if (!outageOpen) {
    outageOpen = true; outageStart = since; olog.count++;
    Outage &o = lastOutage(); memset(&o, 0, sizeof o);
    o.boot = st.boots; o.startS = since / 1000; o.ongoing = 1; o.answered = whoAnswers();
    Serial.printf("OUTAGE %lu START at up_s=%lu\n", olog.count, o.startS);
  }
  Outage &o = lastOutage(); o.durMs = millis() - outageStart; o.lines = cur;
}

// Called whenever a relay module is confirmed correct again
void busSettled() {
  for (int k = 0; k < 4; k++) if (wrongSince[k]) return; // another module is still failing
  if (outageOpen) {
    Outage &o = lastOutage(); o.durMs = millis() - outageStart; o.lines = cur; o.ongoing = 0; outageOpen = false;
    Serial.printf("OUTAGE %lu END after %lu ms\n", olog.count, o.durMs);
  }
  memset(&cur, 0, sizeof cur);
}

String outageReport() {
  char b[200]; String s;
  snprintf(b, sizeof b, "outage_log: %lu long outages since power-on\n", olog.count); s += b;
  uint32_t first = olog.count > LOG_SIZE ? olog.count - LOG_SIZE : 0;
  for (uint32_t i = first; i < olog.count; i++) {
    Outage &o = olog.e[i % LOG_SIZE];
    const char *state = !o.ongoing ? "ended" : o.boot == st.boots ? "STILL DOWN" : "cut short by a reset";
    snprintf(b, sizeof b, "#%lu boot=%lu start_s=%lu length_ms=%lu %s\n", i + 1, o.boot, o.startS, o.durMs, state); s += b;
    for (int p = 0; p < 2; p++) {
      uint32_t *v = p ? o.lines.released : o.lines.driverOn;
      snprintf(b, sizeof b, "   %s: both_high=%lu SDA_low=%lu SCL_low=%lu both_low=%lu changing=%lu\n",
               p ? "ESP32 released" : "driver on     ", v[BOTH_HIGH], v[SDA_LOW], v[SCL_LOW], v[BOTH_LOW], v[CHANGING]);
      s += b;
    }
    snprintf(b, sizeof b, "   SDA_low_after_9_clocks=%lu answered_at_start:", o.lines.sdaStuck); s += b;
    for (unsigned n = 0; n < sizeof PROBE; n++) if (o.answered >> n & 1) { snprintf(b, sizeof b, " 0x%02X", PROBE[n]); s += b; }
    s += o.answered ? "\n" : " none\n";
  }
  return s;
}

// ---------- relay checks ----------

void settled(int k) {
  if (wrongSince[k]) {
    st.outages++;
    st.longestOutageMs = max(st.longestOutageMs, (uint32_t)(millis() - wrongSince[k]));
    wrongSince[k] = 0;
    busSettled();
  }
}

bool matches(uint8_t a, uint8_t w, bool &err) {
  int o = rd(a, 1), p = rd(a, 2), c = rd(a, 3); err = o < 0 || p < 0 || c < 0;
  return !err && o == w && p == 0 && c == 0;
}

// A round fails when any relay module cannot be confirmed correct. Restart the I2C driver after a failed round:
// record the line levels, free the bus with up to 9 clock pulses, then start the driver again.
void restartBus() {
  st.busRestarts++;
  cur.driverOn[lineLevels()]++;
  Wire.end(); pinMode(SDA_PIN, INPUT); pinMode(SCL_PIN, INPUT); delayMicroseconds(50);
  cur.released[lineLevels()]++;
  pinMode(SDA_PIN, INPUT_PULLUP); pinMode(SCL_PIN, OUTPUT_OPEN_DRAIN);
  for (int i = 0; i < 9 && !digitalRead(SDA_PIN); i++) {
    digitalWrite(SCL_PIN, LOW); delayMicroseconds(5); digitalWrite(SCL_PIN, HIGH); delayMicroseconds(5);
  }
  if (!digitalRead(SDA_PIN)) cur.sdaStuck++;
  Wire.begin(SDA_PIN, SCL_PIN, 100000); Wire.setTimeOut(10);
}

void checkRelays() {
  for (int k = 0; k < 4; k++) if (have[k]) {
    uint8_t a = 0x70 + k; bool err; st.checks++;
    if (matches(a, want[k], err)) { settled(k); continue; }
    if (err) { st.checkErr++; if (!wrongSince[k]) wrongSince[k] = millis(); }
    delay(2);
    if (matches(a, want[k], err)) { settled(k); continue; } // only the read was bad
    if (!err) { // wrong twice: really changed
      int in = rd(a, 0); st.relayWrong++; if (in > 0 && (in & ~want[k])) st.relayWrongOn++;
      Serial.printf("WRONG 0x%02X out=%d pol=%d cfg=%d in=%d want=%d\n", a, rd(a, 1), rd(a, 2), rd(a, 3), in, want[k]);
    }
    if (!wrongSince[k]) wrongSince[k] = millis();
    bool ok = false;
    if (err) restartBus();
    for (int i = 0; i < 5 && !ok; i++) {
      wr(a, 1, want[k]); wr(a, 2, 0); wr(a, 3, 0);
      ok = matches(a, want[k], err);
      if (!ok) delay(2);
    }
    if (ok) {
      st.repairs++;
      st.longestWrongMs = max(st.longestWrongMs, (uint32_t)(millis() - wrongSince[k]));
      settled(k);
    } else { st.repairFail++; restartBus(); noteOutage(wrongSince[k]); }
  }
}

uint8_t crc8(uint8_t *d, uint8_t n) {
  uint8_t c = 0;
  while (n--) {
    uint8_t x = *d++;
    for (int i = 0; i < 8; i++) { uint8_t s = (c ^ x) & 1; c >>= 1; if (s) c ^= 0x8C; x >>= 1; }
  }
  return c;
}

void readRtds() {
  for (uint8_t a = 0x3E; a <= 0x3F; a++) if (haveRtd[a - 0x3E]) for (uint8_t s = 1; s <= 3; s += 2) {
    Wire.beginTransmission(a); Wire.write(1); Wire.write(1); Wire.write(s); Wire.write(s + 1);
    if (Wire.endTransmission()) { st.rtdErr++; continue; }
    delay(15); st.rtdReads++;
    if (Wire.requestFrom(a, (uint8_t)24) != 24) { st.rtdErr++; while (Wire.available()) Wire.read(); continue; }
    for (int n = 0; n < 2; n++) {
      uint8_t b[12]; for (auto &x : b) x = Wire.read();
      if (crc8(b, 11) != b[11]) st.rtdCrc++;
    }
  }
}

void readInputs() {
  int a = rd(0x27, 0), b = rd(0x27, 1); st.diReads++;
  if (a < 0 || b < 0) st.diErr++;
  else if (a != 0xFF || b != 0xFF) st.diWrong++;
}

// Minimal ST7789 driver on the Arduino SPI object, so it takes the same lock as Ethernet
void tft(uint8_t c, std::initializer_list<uint8_t> d = {}) {
  digitalWrite(TFT_DC, LOW); SPI.transfer(c); digitalWrite(TFT_DC, HIGH);
  for (auto x : d) SPI.transfer(x);
}

void bar(uint16_t y, uint16_t h, uint16_t col) {
  static uint8_t line[480]; for (int i = 0; i < 480; i += 2) { line[i] = col >> 8; line[i + 1] = col; }
  SPI.beginTransaction(SPISettings(20000000, MSBFIRST, SPI_MODE0)); digitalWrite(TFT_CS, LOW);
  uint16_t e = y + h - 1; tft(0x2A, {0, 0, 0, 239});
  tft(0x2B, {(uint8_t)(y >> 8), (uint8_t)y, (uint8_t)(e >> 8), (uint8_t)e}); tft(0x2C);
  for (int i = 0; i < h; i++) SPI.writeBytes(line, 480);
  digitalWrite(TFT_CS, HIGH); SPI.endTransaction();
}

void screenBegin() {
  pinMode(TFT_CS, OUTPUT); digitalWrite(TFT_CS, HIGH); pinMode(TFT_DC, OUTPUT); pinMode(TFT_RST, OUTPUT);
  digitalWrite(TFT_RST, LOW); delay(20); digitalWrite(TFT_RST, HIGH); delay(130);
  SPI.beginTransaction(SPISettings(20000000, MSBFIRST, SPI_MODE0)); digitalWrite(TFT_CS, LOW);
  tft(0x11); delay(130); tft(0x3A, {0x55}); tft(0x36, {0}); tft(0x21); tft(0x29);
  digitalWrite(TFT_CS, HIGH); SPI.endTransaction(); bar(0, 320, 0);
}

void draw() { // top: network, middle: bus, bottom: buttons, thin bar: alive
  static bool f; f = !f;
  bar(0, 100, ETH.linkUp() ? 0x07E0 : 0xF800);
  bar(100, 100, st.repairFail ? 0xF800 : st.relayWrong ? 0xFFE0 : 0x07E0);
  bar(200, 80, lastBtn & 1 ? 0x001F : lastBtn & 8 ? 0xF81F : 0x8410);
  bar(280, 40, f ? 0xFFFF : 0x0000);
}

String report() {
  char b[900]; snprintf(b, sizeof b,
    "up_s=%lu boots=%lu last_reset=%lu heap=%u mhz=%d\n"
    "checks=%lu check_read_err=%lu relay_wrong=%lu relay_wrong_ON=%lu "
    "repairs=%lu repair_fail=%lu longest_wrong_ms=%lu bus_restarts=%lu outages=%lu longest_outage_ms=%lu\n"
    "rtd_reads=%lu rtd_err=%lu rtd_crc=%lu di_reads=%lu di_err=%lu di_wrong=%lu\n"
    "eth_ok=%d link=%d ip=%s link_up=%lu link_down=%lu ping_ok=%lu ping_lost=%lu "
    "buttons=%lu relays70-73=%d%d%d%d rtd3E-3F=%d%d\n",
    millis() / 1000, st.boots, st.lastReset, ESP.getFreeHeap(), mhz, st.checks, st.checkErr, st.relayWrong, st.relayWrongOn,
    st.repairs, st.repairFail, st.longestWrongMs, st.busRestarts, st.outages, st.longestOutageMs,
    st.rtdReads, st.rtdErr, st.rtdCrc, st.diReads, st.diErr, st.diWrong, ethOk, ETH.linkUp(),
    ETH.localIP().toString().c_str(), st.linkUp, st.linkDown, st.pingOk, st.pingLost, st.buttons,
    have[0], have[1], have[2], have[3], haveRtd[0], haveRtd[1]);
  return b;
}

void onNet(arduino_event_id_t e) {
  if (e == ARDUINO_EVENT_ETH_CONNECTED) st.linkUp++;
  if (e == ARDUINO_EVENT_ETH_DISCONNECTED) st.linkDown++;
}

void startPing() {
  esp_ping_config_t c = ESP_PING_DEFAULT_CONFIG(); c.count = ESP_PING_COUNT_INFINITE; c.interval_ms = 1000; c.timeout_ms = 900;
  IPAddress g = ETH.gatewayIP(); ip_addr_t t; IP_ADDR4(&t, g[0], g[1], g[2], g[3]); c.target_addr = t;
  esp_ping_callbacks_t cb = {};
  cb.on_ping_success = [](esp_ping_handle_t, void *) { st.pingOk++; };
  cb.on_ping_timeout = [](esp_ping_handle_t, void *) { st.pingLost++; };
  if (esp_ping_new_session(&c, &cb, &ping) == ESP_OK) esp_ping_start(ping);
}

void setup() {
  // Safe boot: clear every relay expander before anything else
  digitalWrite(EXP_RST, LOW); pinMode(EXP_RST, OUTPUT); delay(5); digitalWrite(EXP_RST, HIGH);
  Serial.begin(115200); Serial.setTxTimeoutMs(5);
  if (st.magic != MAGIC) { memset(&st, 0, sizeof st); memset(&olog, 0, sizeof olog); st.magic = MAGIC; }
  st.boots++; st.lastReset = esp_reset_reason();
  Wire.begin(SDA_PIN, SCL_PIN, 100000); Wire.setTimeOut(10); delay(300);
  for (int k = 0; k < 4; k++) {
    have[k] = present(0x70 + k);
    if (have[k]) { wr(0x70 + k, 1, 0); wr(0x70 + k, 2, 0); wr(0x70 + k, 3, 0); }
  }
  for (int k = 0; k < 2; k++) haveRtd[k] = present(0x3E + k);
  SPI.begin(12, 13, 11); Network.onEvent(onNet);
  pinMode(TFT_CS, OUTPUT); digitalWrite(TFT_CS, HIGH);
  ETH.setHostname("norvi-bench");
  ethOk = ETH.begin(ETH_PHY_W5500, 1, 1, 4, 2, SPI, mhz);
  screenBegin();
  web.on("/", [] { web.send(200, "text/plain", report() + "\n" + outageReport()); }); web.begin();
  enableLoopWDT();
  Serial.println("SOAK with outage log ready");
  Serial.print(outageReport());
}

void loop() {
  static uint32_t t100, t1s, t10s, t10m; uint32_t n = millis();
  if (n - t100 >= 100) {
    t100 = n; checkRelays(); readInputs();
    int b = rd(0x41, 0);
    if (b >= 0) { b &= 9; if (b & ~lastBtn) { st.buttons++; Serial.printf("BUTTON %d\n", b); } lastBtn = b; }
  }
  if (n - t1s >= 1000) {
    t1s = n; readRtds(); draw();
    if (!ping && ETH.linkUp() && ETH.gatewayIP() != IPAddress()) startPing();
  }
  if (n - t10s >= 10000) { t10s = n; Serial.print(report()); }
  if (n - t10m >= 600000) { t10m = n; for (auto &w : want) w = w ? (w << 1 ? (uint8_t)(w << 1) : 0) : 1; }
  static String line; // "w 72 FF" sets the wanted relay pattern, "log" prints the outage log
  while (Serial.available()) {
    char ch = Serial.read(); if (ch != '\n') { line += ch; continue; }
    unsigned a, v;
    if (line.startsWith("log")) Serial.print(outageReport());
    else if (sscanf(line.c_str(), "w %x %x", &a, &v) == 2 && a >= 0x70 && a <= 0x73) {
      want[a - 0x70] = v; wr(a, 1, v); Serial.printf("WANT 0x%02X %02X\n", a, v);
    }
    line = "";
  }
  web.handleClient(); delay(1);
}
