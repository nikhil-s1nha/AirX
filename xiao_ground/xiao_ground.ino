// =============================================================================
// AirX ground station: Seeed XIAO ESP32C3 on the laptop's USB port
//
//   stand (MKR + its XIAO)  ~~ Wi-Fi ~~  this XIAO  -- USB --  laptop (keeps its own Wi-Fi / internet)
//
// The laptop never touches the stand electrically, so the stand's 5 V cannot flow back into its USB port.
// Do NOT wire anything from this board to the stand: no GND, no 5 V, no UART.
//
// The stand's XIAO needs no changes. This board joins its Wi-Fi and uses its TCP port 3333. That Wi-Fi takes one device,
// so no phone or laptop can be on it at the same time.
//
// Build: board XIAO_ESP32C3 (esp32 core 3.x), USB CDC On Boot: Enabled. Fit the U.FL antenna: the C3 has no other.
//
// USB side: plain text, one line each way.
//   from the stand   every MKR line, unchanged (T, I, A, B, V, ... and '#' messages)
//   from this board  "# GND ..." messages, and once a second  G,ms,link,rssi_dBm,data_age_ms,lines_dropped
//   to the stand     any command line. Ctrl-C or ESC = STOP at once. "gnd" = this board's own status
//
// Safety. The laptop program must send "hb" about 5 times a second. This board never makes up a heartbeat itself:
//   laptop asleep, program closed, USB pulled  no hb for 0.8 s -> STOP is sent
//   Wi-Fi to the stand lost                    no hb arrives -> the MKR stops by itself after 1 s (cfg hb)
//   the link timeout can't be switched off through this board, and commands are refused while the link is stale
//
// LED on D10 (GPIO10 -> 470 ohm..1k -> LED -> GND): slow = starting, fast = no stand, solid = stand data arriving
// =============================================================================
#include <Arduino.h>
#include <WiFi.h>
#include <lwip/sockets.h>

// These must match AP_SSID, AP_PASS and TCP_PORT in xiao_bridge.ino
#define STAND_SSID   "EDF-STAND"
#define STAND_PASS   "edfstand1"
#define STAND_PORT   3333
static const IPAddress STAND_IP(192, 168, 4, 1);

#define LED_PIN      10
#define HOST_MS      800      // laptop silent this long: STOP
#define FRESH_MS     400      // stand data older than this (running or idle): commands are refused
#define DEAD_MS      700      // ... and older than this: the connection is dropped
#define OFF_MS       2500     // the same two limits while the ESC is OFF, when the MKR reports only once a second
#define CMD_MAX      63       // the MKR drops longer lines

static WiFiClient tcp;
static bool     up = false;            // TCP to the stand is open
static bool     stand_off = true;      // last T line said OFF
static uint32_t rx_ms = 0;             // last byte from the stand
static uint32_t hb_ms = 0;             // last hb from the laptop
static bool     hb_on = false;         // the laptop is sending hb
static bool     got_rx = false;        // this connection has delivered data
static uint32_t cmd_ms = 0;            // last command sent (not hb)
static bool     cmd_sent = false;      // ... on this connection
static bool     tx_bad = false;        // a send did not go through: this connection is finished
static uint32_t dropped = 0;
static char     in_b[CMD_MAX + 1], st_b[320];
static uint16_t in_n = 0, st_n = 0;
static bool     in_long = false;

// ---------------------------------------------------------------- USB out --
// Whole lines only. Data lines are dropped and counted when the laptop can't keep up; '#' lines may wait 5 ms.
static void usbLine(const char *s) {
  const size_t n = strlen(s);
  if (!Serial.isConnected()) return;
  if ((size_t)Serial.availableForWrite() < n + 1 && s[0] != '#') { dropped++; return; }
  char b[sizeof st_b + 1];
  memcpy(b, s, n); b[n] = '\n';
  Serial.write((const uint8_t *)b, n + 1);
}
static void gnd(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void gnd(const char *fmt, ...) {
  char b[160] = "# GND ";
  va_list ap; va_start(ap, fmt); vsnprintf(b + 6, sizeof b - 6, fmt, ap); va_end(ap);
  usbLine(b);
}

// ------------------------------------------------------------- stand link --
static uint32_t rxAge(uint32_t now) { return now - rx_ms; }
static bool fresh(uint32_t now) { return up && !tx_bad && got_rx && rxAge(now) < (stand_off ? OFF_MS : FRESH_MS); }

// Never waits. tcp.write() may wait 10 s per call when the link stalls, and the whole station stood still meanwhile.
// After a failed or partial send nothing more goes out: standPoll() drops the connection and makes a new one.
static bool standSend(const char *s) {
  if (!up || tx_bad) return false;
  const int n = (int)strlen(s);
  if (send(tcp.fd(), s, n, MSG_DONTWAIT) != n) tx_bad = true;
  return !tx_bad;
}

static void standStop(const char *why) {
  if (standSend("\x03stop\n")) gnd("STOP sent: %s", why);
  else gnd("STOP NOT DELIVERED, no link (%s). The MKR stops by itself 1 s after losing the link", why);
}

static void standDown(const char *why) {
  up = false; st_n = 0;
  gnd("stand link LOST: %s", why);
  if (cmd_sent && (int32_t)(rx_ms - cmd_ms) < 1500) {   // that command may still be queued in the network stack and arrive late:
    gnd("restarting, so an unconfirmed command can't arrive late");
    Serial.flush();
    ESP.restart();                     // only a restart is sure to throw it away (closing would still deliver it)
  }
  tcp.stop();
}

static void standLine(const char *s) {
  if (s[0] == 'T' && s[1] == ',') { const char *p = strchr(s + 2, ','); if (p) stand_off = !strncmp(p + 1, "OFF,", 4); }
  usbLine(s);
}

static void standPoll(uint32_t now) {
  static uint32_t try_ms = 0;
  if (!up) {
    if (WiFi.status() != WL_CONNECTED || now - try_ms < 500) return;
    try_ms = now;
    tcp.stop();
    if (!tcp.connect(STAND_IP, STAND_PORT, 400)) return;
    tcp.setNoDelay(true);
    up = true; stand_off = true; cmd_sent = got_rx = tx_bad = false; st_n = 0;
    rx_ms = millis();
    standSend("cfg hb 1000\n");        // whatever it was before: over this link the timeout is on
    gnd("stand link up, signal %d dBm", (int)WiFi.RSSI());
    return;
  }
  uint8_t b[512];
  for (int k = 0; k < 8; k++) {
    int n = tcp.available();
    if (n <= 0) break;
    n = tcp.read(b, n > (int)sizeof b ? sizeof b : n);
    if (n <= 0) break;
    rx_ms = millis(); got_rx = true;
    for (int i = 0; i < n; i++) {
      const char c = (char)b[i];
      if (c == '\r') continue;
      if (c != '\n') { if (st_n < sizeof st_b - 1) st_b[st_n++] = c; continue; }
      st_b[st_n] = 0;
      if (st_n) standLine(st_b);
      st_n = 0;
    }
  }
  now = millis();
  if (WiFi.status() != WL_CONNECTED) standDown("Wi-Fi gone");
  else if (tx_bad) standDown("sending stalled");
  else if (!tcp.connected()) standDown("closed by the stand");
  else if (rxAge(now) > (stand_off ? OFF_MS : DEAD_MS)) standDown("no data");
}

// ------------------------------------------------------------ laptop side --
static void status(uint32_t now) {
  gnd("ground station: Wi-Fi %s, stand %s, signal %d dBm, laptop heartbeat %s, %lu lines dropped",
      WiFi.status() == WL_CONNECTED ? "joined" : "searching", !up ? "not connected" : fresh(now) ? "ok" : "SILENT",
      WiFi.status() == WL_CONNECTED ? (int)WiFi.RSSI() : 0, hb_on ? "on" : "off", (unsigned long)dropped);
}

// true = this line would switch the link timeout off or make it long
static bool unsafeLine(const char *line) {
  char b[CMD_MAX + 1]; strcpy(b, line);
  for (char *p = b; *p; p++) *p = (char)tolower((unsigned char)*p);
  const char *a = strtok(b, " \t"), *k = strtok(nullptr, " \t"), *v = strtok(nullptr, " \t");
  if (!a || !k) return false;
  if (!strcmp(a, "cfg") && !strcmp(k, "hb")) { const long n = v ? atol(v) : 1000; return n < 200 || n > 2000; }
  return !strcmp(a, "fault") && !strcmp(k, "off") && v && !strcmp(v, "link");
}

static bool isStop(const char *s) {
  while (*s == ' ' || *s == '\t') s++;
  const size_t n = strcspn(s, " \t");
  return (n == 4 && !strncasecmp(s, "stop", 4)) || (n == 3 && !strncasecmp(s, "off", 3)) ||
         (n == 1 && (*s == 'x' || *s == 'X' || *s == 's' || *s == 'S'));
}

static void hostLine(const char *s, uint32_t now) {
  if (!strcmp(s, "gnd")) { status(now); return; }
  char b[CMD_MAX + 2];
  snprintf(b, sizeof b, "%s\n", s);
  if (!strcmp(s, "hb")) {
    hb_ms = now; hb_on = true;
    if (fresh(now)) standSend(b);      // not while stale: it must not pile up and arrive late
    return;
  }
  if (isStop(s)) {                     // always tried
    if (!standSend(b)) gnd("STOP NOT DELIVERED, no link. The MKR stops by itself 1 s after losing the link");
    return;
  }
  if (unsafeLine(s)) { gnd("ERR refused, a lost link must always stop the motor: %s", s); return; }
  if (!fresh(now)) { gnd("ERR not sent, no live link to the stand: %s", s); return; }
  if (!standSend(b)) { gnd("ERR not sent: %s", s); return; }
  cmd_ms = now; cmd_sent = true;
}

static void hostPoll(uint32_t now) {
  for (int k = 0; k < 256 && Serial.available(); k++) {
    const int c = Serial.read();
    if (c < 0) break;
    if (c == 0x03 || c == 0x1B) { in_n = 0; in_long = false; standStop("Ctrl-C / ESC"); continue; }
    if (c == '\r' || c == '\n') {
      if (in_long) gnd("ERR line too long, not sent");
      else if (in_n) { in_b[in_n] = 0; hostLine(in_b, now); }
      in_n = 0; in_long = false;
    } else if (in_n < CMD_MAX) in_b[in_n++] = (char)c;
    else in_long = true;
  }
  if (hb_on && (int32_t)(now - hb_ms) > HOST_MS) {
    hb_on = false; in_n = 0; in_long = false;
    standStop("laptop silent");
  }
}

// ------------------------------------------------------------------ Wi-Fi --
static volatile uint8_t join_why = 0;  // reason of the last failed or lost Wi-Fi connection
static volatile bool    join_end = false;

static void joinTick(uint32_t now) {
  static uint32_t try_ms = 0, look_ms = 0;
  static uint8_t told = 0;
  if (WiFi.status() == WL_CONNECTED) { try_ms = now; join_end = false; told = 0; return; }
  if (join_end && join_why && join_why != told) {
    told = join_why;
    gnd("ERR can't join %s: %s (%u)", STAND_SSID, WiFi.disconnectReasonName((wifi_err_reason_t)told), (unsigned)told);
  }
  // one attempt at a time: start again 1 s after it failed, or after 12 s without an answer
  if (now - try_ms < (join_end ? 1000u : 12000u)) return;
  if (!look_ms || now - look_ms > 15000) {              // say what is on the air
    const int n = WiFi.scanNetworks();
    int best = -999, ch = 0;
    for (int i = 0; i < n; i++) if (WiFi.SSID(i) == STAND_SSID && WiFi.RSSI(i) > best) { best = WiFi.RSSI(i); ch = WiFi.channel(i); }
    if (best > -999) gnd("%s is on the air: signal %d dBm, channel %d", STAND_SSID, best, ch);
    else gnd("ERR %s not heard (%d other networks). Stand on? Antenna fitted on this board?", STAND_SSID, n);
    WiFi.scanDelete();
    look_ms = millis();
  }
  try_ms = millis(); join_end = false;
  WiFi.begin(STAND_SSID, STAND_PASS);
}

// ------------------------------------------------------------------- main --
void setup() {
  pinMode(LED_PIN, OUTPUT);
  Serial.setRxBufferSize(1024);
  Serial.setTxBufferSize(8192);
  Serial.begin(115200);                // USB: the speed is ignored
  Serial.setTxTimeoutMs(5);
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);                // power saving adds up to 100 ms per packet
  WiFi.setAutoReconnect(false);        // joinTick() does it
  WiFi.onEvent([](arduino_event_id_t, arduino_event_info_t i) { join_why = i.wifi_sta_disconnected.reason; join_end = true; },
               ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  join_end = true;
  gnd("BOOT AirX ground station, looking for %s", STAND_SSID);
}

void loop() {
  hostPoll(millis());                  // laptop first: STOP
  standPoll(millis());
  const uint32_t now = millis();

  joinTick(now);
  static uint32_t g_ms = 0;
  if (now - g_ms >= 1000) {
    g_ms = now;
    char b[64];
    snprintf(b, sizeof b, "G,%lu,%d,%d,%lu,%lu", (unsigned long)now, fresh(now) ? 1 : 0,
             WiFi.status() == WL_CONNECTED ? (int)WiFi.RSSI() : 0, up ? (unsigned long)rxAge(now) : 0ul, (unsigned long)dropped);
    usbLine(b);
  }

  digitalWrite(LED_PIN, fresh(now) ? HIGH : (now / 100) % 2 ? HIGH : LOW);
  delay(1);
}
