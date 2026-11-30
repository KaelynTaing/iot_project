#include <Arduino.h>
// node_twoway.ino - the SAME sketch runs on BOTH boards (set MY_NODE_ID below: 1 on one board, 2 on the other).
// Needs the secure setup finished (atecc_setup on both boards, keys pasted into shared/peer_keys.h).
//
//  * POT = menu dial.  MODE button toggles SEND <-> POINT.  SEND button sends.
//  * SEND mode : pot highlights a preset message, SEND button transmits it (signed + encrypted, with your GPS position).
//  * POINT mode: pot picks the target - the OTHER NODE (its position arrives inside every message it sends) or the RALLY POINT.
//                 Hold SEND (about 1 s) in POINT mode = save your current spot as the rally point.
//  * Incoming message -> beep + shown on the OLED; the sender's coordinates move the servo arrow.
//  * Every message is acked (signed). Both boards can upload what they receive to Adafruit IO (WIFI_UPLOAD 1).
//  * Also sends a position beacon every REPORT_INTERVAL_S (default 3 h).
// Powered from USB / always listening, so this is the BENCH + DEMO version, not the 72 h battery version.
#define MY_NODE_ID 1   // <<< CHANGE TO 2 ON THE OTHER BOARD
#define WIFI_UPLOAD 0  // 1 = upload received messages to Adafruit IO
#define HAVE_COMPASS 1 // 1 = use the compass (run compass_test first), 0 = arrow points relative to north
#define FAKE_GPS 0     // 1 = INDOOR DEMO: each board pretends to be at a fixed spot ~130 m from the other. 0 = real GPS
#define USE_ATECC 0    // 0 = demo, no chip needed (AES only). 1 = sign with the ATECC (needs atecc_setup + peer_keys.h)
#define OLED_I2C 1     // 1 = I2C OLED (VCC GND SCL SDA, address found automatically). 0 = SPI OLED (CS/DC/RES pins)
// Rally point = a "safe spot" the arrow can point to. Hold SEND in POINT mode to save where you are as the rally point.
// Until you save one, this default is used (degrees x 1e7): a made-up spot ~110 m from node 1, matching the fake GPS positions.
#define RALLY_LAT 370005000L   // 37.0005
#define RALLY_LON -1220010000L // -122.0010
// Servo pulse range. If the arrow turns MORE than the board does, narrow it (e.g. 800 / 2200); if it turns LESS, widen it (e.g. 500 / 2500).
#define SERVO_MIN_US 600
#define SERVO_MAX_US 2400
// Set to 1, upload, let it boot ONCE, then set back to 0 and upload again: forgets the saved message counters (fixes 'bad_sig' replay rejections).
#define RESET_COUNTERS_ONCE 0
// Closer than this (metres) the GPS error is bigger than the distance, so the direction is meaningless: the arrow is held straight ahead and the screen says HERE.
#define ARRIVE_M 10
#define SERIAL_SCREEN 1         // 1 = also print what the OLED shows to the serial monitor (use if the OLED is broken)
#define COMPASS_UNIT MY_NODE_ID // board 1 uses compass 1's numbers, board 2 uses compass 2's (set in compass.h)

#include <time.h>
#include <Preferences.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "config.h"
#include "packet.h"
#include "nav.h"
#include "secure.h"
#include "radio.h"
#include "gps.h"
#include "compass.h"
#if WIFI_UPLOAD
#include <time.h>
#include "aio.h"
#endif

#define PEER_ID (MY_NODE_ID == NODE_ID_A ? NODE_ID_B : NODE_ID_A)

#if ESP_ARDUINO_VERSION_MAJOR >= 3
#define SERVO_ATTACH() ledcAttach(PIN_SERVO, 50, 16)
#define SERVO_WRITE(d) ledcWrite(PIN_SERVO, d)
#else
#define SERVO_ATTACH()           \
  do                             \
  {                              \
    ledcSetup(2, 50, 16);        \
    ledcAttachPin(PIN_SERVO, 2); \
  } while (0)
#define SERVO_WRITE(d) ledcWrite(2, d)
#endif

#if OLED_I2C
Adafruit_SSD1306 display(OLED_W, OLED_H, &Wire, -1, 100000UL, 100000UL); // slow I2C (100 kHz): more reliable with several chips and long wires
#else
Adafruit_SSD1306 display(OLED_W, OLED_H, &SPI, PIN_OLED_DC, PIN_OLED_RES, PIN_OLED_CS);
#endif
Preferences prefs;
ReplayGuard guard;

enum Mode
{
  MODE_SEND,
  MODE_POINT
};
Mode mode = MODE_SEND;
float potSm = 0;
int idxSend = 0, idxTarget = 0; // idxTarget: 0 = other node, 1 = rally point
uint16_t seq = 0;
GpsFix myFix = {};
bool peerValid = false;
int32_t peerLat = 0, peerLon = 0;
uint32_t peerMs = 0;
bool rallyValid = false;
int32_t rallyLat = 0, rallyLon = 0;
String alertText = "", alertTitle = "", alertBody = "";
uint32_t alertUntil = 0;
String statusLine = "";
uint32_t statusUntil = 0; // show statusLine in POINT mode until this time
uint16_t pendingSeq = 0;
uint32_t pendingMs = 0;
bool delivered = false;
uint32_t lastBeacon = 0, lastDraw = 0, lastServo = 0;
float heading = 0;
bool compassOk = false;
int servoDegNow = 90;
bool behindNow = false;

struct Btn
{
  uint8_t pin;
  bool down;
  uint32_t t;
  bool longFired;
};
Btn btnMode = {PIN_BTN_MODE, false, 0, false}, btnSend = {PIN_BTN_SEND, false, 0, false};
int btnEvent(Btn &b)
{ // 0 none, 1 short press, 2 long press (fires once while held)
  bool d = !digitalRead(b.pin);
  uint32_t now = millis();
  int ev = 0;
  if (d && !b.down && now - b.t > 30)
  {
    b.down = true;
    b.t = now;
    b.longFired = false;
  }
  else if (d && b.down && !b.longFired && now - b.t > 800)
  {
    b.longFired = true;
    ev = 2;
  }
  else if (!d && b.down && now - b.t > 30)
  {
    b.down = false;
    if (!b.longFired)
      ev = 1;
    b.t = now;
  }
  return ev;
}

void servoDeg(int d)
{
  d = constrain(d, 0, 180);
  int us = map(d, 0, 180, SERVO_MIN_US, SERVO_MAX_US);
  SERVO_WRITE((uint32_t)us * 65536UL / 20000UL);
}
void beep(int ms, int hz = 2000)
{
  uint32_t half = 500000UL / hz, t0 = millis();
  while (millis() - t0 < (uint32_t)ms)
  {
    digitalWrite(PIN_BUZZER, HIGH);
    delayMicroseconds(half);
    digitalWrite(PIN_BUZZER, LOW);
    delayMicroseconds(half);
  }
}
// status LEDs: yellow = I just sent, green = delivered / message received, red = SOS received / no ack / rejected
uint32_t ledOff[3] = {0, 0, 0};
const uint8_t ledPin[3] = {PIN_LED_RED, PIN_LED_YEL, PIN_LED_GRN};
void led(int i, int ms)
{
  digitalWrite(ledPin[i], HIGH);
  ledOff[i] = millis() + ms;
} // 0 red, 1 yellow, 2 green
void ledService()
{
  for (int i = 0; i < 3; i++)
    if (ledOff[i] && (int32_t)(millis() - ledOff[i]) > 0)
    {
      digitalWrite(ledPin[i], LOW);
      ledOff[i] = 0;
    }
}
uint16_t readBatteryMv()
{
  uint32_t s = 0;
  for (int i = 0; i < 8; i++)
    s += analogReadMilliVolts(PIN_VBAT);
  return (uint16_t)((s / 8) * 3);
}

// pot -> menu index with hysteresis so it doesn't flicker between two items
int potIndex(int count, int current)
{
  int bin = 4096 / count;
  int cand = constrain((int)potSm / bin, 0, count - 1);
  if (cand > current && potSm > cand * bin + 80)
    return cand;
  if (cand < current && potSm < (cand + 1) * bin - 80)
    return cand;
  return current;
}

// ---------- cloud queue ----------
#if WIFI_UPLOAD
struct Up
{
  Body b;
  int rssi;
  uint32_t t;
  bool own;
};
Up upq[8];
int upHead = 0, upCount = 0;
void upEnqueue(const Up &u)
{
  if (upCount == 8)
  {
    upHead = (upHead + 1) % 8;
    upCount--;
  }
  upq[(upHead + upCount) % 8] = u;
  upCount++;
}
bool upSend(const Up &u)
{
  const Body &b = u.b;
  const char *typ = b.type == T_SOS ? "SOS" : b.type == T_MSG ? "MSG"
                                          : b.type == T_ACK   ? "ACK"
                                                              : "REPORT";
  String txt = (b.type == T_MSG && b.msg < PRESET_N) ? String(" \"") + PRESETS[b.msg] + "\"" : String("");
  String log = String("n") + b.node + " seq=" + b.seq + " " + typ + txt + (u.own ? String(" SENT") : String(" rssi=") + u.rssi + " verified=1") + " t=" + u.t;
  bool ok = aioPost("lora-log", log);
  if (!u.own)
  {
    ok &= aioPost((String("n") + b.node + "-batt").c_str(), String(b.vbat_mV / 1000.0, 2));
    ok &= aioPost((String("n") + b.node + "-rssi").c_str(), String(u.rssi));
    if (b.lat || b.lon)
      ok &= aioPost((String("n") + b.node + "-loc").c_str(), String(b.seq), true, b.lat / 1e7f, b.lon / 1e7f);
  }
  return ok;
}
void upService()
{
  if (!upCount)
    return;
  if (WiFi.status() != WL_CONNECTED)
  {
    static uint32_t t = 0;
    if (millis() - t > 30000)
    {
      t = millis();
      WiFi.reconnect();
    }
    return;
  }
  if (upSend(upq[upHead]))
  {
    upHead = (upHead + 1) % 8;
    upCount--;
  } // one item per call so the UI stays responsive
}
#endif

// ---------- sending ----------
void sendPacket(uint8_t type, uint8_t msg)
{
  Body b = {};
  b.ver = PKT_VERSION;
  b.node = MY_NODE_ID;
  b.type = type;
  b.msg = msg;
  b.seq = ++seq;
  prefs.putUShort("seq", seq);
  if (myFix.valid)
  {
    b.lat = myFix.lat;
    b.lon = myFix.lon;
    b.sats = myFix.sats;
    b.time = myFix.unixTime;
    b.flags |= F_GPS_FIX;
  }
  b.vbat_mV = readBatteryMv();
  uint8_t wire[WIRE_MAX];
  size_t n = buildWire(b, wire);
  if (!n)
  {
    statusLine = "sign failed";
    return;
  }
  radioSend(wire, n);
  radioListen();
  pendingSeq = b.seq;
  pendingMs = millis();
  delivered = false;
  statusLine = String("sent #") + b.seq + " ...";
  led(1, 400);
  Serial.printf("[%d] TX type=%u msg=%u seq=%u\n", MY_NODE_ID, type, msg, b.seq);
#if WIFI_UPLOAD
  Up u = {b, 0, (uint32_t)time(nullptr), true};
  upEnqueue(u);
#endif
}
void sendAck(const Body &rx)
{
  Body a = {};
  a.ver = PKT_VERSION;
  a.node = MY_NODE_ID;
  a.type = T_ACK;
  a.seq = rx.seq;
  uint8_t wire[WIRE_MAX];
  size_t n = buildWire(a, wire);
  delay(150);
  if (n)
    radioSend(wire, n);
  radioListen();
}

// ---------- receiving ----------
void handleRx()
{
  uint8_t rx[WIRE_MAX + 8];
  int rssi = 0;
  int len = radioPoll(rx, sizeof(rx), &rssi);
  if (len == 0)
    return;
  Body b;
  SecResult r = (len < 0) ? SEC_BAD_LEN : parseWire(rx, len, MY_NODE_ID, b);
  // Acks carry the sequence number of the message they confirm (the OTHER board's counter), so they must not go through the
  // replay check, which tracks each sender's own counter. An ack is still authenticated (AES-GCM) and must match the pending message.
  if (r == SEC_OK && b.type != T_ACK && !guard.accept(b.node, b.seq))
  {
    Serial.printf("replay rejected: n%u seq=%u (last accepted %u)\n", b.node, b.seq, guard.last[b.node]);
    r = SEC_BAD_SIG;
  }
  else if (r == SEC_OK && b.type != T_ACK)
  {
    char k[5];
    snprintf(k, sizeof k, "rg%u", b.node);
    prefs.putUShort(k, b.seq);
  } // survive reboots
  if (r != SEC_OK)
  {
    Serial.printf("rejected: %s\n", secResultName(r));
    statusLine = String("rejected ") + secResultName(r);
    led(0, 500);
    return;
  }

  if (b.type == T_ACK)
  {
    if (b.seq == pendingSeq)
    {
      delivered = true;
      statusLine = String("delivered #") + b.seq;
      led(2, 1200);
    }
    return;
  }

  sendAck(b);
  if (b.lat || b.lon)
  {
    peerLat = b.lat;
    peerLon = b.lon;
    peerValid = true;
    peerMs = millis();
  }
  if (b.type == T_SOS)
  {
    alertTitle = String("SOS! n") + b.node;
    alertBody = "";
    alertText = alertTitle;
    led(0, 3000);
    beep(150);
    delay(80);
    beep(150);
    delay(80);
    beep(400, 1500);
  }
  else if (b.type == T_MSG)
  {
    led(2, 800);
    alertTitle = String("From n") + b.node;
    alertBody = (b.msg < PRESET_N ? PRESETS[b.msg] : "?");
    alertText = alertTitle + ": " + alertBody;
    beep(120);
  }
  else
  {
    led(2, 300);
    alertTitle = String("Pos n") + b.node;
    alertBody = "position update";
    alertText = alertTitle;
    beep(40);
  }
  alertUntil = millis() + 8000;
  Serial.printf("[%d] RX from n%u type=%u msg=%u seq=%u lat=%.5f lon=%.5f rssi=%d\n", MY_NODE_ID, b.node, b.type, b.msg, b.seq, b.lat / 1e7, b.lon / 1e7, rssi);
#if WIFI_UPLOAD
  Up u = {b, rssi, (uint32_t)time(nullptr), false};
  upEnqueue(u);
#endif
}

// ---------- display ----------
void draw()
{
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.printf("N%d %s%s%s", MY_NODE_ID, mode == MODE_SEND ? "SEND" : "POINT", myFix.valid ? "" : " noGPS", compassOk ? "" : " nocmp");
  if (millis() < alertUntil)
  { // incoming message takes over the screen
    display.setTextSize(2);
    display.setCursor(0, 16);
    display.println(alertTitle);
    display.setTextSize(1);
    display.setCursor(0, 40);
    display.println(alertBody);
  }
  else if (mode == MODE_SEND)
  {
    for (int k = -1; k <= 1; k++)
    {
      int i = idxSend + k;
      if (i < 0 || i >= PRESET_N)
        continue;
      display.setCursor(0, 14 + (k + 1) * 11);
      display.print(k == 0 ? "> " : "  ");
      display.print(PRESETS[i]);
    }
    display.setCursor(0, 54);
    display.print(statusLine);
  }
  else
  {
    bool rally = idxTarget == 1;
    bool ok = rally ? rallyValid : peerValid;
    display.setCursor(0, 14);
    display.print(rally ? "> rally point" : "> other node");
    if (ok && myFix.valid)
    {
      int32_t tl = rally ? rallyLat : peerLat, tn = rally ? rallyLon : peerLon;
      float d = distanceM(myFix.lat / 1e7f, myFix.lon / 1e7f, tl / 1e7f, tn / 1e7f);
      float br = bearingDeg(myFix.lat / 1e7f, myFix.lon / 1e7f, tl / 1e7f, tn / 1e7f);
      display.setCursor(0, 28);
      display.printf(d < ARRIVE_M ? "%.0f m  HERE" : "%.0f m", d);
      display.setCursor(0, 40);
      display.printf("brg %.0f hdg %.0f", br, heading);
      if (behindNow)
      {
        display.setCursor(0, 54);
        display.print("BEHIND YOU");
      }
    }
    else
    {
      display.setCursor(0, 30);
      display.print(ok ? "no GPS fix" : "no signal yet");
    }
    if (millis() < statusUntil)
    { // short confirmation, e.g. "rally saved"
      display.fillRect(0, 54, 128, 10, SSD1306_BLACK);
      display.setCursor(0, 54);
      display.print(statusLine);
    }
    else if (rally && !behindNow)
    {
      display.setCursor(0, 54);
      display.print("hold SEND: set");
    }
  }
  display.display();
}

#if SERIAL_SCREEN
// Prints the same thing the OLED would show, whenever it changes (max 2x per second).
void serialScreen()
{
  static String last;
  static uint32_t t = 0;
  if (millis() - t < 500)
    return;
  String o = String("[screen N") + MY_NODE_ID + " " + (mode == MODE_SEND ? "SEND" : "POINT") + " GPS:" + (myFix.valid ? "ok" : "--") + "] ";
  if (millis() < alertUntil)
  {
    o += String("ALERT: ") + alertText;
  }
  else if (mode == MODE_SEND)
  {
    o += "menu: ";
    for (int i = 0; i < PRESET_N; i++)
    {
      o += (i == idxSend) ? "[> " : "";
      o += PRESETS[i];
      o += (i == idxSend) ? "]" : "";
      o += (i < PRESET_N - 1) ? " | " : "";
    }
    o += String("  status: ") + statusLine;
  }
  else
  {
    bool rally = idxTarget == 1;
    bool ok = rally ? rallyValid : peerValid;
    o += rally ? "> rally" : "> other node";
    if (ok && myFix.valid)
    {
      int32_t tl = rally ? rallyLat : peerLat, tn = rally ? rallyLon : peerLon;
      float d = distanceM(myFix.lat / 1e7f, myFix.lon / 1e7f, tl / 1e7f, tn / 1e7f);
      float br = bearingDeg(myFix.lat / 1e7f, myFix.lon / 1e7f, tl / 1e7f, tn / 1e7f);
      o += String("  ") + (int)d + " m  brg " + (int)br + "  hdg " + ((int)(heading / 5 + 0.5f) * 5) % 360 + "  servo " + servoDegNow + (behindNow ? "  BEHIND YOU" : "");
    }
    else
      o += ok ? "  no GPS fix" : "  no signal yet";
  }
  if (mode == MODE_POINT && millis() < statusUntil)
    o += String("  [") + statusLine + "]";
  if (strcmp(o.c_str(), last.c_str()) != 0)
  {
    last = o;
    Serial.println(o);
  }
  t = millis();
}
#endif

static float servoCur = 90; // where the servo actually is (moves a few degrees per update)
static void servoGlide(float target)
{
  float d = target - servoCur;
  if (fabsf(d) < 2.0f)
    return;                              // dead band: ignore tiny changes
  servoCur += constrain(d, -6.0f, 6.0f); // speed limit: at most 6 degrees per 100 ms
  servoDeg((int)lroundf(servoCur));
}
void updateServo()
{
  bool rally = idxTarget == 1;
  bool ok = (rally ? rallyValid : peerValid) && myFix.valid;
  if (!ok)
  {
    servoGlide(90);
    return;
  }
  int32_t tl = rally ? rallyLat : peerLat, tn = rally ? rallyLon : peerLon;
  float dist = distanceM(myFix.lat / 1e7f, myFix.lon / 1e7f, tl / 1e7f, tn / 1e7f);
  if (dist < ARRIVE_M)
  { // too close: GPS jitter would make the arrow swing at random
    behindNow = false;
    servoDegNow = 90;
    servoGlide(90);
    return;
  }
  float br = bearingDeg(myFix.lat / 1e7f, myFix.lon / 1e7f, tl / 1e7f, tn / 1e7f);
  servoDegNow = arrowServoDeg(br, heading, &behindNow);
  servoGlide(servoDegNow);
}

void setup()
{
  Serial.begin(115200);
  delay(800);
  pinMode(PIN_BTN_MODE, INPUT_PULLUP);
  pinMode(PIN_BTN_SEND, INPUT_PULLUP);
  pinMode(PIN_BUZZER, OUTPUT);
  for (int i = 0; i < 3; i++)
  {
    pinMode(ledPin[i], OUTPUT);
    digitalWrite(ledPin[i], LOW);
  }
  SERVO_ATTACH();
  servoDeg(90);
  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI);
#if OLED_I2C
  Wire.begin(PIN_SDA, PIN_SCL);
  uint8_t oledAddr = 0; // scan the I2C bus, use the OLED wherever it answers
  for (uint8_t a = 1; a < 127; a++)
  {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0)
    {
      Serial.printf("[twoway] I2C device at 0x%02X\n", a);
      if (a == 0x3C || a == 0x3D)
        oledAddr = a;
    }
  }
  bool oledOk = oledAddr && display.begin(SSD1306_SWITCHCAPVCC, oledAddr);
#else
  bool oledOk = display.begin(SSD1306_SWITCHCAPVCC);
#endif
  if (!oledOk)
    Serial.println("[twoway] OLED init FAILED - check OLED pins/driver");
  else
    Serial.println("[twoway] OLED init ok");
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println("starting...");
  display.display();
  if (!secInit())
  {
    display.println("ATECC not ready");
    display.display();
    Serial.println("run atecc_setup + paste keys");
    while (1)
      delay(1000);
  }
  if (!radioBegin())
  {
    Serial.printf("[twoway] LoRa init FAILED. Pins used: CS=%d RST=%d DIO0=%d SCK=%d MISO=%d MOSI=%d\n", PIN_LORA_CS, PIN_LORA_RST, PIN_LORA_DIO0, PIN_SCK, PIN_MISO, PIN_MOSI);
    display.println("LoRa error");
    display.display();
    while (1)
      delay(1000);
  }
  Serial.println("[twoway] LoRa init ok");
  radioListen();
#if !FAKE_GPS
  gpsPower(true);
  gpsBegin(); // real GPS only (its UART pins must not collide with the OLED)
#endif
#if HAVE_COMPASS
  compassOk = compassBegin();
#endif
  prefs.begin("tw", false);
#if RESET_COUNTERS_ONCE
  prefs.remove("seq");
  prefs.remove("rg1");
  prefs.remove("rg2");
  Serial.println("[twoway] saved message counters cleared (set RESET_COUNTERS_ONCE back to 0 now)");
#endif
  seq = prefs.getUShort("seq", 0);
  for (uint8_t n = 1; n <= 2; n++)
  {
    char k[5];
    snprintf(k, sizeof k, "rg%u", n);
    uint16_t v = prefs.getUShort(k, 0);
    if (v)
    {
      guard.last[n] = v;
      guard.seen[n] = true;
    }
  }
  rallyValid = true;
  rallyLat = prefs.getInt("rlat", RALLY_LAT);
  rallyLon = prefs.getInt("rlon", RALLY_LON); // saved rally, else the default above
#if WIFI_UPLOAD
  display.println("Wi-Fi...");
  display.display();
  wifiConnect(15000);
  configTime(0, 0, "pool.ntp.org");
#endif
  lastBeacon = millis();
  Serial.printf("[%d] ready\n", MY_NODE_ID);
}

void loop()
{
#if FAKE_GPS
  myFix.valid = true;
  myFix.sats = 8;
  myFix.unixTime = (uint32_t)time(nullptr);
  myFix.lat = (MY_NODE_ID == 1) ? 370000000 : 370010000; // node 2 is ~111 m north and ~89 m east of node 1
  myFix.lon = (MY_NODE_ID == 1) ? -1220000000 : -1219990000;
#else
  gpsFeed();
  if (gpsHasFix())
    gpsSnapshot(myFix);
#endif
  potSm += ((float)analogRead(PIN_POT) - potSm) * 0.2f;
#if HAVE_COMPASS
  if (compassOk)
  {
    float h = compassHeading();
    if (h >= 0)
    {
      float dh = fmodf(h - heading + 540.0f, 360.0f) - 180.0f;
      heading = fmodf(heading + dh * 0.2f + 360.0f, 360.0f);
    } // smoothed (wraps at 360)
  }
#endif
  handleRx();

  int em = btnEvent(btnMode), es = btnEvent(btnSend);
  if (em == 1)
    mode = (mode == MODE_SEND) ? MODE_POINT : MODE_SEND;
  if (em == 2 && mode == MODE_POINT)
  { // hold MODE in POINT mode: forget the saved rally point, go back to the default
    prefs.remove("rlat");
    prefs.remove("rlon");
    rallyLat = RALLY_LAT;
    rallyLon = RALLY_LON;
    rallyValid = true;
    beep(80);
    statusLine = "rally reset";
    statusUntil = millis() + 3000;
    led(2, 600);
    Serial.println("[rally] reset to default");
  }
  if (mode == MODE_SEND)
  {
    idxSend = potIndex(PRESET_N, idxSend);
    if (es == 1)
    {
      if (idxSend == 5)
        sendPacket(T_SOS, 5);
      else if (idxSend == 3)
        sendPacket(T_REPORT, 0);
      else
        sendPacket(T_MSG, idxSend);
    }
  }
  else
  {
    idxTarget = potIndex(2, idxTarget); // pot: 0 = other node, 1 = rally point
    if (es == 2)
    { // long press SEND: remember where we are as the rally point
      if (myFix.valid)
      {
        rallyLat = myFix.lat;
        rallyLon = myFix.lon;
        rallyValid = true;
        prefs.putInt("rlat", rallyLat);
        prefs.putInt("rlon", rallyLon);
        beep(80);
        statusLine = "rally saved";
        led(2, 600);
        Serial.printf("[rally] saved at lat=%.5f lon=%.5f\n", rallyLat / 1e7, rallyLon / 1e7);
      }
      else
      {
        statusLine = "no GPS fix yet";
        Serial.println("[rally] cannot save: no GPS fix yet");
      }
      statusUntil = millis() + 3000;
    }
  }
  if (millis() - lastServo > 100)
  {
    lastServo = millis();
    updateServo();
  }
  if (pendingSeq && !delivered && millis() - pendingMs > 8000)
  {
    statusLine = String("no ack #") + pendingSeq;
    led(0, 1000);
    pendingSeq = 0;
  }
  if (millis() - lastBeacon > REPORT_INTERVAL_S * 1000UL)
  {
    lastBeacon = millis();
    sendPacket(T_REPORT, 0);
  }
#if WIFI_UPLOAD
  upService();
#endif
  ledService();
#if SERIAL_SCREEN
  serialScreen();
#endif
  if (millis() - lastDraw > 250)
  {
    lastDraw = millis();
    draw();
  }
}