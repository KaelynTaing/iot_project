#include <Arduino.h>
// node_b_72h - NODE B: battery gateway for the 72-hour test (no OLED).
// The LoRa radio listens by itself; the ESP32 sleeps (light sleep) and wakes only when a packet arrives (radio pin DIO0 goes high)
// or when it is time for a heartbeat / upload retry. On a good packet: verify -> ack -> queue. Wi-Fi is switched on ONLY to upload,
// then switched off again. Runs from 4xAA; a USB power bank is a safe backup.
// Board: "ESP32 Dev Module". Libraries: LoRa, TinyGPSPlus/SparkFun/SSD1306 are only needed because they are in platformio.ini.
#define USE_ATECC 0 // 0 = AES only (no chip needed). 1 = needs the ATECC set up
#include <time.h>
#include <Preferences.h>
#include <esp_sleep.h>
#include <driver/gpio.h>
#include "config.h"
#include "packet.h"
#include "secure.h"
#include "radio.h"
#include "aio.h"

#define MY_ID NODE_ID_B
#define HEARTBEAT_S 1800  // "gateway alive" post every 30 minutes
#define RETRY_MS 300000UL // if an upload fails, try again in 5 minutes
#define QUEUE_N 24
#define B_LIGHT_SLEEP 0 // 0 = just poll the radio (always hears; use for testing). 1 = light sleep, wakes on DIO0 (saves power)

ReplayGuard guard;
Preferences rgPrefs; // last sequence number per node, so a reboot can't re-open a replay window
static void loadGuard()
{
  rgPrefs.begin("replay", false);
  for (uint8_t n = 1; n <= 2; n++)
  {
    char k[4];
    snprintf(k, sizeof k, "n%u", n);
    uint16_t v = rgPrefs.getUShort(k, 0);
    if (v)
    {
      guard.last[n] = v;
      guard.seen[n] = true;
    }
  }
}
static void saveGuard(uint8_t n, uint16_t seq)
{
  char k[4];
  snprintf(k, sizeof k, "n%u", n);
  rgPrefs.putUShort(k, seq);
}

struct Report
{
  Body b;
  int rssi;
  uint32_t rxTime;
};
Report queue_[QUEUE_N];
int qHead = 0, qCount = 0;
uint32_t rxOk = 0, rxRejected = 0, uploadsOk = 0, lastBeat = 0, lastTry = 0, lastRejectPost = 0;
bool pendingReject = false;
String rejectText;

static void enqueue(const Report &r)
{
  if (qCount == QUEUE_N)
  {
    qHead = (qHead + 1) % QUEUE_N;
    qCount--;
  }
  queue_[(qHead + qCount) % QUEUE_N] = r;
  qCount++;
}
static String feedName(uint8_t node, const char *what) { return String("n") + node + "-" + what; }

static bool uploadReport(const Report &r)
{
  const Body &b = r.b;
  const char *typ = b.type == T_SOS ? "SOS" : b.type == T_MSG ? "MSG"
                                                              : "REPORT";
  String log = String("n") + b.node + " seq=" + b.seq + " " + typ + " bat=" + String(b.vbat_mV / 1000.0, 2) + "V rssi=" + r.rssi +
               " sats=" + b.sats + " fix=" + ((b.flags & F_GPS_FIX) ? 1 : 0) + " missed=" + b.msg + " verified=1 t=" + r.rxTime;
  bool ok = aioPost("lora-log", log);
  ok &= aioPost(feedName(b.node, "batt").c_str(), String(b.vbat_mV / 1000.0, 2));
  ok &= aioPost(feedName(b.node, "rssi").c_str(), String(r.rssi));
  if (b.lat != 0 || b.lon != 0)
    ok &= aioPost(feedName(b.node, "loc").c_str(), String(b.seq), true, b.lat / 1e7f, b.lon / 1e7f);
  return ok;
}

static void wifiOff()
{
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
}

// Wi-Fi on -> upload everything queued (+ a heartbeat if due) -> Wi-Fi off.
static void uploadNow(bool heartbeat)
{
  lastTry = millis();
  if (!wifiConnect(15000))
  {
    Serial.println("[B] Wi-Fi failed, will retry later");
    wifiOff();
    return;
  }
  while (qCount)
  {
    if (!uploadReport(queue_[qHead]))
    {
      Serial.println("[B] upload failed, will retry later");
      break;
    }
    qHead = (qHead + 1) % QUEUE_N;
    qCount--;
    uploadsOk++;
  }
  if (pendingReject && millis() - lastRejectPost > 60000)
  {
    lastRejectPost = millis();
    pendingReject = false;
    aioPost("lora-log", rejectText);
  }
  if (heartbeat)
  {
    lastBeat = millis();
    aioPost("gateway-hb", String("up=") + (millis() / 60000) + "min rx=" + rxOk + " rej=" + rxRejected + " up_ok=" + uploadsOk + " queued=" + qCount);
  }
  wifiOff();
}

static void sendAck(const Body &rx)
{
  Body a = {};
  a.ver = PKT_VERSION;
  a.node = MY_ID;
  a.type = T_ACK;
  a.seq = rx.seq;
  a.time = (uint32_t)time(nullptr);
  uint8_t wire[WIRE_MAX];
  size_t n = buildWire(a, wire);
  delay(150); // give Node A time to switch to receive
  if (n)
    radioSend(wire, n);
  radioListen(); // back to listening
}

static void handlePacket(uint8_t *rx, int len, int rssi)
{
  Body b;
  SecResult r = (len < 0) ? SEC_BAD_LEN : parseWire(rx, len, MY_ID, b);
  if (r == SEC_OK && !guard.accept(b.node, b.seq))
  {
    r = SEC_BAD_SIG;
    Serial.println("[B] REPLAY: old sequence number rejected");
  }
  else if (r == SEC_OK)
    saveGuard(b.node, b.seq);
  if (r == SEC_OK)
  {
    rxOk++;
    digitalWrite(PIN_LED_GRN, HIGH);
    Serial.printf("[B] OK  n%u seq=%u type=%u bat=%umV lat=%.5f lon=%.5f rssi=%d\n", b.node, b.seq, b.type, b.vbat_mV, b.lat / 1e7, b.lon / 1e7, rssi);
    if (b.type != T_ACK)
    {
      sendAck(b);
      Report rep = {b, rssi, (uint32_t)time(nullptr)};
      enqueue(rep);
    }
    digitalWrite(PIN_LED_GRN, LOW);
  }
  else
  {
    rxRejected++;
    digitalWrite(PIN_LED_RED, HIGH);
    delay(150);
    digitalWrite(PIN_LED_RED, LOW);
    Serial.printf("[B] REJECTED (%s) len=%d rssi=%d\n", secResultName(r), len, rssi);
    pendingReject = true;
    rejectText = String("REJECTED ") + secResultName(r) + " len=" + len + " rssi=" + rssi;
  }
}

// Sleep until the radio pulls DIO0 high (packet received) or maxMs passes.
static void lightSleep(uint32_t maxMs)
{
#if !B_LIGHT_SLEEP
  delay(10);
  return;
#endif
  Serial.flush();
  gpio_wakeup_enable((gpio_num_t)PIN_LORA_DIO0, GPIO_INTR_HIGH_LEVEL);
  esp_sleep_enable_gpio_wakeup();
  esp_sleep_enable_timer_wakeup((uint64_t)maxMs * 1000ULL);
  esp_light_sleep_start();
}

void setup()
{
  Serial.begin(115200);
  delay(1000);
  loadGuard();
  pinMode(PIN_LED_GRN, OUTPUT);
  pinMode(PIN_LED_RED, OUTPUT);
  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI);
  if (!secInit())
  {
    Serial.println("[B] ATECC not ready");
    while (1)
      delay(1000);
  }
  if (!radioBegin())
  {
    Serial.printf("[B] LoRa init failed. Pins: CS=%d RST=%d DIO0=%d\n", PIN_LORA_CS, PIN_LORA_RST, PIN_LORA_DIO0);
    while (1)
      delay(1000);
  }
  Serial.print("[B] Wi-Fi... ");
  bool w = wifiConnect(20000);
  Serial.println(w ? "connected" : "FAILED (will retry later)");
  if (w)
    aioPost("gateway-hb", "gateway started");
  wifiOff();
  lastBeat = lastTry = millis();
  radioListen();
  Serial.println("[B] listening (light sleep between packets)");
}

void loop()
{
  uint8_t rx[WIRE_MAX + 8];
  int rssi = 0;
  int len = radioPoll(rx, sizeof(rx), &rssi);
  if (len != 0)
  {
    handlePacket(rx, len, rssi);
  }

  bool beatDue = millis() - lastBeat > HEARTBEAT_S * 1000UL;
  bool retryDue = (qCount || pendingReject) && millis() - lastTry > (len != 0 ? 0 : RETRY_MS);
  if (beatDue || retryDue || (qCount && len != 0))
  {
    uploadNow(beatDue);
    radioListen();
  }

  // sleep until the next packet, or until the next heartbeat / retry is due
  uint32_t untilBeat = HEARTBEAT_S * 1000UL - (millis() - lastBeat);
  uint32_t wait = untilBeat;
  if ((qCount || pendingReject) && RETRY_MS < wait)
    wait = RETRY_MS;
  lightSleep(wait < 1000 ? 1000 : wait);
}