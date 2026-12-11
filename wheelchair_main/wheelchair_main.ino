/*
 * Smart Voice-Controlled Wheelchair Prototype - ESP32-S3
 * Arduino IDE, Espressif "esp32" board package 3.3.x  (tested with 3.3.6)
 *   NOTE: package 4.0.0 does NOT ship the voice model (srmodels.bin) -> upload fails.
 *
 * Libraries (Library Manager): LovyanGFX, TinyGPSPlus
 *
 * Board settings (Tools menu):
 *   Board: ESP32S3 Dev Module | Flash 16MB | PSRAM: OPI PSRAM
 *   Partition: "ESP SR 16M (3MB APP/7MB SPIFFS/2.9MB MODEL)"   (needed for voice)
 *   Or skip the IDE: double-click tools\flash.bat (installs tools, compiles, uploads to COM5)
 *   USB CDC On Boot: Enabled
 *
 * Core 0 : motor/safety (prio 5), ultrasonic (4), GPS (2), buzzer (2), TFT+touch UI (1), Wi-Fi web (1),
 *          ESP-SR audio feed task (5, created by the library)
 * Core 1 : Arduino loop() + ESP-SR recognition / event tasks (created by the library)
 *
 * Voice flow:
 *   say "Hi ESP"  -> short beep, screen shows LISTENING
 *   say a command -> forward / backward / left / right / faster / slower (more commands allowed)
 *                    or in Arabic: amam / wara / yasar / yameen / asra / abta  (ENABLE_ARABIC)
 *   say "stop"    -> (Arabic: "qif" / "waqqif") chair stops and voice goes back to sleep (say "Hi ESP" again to move)
 *   silence       -> after ~6 s voice goes back to sleep, BUT only while the chair is stopped:
 *                    while it is moving it keeps listening so "stop" always works without "Hi ESP"
 *
 * Wi-Fi (monitoring only - the app can READ status, it can NEVER drive the chair):
 *   1. Tries to join WIFI_SSID (your phone hotspot or home router) for 15 s.
 *   2. If that fails it makes its own network "Wheelchair-ESP32" (password wheelchair123),
 *      IP 192.168.4.1.
 *   TFT top right: green "WiFi ON" = connected, yellow "WiFi ..." = connecting,
 *   red "WiFi LOST"/"WiFi OFF", cyan "WiFi AP" = own network. The IP is on the line below.
 *   The IP is also printed in the Serial Monitor.
 *   Open  http://<IP>/        in the phone browser  -> live status page
 *         http://<IP>/status  from the mobile app    -> JSON data
 *   Losing Wi-Fi changes nothing for driving or safety.
 *
 * Wiring (final):
 *   GPS RX<-18 TX->17 | INMP441 BCLK 4, WS 5, SD 6 (L/R pin tied to GND = Left channel)
 *   US front TRIG 14 ECHO 21 | US rear TRIG 16 ECHO 38 (both ECHO pins via voltage divider)
 *   TFT SCK 12 MOSI 11 CS 10 DC 9 RST 8 LED 3.3V | Touch CLK 12 DIN 11 DO 13 CS 7 (IRQ not connected)
 *   L298N: ENA 1, IN1 2, IN2 42, IN3 41, IN4 40, ENB 39 (ENA/ENB jumpers removed) | Buzzer 47
 */

#include <Arduino.h>
#include <esp_task_wdt.h>
#include <TinyGPSPlus.h>
#define LGFX_USE_V1
#include <LovyanGFX.hpp>

// ---------------------------------------------------------------- feature flags
#define ENABLE_VOICE   1     // 0 = test everything else without voice (serial keys work either way)
#define RUN_TOUCH_CAL  1     // 1 = run touch calibration at boot, prints values to Serial
                             // then paste them in CAL_DATA below and set this to 0
#define BUZZER_PASSIVE 1     // 1 = passive buzzer (PWM tone), 0 = active buzzer (on/off)
#define GPS_DEBUG      1     // 1 = print GPS status to Serial Monitor (115200) every 3 s
#define US_DEBUG       1     // 1 = print ultrasonic readings to Serial every 0.5 s (for wiring checks)
#define MIC_SHIFT      4     // mic gain: smaller = LOUDER (4 = x16, tested OK). 5 if it clips a lot
#define ENABLE_WIFI    1     // 1 = Wi-Fi status web server for the caregiver app
#define ENABLE_ARABIC  1     // 1 = Arabic voice commands as well as English (both active at once)

// ---- Wi-Fi: put your phone hotspot / router name and password here
#define WIFI_SSID      "YOUR_WIFI_NAME"
#define WIFI_PASS      "YOUR_WIFI_PASSWORD"
#define AP_SSID        "Wheelchair-ESP32"   // own network if WIFI_SSID is not found
#define AP_PASS        "wheelchair123"      // at least 8 characters

#if ENABLE_VOICE
#include "ESP_I2S.h"
#include "ESP_SR.h"
#endif
#if ENABLE_WIFI
#include <WiFi.h>
#include <WebServer.h>
#endif

// ---------------------------------------------------------------- pins
#define PIN_GPS_RX   18      // ESP32 RX  <- GPS TX
#define PIN_GPS_TX   17      // ESP32 TX  -> GPS RX
#define PIN_I2S_BCLK 4
#define PIN_I2S_WS   5
#define PIN_I2S_SD   6
#define PIN_F_TRIG   14
#define PIN_F_ECHO   21
#define PIN_R_TRIG   16
#define PIN_R_ECHO   38

// L298N Motor Driver Pins
#define PIN_ENA      1       // Left motor PWM speed
#define PIN_IN1      2       // Left motor dir A
#define PIN_IN2      42      // Left motor dir B
#define PIN_IN3      41      // Right motor dir A
#define PIN_IN4      40      // Right motor dir B
#define PIN_ENB      39      // Right motor PWM speed

#define PIN_BUZZER   47

// ---------------------------------------------------------------- tuning
#define LEFT_INVERT           true    // left motor is wired reversed on this car
#define RIGHT_INVERT          false   // flip to true if right wheel drives backward
#define PWM_FREQ              2000
#define MIN_PWM               100     // below this the gear motors stall
#define SPEED_MIN             100
#define SPEED_MAX             255
#define SPEED_STEP            25
#define SPEED_DEFAULT         150
#define TURN_PERCENT          80      // pivot-turn speed as % of current speed
#define RAMP_STEP             10      // PWM increase per 20 ms (smooth acceleration)
#define STOP_CM               40.0f   // obstacle threshold
#define HYST_CM               5.0f    // must be this much farther to clear
#define DIST_NONE             999.0f
#define VOICE_MOVE_TIMEOUT_MS 5000    // voice-started motion auto-stops (0 = disabled)
#define ESTOP_COOLDOWN_MS     500     // minimum delay before E-Stop can be reset via touch
#define BUZZER_FREQ           2500
#define GPS_BAUD              9600    // NEO-6M default (other speeds are found automatically)
#define GPS_STALE_MS          3000    // fix older than this is treated as lost
#define GPS_ALIVE_MS          3000    // no GPS characters for this long = "NO DATA"

// ---------------------------------------------------------------- colours (RGB565)
#define C_BLACK  0x0000
#define C_WHITE  0xFFFF
#define C_RED    0xF800
#define C_GREEN  0x07E0
#define C_YELLOW 0xFFE0
#define C_ORANGE 0xFD20
#define C_NAVY   0x000F
#define C_DGREEN 0x03E0
#define C_MAROON 0x7800
#define C_CYAN   0x07FF

// ---------------------------------------------------------------- types
enum Motion  : uint8_t { M_STOP, M_FWD, M_BACK, M_LEFT, M_RIGHT };
enum CmdType : uint8_t { C_FWD, C_BACK, C_LEFT, C_RIGHT, C_STOP, C_ESTOP, C_RESET, C_FASTER, C_SLOWER };
enum Src     : uint8_t { SRC_VOICE, SRC_TOUCH, SRC_SERIAL };
struct Cmd { CmdType type; Src src; };

struct GpsData {
  bool fix = false;        // valid and fresh position
  bool alive = false;      // GPS module is sending characters
  double lat = 0, lon = 0;
  uint32_t sats = 0;        // satellites USED in the fix
  uint32_t satsView = 0;    // satellites the antenna can SEE (from $GPGSV)
  uint32_t baud = 0;        // detected GPS baud rate (0 = not found yet)
  bool everFix = false;     // had a fix since power-up (lat/lon = last known position)
  uint32_t fixAgeS = 0;     // seconds since the last good fix
  double kmh = 0;
};

struct Echo {
  volatile uint32_t t0 = 0;
  volatile uint32_t dur = 0;
  volatile bool rose = false;     // echo pulse started  (sensor answered)
  volatile bool done = false;     // echo pulse finished (distance measured)
};

// Ultrasonic result + filter state. Must be defined up here (before any function) because
// Arduino IDE auto-generates function prototypes near the top of the file.
enum UsResult : uint8_t { US_OK, US_FAR, US_NOREPLY };

struct UsFilter {
  float hist[3] = {DIST_NONE, DIST_NONE, DIST_NONE};
  uint8_t idx = 0;
  uint8_t farCnt = 0, failCnt = 0, okCnt = 0;
  bool close = false, fault = false;
  float dist = DIST_NONE;
  UsResult last = US_FAR;
};

// Wi-Fi state shown at the top right of the TFT (also needed before the functions)
enum WifiState : uint8_t { WS_OFF, WS_CONNECTING, WS_CONNECTED, WS_LOST, WS_AP };

// ---------------------------------------------------------------- display config (LovyanGFX)
class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_ILI9341 _panel;
  lgfx::Bus_SPI       _bus;
  lgfx::Touch_XPT2046 _touch;
public:
  LGFX() {
    {
      auto cfg = _bus.config();
      cfg.spi_host    = SPI2_HOST;
      cfg.spi_mode    = 0;
      cfg.freq_write  = 16000000;   // 16 MHz is safe for jumper wires
      cfg.freq_read   = 8000000;
      cfg.spi_3wire   = false;
      cfg.use_lock    = true;
      cfg.dma_channel = SPI_DMA_CH_AUTO;
      cfg.pin_sclk    = 12;
      cfg.pin_mosi    = 11;
      cfg.pin_miso    = 13;   // used by the touch controller only
      cfg.pin_dc      = 9;
      _bus.config(cfg);
      _panel.setBus(&_bus);
    }
    {
      auto cfg = _panel.config();
      cfg.pin_cs       = 10;
      cfg.pin_rst      = 8;
      cfg.pin_busy     = -1;
      cfg.panel_width  = 240;
      cfg.panel_height = 320;
      cfg.offset_x     = 0;
      cfg.offset_y     = 0;
      cfg.readable     = false;
      cfg.invert       = false;  // set true if colours look inverted
      cfg.rgb_order    = false;  // set true if red and blue are swapped
      cfg.dlen_16bit   = false;
      cfg.bus_shared   = true;
      _panel.config(cfg);
    }
    {
      auto cfg = _touch.config();
      cfg.x_min = 300;  cfg.x_max = 3900;
      cfg.y_min = 200;  cfg.y_max = 3800;
      cfg.pin_int = -1;            // T_IRQ not used, we poll
      cfg.bus_shared = true;
      cfg.offset_rotation = 0;
      cfg.spi_host = SPI2_HOST;
      cfg.freq = 1000000;
      cfg.pin_sclk = 12;
      cfg.pin_mosi = 11;
      cfg.pin_miso = 13;
      cfg.pin_cs   = 7;            // Touch CS on GPIO 7 (distinct from TFT CS 10)
      _touch.config(cfg);
      _panel.setTouch(&_touch);
    }
    setPanel(&_panel);
  }
};

// ---------------------------------------------------------------- globals
LGFX tft;
TinyGPSPlus gps;
QueueHandle_t cmdQ;
SemaphoreHandle_t gpsMutex;
GpsData gGps;

volatile Motion   gMotion = M_STOP;
volatile bool     gEstop = false;
volatile uint32_t gEstopTime = 0;
volatile bool     gFrontClose = false;
volatile bool     gRearClose = false;
volatile float    gDistF = DIST_NONE;
volatile float    gDistR = DIST_NONE;
volatile bool     gFrontFault = false;       // sensor not answering (wire loose / no power)
volatile bool     gRearFault = false;
volatile int      gSpeed = SPEED_DEFAULT;
const char* volatile gVoiceText = "-";       // last voice command heard
volatile bool     gVoiceAwake = false;       // true = listening for commands (after "Hi ESP")
volatile bool     gVoiceOk = false;          // true = speech recognition started
volatile WifiState gWifi = WS_OFF;
char              gIpText[24] = "no network"; // IP shown under the Wi-Fi state

volatile bool     gAlarm = false;
volatile uint32_t gBeepUntil = 0;

Echo echoF, echoR;

static int curL = 0, curR = 0, tgtL = 0, tgtR = 0;
static uint32_t moveStart = 0;
static Src moveSrc = SRC_TOUCH;

static uint16_t CAL_DATA[8] = {0};   // paste calibration values here, then RUN_TOUCH_CAL 0

// ---------------------------------------------------------------- helpers
void sendCmd(CmdType t, Src s) {
  Cmd c = {t, s};
  if (t == C_STOP || t == C_ESTOP) xQueueSendToFront(cmdQ, &c, 0);  // stop jumps the queue
  else                             xQueueSendToBack(cmdQ, &c, 0);
}

void beep(uint32_t ms) { gBeepUntil = millis() + ms; }

static inline void buzzerSet(bool on) {
#if BUZZER_PASSIVE
  ledcWriteTone(PIN_BUZZER, on ? BUZZER_FREQ : 0);
#else
  digitalWrite(PIN_BUZZER, on ? HIGH : LOW);
#endif
}

// ================================================================ L298N MOTORS
static void writeSide(int a, int b, int en, int v, bool inv) {
  if (inv) v = -v;
  if (v > 0)      { digitalWrite(a, HIGH); digitalWrite(b, LOW); }
  else if (v < 0) { digitalWrite(a, LOW);  digitalWrite(b, HIGH); }
  else            { digitalWrite(a, LOW);  digitalWrite(b, LOW); }
  ledcWrite(en, abs(v));
}

static void applyOutputs() {
  writeSide(PIN_IN1, PIN_IN2, PIN_ENA, curL, LEFT_INVERT);
  writeSide(PIN_IN3, PIN_IN4, PIN_ENB, curR, RIGHT_INVERT);
}

static void hardStop() {            // instant stop, no ramp
  curL = curR = tgtL = tgtR = 0;
  applyOutputs();
  gMotion = M_STOP;
}

static void computeTargets() {
  int s = gSpeed;
  int t = (s * TURN_PERCENT) / 100;
  if (t < MIN_PWM) t = MIN_PWM;
  switch (gMotion) {
    case M_FWD:   tgtL =  s; tgtR =  s; break;
    case M_BACK:  tgtL = -s; tgtR = -s; break;
    case M_LEFT:  tgtL = -t; tgtR =  t; break;
    case M_RIGHT: tgtL =  t; tgtR = -t; break;
    default:      tgtL = 0;  tgtR = 0;  break;
  }
}

static void rampSide(int &cur, int tgt) {
  if (tgt == 0) { cur = 0; return; }                             // stopping is always instant
  if (cur != 0 && ((cur > 0) != (tgt > 0))) { cur = 0; return; } // reversing: stop first
  if (abs(tgt) < abs(cur)) { cur = tgt; return; }                // slowing down
  if (cur == 0) {                                                // start above the stall zone
    cur = (abs(tgt) < MIN_PWM) ? tgt : (tgt > 0 ? MIN_PWM : -MIN_PWM);
    return;
  }
  int d = tgt - cur;
  if (d > RAMP_STEP) d = RAMP_STEP;
  if (d < -RAMP_STEP) d = -RAMP_STEP;
  cur += d;
}

static bool blockedToward(Motion m) {
  switch (m) {
    case M_FWD:   return gFrontClose;
    case M_BACK:  return gRearClose;
    case M_LEFT:
    case M_RIGHT: return gFrontClose || gRearClose;
    default:      return false;
  }
}

static void startMove(Motion m, Src s) {
  if (gEstop || blockedToward(m)) { beep(120); return; }         // refuse unsafe motion
  gMotion = m;
  moveStart = millis();
  moveSrc = s;
  computeTargets();
}

static void handleCmd(const Cmd &c) {
  switch (c.type) {
    case C_FWD:   startMove(M_FWD,   c.src); break;
    case C_BACK:  startMove(M_BACK,  c.src); break;
    case C_LEFT:  startMove(M_LEFT,  c.src); break;
    case C_RIGHT: startMove(M_RIGHT, c.src); break;
    case C_STOP:
      hardStop();
      if (c.src == SRC_VOICE) beep(200);
      break;
    case C_ESTOP:
      if (!gEstop) gEstopTime = millis();
      gEstop = true;
      hardStop();
      break;
    case C_RESET:
      // Enforce cooldown so touch bounce cannot immediately clear an E-Stop
      if (gEstop && (millis() - gEstopTime >= ESTOP_COOLDOWN_MS)) {
        gEstop = false;
        beep(100);
      }
      break;
    case C_FASTER:
      gSpeed = min(SPEED_MAX, (int)gSpeed + SPEED_STEP);
      computeTargets();
      break;
    case C_SLOWER:
      gSpeed = max(SPEED_MIN, (int)gSpeed - SPEED_STEP);
      computeTargets();
      break;
  }
}

static void safetyCheck() {
  static bool prevClose = false;
  bool close = gFrontClose || gRearClose;
  gAlarm = gEstop || close;

  if (gEstop && gMotion != M_STOP) hardStop();
  if (close && !prevClose && gMotion != M_STOP) hardStop();          // new obstacle: stop whatever we do
  if (gMotion != M_STOP && blockedToward(gMotion)) hardStop();       // never drive toward an obstacle
  prevClose = close;

#if VOICE_MOVE_TIMEOUT_MS > 0
  if (gMotion != M_STOP && moveSrc == SRC_VOICE && millis() - moveStart > VOICE_MOVE_TIMEOUT_MS) {
    hardStop();
    beep(300);
  }
#endif
}

void motorTask(void *) {
  esp_task_wdt_add(NULL);           // if this loop ever hangs, the chip resets -> motors off
  uint32_t lastRamp = 0;
  Cmd c;
  for (;;) {
    if (xQueueReceive(cmdQ, &c, pdMS_TO_TICKS(10)) == pdTRUE) {
      handleCmd(c);
      while (xQueueReceive(cmdQ, &c, 0) == pdTRUE) handleCmd(c);
    }
    safetyCheck();
    if (millis() - lastRamp >= 20) {
      lastRamp = millis();
      if (gMotion != M_STOP) { rampSide(curL, tgtL); rampSide(curR, tgtR); }
      applyOutputs();
    }
    esp_task_wdt_reset();
  }
}

// ================================================================ ULTRASONIC
// Each sensor is pinged every ~80 ms (front, rear, front, ...). HC-SR04 needs >= 60 ms
// between pings and holds ECHO high up to ~38 ms when nothing is in range, so we wait
// up to 40 ms for the echo to finish before pinging the other sensor.
//
// Three kinds of result:
//   US_OK       echo measured -> distance in cm
//   US_FAR      sensor answered but nothing within 400 cm
//   US_NOREPLY  ECHO never went high -> wire loose / no 5V / sensor dead
// A median of the last 3 readings removes single wrong values. 5 NOREPLY in a row =
// SENSOR ERROR, which blocks motion in that direction (fail-safe) until it answers again.

void IRAM_ATTR isrFront() {
  if (digitalRead(PIN_F_ECHO)) { echoF.t0 = micros(); echoF.rose = true; }
  else if (echoF.rose && !echoF.done) { echoF.dur = micros() - echoF.t0; echoF.done = true; }
}
void IRAM_ATTR isrRear() {
  if (digitalRead(PIN_R_ECHO)) { echoR.t0 = micros(); echoR.rose = true; }
  else if (echoR.rose && !echoR.done) { echoR.dur = micros() - echoR.t0; echoR.done = true; }
}

static UsResult measure(int trig, int echoPin, Echo &e, float &cm) {
  // sensor still busy with the previous ping? give it up to 30 ms to finish
  for (int i = 0; i < 30 && digitalRead(echoPin); i++) vTaskDelay(pdMS_TO_TICKS(1));

  e.rose = false;
  e.done = false;
  digitalWrite(trig, LOW);  delayMicroseconds(4);
  digitalWrite(trig, HIGH); delayMicroseconds(12);
  digitalWrite(trig, LOW);

  uint32_t start = millis();
  while (!e.done && millis() - start < 40) vTaskDelay(pdMS_TO_TICKS(2));

  if (!e.rose) return US_NOREPLY;                // sensor never answered
  if (!e.done) return US_FAR;                    // still waiting = no echo = nothing in range
  uint32_t d = e.dur;
  if (d > 23200) return US_FAR;                  // > 400 cm
  cm = (d < 116) ? 2.0f : d / 58.0f;             // < 2 cm counts as 2 cm (very close!)
  return US_OK;
}

static float median3(float a, float b, float c) {
  if (a > b) { float t = a; a = b; b = t; }
  if (b > c) { b = c; }
  return (a > b) ? a : b;
}

static void usUpdate(UsFilter &u, UsResult r, float cm) {
  u.last = r;
  if (r == US_NOREPLY) {
    u.okCnt = 0;
    if (u.failCnt < 255) u.failCnt++;
    if (u.failCnt >= 5) u.fault = true;          // ~0.4 s without any answer
    return;                                      // keep the last good distance
  }
  u.failCnt = 0;
  if (u.okCnt < 255) u.okCnt++;
  if (u.fault && u.okCnt >= 3) u.fault = false;  // answering again

  u.hist[u.idx] = (r == US_OK) ? cm : DIST_NONE;
  u.idx = (u.idx + 1) % 3;
  u.dist = median3(u.hist[0], u.hist[1], u.hist[2]);

  if (u.dist < STOP_CM) {                        // 2 of the last 3 readings are close
    u.close = true;
    u.farCnt = 0;
  } else if (u.dist >= STOP_CM + HYST_CM) {      // clear only after 3 clear readings in a row
    if (u.farCnt < 255) u.farCnt++;
    if (u.farCnt >= 3) u.close = false;
  } else {
    u.farCnt = 0;                                // inside the hysteresis band: keep state
  }
}

void ultrasonicTask(void *) {
  UsFilter uf, ur;
  uint32_t lastDbg = 0;
  for (;;) {
    float cm = DIST_NONE;
    UsResult r = measure(PIN_F_TRIG, PIN_F_ECHO, echoF, cm);
    usUpdate(uf, r, cm);
    gDistF = uf.dist;  gFrontFault = uf.fault;  gFrontClose = uf.close || uf.fault;   // fault = fail-safe

    cm = DIST_NONE;
    r = measure(PIN_R_TRIG, PIN_R_ECHO, echoR, cm);
    usUpdate(ur, r, cm);
    gDistR = ur.dist;  gRearFault = ur.fault;  gRearClose = ur.close || ur.fault;

#if US_DEBUG
    if (millis() - lastDbg >= 500) {
      lastDbg = millis();
      static const char *rn[] = {"ok", "far", "NO REPLY"};
      Serial.printf("[US] front: %-8s %5.0f cm %s%s | rear: %-8s %5.0f cm %s%s\n",
                    rn[uf.last], uf.dist >= 400 ? -1.0f : uf.dist, uf.close ? "CLOSE" : "", uf.fault ? " ERROR" : "",
                    rn[ur.last], ur.dist >= 400 ? -1.0f : ur.dist, ur.close ? "CLOSE" : "", ur.fault ? " ERROR" : "");
    }
#endif
  }
}

// ================================================================ BUZZER
void buzzerTask(void *) {
  bool st = false;
  for (;;) {
    if (gAlarm) {                                  // alarm: beep-beep until the cause is gone
      st = !st;
      buzzerSet(st);
      vTaskDelay(pdMS_TO_TICKS(150));
    } else {
      st = false;
      buzzerSet((int32_t)(gBeepUntil - millis()) > 0);
      vTaskDelay(pdMS_TO_TICKS(20));
    }
  }
}

// ================================================================ GPS
// Satellites in VIEW (field 3 of $GPGSV). TinyGPS++ only gives satellites USED in a fix,
// which is 0 until the fix happens - "in view" tells you if the antenna sees the sky at all.
TinyGPSCustom gpsSatsView(gps, "GPGSV", 3);

// Listen for `ms` at one baud rate and count good NMEA sentences (checksum OK).
static bool gpsTryBaud(uint32_t baud, uint32_t ms) {
  Serial1.end();
  Serial1.setRxBufferSize(2048);                   // must be set before begin()
  Serial1.begin(baud, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
  uint32_t good0 = gps.passedChecksum(), t0 = millis();
  while (millis() - t0 < ms) {
    while (Serial1.available()) gps.encode(Serial1.read());
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  return gps.passedChecksum() - good0 >= 2;
}

// Many NEO-6M clones are set to another speed than 9600. With the wrong speed the module
// "sends data" but every sentence is garbage, so the fix stays NO forever.
static uint32_t gpsFindBaud() {
  static const uint32_t bauds[] = {GPS_BAUD, 9600, 38400, 115200, 57600, 19200, 4800};
  for (uint32_t b : bauds) {
    if (gpsTryBaud(b, 1500)) { Serial.printf("[GPS] module found at %lu baud\n", (unsigned long)b); return b; }
  }
  Serial.println("[GPS] no valid NMEA at any baud - check wiring (GPS TX -> GPIO 18) and power");
  Serial1.end();
  Serial1.setRxBufferSize(2048);
  Serial1.begin(GPS_BAUD, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
  return 0;
}

void gpsTask(void *) {
  uint32_t baud = gpsFindBaud();
  uint32_t lastGood = gps.passedChecksum(), lastGoodMs = millis(), lastDbg = 0, lastFixMs = 0;
  uint32_t lastSearch = millis(), satsView = 0, startMs = millis();
  bool everFix = false;
  double lat = 0, lon = 0;

  for (;;) {
    int n = 0;
    while (Serial1.available() && n < 256) { gps.encode(Serial1.read()); n++; }

    // alive = GOOD sentences are arriving (not just noise at the wrong baud rate)
    uint32_t good = gps.passedChecksum();
    if (good != lastGood) { lastGood = good; lastGoodMs = millis(); }
    bool alive = (millis() - lastGoodMs) < GPS_ALIVE_MS;

    // lost the module or never found it: search the baud rates again every 10 s
    if (!alive && millis() - lastSearch > 10000) {
      lastSearch = millis();
      baud = gpsFindBaud();
      lastGood = gps.passedChecksum();
      if (baud) lastGoodMs = millis();
      continue;
    }

    if (gpsSatsView.isUpdated()) satsView = atoi(gpsSatsView.value());

    // a valid AND fresh position (an old fix is treated as lost, but kept as "last known")
    bool fix = gps.location.isValid() && gps.location.age() < GPS_STALE_MS;
    if (fix) {
      lat = gps.location.lat(); lon = gps.location.lng();
      if (!everFix) Serial.printf("[GPS] FIRST FIX after %lu s\n", (unsigned long)((millis() - startMs) / 1000));
      everFix = true; lastFixMs = millis();
    }

    if (xSemaphoreTake(gpsMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
      gGps.alive    = alive;
      gGps.fix      = fix;
      gGps.everFix  = everFix;
      gGps.lat      = lat;
      gGps.lon      = lon;
      gGps.fixAgeS  = everFix ? (millis() - lastFixMs) / 1000 : 0;
      gGps.sats     = gps.satellites.isValid() ? gps.satellites.value() : 0;
      gGps.satsView = alive ? satsView : 0;
      gGps.baud     = baud;
      gGps.kmh      = (fix && gps.speed.isValid()) ? gps.speed.kmph() : 0;
      xSemaphoreGive(gpsMutex);
    }

#if GPS_DEBUG
    if (millis() - lastDbg >= 3000) {
      lastDbg = millis();
      unsigned used = gps.satellites.isValid() ? (unsigned)gps.satellites.value() : 0u;
      Serial.printf("[GPS] baud=%lu good=%lu bad=%lu inView=%lu used=%u fix=%s  ",
                    (unsigned long)baud, (unsigned long)gps.passedChecksum(),
                    (unsigned long)gps.failedChecksum(), (unsigned long)satsView, used,
                    fix ? "YES" : "no");
      // plain-language reason, so you know what to do
      if (!alive)             Serial.println("-> NO DATA: check GPS TX->GPIO18, GND, power (use 5V on VCC)");
      else if (fix)           Serial.printf("-> OK %.6f, %.6f  https://maps.google.com/?q=%.6f,%.6f\n", lat, lon, lat, lon);
      else if (satsView == 0) Serial.println("-> sees NO satellites: go outdoors / open sky, antenna side UP, away from TFT & motors");
      else if (satsView < 4)  Serial.println("-> few satellites: needs 4+ for a fix, move to open sky");
      else                    Serial.printf("-> satellites seen, getting fix... (%lu s since power-up, cold start takes 1-5 min)\n",
                                            (unsigned long)((millis() - startMs) / 1000));
    }
#endif
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ================================================================ TFT UI + TOUCH
struct Btn { int16_t x, y, w, h; const char *label; uint16_t color; CmdType cmd; };
#define BTN_ESTOP 6
static Btn btns[8] = {
  {  4, 104, 76, 62, "LEFT",   C_NAVY,   C_LEFT   },
  { 82, 104, 76, 62, "FWD",    C_NAVY,   C_FWD    },
  {160, 104, 76, 62, "RIGHT",  C_NAVY,   C_RIGHT  },
  {238, 104, 76, 62, "FAST +", C_DGREEN, C_FASTER },
  {  4, 172, 76, 62, "STOP",   C_MAROON, C_STOP   },
  { 82, 172, 76, 62, "BACK",   C_NAVY,   C_BACK   },
  {160, 172, 76, 62, "E-STOP", C_RED,    C_ESTOP  },
  {238, 172, 76, 62, "SLOW -", C_DGREEN, C_SLOWER },
};

static void drawButton(int i) {
  Btn &b = btns[i];
  uint16_t col = b.color;
  const char *lbl = b.label;
  if (i == BTN_ESTOP && gEstop) { col = C_GREEN; lbl = "RESET"; }
  tft.fillRoundRect(b.x, b.y, b.w, b.h, 8, col);
  tft.drawRoundRect(b.x, b.y, b.w, b.h, 8, C_WHITE);
  tft.setFont(&fonts::Font2);
  tft.setTextColor(C_WHITE, col);
  tft.setTextDatum(lgfx::middle_center);
  tft.setTextPadding(0);
  tft.drawString(lbl, b.x + b.w / 2, b.y + b.h / 2);
}

static void txt(int y, const lgfx::IFont *f, uint16_t fg, uint16_t bg, const char *s) {
  tft.setFont(f);
  tft.setTextColor(fg, bg);
  tft.setTextDatum(lgfx::top_left);
  tft.setTextPadding(320);
  tft.drawString(s, 4, y);
}

static void fmtDist(char *out, size_t n, float d, bool fault) {
  if (fault)            snprintf(out, n, "ERR");
  else if (d >= 400.0f) snprintf(out, n, ">400");
  else             snprintf(out, n, "%d", (int)d);
}

static void drawTelemetry() {
  static const char *names[] = {"STOPPED", "FORWARD", "BACKWARD", "TURN LEFT", "TURN RIGHT"};
  Motion m = gMotion;
  bool es = gEstop, fc = gFrontClose, rc = gRearClose, sf = gFrontFault || gRearFault;
  char b[64], f[8], r[8];

  const char *st; uint16_t fg = C_WHITE, bg = C_BLACK;
  if (es)            { st = "EMERGENCY STOP"; bg = C_RED; }
  else if (sf)       { st = gFrontFault ? "F-SENSOR ERROR" : "R-SENSOR ERROR"; bg = C_ORANGE; fg = C_BLACK; }
  else if (fc || rc) { st = (m == M_STOP) ? "OBSTACLE < 40cm" : names[m]; bg = C_ORANGE; fg = C_BLACK; }
  else               { st = names[m]; bg = (m == M_STOP) ? C_BLACK : C_DGREEN; fg = (m == M_STOP) ? C_YELLOW : C_WHITE; }
  tft.setFont(&fonts::Font4);                      // title, left part of the top line
  tft.setTextColor(fg, bg);
  tft.setTextDatum(lgfx::top_left);
  tft.setTextPadding(220);
  tft.drawString(st, 4, 0);

  // Wi-Fi state, top right:  green ON / yellow connecting / red OFF or LOST / cyan own network
  static const char *wTxt[] = {"WiFi OFF", "WiFi ...", "WiFi ON", "WiFi LOST", "WiFi AP"};
  static const uint16_t wCol[] = {C_RED, C_YELLOW, C_GREEN, C_RED, C_CYAN};
  WifiState ws = gWifi;
  tft.fillRect(226, 0, 94, 28, C_BLACK);
  tft.fillCircle(234, 13, 5, wCol[ws]);
  tft.setFont(&fonts::Font2);
  tft.setTextColor(wCol[ws], C_BLACK);
  tft.setTextDatum(lgfx::middle_left);
  tft.setTextPadding(0);
  tft.drawString(wTxt[ws], 243, 13);

  fmtDist(f, sizeof f, gDistF, gFrontFault);
  fmtDist(r, sizeof r, gDistR, gRearFault);
  snprintf(b, sizeof b, "F:%s R:%s cm", f, r);
  tft.setFont(&fonts::Font2);
  tft.setTextColor((fc || rc) ? C_ORANGE : C_CYAN, C_BLACK);
  tft.setTextDatum(lgfx::top_left);
  tft.setTextPadding(140);
  tft.drawString(b, 4, 30);
  tft.setTextColor(ws == WS_CONNECTED || ws == WS_AP ? C_WHITE : C_RED, C_BLACK);  // IP on the right
  tft.setTextDatum(lgfx::top_right);
  tft.setTextPadding(170);
  tft.drawString(gIpText, 316, 30);

  // voice status line: green while listening, white while asleep
  if (!gVoiceOk) {
    snprintf(b, sizeof b, "Voice: OFF   Spd:%d", (int)gSpeed);
    txt(48, &fonts::Font2, C_RED, C_BLACK, b);
  } else if (gVoiceAwake) {
    snprintf(b, sizeof b, "LISTENING  Last:%s  Spd:%d", (const char *)gVoiceText, (int)gSpeed);
    txt(48, &fonts::Font2, C_GREEN, C_BLACK, b);
  } else {
    snprintf(b, sizeof b, "Say \"Hi ESP\"  Last:%s  Spd:%d", (const char *)gVoiceText, (int)gSpeed);
    txt(48, &fonts::Font2, C_WHITE, C_BLACK, b);
  }

  GpsData g;
  if (xSemaphoreTake(gpsMutex, pdMS_TO_TICKS(20)) == pdTRUE) { g = gGps; xSemaphoreGive(gpsMutex); }
  if (!g.alive) {
    txt(66, &fonts::Font2, C_RED, C_BLACK, "GPS: NO DATA - check wiring");
    txt(84, &fonts::Font2, C_RED, C_BLACK, "(GPS TX -> GPIO 18, RX -> 17)");
  } else if (g.fix) {
    snprintf(b, sizeof b, "Lat: %.6f", g.lat);             txt(66, &fonts::Font2, C_GREEN, C_BLACK, b);
    snprintf(b, sizeof b, "Lon: %.6f  Sat:%u", g.lon, (unsigned)g.sats); txt(84, &fonts::Font2, C_GREEN, C_BLACK, b);
  } else if (g.everFix) {               // lost the fix: show the last known position
    snprintf(b, sizeof b, "GPS: no fix, last %lus ago", (unsigned long)g.fixAgeS); txt(66, &fonts::Font2, C_ORANGE, C_BLACK, b);
    snprintf(b, sizeof b, "%.5f,%.5f  in view:%u", g.lat, g.lon, (unsigned)g.satsView); txt(84, &fonts::Font2, C_ORANGE, C_BLACK, b);
  } else {
    txt(66, &fonts::Font2, C_YELLOW, C_BLACK, g.satsView == 0 ? "GPS: no satellites - go outdoors"
                                                             : "GPS: searching for fix...");
    snprintf(b, sizeof b, "Sats in view: %u  used: %u", (unsigned)g.satsView, (unsigned)g.sats);
    txt(84, &fonts::Font2, C_YELLOW, C_BLACK, b);
  }
}

static int hitTest(int32_t x, int32_t y) {
  for (int i = 0; i < 8; i++)
    if (x >= btns[i].x && x < btns[i].x + btns[i].w && y >= btns[i].y && y < btns[i].y + btns[i].h) return i;
  return -1;
}

static bool isMove(CmdType t) { return t == C_FWD || t == C_BACK || t == C_LEFT || t == C_RIGHT; }

static void pollTouch() {
  static int heldBtn = -1;
  static bool touching = false;
  static uint8_t miss = 0;
  int32_t x, y;
  bool t = tft.getTouch(&x, &y);
  if (t) {
    miss = 0;
    int b = hitTest(x, y);
    if (!touching) {
      touching = true;
      if (b >= 0) {
        CmdType c = btns[b].cmd;
        if (b == BTN_ESTOP) {
          if (gEstop) {
            if (millis() - gEstopTime < ESTOP_COOLDOWN_MS) return; // ignore bounce right after E-Stop
            c = C_RESET;
          } else {
            c = C_ESTOP;
          }
        }
        sendCmd(c, SRC_TOUCH);
        if (isMove(c)) heldBtn = b;               // hold-to-move
      }
    } else if (heldBtn >= 0 && b != heldBtn) {    // finger slid off -> stop
      sendCmd(C_STOP, SRC_TOUCH);
      heldBtn = -1;
    }
  } else if (touching) {
    if (++miss >= 3) {                            // released
      touching = false;
      if (heldBtn >= 0) { sendCmd(C_STOP, SRC_TOUCH); heldBtn = -1; }
    }
  }
}

void uiTask(void *) {
  tft.init();                                     // display and touch both live in this task
  tft.setRotation(1);                             // landscape 320x240
  tft.fillScreen(C_BLACK);
#if RUN_TOUCH_CAL
  tft.setFont(&fonts::Font2);
  tft.setTextColor(C_WHITE, C_BLACK);
  tft.setCursor(20, 100);
  tft.print("Touch the arrows to calibrate");
  tft.calibrateTouch(CAL_DATA, C_WHITE, C_BLACK, 20);
  Serial.print("CAL_DATA = {");
  for (int i = 0; i < 8; i++) { Serial.print(CAL_DATA[i]); Serial.print(i < 7 ? ", " : "};\n"); }
  tft.fillScreen(C_BLACK);
#else
  tft.setTouchCalibrate(CAL_DATA);
#endif
  for (int i = 0; i < 8; i++) drawButton(i);

  bool prevEstop = gEstop;
  uint32_t lastDraw = 0;
  for (;;) {
    pollTouch();
    if (gEstop != prevEstop) { prevEstop = gEstop; drawButton(BTN_ESTOP); }
    if (millis() - lastDraw >= 250) { lastDraw = millis(); drawTelemetry(); }
    vTaskDelay(pdMS_TO_TICKS(15));
  }
}

// ================================================================ VOICE (ESP-SR, wake word "Hi ESP")
#if ENABLE_VOICE
enum VoiceId { V_FWD, V_BACK, V_LEFT, V_RIGHT, V_STOP, V_FASTER, V_SLOWER };

I2SClass i2s;

// Older cores (3.0 - 3.3.x): sr_cmd_t = {id, text, phonemes} (Espressif MultiNet alphabet).
// Newer cores: sr_cmd_t = {id, text}. SR_CMD_PHONEME_LEN_MAX only exists in the old one.
#ifdef SR_CMD_PHONEME_LEN_MAX
#define CMD(id, text, ph) {id, text, ph}
#define SR_OLD_API 1
#else
#define CMD(id, text, ph) {id, text}
#define SR_OLD_API 0
#endif

// Same list that passed tests/voice_test. Several phrases can map to one command.
static const sr_cmd_t srCommands[] = {
  CMD(V_FWD,    "forward",      "FeRWkD"),
  CMD(V_FWD,    "go forward",   "Gb FeRWkD"),
  CMD(V_FWD,    "move forward", "MoV FeRWkD"),
  CMD(V_BACK,   "backward",     "BaKWkD"),
  CMD(V_BACK,   "go back",      "Gb BaK"),
  CMD(V_BACK,   "reverse",      "RgVkS"),
  CMD(V_LEFT,   "left",         "LfFT"),
  CMD(V_LEFT,   "turn left",    "TkN LfFT"),
  CMD(V_LEFT,   "go left",      "Gb LfFT"),
  CMD(V_RIGHT,  "right",        "RiT"),
  CMD(V_RIGHT,  "turn right",   "TkN RiT"),
  CMD(V_RIGHT,  "go right",     "Gb RiT"),
  CMD(V_STOP,   "stop",         "STnP"),
  CMD(V_STOP,   "stop now",     "STnP Nt"),
  CMD(V_STOP,   "halt",         "heLT"),
  CMD(V_FASTER, "faster",       "FaSTk"),
  CMD(V_FASTER, "speed up",     "SPmD cP"),
  CMD(V_SLOWER, "slower",       "SLbk"),
  CMD(V_SLOWER, "slow down",    "SLb DtN"),
#if ENABLE_ARABIC
  // ---- Arabic. ESP-SR has no Arabic model, so these are Arabic words written with the
  // English model's sounds. Say them clearly. If one is weak, try the other phrase for it.
  //   AA=n AE=a AH=c IH=g IY=m UW=o, consonants = same letter
  CMD(V_FWD,    "amam",         "cMnM"),       // أمام
  CMD(V_FWD,    "la amam",      "Ln cMnM"),    // لَ أمام
  CMD(V_FWD,    "quddam",       "KoDnM"),      // قدّام (Lebanese)
  CMD(V_BACK,   "wara",         "WnRn"),       // وَرا
  CMD(V_BACK,   "la wara",      "Ln WnRn"),    // لَ وَرا
  CMD(V_LEFT,   "yasar",        "YnSnR"),      // يسار
  CMD(V_LEFT,   "ala al yasar", "cLn cL YnSnR"), // على اليسار
  CMD(V_RIGHT,  "yameen",       "YnMmN"),      // يمين
  CMD(V_RIGHT,  "ala al yameen","cLn cL YnMmN"), // على اليمين
  CMD(V_STOP,   "qif",          "KgF"),        // قِف
  CMD(V_STOP,   "waqqif",       "WcKgF"),      // وَقِّف
  CMD(V_FASTER, "asra",         "cSRn"),       // أسرع
  CMD(V_SLOWER, "abta",         "cBTn"),       // أبطأ
#endif
};
static const int N_EN_CMDS = 19;             // English phrases come first in the list above
static const int N_CMDS = sizeof(srCommands) / sizeof(srCommands[0]);

// ---- audio feed: INMP441 32-bit -> 16-bit for ESP-SR, DC removed, gain applied.
// Called by the library's feed task (Core 0) whenever it needs more audio.
static int32_t rawBuf[2 * 512];                  // stereo 32-bit frames, mic is on LEFT

static esp_err_t micFill(void *arg, void *out, size_t len, size_t *bytes_read, uint32_t timeout_ms) {
  static int32_t dc = 0;
  int16_t *dst = (int16_t *)out;
  size_t want = len / sizeof(int16_t);
  size_t done = 0;
  while (done < want) {
    size_t frames = want - done;
    if (frames > 512) frames = 512;
    size_t got = i2s.readBytes((char *)rawBuf, frames * 8) / 8;
    if (got == 0) { *bytes_read = done * 2; return ESP_FAIL; }
    for (size_t i = 0; i < got; i++) {
      int32_t s = rawBuf[i * 2] >> 8;            // LEFT slot, 24-bit value
      dc += (s - dc) >> 10;                      // slow DC tracker
      int32_t v = (s - dc) >> MIC_SHIFT;
      if (v > 32767)  v = 32767;
      if (v < -32768) v = -32768;
      dst[done + i] = (int16_t)v;
    }
    done += got;
  }
  *bytes_read = done * 2;
  return ESP_OK;
}

static void voiceSleep(const char *why) {
  gVoiceAwake = false;
  sr_set_mode(SR_MODE_WAKEWORD);
  Serial.printf("[VOICE] sleeping (%s) - say \"Hi ESP\"\n", why);
}

// phrase_id = position in srCommands, so it tells us which language was spoken.
// The TFT font has no Arabic letters, so Arabic commands are shown as "Fwd-AR" etc.
static void voiceHandle(int id, int phrase) {
  static const char *EN[] = {"Forward", "Backward", "Left", "Right", "STOP", "Faster", "Slower"};
  static const char *AR[] = {"Fwd-AR", "Back-AR", "Left-AR", "Right-AR", "STOP-AR", "Fast-AR", "Slow-AR"};
  static const CmdType CMDS[] = {C_FWD, C_BACK, C_LEFT, C_RIGHT, C_STOP, C_FASTER, C_SLOWER};
  if (id < V_FWD || id > V_SLOWER) return;
  gVoiceText = (phrase >= N_EN_CMDS) ? AR[id] : EN[id];
  sendCmd(CMDS[id], SRC_VOICE);
  Serial.printf("[VOICE] command: %s\n", (const char *)gVoiceText);
}

// Runs in the library's handler task (Core 1). Keep it short: only queue commands and switch modes.
// The library turns detection OFF after every result, so every branch must set the next mode.
static void onSrEvent(void *arg, sr_event_t event, int command_id, int phrase_id) {
  switch (event) {
    case SR_EVENT_WAKEWORD:                      // "Hi ESP" heard
      gVoiceAwake = true;
      beep(80);
      Serial.println("[VOICE] wake word - listening");
      sr_set_mode(SR_MODE_COMMAND);              // mono mic: no WAKEWORD_CHANNEL event follows
      break;

    case SR_EVENT_WAKEWORD_CHANNEL:
      sr_set_mode(SR_MODE_COMMAND);
      break;

    case SR_EVENT_COMMAND:
      voiceHandle(command_id, phrase_id);
      if (command_id == V_STOP) voiceSleep("stop");      // "stop" -> go to sleep
      else                      sr_set_mode(SR_MODE_COMMAND);  // keep listening for more
      break;

    case SR_EVENT_TIMEOUT:                       // ~6 s without a command
      // Safety: never fall asleep while the chair is moving, so "stop" works without "Hi ESP"
      if (gMotion != M_STOP) sr_set_mode(SR_MODE_COMMAND);
      else                   voiceSleep("timeout");
      break;

    default: break;
  }
}

static void voiceBegin() {
  if (!psramFound()) { Serial.println("[VOICE] ERROR: no PSRAM (Tools > PSRAM > OPI PSRAM)"); return; }

  i2s.setPins(PIN_I2S_BCLK, PIN_I2S_WS, -1, PIN_I2S_SD);
  i2s.setTimeout(1000);
  // 32-bit stereo: the mode that passed tests/mic_test; micFill() picks the LEFT slot
  if (!i2s.begin(I2S_MODE_STD, 16000, I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO)) {
    Serial.println("[VOICE] ERROR: I2S begin failed");
    return;
  }

#if !SR_OLD_API
  esp_err_t err = sr_start(micFill, NULL, SR_CHANNELS_MONO, SR_MODE_WAKEWORD, "M", srCommands, N_CMDS, onSrEvent, NULL);
#elif ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 3, 1)
  esp_err_t err = sr_start(micFill, NULL, SR_CHANNELS_MONO, SR_MODE_WAKEWORD, "MNN", srCommands, N_CMDS, onSrEvent, NULL);
#else
  esp_err_t err = sr_start(micFill, NULL, SR_CHANNELS_MONO, SR_MODE_WAKEWORD, srCommands, N_CMDS, onSrEvent, NULL);
#endif
  if (err != ESP_OK) {
    Serial.printf("[VOICE] ERROR: sr_start failed (%s) - check ESP SR partition scheme\n", esp_err_to_name(err));
    return;
  }
  gVoiceOk = true;
  Serial.println("[VOICE] ready - say \"Hi ESP\" then a command");
}
#endif

// ================================================================ WI-FI STATUS SERVER (read-only)
#if ENABLE_WIFI
WebServer server(80);

static const char *motionName(Motion m) {
  static const char *n[] = {"STOPPED", "FORWARD", "BACKWARD", "LEFT", "RIGHT"};
  return n[m];
}

// GET /status -> JSON for the mobile app
static void handleStatus() {
  GpsData g;
  if (xSemaphoreTake(gpsMutex, pdMS_TO_TICKS(50)) == pdTRUE) { g = gGps; xSemaphoreGive(gpsMutex); }
  float df = gDistF, dr = gDistR;
  char j[768];
  snprintf(j, sizeof j,
    "{\"motion\":\"%s\",\"speed\":%d,\"estop\":%s,"
    "\"front_cm\":%d,\"rear_cm\":%d,\"obstacle_front\":%s,\"obstacle_rear\":%s,"
    "\"front_sensor_ok\":%s,\"rear_sensor_ok\":%s,"
    "\"voice_ok\":%s,\"voice_listening\":%s,\"last_voice\":\"%s\","
    "\"gps_alive\":%s,\"gps_fix\":%s,\"lat\":%.6f,\"lon\":%.6f,\"sats\":%lu,\"kmh\":%.1f,"
    "\"sats_view\":%lu,\"gps_ever_fix\":%s,\"gps_age_s\":%lu,"
    "\"map\":\"https://maps.google.com/?q=%.6f,%.6f\","
    "\"wifi_rssi\":%d,\"uptime_s\":%lu}",
    motionName(gMotion), (int)gSpeed, gEstop ? "true" : "false",
    df >= 400 ? -1 : (int)df, dr >= 400 ? -1 : (int)dr,
    gFrontClose ? "true" : "false", gRearClose ? "true" : "false",
    gFrontFault ? "false" : "true", gRearFault ? "false" : "true",
    gVoiceOk ? "true" : "false", gVoiceAwake ? "true" : "false", (const char *)gVoiceText,
    g.alive ? "true" : "false", g.fix ? "true" : "false", g.lat, g.lon, (unsigned long)g.sats, g.kmh,
    (unsigned long)g.satsView, g.everFix ? "true" : "false", (unsigned long)g.fixAgeS,
    g.lat, g.lon,
    WiFi.getMode() == WIFI_STA ? (int)WiFi.RSSI() : 0, (unsigned long)(millis() / 1000));
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", j);
}

// GET / -> small live page to check everything from the phone browser
static const char PAGE[] PROGMEM = R"HTML(<!doctype html><html><head><meta name=viewport content="width=device-width,initial-scale=1">
<title>Wheelchair</title><style>body{font-family:sans-serif;margin:16px;background:#111;color:#eee}
h1{font-size:20px}td{padding:4px 10px;border-bottom:1px solid #333}.bad{color:#f55}.ok{color:#5f5}</style></head>
<body><h1>Smart Wheelchair - live status</h1><table id=t></table><p><a id=m href=#>Open location in Maps</a></p>
<script>
async function u(){try{const d=await(await fetch('/status')).json();let h='';
for(const k in d){if(k=='map')continue;let c=(k=='estop'||k.startsWith('obstacle'))&&d[k]?'bad':'';h+=`<tr><td>${k}</td><td class=${c}>${d[k]}</td></tr>`}
document.getElementById('t').innerHTML=h;document.getElementById('m').href=d.map;}catch(e){}}
u();setInterval(u,1000);</script></body></html>)HTML";

static void handleRoot() { server.send_P(200, "text/html", PAGE); }

static void setIp(const char *prefix, IPAddress ip) {
  snprintf(gIpText, sizeof gIpText, "%s%u.%u.%u.%u", prefix, ip[0], ip[1], ip[2], ip[3]);
}

void netTask(void *) {
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  gWifi = WS_CONNECTING;
  snprintf(gIpText, sizeof gIpText, "connecting...");
  Serial.printf("[WIFI] connecting to \"%s\"...\n", WIFI_SSID);

  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) vTaskDelay(pdMS_TO_TICKS(250));

  bool apMode = (WiFi.status() != WL_CONNECTED);
  if (apMode) {                                   // no router / hotspot -> make our own network
    WiFi.disconnect(true);
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
    setIp("", WiFi.softAPIP());
    gWifi = WS_AP;
    Serial.printf("[WIFI] \"%s\" not found. Own network: \"%s\" password \"%s\"\n", WIFI_SSID, AP_SSID, AP_PASS);
    Serial.printf("[WIFI] connect the phone to it, then open http://%s/\n", WiFi.softAPIP().toString().c_str());
  } else {
    setIp("", WiFi.localIP());
    gWifi = WS_CONNECTED;
    Serial.printf("[WIFI] connected, IP = %s   open http://%s/\n",
                  WiFi.localIP().toString().c_str(), WiFi.localIP().toString().c_str());
  }

  server.on("/", handleRoot);
  server.on("/status", handleStatus);
  server.onNotFound([]() { server.send(404, "text/plain", "use / or /status"); });
  server.begin();

  bool wasConnected = !apMode;
  for (;;) {
    server.handleClient();
    if (!apMode) {                                // keep the IP on screen up to date
      bool c = (WiFi.status() == WL_CONNECTED);
      if (c && !wasConnected) { setIp("", WiFi.localIP()); gWifi = WS_CONNECTED; Serial.printf("[WIFI] reconnected, IP = %s\n", WiFi.localIP().toString().c_str()); }
      if (!c && wasConnected) { snprintf(gIpText, sizeof gIpText, "no network"); gWifi = WS_LOST; Serial.println("[WIFI] connection lost, retrying"); }
      wasConnected = c;
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}
#endif

// ================================================================ SETUP / LOOP
void setup() {
  // 1) Motors safe before anything else
  const int outs[] = {PIN_ENA, PIN_ENB, PIN_IN1, PIN_IN2, PIN_IN3, PIN_IN4};
  for (int p : outs) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  Serial.begin(115200);

  ledcAttach(PIN_ENA, PWM_FREQ, 8);
  ledcAttach(PIN_ENB, PWM_FREQ, 8);
  ledcWrite(PIN_ENA, 0);
  ledcWrite(PIN_ENB, 0);

  // 2) Buzzer
#if BUZZER_PASSIVE
  ledcAttach(PIN_BUZZER, BUZZER_FREQ, 8);
  ledcWriteTone(PIN_BUZZER, 0);
#else
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
#endif

  // 3) Ultrasonics
  pinMode(PIN_F_TRIG, OUTPUT); digitalWrite(PIN_F_TRIG, LOW);
  pinMode(PIN_R_TRIG, OUTPUT); digitalWrite(PIN_R_TRIG, LOW);
  pinMode(PIN_F_ECHO, INPUT);
  pinMode(PIN_R_ECHO, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_F_ECHO), isrFront, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_R_ECHO), isrRear, CHANGE);

  // 4) RTOS objects and Core 0 tasks
  cmdQ = xQueueCreate(16, sizeof(Cmd));
  gpsMutex = xSemaphoreCreateMutex();
  xTaskCreatePinnedToCore(motorTask,      "motor",  4096, NULL, 5, NULL, 0);
  xTaskCreatePinnedToCore(ultrasonicTask, "ultra",  4096, NULL, 4, NULL, 0);
  xTaskCreatePinnedToCore(gpsTask,        "gps",    4096, NULL, 2, NULL, 0);
  xTaskCreatePinnedToCore(buzzerTask,     "buzzer", 2048, NULL, 2, NULL, 0);
  xTaskCreatePinnedToCore(uiTask,         "ui",     8192, NULL, 1, NULL, 0);

#if ENABLE_WIFI
  xTaskCreatePinnedToCore(netTask,        "net",    6144, NULL, 1, NULL, 0);
#endif

  // 5) Voice (the library creates its own tasks)
#if ENABLE_VOICE
  voiceBegin();
#endif
  Serial.println("Ready. Serial test keys: f b l r s + - e c  (fwd back left right stop faster slower estop reset)");
}

void loop() {
  // Serial test keys so you can verify motors/safety without voice or touch
  while (Serial.available()) {
    switch (Serial.read()) {
      case 'f': sendCmd(C_FWD,    SRC_SERIAL); break;
      case 'b': sendCmd(C_BACK,   SRC_SERIAL); break;
      case 'l': sendCmd(C_LEFT,   SRC_SERIAL); break;
      case 'r': sendCmd(C_RIGHT,  SRC_SERIAL); break;
      case 's': sendCmd(C_STOP,   SRC_SERIAL); break;
      case '+': sendCmd(C_FASTER, SRC_SERIAL); break;
      case '-': sendCmd(C_SLOWER, SRC_SERIAL); break;
      case 'e': sendCmd(C_ESTOP,  SRC_SERIAL); break;
      case 'c': sendCmd(C_RESET,  SRC_SERIAL); break;
    }
  }
  vTaskDelay(pdMS_TO_TICKS(20));
}
