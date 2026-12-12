/*
 * Ultrasonic (HC-SR04) test - ESP32-S3, Arduino core 3.x, no libraries.
 * Use it when the TFT shows "F-SENSOR ERROR" / "F:ERR" (front sensor never answers).
 *
 * Wiring the main sketch expects:
 *   FRONT: VCC->5V  GND->GND  TRIG->GPIO14  ECHO->divider->GPIO21
 *   REAR : VCC->5V  GND->GND  TRIG->GPIO16  ECHO->divider->GPIO38
 *   Divider on ECHO: sensor ECHO -- 1k (or 2k) -- GPIO -- 2k (or 3.3k) -- GND
 *                    (small resistor toward the sensor, big one toward GND)
 *
 * Serial Monitor 115200, line ending "No line ending" or "Newline". Keys:
 *   (nothing)  every 0.5 s: front + rear distance with a diagnosis   <- start here
 *   p          ECHO PIN FINDER: pings TRIG 14 and TRIG 16 and shows which GPIO
 *              the echo REALLY arrives on (finds swapped / wrong-hole wires)
 *   t          TRIG PIN FINDER: pings every free pin and shows which one makes
 *              GPIO 21 answer (finds a TRIG wire on the wrong pin)
 *   r          back to the normal readout
 *
 * Motor pins (1 2 42 41 40 39) are set LOW and never touched, so the wheels stay still.
 */

#include <Arduino.h>

#define PIN_F_TRIG 14
#define PIN_F_ECHO 21
#define PIN_R_TRIG 16
#define PIN_R_ECHO 38

// pins that are free or harmless to listen on / pulse for a few microseconds
// (no motors 1 2 39-42, no TFT/touch 7-13, no mic 4-6, no USB 19 20, no PSRAM 33-37)
static const int LISTEN_PINS[] = {14, 15, 16, 17, 18, 21, 38, 47, 48};
static const int TRIG_PINS[]   = {14, 15, 16, 38, 47, 48};
#define N_LISTEN (sizeof(LISTEN_PINS) / sizeof(LISTEN_PINS[0]))
#define N_TRIG   (sizeof(TRIG_PINS) / sizeof(TRIG_PINS[0]))

enum Res { US_OK, US_FAR, US_NOREPLY, US_STUCK };

static void ping(int trig) {
  pinMode(trig, OUTPUT);
  digitalWrite(trig, LOW);  delayMicroseconds(4);
  digitalWrite(trig, HIGH); delayMicroseconds(12);
  digitalWrite(trig, LOW);
}

// One measurement, all by polling (no interrupts), so it is independent of the main sketch.
static Res measure(int trig, int echo, float &cm, uint32_t &highUs) {
  pinMode(echo, INPUT);
  highUs = 0;
  // ECHO must be LOW before we ping. HIGH for 60 ms = stuck (wrong divider / sensor fault).
  uint32_t t0 = millis();
  while (digitalRead(echo)) if (millis() - t0 > 60) return US_STUCK;

  ping(trig);
  uint32_t s = micros();
  while (!digitalRead(echo)) if (micros() - s > 30000) return US_NOREPLY;   // never rose
  uint32_t rise = micros();
  while (digitalRead(echo)) if (micros() - rise > 40000) break;
  highUs = micros() - rise;
  if (highUs > 23200) return US_FAR;
  cm = highUs / 58.0f;
  return US_OK;
}

static void report(const char *name, int trig, int echo) {
  float cm = 0; uint32_t us = 0;
  Res r = measure(trig, echo, cm, us);
  Serial.printf("%-5s TRIG %2d ECHO %2d : ", name, trig, echo);
  switch (r) {
    case US_OK:         Serial.printf("%6.1f cm   (echo %lu us)  OK\n", cm, (unsigned long)us); break;
    case US_FAR:        Serial.printf("  far       (echo %lu us)  OK, nothing within 4 m\n", (unsigned long)us); break;
    case US_STUCK: Serial.println("ECHO STUCK HIGH -> divider wrong (GPIO side to 5V?) or sensor broken"); break;
    case US_NOREPLY:   Serial.println("NO REPLY -> ECHO never went HIGH. Press 'p' then 't' to find the wire"); break;
  }
}

// ---- 'p': ping one TRIG, watch all listen pins, report every pin that goes HIGH
static void echoFinder(int trig) {
  int hits[N_LISTEN] = {0};
  for (int k = 0; k < 10; k++) {
    for (size_t i = 0; i < N_LISTEN; i++) if (LISTEN_PINS[i] != trig) pinMode(LISTEN_PINS[i], INPUT_PULLDOWN);
    delay(70);
    bool before[N_LISTEN];
    for (size_t i = 0; i < N_LISTEN; i++) before[i] = digitalRead(LISTEN_PINS[i]);
    ping(trig);
    bool seen[N_LISTEN] = {false};
    uint32_t s = micros();
    while (micros() - s < 30000)
      for (size_t i = 0; i < N_LISTEN; i++)
        if (LISTEN_PINS[i] != trig && !before[i] && digitalRead(LISTEN_PINS[i])) seen[i] = true;
    for (size_t i = 0; i < N_LISTEN; i++) if (seen[i]) hits[i]++;
  }
  Serial.printf("  ping TRIG %2d -> echo seen on:", trig);
  bool any = false;
  for (size_t i = 0; i < N_LISTEN; i++)
    if (hits[i]) { Serial.printf("  GPIO%d (%d/10)", LISTEN_PINS[i], hits[i]); any = true; }
  Serial.println(any ? "" : "  NOTHING  (this TRIG reaches no sensor, or that sensor has no 5V/GND)");
  for (size_t i = 0; i < N_LISTEN; i++) pinMode(LISTEN_PINS[i], INPUT);
}

// ---- 't': pulse every candidate TRIG pin, see which one makes ECHO 21 (and 38) answer
static void trigFinder(int echo) {
  Serial.printf("  who makes GPIO%d answer?", echo);
  bool any = false;
  for (size_t i = 0; i < N_TRIG; i++) {
    int t = TRIG_PINS[i];
    if (t == echo) continue;
    int ok = 0;
    for (int k = 0; k < 5; k++) {
      float cm; uint32_t us;
      Res r = measure(t, echo, cm, us);
      if (r == US_OK || r == US_FAR) ok++;
      delay(70);
    }
    pinMode(t, INPUT);
    if (ok) { Serial.printf("  TRIG GPIO%d (%d/5)", t, ok); any = true; }
  }
  Serial.println(any ? "" : "  NOBODY  (ECHO wire not reaching this GPIO, or divider to GND too strong)");
  pinMode(PIN_F_TRIG, OUTPUT); digitalWrite(PIN_F_TRIG, LOW);
  pinMode(PIN_R_TRIG, OUTPUT); digitalWrite(PIN_R_TRIG, LOW);
}

void setup() {
  const int motors[] = {1, 2, 42, 41, 40, 39};
  for (int p : motors) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }   // wheels off
  Serial.begin(115200);
  delay(1500);
  pinMode(PIN_F_TRIG, OUTPUT); digitalWrite(PIN_F_TRIG, LOW);
  pinMode(PIN_R_TRIG, OUTPUT); digitalWrite(PIN_R_TRIG, LOW);
  pinMode(PIN_F_ECHO, INPUT);
  pinMode(PIN_R_ECHO, INPUT);
  Serial.println("\n=== Ultrasonic test ===  keys: p = echo pin finder, t = trig pin finder, r = readout");
  Serial.printf("idle level: front ECHO(21)=%d  rear ECHO(38)=%d   (both should be 0)\n",
                digitalRead(PIN_F_ECHO), digitalRead(PIN_R_ECHO));
}

void loop() {
  static char mode = 'r';
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'p' || c == 't' || c == 'r') mode = c;
  }
  if (mode == 'p') {
    Serial.println("\n--- ECHO PIN FINDER (hold a hand ~20 cm in front of the sensor) ---");
    echoFinder(PIN_F_TRIG);
    echoFinder(PIN_R_TRIG);
    Serial.println("expected: TRIG 14 -> GPIO21,  TRIG 16 -> GPIO38");
    mode = 'r';
  } else if (mode == 't') {
    Serial.println("\n--- TRIG PIN FINDER ---");
    trigFinder(PIN_F_ECHO);
    trigFinder(PIN_R_ECHO);
    Serial.println("expected: GPIO21 <- TRIG 14,  GPIO38 <- TRIG 16");
    mode = 'r';
  } else {
    report("FRONT", PIN_F_TRIG, PIN_F_ECHO);
    delay(70);                                     // let the first sensor's echo die out
    report("REAR ", PIN_R_TRIG, PIN_R_ECHO);
    Serial.println();
    delay(400);
  }
}
