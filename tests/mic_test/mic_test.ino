/*
 * INMP441 microphone test - ESP32-S3, Arduino core 3.x (uses built-in ESP_I2S.h)
 *
 * Wiring:  VDD->3.3V  GND->GND  L/R->GND  SCK->GPIO4  WS->GPIO5  SD->GPIO6
 *
 * Open Serial Monitor at 115200. Every 100 ms it prints the sound level of the
 * LEFT and RIGHT I2S slots. With L/R tied to GND the mic should talk on LEFT.
 *   - Quiet room: small numbers. Talk / clap: numbers jump up a lot.
 *   - Serial Plotter also works (Tools > Serial Plotter) - you will see 2 lines.
 */

#include <Arduino.h>
#include "ESP_I2S.h"

#define PIN_I2S_BCLK 4
#define PIN_I2S_WS   5
#define PIN_I2S_SD   6
#define SAMPLE_RATE  16000
#define FRAMES       512          // 512 frames = 32 ms of audio

I2SClass i2s;
int32_t buf[FRAMES * 2];          // stereo: L, R, L, R ...

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n=== INMP441 mic test ===");

  i2s.setPins(PIN_I2S_BCLK, PIN_I2S_WS, -1, PIN_I2S_SD);   // bclk, ws, dout(none), din
  if (!i2s.begin(I2S_MODE_STD, SAMPLE_RATE, I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO)) {
    Serial.println("I2S begin FAILED - check board/core version");
    while (true) delay(1000);
  }
  Serial.println("I2S started. Raw first samples (hex) for alignment check:");

  size_t n = i2s.readBytes((char *)buf, sizeof(buf));        // first read often junk, show 2nd
  n = i2s.readBytes((char *)buf, sizeof(buf));
  for (int i = 0; i < 8 && i < (int)(n / 4); i++)
    Serial.printf("  %s[%d] = 0x%08lX\n", (i & 1) ? "R" : "L", i / 2, (unsigned long)buf[i]);
  Serial.println("Now printing levels: talk or clap near the mic.\n");
}

// RMS of one slot (0 = left, 1 = right), DC offset removed. INMP441 gives 24-bit
// data in the top bits of a 32-bit word, so >> 8 gives the real 24-bit value.
static void analyse(int slot, int frames, float &rms, int32_t &peak, bool &allZero, bool &allSame) {
  int64_t sum = 0;
  int32_t first = buf[slot] >> 8;
  allZero = true; allSame = true;
  for (int i = 0; i < frames; i++) {
    int32_t s = buf[i * 2 + slot] >> 8;
    sum += s;
    if (s != 0) allZero = false;
    if (s != first) allSame = false;
  }
  int32_t mean = sum / frames;
  double acc = 0; peak = 0;
  for (int i = 0; i < frames; i++) {
    int32_t s = (buf[i * 2 + slot] >> 8) - mean;
    acc += (double)s * s;
    if (abs(s) > peak) peak = abs(s);
  }
  rms = sqrt(acc / frames);
}

static void bar(float rms) {
  int len = constrain((int)(log10(rms + 1) * 8), 0, 50);    // log scale, 0..50 chars
  for (int i = 0; i < len; i++) Serial.print('#');
}

void loop() {
  size_t n = i2s.readBytes((char *)buf, sizeof(buf));
  int frames = n / 8;
  if (frames < 16) { Serial.println("No data from I2S (timeout) - check SCK/WS wiring"); delay(500); return; }

  float rmsL, rmsR; int32_t pkL, pkR; bool zL, zR, sL, sR;
  analyse(0, frames, rmsL, pkL, zL, sL);
  analyse(1, frames, rmsR, pkR, zR, sR);

  static uint32_t last = 0;
  if (millis() - last < 100) return;
  last = millis();

  // Serial Plotter friendly line
  Serial.printf("L:%.0f R:%.0f  ", rmsL, rmsR);
  Serial.print(" |"); bar(rmsL); Serial.println();

  static uint32_t lastDiag = 0;
  if (millis() - lastDiag > 3000) {
    lastDiag = millis();
    if (zL && zR)            Serial.println("[DIAG] Both slots all ZERO -> SD not connected, or mic has no 3.3V/GND");
    else if (sL && sR)       Serial.println("[DIAG] Values never change -> SD stuck, check SD wire / bad mic");
    else if (rmsL > 4 * rmsR) Serial.println("[DIAG] OK - mic is on LEFT slot (matches L/R->GND)");
    else if (rmsR > 4 * rmsL) Serial.println("[DIAG] Mic is on RIGHT slot -> use I2S_STD_SLOT_RIGHT in main code");
    else                     Serial.println("[DIAG] Signal on both slots - make some noise to compare");
  }
}
