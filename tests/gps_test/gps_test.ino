/*
 * NEO-6M GPS test - ESP32-S3, Arduino core 3.x, library TinyGPSPlus (by Mikal Hart)
 *
 * Wiring: GPS VCC->3.3V  GND->GND  GPS TX->GPIO18 (ESP32 RX)  GPS RX->GPIO17 (ESP32 TX)
 *
 * Serial Monitor 115200. What it does:
 *   1. Finds the GPS baud rate automatically (NEO-6M default is 9600).
 *   2. Shows 5 s of raw NMEA sentences ($GPRMC, $GPGGA ...) so you can see the module talks.
 *   3. Every 2 s prints: satellites, fix, latitude/longitude, speed, time + a diagnosis.
 *
 * A fix needs the SKY: test outdoors or at an open window. The first fix after power-up
 * (cold start) can take 1 - 5 minutes. When the module has a fix its small LED blinks.
 */

#include <Arduino.h>
#include <TinyGPSPlus.h>

#define PIN_GPS_RX 18      // ESP32 RX <- GPS TX
#define PIN_GPS_TX 17      // ESP32 TX -> GPS RX

TinyGPSPlus gps;
uint32_t gpsBaud = 0;

// Listen for 1.5 s at a baud rate and check that we get real NMEA sentences.
static bool tryBaud(uint32_t baud) {
  Serial1.end();
  Serial1.begin(baud, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
  TinyGPSPlus t;
  uint32_t start = millis(), chars = 0;
  while (millis() - start < 1500) {
    while (Serial1.available()) { t.encode(Serial1.read()); chars++; }
    delay(5);
  }
  Serial.printf("  %6lu baud: %4lu chars, %lu good sentences, %lu bad\n",
                (unsigned long)baud, (unsigned long)chars,
                (unsigned long)t.passedChecksum(), (unsigned long)t.failedChecksum());
  return t.passedChecksum() >= 2;
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n=== NEO-6M GPS test ===");
  Serial1.setRxBufferSize(2048);

  Serial.println("Searching GPS baud rate...");
  const uint32_t bauds[] = {9600, 4800, 38400, 57600, 115200};
  for (uint32_t b : bauds) if (tryBaud(b)) { gpsBaud = b; break; }

  if (!gpsBaud) {
    Serial.println("\nNO GPS DATA at any baud rate. Check:");
    Serial.println("  - GPS VCC on 3.3V and GND on GND (is the GPS board LED on?)");
    Serial.println("  - GPS TX -> GPIO18 and GPS RX -> GPIO17 (try swapping the two wires)");
    Serial.println("Retrying at 9600 anyway...\n");
    gpsBaud = 9600;
  } else {
    Serial.printf("\nGPS found at %lu baud", (unsigned long)gpsBaud);
    Serial.println(gpsBaud == 9600 ? " (matches main code)\n" : "  <- set GPS_BAUD to this in the main code!\n");
  }
  Serial1.end();
  Serial1.begin(gpsBaud, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);

  Serial.println("---- raw NMEA for 5 s ----");
  uint32_t start = millis();
  while (millis() - start < 5000) {
    while (Serial1.available()) { char c = Serial1.read(); Serial.write(c); gps.encode(c); }
    delay(2);
  }
  Serial.println("\n---- live status every 2 s ----");
}

void loop() {
  while (Serial1.available()) gps.encode(Serial1.read());

  static uint32_t last = 0;
  if (millis() - last < 2000) return;
  last = millis();

  uint32_t sats = gps.satellites.isValid() ? gps.satellites.value() : 0;
  bool fix = gps.location.isValid() && gps.location.age() < 3000;

  Serial.printf("[GPS] chars=%lu good=%lu bad=%lu | sats=%lu | fix=%s",
                (unsigned long)gps.charsProcessed(), (unsigned long)gps.passedChecksum(),
                (unsigned long)gps.failedChecksum(), (unsigned long)sats, fix ? "YES" : "no");
  if (fix) {
    Serial.printf(" | lat=%.6f lon=%.6f", gps.location.lat(), gps.location.lng());
    if (gps.speed.isValid()) Serial.printf(" | %.1f km/h", gps.speed.kmph());
    if (gps.hdop.isValid())  Serial.printf(" | hdop=%.1f", gps.hdop.hdop());
  }
  if (gps.time.isValid())
    Serial.printf(" | UTC %02d:%02d:%02d", gps.time.hour(), gps.time.minute(), gps.time.second());
  Serial.println();

  // diagnosis
  static uint32_t lastChars = 0;
  uint32_t chars = gps.charsProcessed();
  if (chars == lastChars)                         Serial.println("   -> no data: check wiring / power");
  else if (gps.passedChecksum() == 0)             Serial.println("   -> data but no valid sentences: wrong baud or noise");
  else if (!fix && sats == 0)                     Serial.println("   -> module OK, no satellites yet: go outside / near a window, wait 1-5 min");
  else if (!fix)                                  Serial.println("   -> module OK, satellites seen, waiting for fix (need about 4)...");
  else                                            Serial.printf ("   -> FIX OK! Map: https://maps.google.com/?q=%.6f,%.6f\n", gps.location.lat(), gps.location.lng());
  lastChars = chars;
}
