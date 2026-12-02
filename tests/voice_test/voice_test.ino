/*
 * Voice command test (ESP-SR MultiNet, offline) - ESP32-S3 + INMP441
 * Arduino IDE, ESP32 Arduino core 3.x or newer (auto-detects the ESP_SR API version)
 *
 * NO motors, NO screen: it only prints the recognised command to Serial (115200).
 *
 * Board settings (Tools menu) - REQUIRED, voice will not work otherwise:
 *   Board:            ESP32S3 Dev Module        (NOT "4D Systems gen4-ESP32")
 *   Flash Size:       16MB
 *   PSRAM:            OPI PSRAM
 *   Partition Scheme: ESP SR 16M (3MB APP/7MB SPIFFS/2.9MB MODEL)
 *   USB CDC On Boot:  Enabled
 *   Erase All Flash Before Sketch Upload: Enabled   (first upload only, then Disabled)
 *
 * Wiring: INMP441 VDD->3.3V GND->GND L/R->GND SCK->GPIO4 WS->GPIO5 SD->GPIO6
 *
 * Why this sketch feeds the audio itself instead of ESP_SR.begin(i2s, ...):
 *   ESP-SR wants 16-bit audio. The INMP441 gives 24-bit audio inside 32-bit words
 *   and is quiet, so taking just the top 16 bits makes speech too weak to recognise.
 *   micFill() below converts 32 -> 16 bit, removes DC offset and adds gain.
 */

#include <Arduino.h>
#include "ESP_I2S.h"
#include "ESP_SR.h"
#include "esp_partition.h"

// ---------------------------------------------------------------- settings
#define PIN_I2S_BCLK 4
#define PIN_I2S_WS   5
#define PIN_I2S_SD   6

#define USE_WAKEWORD    0   // 0 = always listening for commands
                            // 1 = say "Hi ESP" first, then the command (fewer false triggers)
#define MIC_SHIFT       4   // gain: smaller = LOUDER. 4 = x16, 3 = x32, 5 = x8, 6 = x4
#define MIC_LEVEL_DEBUG 1   // 1 = print microphone level every 2 s (to tune MIC_SHIFT)

// ---------------------------------------------------------------- commands
enum VoiceId { V_FWD, V_BACK, V_LEFT, V_RIGHT, V_STOP, V_FASTER, V_SLOWER };
static const char *VOICE_NAMES[] = {"FORWARD", "BACKWARD", "LEFT", "RIGHT", "STOP", "FASTER", "SLOWER"};

// Older cores (3.0 - 3.3.x): sr_cmd_t = {id, text, phonemes}, phonemes in Espressif's
//   MultiNet alphabet (same mapping as Espressif's gen_sr_commands.py, CMU dictionary).
// Newer cores: sr_cmd_t = {id, text}, the library converts the text itself.
// SR_CMD_PHONEME_LEN_MAX only exists in the old version, so we pick automatically.
#ifdef SR_CMD_PHONEME_LEN_MAX
#define CMD(id, text, ph) {id, text, ph}
#define SR_OLD_API 1
#else
#define CMD(id, text, ph) {id, text}
#define SR_OLD_API 0
#endif

// Several phrases can map to the same id.
static const sr_cmd_t srCommands[] = {
  CMD(V_FWD, "forward", "FeRWkD"),
  CMD(V_FWD, "go forward", "Gb FeRWkD"),
  CMD(V_FWD, "move forward", "MoV FeRWkD"),
  CMD(V_BACK, "backward", "BaKWkD"),
  CMD(V_BACK, "go back", "Gb BaK"),
  CMD(V_BACK, "reverse", "RgVkS"),
  CMD(V_LEFT, "left", "LfFT"),
  CMD(V_LEFT, "turn left", "TkN LfFT"),
  CMD(V_LEFT, "go left", "Gb LfFT"),
  CMD(V_RIGHT, "right", "RiT"),
  CMD(V_RIGHT, "turn right", "TkN RiT"),
  CMD(V_RIGHT, "go right", "Gb RiT"),
  CMD(V_STOP, "stop", "STnP"),
  CMD(V_STOP, "stop now", "STnP Nt"),
  CMD(V_STOP, "halt", "heLT"),
  CMD(V_FASTER, "faster", "FaSTk"),
  CMD(V_FASTER, "speed up", "SPmD cP"),
  CMD(V_SLOWER, "slower", "SLbk"),
  CMD(V_SLOWER, "slow down", "SLb DtN"),
};
static const int N_CMDS = sizeof(srCommands) / sizeof(srCommands[0]);

I2SClass i2s;

// ---------------------------------------------------------------- audio feed (32-bit -> 16-bit + gain)
static int32_t rawBuf[2 * 512];                  // stereo 32-bit frames from I2S
static volatile uint64_t lvlSumSq = 0;
static volatile uint32_t lvlCount = 0, lvlClip = 0, lvlPeak = 0;

static esp_err_t micFill(void *arg, void *out, size_t len, size_t *bytes_read, uint32_t timeout_ms) {
  static int32_t dc = 0;                         // running DC offset (24-bit units)
  int16_t *dst = (int16_t *)out;
  size_t want = len / sizeof(int16_t);           // mono 16-bit samples requested
  size_t done = 0;

  while (done < want) {
    size_t frames = want - done;
    if (frames > 512) frames = 512;
    size_t got = i2s.readBytes((char *)rawBuf, frames * 8) / 8;   // 8 bytes per stereo frame
    if (got == 0) { *bytes_read = done * 2; return ESP_FAIL; }

    for (size_t i = 0; i < got; i++) {
      int32_t s = rawBuf[i * 2] >> 8;            // LEFT slot, real 24-bit value
      dc += (s - dc) >> 10;                      // slow DC tracker
      int32_t v = (s - dc) >> MIC_SHIFT;         // remove DC, apply gain
      if (v > 32767)  { v = 32767;  lvlClip++; }
      if (v < -32768) { v = -32768; lvlClip++; }
      dst[done + i] = (int16_t)v;
#if MIC_LEVEL_DEBUG
      uint32_t a = abs(v);
      lvlSumSq += (uint64_t)a * a;
      lvlCount++;
      if (a > lvlPeak) lvlPeak = a;
#endif
    }
    done += got;
  }
  *bytes_read = done * 2;
  return ESP_OK;
}

// ---------------------------------------------------------------- recognition events
static void onSrEvent(void *arg, sr_event_t event, int command_id, int phrase_id) {
  switch (event) {
    case SR_EVENT_WAKEWORD:
      Serial.println(">> Wake word heard - say a command");
      sr_set_mode(SR_MODE_COMMAND);              // mono mic: no CHANNEL event follows
      break;

    case SR_EVENT_WAKEWORD_CHANNEL:
      sr_set_mode(SR_MODE_COMMAND);
      break;

    case SR_EVENT_COMMAND: {
      const char *phrase = (phrase_id >= 0 && phrase_id < N_CMDS) ? srCommands[phrase_id].str : "?";
      const char *name   = (command_id >= 0 && command_id <= V_SLOWER) ? VOICE_NAMES[command_id] : "?";
      Serial.printf("\n*** COMMAND: %-8s  (heard \"%s\") ***\n\n", name, phrase);
      // the library switches detection OFF after every result -> turn it back on
      sr_set_mode(SR_MODE_COMMAND);
      break;
    }

    case SR_EVENT_TIMEOUT:
#if USE_WAKEWORD
      Serial.println(">> Timeout - say \"Hi ESP\" again");
      sr_set_mode(SR_MODE_WAKEWORD);
#else
      sr_set_mode(SR_MODE_COMMAND);              // keep listening forever
#endif
      break;

    default: break;
  }
}

// ---------------------------------------------------------------- setup / loop
void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n=== Voice command test ===");
  Serial.printf("Arduino core %d.%d.%d\n", ESP_ARDUINO_VERSION_MAJOR, ESP_ARDUINO_VERSION_MINOR, ESP_ARDUINO_VERSION_PATCH);

  // ---- pre-flight checks (the usual reasons ESP-SR crashes at boot)
  bool ok = true;
  if (!psramFound()) {
    Serial.println("ERROR: no PSRAM. Tools > PSRAM > OPI PSRAM");
    ok = false;
  } else {
    Serial.printf("PSRAM: %u KB free\n", (unsigned)(ESP.getFreePsram() / 1024));
  }
  if (!esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "model")) {
    Serial.println("ERROR: no 'model' partition. Tools > Partition Scheme > ESP SR 16M (3MB APP/7MB SPIFFS/2.9MB MODEL)");
    ok = false;
  }
  if (!ok) { Serial.println("Fix the settings above and upload again."); while (true) delay(1000); }

  // ---- microphone: same mode that passed tests/mic_test (32-bit stereo, mic on LEFT)
  i2s.setPins(PIN_I2S_BCLK, PIN_I2S_WS, -1, PIN_I2S_SD);
  i2s.setTimeout(1000);
  if (!i2s.begin(I2S_MODE_STD, 16000, I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO)) {
    Serial.println("ERROR: I2S begin failed");
    while (true) delay(1000);
  }

  // ---- speech recognition
  sr_mode_t startMode = USE_WAKEWORD ? SR_MODE_WAKEWORD : SR_MODE_COMMAND;
#if !SR_OLD_API
  // newest cores: 1 microphone channel
  esp_err_t err = sr_start(micFill, NULL, SR_CHANNELS_MONO, startMode, "M", srCommands, N_CMDS, onSrEvent, NULL);
#elif ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 3, 1)
  // 3.3.x: the library always feeds 3 channels, our mic is channel 0, the others unused
  esp_err_t err = sr_start(micFill, NULL, SR_CHANNELS_MONO, startMode, "MNN", srCommands, N_CMDS, onSrEvent, NULL);
#else
  esp_err_t err = sr_start(micFill, NULL, SR_CHANNELS_MONO, startMode, srCommands, N_CMDS, onSrEvent, NULL);
#endif
  if (err != ESP_OK) {
    Serial.printf("ERROR: sr_start failed (%s)\n", esp_err_to_name(err));
    while (true) delay(1000);
  }

#if USE_WAKEWORD
  Serial.println("Ready. Say \"Hi ESP\", then: forward / backward / left / right / stop / faster / slower");
#else
  Serial.println("Ready. Say: forward / backward / left / right / stop / faster / slower");
#endif
  Serial.println("Tip: speak clearly, about 30-50 cm from the mic.\n");
}

void loop() {
#if MIC_LEVEL_DEBUG
  static uint32_t last = 0;
  if (millis() - last >= 2000) {
    last = millis();
    uint32_t n = lvlCount, clip = lvlClip, peak = lvlPeak;
    uint64_t ss = lvlSumSq;
    lvlCount = 0; lvlSumSq = 0; lvlClip = 0; lvlPeak = 0;
    if (n == 0) {
      Serial.println("[MIC] no audio reaching ESP-SR!");
    } else {
      uint32_t rms = (uint32_t)sqrt((double)ss / n);
      Serial.printf("[MIC] rms=%5lu peak=%5lu clip=%lu  %s\n", (unsigned long)rms, (unsigned long)peak, (unsigned long)clip,
                    clip > 50 ? "<- TOO LOUD: increase MIC_SHIFT" : "");
    }
  }
#endif
  delay(50);
}
