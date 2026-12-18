/*
 * ILI9341 TFT + XPT2046 touch test - ESP32-S3, Arduino core 3.x, library LovyanGFX
 * Same pins and settings as wheelchair_main.ino.
 *
 * Wiring:  TFT  VCC->3.3V GND->GND CS->10 RESET->8 DC->9 MOSI->11 SCK->12 LED->3.3V (MISO not needed)
 *          Touch T_CLK->12 T_DIN->11 T_DO->13 T_CS->7 (T_IRQ not connected)
 *
 * Serial Monitor 115200. What it does:
 *   1. Fills the screen RED, GREEN, BLUE, WHITE, BLACK (1 s each). Check what you SEE:
 *        - all colours correct        -> screen wiring OK
 *        - screen stays white / black -> check CS 10, DC 9, RST 8, SCK 12, MOSI 11, VCC
 *        - red and blue swapped       -> set cfg.rgb_order = true in the main code
 *        - colours inverted (negative)-> set cfg.invert = true in the main code
 *        - garbage / stripes          -> loose SCK 12 or MOSI 11 wire
 *   2. Draws a test pattern (border, text, 4 corner boxes) -> checks size and rotation.
 *   3. Touch: press the screen. It prints raw X/Y/pressure and draws a dot where you press.
 *      The Serial Monitor tells you if the touch controller answers (T_DO 13, T_CS 7).
 */

#define LGFX_USE_V1
#include <Arduino.h>
#include <LovyanGFX.hpp>

class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_ILI9341 _panel;
  lgfx::Bus_SPI       _bus;
  lgfx::Touch_XPT2046 _touch;
public:
  LGFX() {
    {
      auto cfg = _bus.config();
      cfg.spi_host = SPI2_HOST; cfg.spi_mode = 0;
      cfg.freq_write = 16000000; cfg.freq_read = 8000000;
      cfg.spi_3wire = false; cfg.use_lock = true; cfg.dma_channel = SPI_DMA_CH_AUTO;
      cfg.pin_sclk = 12; cfg.pin_mosi = 11; cfg.pin_miso = 13; cfg.pin_dc = 9;
      _bus.config(cfg);
      _panel.setBus(&_bus);
    }
    {
      auto cfg = _panel.config();
      cfg.pin_cs = 10; cfg.pin_rst = 8; cfg.pin_busy = -1;
      cfg.panel_width = 240; cfg.panel_height = 320;
      cfg.readable = false; cfg.invert = false; cfg.rgb_order = false;
      cfg.dlen_16bit = false; cfg.bus_shared = true;
      _panel.config(cfg);
    }
    {
      auto cfg = _touch.config();
      cfg.x_min = 300; cfg.x_max = 3900; cfg.y_min = 200; cfg.y_max = 3800;
      cfg.pin_int = -1; cfg.bus_shared = true; cfg.offset_rotation = 0;
      cfg.spi_host = SPI2_HOST; cfg.freq = 1000000;
      cfg.pin_sclk = 12; cfg.pin_mosi = 11; cfg.pin_miso = 13; cfg.pin_cs = 7;
      _touch.config(cfg);
      _panel.setTouch(&_touch);
    }
    setPanel(&_panel);
  }
};

LGFX tft;

static void fill(uint16_t c, const char *name) {
  Serial.printf("  screen should now be %s\n", name);
  tft.fillScreen(c);
  delay(1000);
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n=== TFT + touch test ===");
  Serial.println("Pins: SCK 12, MOSI 11, MISO/T_DO 13, DC 9, CS 10, RST 8, T_CS 7");

  if (!tft.init()) Serial.println("tft.init() FAILED - check wiring / LovyanGFX install");
  else             Serial.println("tft.init() OK (note: the ESP32 cannot read back the screen, so LOOK at it)");
  tft.setRotation(1);                               // landscape 320x240, same as main code

  Serial.println("Colour test:");
  fill(0xF800, "RED");
  fill(0x07E0, "GREEN");
  fill(0x001F, "BLUE");
  fill(0xFFFF, "WHITE");
  fill(0x0000, "BLACK");

  tft.drawRect(0, 0, tft.width(), tft.height(), 0xFFFF);
  tft.fillRect(0, 0, 20, 20, 0xF800);                               // top-left red
  tft.fillRect(tft.width() - 20, 0, 20, 20, 0x07E0);                // top-right green
  tft.fillRect(0, tft.height() - 20, 20, 20, 0x001F);               // bottom-left blue
  tft.fillRect(tft.width() - 20, tft.height() - 20, 20, 20, 0xFFE0); // bottom-right yellow
  tft.setFont(&fonts::Font2);
  tft.setTextColor(0xFFFF, 0x0000);
  tft.setTextDatum(lgfx::middle_center);
  tft.drawString("TFT TEST - touch the screen", tft.width() / 2, tft.height() / 2);
  Serial.printf("Pattern: %dx%d, white border, red box TOP-LEFT, green TOP-RIGHT,\n", tft.width(), tft.height());
  Serial.println("         blue BOTTOM-LEFT, yellow BOTTOM-RIGHT, text in the middle.");
  Serial.println("\nTouch test: press the screen with a finger or pen...\n");
}

void loop() {
  static uint32_t lastPrint = 0, lastDiag = 0, presses = 0;
  static int32_t lastRawX = -1, lastRawY = -1;
  static bool sameEveryTime = true;

  lgfx::touch_point_t raw;
  int n = tft.getTouchRaw(&raw, 1);                 // raw XPT2046 values (0..4095)
  if (n > 0 && millis() - lastPrint > 150) {
    lastPrint = millis();
    presses++;
    if (lastRawX >= 0 && (raw.x != lastRawX || raw.y != lastRawY)) sameEveryTime = false;
    lastRawX = raw.x; lastRawY = raw.y;

    int32_t x, y;
    if (tft.getTouch(&x, &y)) {                     // rough screen position (uncalibrated)
      tft.fillCircle(x, y, 3, 0x07FF);
      Serial.printf("[TOUCH] raw x=%4d y=%4d pressure=%4d -> screen ~(%3ld,%3ld)\n",
                    raw.x, raw.y, raw.size, (long)x, (long)y);
    } else {
      Serial.printf("[TOUCH] raw x=%4d y=%4d pressure=%4d\n", raw.x, raw.y, raw.size);
    }
  }

  if (millis() - lastDiag > 5000) {
    lastDiag = millis();
    if (presses == 0)
      Serial.println("[DIAG] no touch seen yet. If you ARE pressing: check T_DO->13, T_CS->7, T_CLK->12, T_DIN->11");
    else if (presses > 10 && sameEveryTime)
      Serial.println("[DIAG] touch values never change -> T_DO 13 stuck / T_CS 7 wrong");
    else
      Serial.println("[DIAG] touch controller answers - press the 4 corners, dots should follow your finger");
  }
  delay(10);
}
