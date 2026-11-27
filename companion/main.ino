#include <Wire.h>
#include <U8g2lib.h>
#include "images/TEST/1.xbm"
#include "images/TEST/2.xbm"

// T-Beam Supreme OLED I2C pins
#define OLED_SDA 17
#define OLED_SCL 18

// Animation speed in milliseconds (e.g., 500 = 2 frames per second)
const unsigned long FRAME_DELAY = 500;

U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);

// Store both frames in an array so you can easily add more later
const unsigned char* frames[] = { _1_bits, _2_bits };
const int TOTAL_FRAMES = sizeof(frames) / sizeof(frames[0]);

int currentFrame = 0;
unsigned long lastFrameTime = 0;

void setup() {
  Wire.begin(OLED_SDA, OLED_SCL);
  u8g2.begin();
}

void loop() {
  unsigned long now = millis();

  // Non-blocking timer keeps the ESP32 responsive for LoRa/GPS tasks
  if (now - lastFrameTime >= FRAME_DELAY) {
    lastFrameTime = now;

    u8g2.clearBuffer();
    u8g2.drawXBMP(0, 0, _1_width, _1_height, frames[currentFrame]);
    u8g2.sendBuffer();

    // Advance to the next frame and wrap back to 0
    currentFrame = (currentFrame + 1) % TOTAL_FRAMES;
  }
}
