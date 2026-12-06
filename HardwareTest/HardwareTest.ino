// SPDX-License-Identifier: GPL-2.0-or-later
// FallWatch - Copyright (C) 2026 TECHBUDDY-1270
//
// This program is free software; you can redistribute it and/or modify it
// under the terms of the GNU General Public License as published by the Free
// Software Foundation; either version 2 of the License, or (at your option)
// any later version. It is distributed WITHOUT ANY WARRANTY; see the file
// LICENSE for details.

// ============================================================================
//  FallWatch - HardwareTest
//  Flash this first. It checks each module and shows the result on the OLED
//  and the Serial Monitor (115200 baud).
//
//   - I2C scan   : expects 0x3C (OLED) and 0x68 (MPU-6050)
//   - MPU-6050   : live |a| in g (should read ~1.00 lying flat)
//   - GPS        : bytes received, satellites, fix
//   - SD card    : card size, map.bin present?
//   - Motor      : buzzes on every button press
// ============================================================================
#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <TinyGPS++.h>

// Same pins as FallWatch/config.h
#define PIN_SD_CS    D0
#define PIN_MOTOR    D1
#define PIN_BUTTON   D3
#define PIN_I2C_SDA  D4
#define PIN_I2C_SCL  D5
#define PIN_GPS_TX   D6
#define PIN_GPS_RX   D7
#define PIN_SPI_SCK  D8
#define PIN_SPI_MISO D9
#define PIN_SPI_MOSI D10

Adafruit_SSD1306 display(128, 64, &Wire, -1, 100000, 100000);
HardwareSerial GPSSerial(1);
TinyGPSPlus gps;

bool oledOk = false, mpuOk = false, sdOk = false, mapOk = false;
uint8_t whoAmI = 0;
unsigned long cardMB = 0;
uint32_t gpsBytes = 0;
int i2cCount = 0;
uint8_t i2cAddr[8];

bool mpuWrite(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(0x68); Wire.write(reg); Wire.write(v); return Wire.endTransmission() == 0;
}

float readAccMag() {
  Wire.beginTransmission(0x68);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom(0x68, 6) != 6) return -1;
  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();
  float x = ax / 4096.0f, y = ay / 4096.0f, z = az / 4096.0f;   // +-8 g
  return sqrtf(x * x + y * y + z * z);
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n=== FallWatch hardware test ===");

  pinMode(PIN_MOTOR, OUTPUT);
  digitalWrite(PIN_MOTOR, LOW);
  pinMode(PIN_BUTTON, INPUT_PULLUP);

  // ---- I2C scan
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(100000);
  Wire.setTimeOut(30);
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf("I2C device at 0x%02X\n", a);
      if (i2cCount < 8) i2cAddr[i2cCount++] = a;
    }
  }
  if (i2cCount == 0) Serial.println("No I2C devices! Check SDA=D4, SCL=D5, 3V3, GND");

  // ---- OLED
  Wire.beginTransmission(0x3C);
  oledOk = Wire.endTransmission() == 0 && display.begin(SSD1306_SWITCHCAPVCC, 0x3C, true, false);
  Serial.printf("OLED: %s\n", oledOk ? "OK" : "FAILED (try address 0x3D)");

  // ---- MPU-6050
  Wire.beginTransmission(0x68); Wire.write(0x75); Wire.endTransmission(false);
  if (Wire.requestFrom(0x68, 1) == 1) whoAmI = Wire.read();
  mpuOk = (whoAmI != 0 && whoAmI != 0xFF);
  if (mpuOk) {
    mpuOk = mpuWrite(0x6B, 0x01) && mpuWrite(0x1C, 0x10); // wake, +/-8 g
  }
  Serial.printf("MPU-6050: %s WHO_AM_I=0x%02X (0x68 genuine, 0x70/0x72/0x98 clones are fine)\n",
                mpuOk ? "OK" : "FAILED", whoAmI);

  // ---- GPS
  GPSSerial.begin(9600, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);

  // ---- SD
  SPI.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_SD_CS);
  sdOk = SD.begin(PIN_SD_CS, SPI, 4000000);
  if (sdOk) {
    cardMB = (unsigned long)(SD.cardSize() / (1024 * 1024));
    mapOk = SD.exists("/map.bin");
    File f = SD.open("/hwtest.txt", FILE_WRITE);
    bool writeOk = f && f.println("FallWatch SD write test");
    if (f) f.close();
    Serial.printf("SD: OK, %lu MB, write %s, map.bin %s\n", cardMB, writeOk ? "ok" : "FAILED",
                  mapOk ? "found" : "missing");
  } else {
    Serial.println("SD: FAILED - card inserted? FAT32? native 3.3V SD breakout powered correctly?");
  }

  // ---- Motor
  Serial.println("Motor: buzzing once now, then on every button press");
  digitalWrite(PIN_MOTOR, HIGH); delay(300); digitalWrite(PIN_MOTOR, LOW);
}

void loop() {
  while (GPSSerial.available()) {
    char c = GPSSerial.read();
    gps.encode(c);
    gpsBytes++;
  }

  bool pressed = digitalRead(PIN_BUTTON) == LOW;
  digitalWrite(PIN_MOTOR, pressed ? HIGH : LOW);

  static uint32_t last = 0;
  if (millis() - last < 250) return;
  last = millis();

  float acc = mpuOk ? readAccMag() : -1;
  if (acc < 0) Serial.println("MPU read failure");

  Serial.printf("acc=%.2fg  gps bytes=%lu sats=%d fix=%s  button=%s\n", acc, (unsigned long)gpsBytes,
                (int)gps.satellites.value(), gps.location.isValid() ? "yes" : "no",
                pressed ? "DOWN" : "up");

  if (!oledOk) return;
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.print("I2C:");
  for (int i = 0; i < i2cCount; i++) display.printf(" %02X", i2cAddr[i]);
  display.setCursor(0, 11);
  display.printf("MPU %s |a|=%.2fg", mpuOk && acc >= 0 ? "ok" : "ERR", acc);
  display.setCursor(0, 22);
  if (gpsBytes == 0) display.print("GPS: no data (TX/RX?)");
  else display.printf("GPS %dsat %s", (int)gps.satellites.value(), gps.location.isValid() ? "FIX" : "no fix");
  display.setCursor(0, 33);
  if (gps.location.isValid()) display.printf("%.5f,%.5f", gps.location.lat(), gps.location.lng());
  else display.printf("bytes %lu", (unsigned long)gpsBytes);
  display.setCursor(0, 44);
  if (sdOk) display.printf("SD %luMB map:%s", cardMB, mapOk ? "yes" : "no");
  else display.print("SD: FAILED");
  display.setCursor(0, 55);
  display.print(pressed ? "Button DOWN - buzz" : "Press button = buzz");
  display.display();
}
