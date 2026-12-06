// SPDX-License-Identifier: GPL-2.0-or-later
// FallWatch - Copyright (C) 2026 TECHBUDDY-1270
//
// This program is free software; you can redistribute it and/or modify it
// under the terms of the GNU General Public License as published by the Free
// Software Foundation; either version 2 of the License, or (at your option)
// any later version. It is distributed WITHOUT ANY WARRANTY; see the file
// LICENSE for details.

// ============================================================================
//  FallWatch - fall-detecting navigation watch (breadboard prototype)
//
//  Hardware : Seeed XIAO ESP32-S3, NEO-6M GPS, MPU-6050, SSD1306 128x64 OLED,
//             micro SD module, coin vibration motor, 3.7 V LiPo, 1 push button
//  Libraries: Adafruit SSD1306, Adafruit GFX, TinyGPSPlus (Mikal Hart)
//             SD / SPI / Wire / FS come with the ESP32 core.
//  Board    : Tools > Board > esp32 > XIAO_ESP32S3
//             Tools > PSRAM > "OPI PSRAM"   (needed for larger maps)
//
//  Button   : short press  -> next screen (Map / Home arrow / Status)
//             hold 0.8 s   -> zoom (Map screen)
//             hold 3 s     -> set home to current position (Status screen)
//             any press    -> cancel a fall alarm during the countdown
//             hold 3 s     -> clear an active alarm
// ============================================================================
#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <TinyGPS++.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>

#include "config.h"
#include "helpers.h"
#include "fall_detector.h"
#include "osm_map.h"

// ---------------------------------------------------------------------------
//  Objects
// ---------------------------------------------------------------------------
Adafruit_SSD1306 display(128, 64, &Wire, -1, I2C_CLOCK_HZ, I2C_CLOCK_HZ);
HardwareSerial   GPSSerial(1);
TinyGPSPlus      gps;
Mpu6050          imu;
FallDetector     fall;
OsmMap           osm;
LocalProjection  proj;
Button           button;
Vibration        vib;
Breadcrumbs<CRUMB_COUNT> crumbs;

// ---------------------------------------------------------------------------
//  State
// ---------------------------------------------------------------------------
bool oledOk = false, imuOk = false, sdOk = false;

// screens
const uint8_t SCR_MAP = 0, SCR_NAV = 1, SCR_STATUS = 2, SCR_COUNT = 3;
uint8_t screen = SCR_NAV;
const float ZOOMS[] = {2, 4, 8, 16, 32};          // metres per pixel
const uint8_t ZOOM_COUNT = sizeof(ZOOMS) / sizeof(ZOOMS[0]);
uint8_t zoomIdx = 1;

// alert
const uint8_t AL_NONE = 0, AL_COUNTDOWN = 1, AL_ACTIVE = 2;
uint8_t alertState = AL_NONE;
uint32_t alertStart = 0, lastAlertBuzz = 0;
double alertLat = 0, alertLon = 0;
bool alertFix = false;
FallDetector alertDiagnostics;

// position
bool haveFix = false, headingValid = false;
double curLat = 0, curLon = 0;
float posX = 0, posY = 0, headingDeg = 0, speedKmph = 0;

// home + navigation
bool homeSet = false, routeMode = false;
double homeLat = 0, homeLon = 0;
int32_t nearNode = -1, targetNode = -1;
float nearDist = 0, remainM = 0, bearingDeg = 0, targetX = 0, targetY = 0;
bool goToRoad = false;

// timing
uint32_t lastDraw = 0, lastNav = 0, lastTrackLog = 0;
uint32_t imuErrors = 0;
bool ignoreUntilRelease = false;
ImuSample lastSample{};
// Only the acquisition task owns the MPU and live detector. Queue copies
// isolate the UI from concurrent writes. The mutex protects all I2C transfers.
struct ImuReport {
  ImuSample sample;
  FallDetector detector;
  uint32_t errors, receivedAt;
  bool healthy;
};
SemaphoreHandle_t i2cMutex = nullptr;
QueueHandle_t imuReports = nullptr, fallEvents = nullptr;
uint32_t lastImuReport = 0;

void imuTask(void*) {
  ImuReport report{};
  bool ready = false, clockValid = false;
  uint32_t sampleAt = 0, lastGood = 0, retryAt = 0;
  for (;;) {
    if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
      uint32_t now = millis();
      if (!ready && (int32_t)(now - retryAt) >= 0) {
        ready = imu.begin(Wire, MPU_ADDR);
        retryAt = millis() + IMU_RETRY_MS;
        lastGood = millis();
        clockValid = false;
        report.detector = FallDetector{};
        if (!ready) ++report.errors;
      }
      if (ready) {
        int n = imu.packets();
        bool ok = n >= 0;
        if (n > 0 && !clockValid) {
          sampleAt = now - uint32_t(n) * IMU_SAMPLE_MS;
          clockValid = true;
        }
        for (int i = 0; i < n && ok; ++i) {
          ok = imu.readFifo(report.sample);
          if (!ok) break;
          sampleAt += IMU_SAMPLE_MS;
          lastGood = millis();
          if (report.detector.update(report.sample, sampleAt)) {
            if (xQueueSend(fallEvents, &report.detector, 0) != pdTRUE)
              ++report.errors;
          }
        }
        if (!ok || millis() - lastGood > IMU_STALE_MS) {
          ++report.errors;
          ready = false;
          retryAt = millis() + IMU_RETRY_MS;
          clockValid = false;
          report.detector = FallDetector{};
          Serial.println("IMU stream lost; retrying");
        }
      }
      xSemaphoreGive(i2cMutex);
    }
    report.healthy = ready && clockValid && millis() - lastGood <= IMU_STALE_MS;
    report.receivedAt = lastGood;
    xQueueOverwrite(imuReports, &report);
    vTaskDelay(pdMS_TO_TICKS(IMU_SAMPLE_MS));
  }
}


// ============================================================================
//  Setup
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\nFallWatch starting");

  button.begin(PIN_BUTTON);
  vib.begin(PIN_MOTOR);


  // I2C: OLED + MPU-6050
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(I2C_CLOCK_HZ);

  Wire.setTimeOut(30);
  Wire.beginTransmission(OLED_ADDR);
  oledOk = Wire.endTransmission() == 0 && display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR, true, false);
  if (oledOk) {
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(2);
    display.setCursor(10, 8);
    display.print("FallWatch");
    display.setTextSize(1);
    display.setCursor(10, 40);
    display.print("starting...");
    display.display();
  } else {
    Serial.println("OLED not found - check SDA/SCL and address");
  }

  i2cMutex = xSemaphoreCreateMutex();
  imuReports = xQueueCreate(1, sizeof(ImuReport));
  fallEvents = xQueueCreate(4, sizeof(FallDetector));
  if (!i2cMutex || !imuReports || !fallEvents ||
      xTaskCreatePinnedToCore(imuTask, "imu", 4096, nullptr, 3, nullptr, 0) != pdPASS) {
    Serial.println("IMU task creation failed; fall detection unavailable");
  }

  // GPS on UART1
  GPSSerial.begin(GPS_BAUD, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);

  // SD on SPI
  SPI.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_SD_CS);
  sdOk = SD.begin(PIN_SD_CS, SPI, SD_SPI_HZ);
  Serial.printf("SD card: %s\n", sdOk ? "OK" : "FAILED");

  if (sdOk) {
    if (osm.load(SD, MAP_FILE)) {
      proj.set(osm.originLat(), osm.originLon());
      homeLat = osm.originLat();
      homeLon = osm.originLon();
      homeSet = true;
      Serial.printf("Map: %u nodes, %u ways, home %.6f,%.6f\n",
                    osm.hdr.nodeCount, osm.hdr.wayCount, homeLat, homeLon);
    } else {
      Serial.printf("Map not loaded: %s\n", osm.error.c_str());
    }
    loadHomeFile();
  }
  updateRouteMode();
  if (homeSet && !proj.valid) proj.set(homeLat, homeLon);

  vib.pulse(80);

}

// ============================================================================
//  Loop
// ============================================================================
void loop() {
  uint32_t now = millis();

  // 1. GPS
  while (GPSSerial.available()) gps.encode(GPSSerial.read());
  if (gps.location.isUpdated()) onGpsUpdate();
  if (haveFix && gps.location.age() > 5000) { haveFix = false; headingValid = false; }

  // 2. Read task reports and deliver confirmed events on the UI thread.
  ImuReport report;
  if (imuReports && xQueueReceive(imuReports, &report, 0) == pdTRUE) {
    lastSample = report.sample;
    fall = report.detector;
    imuErrors = report.errors;
    lastImuReport = report.receivedAt;
    imuOk = report.healthy;
    if (DEBUG_IMU) Serial.printf("acc:%.2f gyro:%.2f\n", lastSample.accMag, lastSample.gyroMag);
  }
  if (now - lastImuReport > IMU_STALE_MS && (int32_t)(now - lastImuReport) > 0) imuOk = false;
  FallDetector event;
  while (fallEvents && xQueueReceive(fallEvents, &event, 0) == pdTRUE) {
    if (alertState == AL_NONE) {
      alertDiagnostics = event;
      startAlert(millis());
    }
  }
  now = millis();

  // 3. Button
  handleButton(button.poll(now), now);

  // 4. Alert handling, motor
  updateAlert(now);
  vib.update(now);

  // 5. Navigation (1 Hz)
  if (now - lastNav >= 1000) { lastNav = now; updateNavigation(); }

  // 6. Track log
  if (TRACK_LOG_ENABLED && sdOk && haveFix && now - lastTrackLog >= TRACK_LOG_EVERY_MS) {
    lastTrackLog = now;
    logTrack();
  }

  // 7. Display (5 Hz)
  if (oledOk && now - lastDraw >= 200) { lastDraw = now; drawScreen(now); }
}

// ============================================================================
//  GPS
// ============================================================================
void onGpsUpdate() {
  if (!gps.location.isValid() || gps.location.age() > 5000) return;
  if (!isfinite(gps.location.lat()) || !isfinite(gps.location.lng()) ||
      fabs(gps.location.lat()) > 90 || fabs(gps.location.lng()) > 180) return;
  haveFix = true;
  curLat = gps.location.lat();
  curLon = gps.location.lng();
  if (!proj.valid) proj.set(curLat, curLon);      // no map and no home yet
  proj.toXY(curLat, curLon, posX, posY);

  speedKmph = gps.speed.isValid() && gps.speed.age() <= 5000 ? gps.speed.kmph() : 0;
  if (gps.course.isValid() && gps.course.age() <= 5000 && speedKmph >= HEADING_MIN_KMPH) {
    headingDeg = gps.course.deg();
    headingValid = true;
  } else {
    headingValid = false;
  }
  crumbs.add(posX, posY, CRUMB_SPACING_M);
}

// ============================================================================
//  Home
// ============================================================================
void loadHomeFile() {
  File f = SD.open(HOME_FILE, FILE_READ);
  if (!f) return;
  String line = f.readStringUntil('\n');
  f.close();
  int comma = line.indexOf(',');
  if (comma < 0) return;
  String latText = line.substring(0, comma), lonText = line.substring(comma + 1);
  latText.trim(); lonText.trim();
  char *endLat, *endLon;
  const char *lp = latText.c_str(), *op = lonText.c_str();
  double la = strtod(lp, &endLat), lo = strtod(op, &endLon);
  if (endLat == lp || endLon == op || *endLat || *endLon ||
      !isfinite(la) || !isfinite(lo) || fabs(la) > 90 || fabs(lo) > 180) return;
  homeLat = la; homeLon = lo; homeSet = true;
  Serial.printf("Home from %s: %.6f,%.6f\n", HOME_FILE, homeLat, homeLon);
}

void saveHomeHere() {
  if (!haveFix) { vib.pulse(60, 3, 80); return; }
  homeLat = curLat; homeLon = curLon; homeSet = true;
  if (!proj.valid) proj.set(homeLat, homeLon);
  if (sdOk) {
    File f = SD.open(HOME_FILE, FILE_WRITE);
    if (f) { f.printf("%.7f,%.7f\n", homeLat, homeLon); f.close(); }
  }
  updateRouteMode();
  vib.pulse(200, 2, 150);
}

// Road routing only works for the home the map was built for.
void updateRouteMode() {
  routeMode = false;
  if (!osm.loaded || !homeSet) return;
  double d = TinyGPSPlus::distanceBetween(homeLat, homeLon, osm.originLat(), osm.originLon());
  routeMode = d <= HOME_MATCH_M;
  if (!routeMode) Serial.println("Home differs from map home: using direct arrow");
}

// ============================================================================
//  Navigation
// ============================================================================
void updateNavigation() {
  if (!haveFix || !homeSet || !proj.valid) { targetNode = -1; return; }
  float hx, hy;
  proj.toXY(homeLat, homeLon, hx, hy);
  goToRoad = false;
  nearNode = -1;

  if (routeMode) {
    nearNode = osm.nearestRoutable(posX, posY, &nearDist);
    if (nearNode >= 0) {
      remainM = nearDist + osm.nodes[nearNode].dist;
      if (nearDist > OFF_ROAD_M) { targetNode = nearNode; goToRoad = true; }
      else targetNode = osm.lookahead(nearNode, ROUTE_LOOKAHEAD_M);
      targetX = osm.nodes[targetNode].x;
      targetY = osm.nodes[targetNode].y;
      // Very close to home: point straight at it
      if (remainM < ROUTE_LOOKAHEAD_M) { targetX = hx; targetY = hy; }
    } else {
      targetNode = -1;
    }
  }
  if (!routeMode || nearNode < 0) {
    targetX = hx; targetY = hy;
    remainM = sqrtf((hx - posX) * (hx - posX) + (hy - posY) * (hy - posY));
    targetNode = -1;
  }
  bearingDeg = wrap360(atan2f(targetX - posX, targetY - posY) * RAD_TO_DEG);
}

// ============================================================================
//  Fall alert
// ============================================================================
void startAlert(uint32_t now) {
  alertState = AL_COUNTDOWN;
  alertStart = now;
  lastAlertBuzz = 0;
  alertFix = haveFix && gps.location.isValid() && gps.location.age() <= 5000;
  alertLat = alertFix ? curLat : NAN; alertLon = alertFix ? curLon : NAN;
  Serial.printf("FALL? peak=%.1fg still=%.0f%% angle=%.0f freefall=%d\n",
                alertDiagnostics.lastPeakG, alertDiagnostics.lastStillFrac * 100, alertDiagnostics.lastAngleDeg, alertDiagnostics.lastHadFreefall);
  logFall("detected");
}

void updateAlert(uint32_t now) {
  if (alertState == AL_COUNTDOWN) {
    if (now - lastAlertBuzz >= 1000) { lastAlertBuzz = now; vib.pulse(250); }
    if (now - alertStart >= FALL_CANCEL_SECONDS * 1000UL) {
      alertState = AL_ACTIVE;
      logFall("ALARM");
      // TODO next step: send an SMS / phone notification over BLE or Wi-Fi here
    }
  } else if (alertState == AL_ACTIVE) {
    if (now - lastAlertBuzz >= 1700) { lastAlertBuzz = now; vib.pulse(500, 2, 250); }
  }
}

void handleButton(uint8_t ev, uint32_t now) {
  if (ignoreUntilRelease) { if (!button.isDown()) ignoreUntilRelease = false; return; }
  if (ev == Button::NONE) return;

  if (alertState == AL_COUNTDOWN) {                 // any press cancels
    alertState = AL_NONE; vib.stop(); vib.pulse(60, 2, 100);
    ignoreUntilRelease = true;
    logFall("cancelled");
    return;
  }
  if (alertState == AL_ACTIVE) {                    // hold 3 s to clear
    if (ev == Button::VERY_LONG) { alertState = AL_NONE; vib.stop(); ignoreUntilRelease = true; logFall("cleared"); }
    return;
  }

  if (ev == Button::SHORT) {
    screen = (screen + 1) % SCR_COUNT;
    vib.pulse(25);
  } else if (ev == Button::LONG && screen == SCR_MAP) {
    zoomIdx = (zoomIdx + 1) % ZOOM_COUNT;
    vib.pulse(25);
  } else if (ev == Button::VERY_LONG && screen == SCR_STATUS) {
    saveHomeHere();
  }
}

// ============================================================================
//  SD logging
// ============================================================================
void appendLine(const char* path, const char* header, const char* line) {
  if (!sdOk) return;
  bool isNew = !SD.exists(path);
  File f = SD.open(path, FILE_APPEND);
  if (!f) return;
  if (isNew) f.println(header);
  f.println(line);
  f.close();
}

void utcStamp(char* buf, size_t len) {
  if (gps.date.isValid() && gps.time.isValid())
    snprintf(buf, len, "%04d-%02d-%02d,%02d:%02d:%02d", gps.date.year(), gps.date.month(),
             gps.date.day(), gps.time.hour(), gps.time.minute(), gps.time.second());
  else
    snprintf(buf, len, "-,uptime %lus", (unsigned long)(millis() / 1000));
}

void logFall(const char* status) {
  char ts[32], line[160];
  utcStamp(ts, sizeof(ts));
  snprintf(line, sizeof(line), "%s,%.7f,%.7f,%d,%.2f,%.2f,%.0f,%s",
           ts, alertLat, alertLon, alertFix ? 1 : 0,
           alertDiagnostics.lastPeakG, alertDiagnostics.lastStillFrac, alertDiagnostics.lastAngleDeg, status);
  appendLine(FALL_LOG_FILE, "date_utc,time_utc,lat,lon,fix,peak_g,still_frac,angle_deg,status", line);
}

void logTrack() {
  char ts[32], line[120];
  utcStamp(ts, sizeof(ts));
  snprintf(line, sizeof(line), "%s,%.7f,%.7f,%.1f,%d",
           ts, curLat, curLon, speedKmph, (int)gps.satellites.value());
  appendLine(TRACK_LOG_FILE, "date_utc,time_utc,lat,lon,kmph,sats", line);
}

// ============================================================================
//  Drawing
// ============================================================================
void drawScreen(uint32_t now) {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);

  if (alertState != AL_NONE)      drawAlert(now);
  else if (!imuOk) {
    display.setCursor(0, 4); display.println("IMU FAULT");
    display.println("Fall detection off");
    display.printf("Errors: %lu", (unsigned long)imuErrors);
    display.setCursor(0, 45); display.println("Check sensor/wiring");
  }
  else if (screen == SCR_MAP)     drawMap();
  else if (screen == SCR_NAV)     drawNav();
  else                            drawStatus(now);

  // progress bar while holding the button (useful for "hold 3 s")
  uint32_t held = button.heldMs(now);
  if (held > 300) display.fillRect(0, 63, (int)min<uint32_t>(128, held * 128 / 3000), 1, SSD1306_WHITE);

  if (i2cMutex && xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
    display.display();
    xSemaphoreGive(i2cMutex);
  } else if (!i2cMutex) display.display();
}

// Arrow centred on (cx,cy) pointing at angle deg (0 = up, clockwise)
void drawArrow(int cx, int cy, int r, float deg) {
  float a = deg * DEG_TO_RAD;
  auto pt = [&](float ang, float rad, int& x, int& y) {
    x = cx + (int)lroundf(rad * sinf(ang));
    y = cy - (int)lroundf(rad * cosf(ang));
  };
  int tx, ty, lx, ly, rx, ry, nx, ny;
  pt(a, r, tx, ty);
  pt(a + 2.5f, r * 0.85f, lx, ly);
  pt(a - 2.5f, r * 0.85f, rx, ry);
  pt(a + PI, r * 0.25f, nx, ny);
  display.fillTriangle(tx, ty, lx, ly, nx, ny, SSD1306_WHITE);
  display.fillTriangle(tx, ty, nx, ny, rx, ry, SSD1306_WHITE);
}

void drawHouse(int x, int y) {
  display.fillTriangle(x - 4, y - 1, x + 4, y - 1, x, y - 5, SSD1306_WHITE);
  display.drawRect(x - 3, y - 1, 7, 5, SSD1306_WHITE);
}

// ---- Map screen -----------------------------------------------------------
const int MAP_W = 128, MAP_H = 56, MAP_CX = 64, MAP_CY = 28;
float mScale = 4, mCos = 1, mSin = 0, mCx = 0, mCy = 0;

void toScreen(float x, float y, float& sx, float& sy) {
  float dx = x - mCx, dy = y - mCy;
  sx = MAP_CX + (dx * mCos - dy * mSin) / mScale;
  sy = MAP_CY - (dx * mSin + dy * mCos) / mScale;
}

void mapLine(float x1, float y1, float x2, float y2, int thick) {
  float ax, ay, bx, by;
  toScreen(x1, y1, ax, ay);
  toScreen(x2, y2, bx, by);
  if (!clipLine(ax, ay, bx, by, 0, 0, MAP_W - 1, MAP_H - 1)) return;
  int a0 = lroundf(ax), a1 = lroundf(ay), b0 = lroundf(bx), b1 = lroundf(by);
  display.drawLine(a0, a1, b0, b1, SSD1306_WHITE);
  if (thick >= 2) display.drawLine(a0 + 1, a1, b0 + 1, b1, SSD1306_WHITE);
  if (thick >= 3) display.drawLine(a0, a1 + 1, b0, b1 + 1, SSD1306_WHITE);
}

void drawMap() {
  mScale = ZOOMS[zoomIdx];
  float h = headingValid ? headingDeg * DEG_TO_RAD : 0;
  mCos = cosf(h); mSin = sinf(h);
  if (haveFix) { mCx = posX; mCy = posY; }
  else if (homeSet && proj.valid) { proj.toXY(homeLat, homeLon, mCx, mCy); }

  // roads
  if (osm.loaded) {
    float r = mScale * 80;                          // view radius in metres
    for (uint32_t w = 0; w < osm.hdr.wayCount; w++) {
      const MapWay& way = osm.ways[w];
      if (way.maxX < mCx - r || way.minX > mCx + r || way.maxY < mCy - r || way.minY > mCy + r) continue;
      if (way.type == ROAD_PATH && mScale > 8) continue;
      int thick = (way.type == ROAD_MAJOR && mScale <= 8) ? 2 : 1;
      for (uint16_t i = 1; i < way.n; i++) {
        const MapNode& a = osm.nodes[osm.refs[way.first + i - 1]];
        const MapNode& b = osm.nodes[osm.refs[way.first + i]];
        mapLine(a.x, a.y, b.x, b.y, thick);
      }
    }
  }

  // breadcrumbs
  for (int i = 0; i < crumbs.count(); i++) {
    float x, y, sx, sy;
    crumbs.get(i, x, y);
    toScreen(x, y, sx, sy);
    if (sx >= 0 && sx < MAP_W && sy >= 0 && sy < MAP_H) display.drawPixel((int)sx, (int)sy, SSD1306_WHITE);
  }

  // route home / direct line
  if (haveFix && homeSet) {
    if (routeMode && nearNode >= 0) {
      int32_t cur = nearNode;
      mapLine(posX, posY, osm.nodes[cur].x, osm.nodes[cur].y, 3);
      for (int guard = 0; guard < 20000 && osm.nodes[cur].parent >= 0; guard++) {
        int32_t p = osm.nodes[cur].parent;
        mapLine(osm.nodes[cur].x, osm.nodes[cur].y, osm.nodes[p].x, osm.nodes[p].y, 3);
        cur = p;
      }
    } else {
      float hx, hy, ax, ay, bx, by;
      proj.toXY(homeLat, homeLon, hx, hy);
      toScreen(posX, posY, ax, ay);
      toScreen(hx, hy, bx, by);
      if (clipLine(ax, ay, bx, by, 0, 0, MAP_W - 1, MAP_H - 1)) {
        float len = sqrtf((bx - ax) * (bx - ax) + (by - ay) * (by - ay));
        for (float t = 0; t <= len; t += 4)
          display.drawPixel((int)(ax + (bx - ax) * t / max(len, 1.0f)),
                            (int)(ay + (by - ay) * t / max(len, 1.0f)), SSD1306_WHITE);
      }
    }
  }

  // home marker
  if (homeSet && proj.valid) {
    float hx, hy, sx, sy;
    proj.toXY(homeLat, homeLon, hx, hy);
    toScreen(hx, hy, sx, sy);
    if (sx > 4 && sx < MAP_W - 4 && sy > 5 && sy < MAP_H - 4) drawHouse((int)sx, (int)sy);
  }

  // me
  if (haveFix) {
    display.fillCircle(MAP_CX, MAP_CY, 4, SSD1306_BLACK);
    if (headingValid) display.fillTriangle(MAP_CX, MAP_CY - 4, MAP_CX - 3, MAP_CY + 3, MAP_CX + 3, MAP_CY + 3, SSD1306_WHITE);
    else { display.drawCircle(MAP_CX, MAP_CY, 3, SSD1306_WHITE); display.drawPixel(MAP_CX, MAP_CY, SSD1306_WHITE); }
  }

  // north indicator
  display.fillRect(0, 0, 13, 13, SSD1306_BLACK);
  display.drawLine(6, 6, 6 + (int)lroundf(-mSin * 5), 6 - (int)lroundf(mCos * 5), SSD1306_WHITE);
  display.setCursor(8, 0);
  display.print("N");

  // bottom bar
  display.fillRect(0, MAP_H, 128, 8, SSD1306_BLACK);
  display.drawFastHLine(0, MAP_H, 128, SSD1306_WHITE);
  display.setCursor(0, MAP_H + 1);
  char d[16];
  if (!haveFix) {
    display.printf("No fix  %d sats", (int)gps.satellites.value());
  } else if (homeSet) {
    formatDistance(remainM, d, sizeof(d));
    display.printf("Home %s", d);
  } else {
    display.print("Home not set");
  }
  display.setCursor(92, MAP_H + 1);
  display.printf("%dm/p", (int)mScale);
  if (!osm.loaded) { display.setCursor(18, 0); display.print("(no map)"); }
}

// ---- Home arrow screen ----------------------------------------------------
void drawNav() {
  char d[16];
  if (!homeSet) {
    display.setCursor(0, 10); display.println("Home not set.");
    display.println();
    display.println("Put map.bin on SD, or");
    display.println("go home, open Status");
    display.println("and hold button 3s.");
    return;
  }
  if (!haveFix) {
    display.drawCircle(32, 32, 26, SSD1306_WHITE);
    display.setCursor(20, 28); display.print("GPS..");
    display.setCursor(68, 10); display.print("Waiting");
    display.setCursor(68, 20); display.print("for fix");
    display.setCursor(68, 40); display.printf("Sats: %d", (int)gps.satellites.value());
    return;
  }
  if (remainM < 25) {
    drawHouse(32, 34);
    display.setTextSize(2);
    display.setCursor(64, 18); display.print("HOME");
    display.setTextSize(1);
    return;
  }

  float rel = headingValid ? wrap360(bearingDeg - headingDeg) : bearingDeg;
  display.drawCircle(32, 32, 30, SSD1306_WHITE);
  drawArrow(32, 32, 24, rel);
  if (!headingValid) {                               // mark north on the ring
    display.fillRect(29, 0, 7, 9, SSD1306_BLACK);
    display.setCursor(30, 1); display.print("N");
  }

  formatDistance(remainM, d, sizeof(d));
  display.setTextSize(strlen(d) <= 5 ? 2 : 1);
  display.setCursor(66, 4);
  display.print(d);
  display.setTextSize(1);
  display.setCursor(66, 24); display.print("to home");
  display.setCursor(66, 34);
  display.print(goToRoad ? "go to road" : (routeMode ? "by road" : "direct"));
  display.setCursor(66, 44);
  display.print(headingValid ? "up = ahead" : "up = north");
  display.setCursor(66, 54);
  display.printf("%.0fkm/h %ds", speedKmph, (int)gps.satellites.value());
}

// ---- Status screen ---------------------------------------------------------
void drawStatus(uint32_t now) {
  if (gps.time.isValid()) {
    int mins = gps.time.hour() * 60 + gps.time.minute() + TZ_OFFSET_MIN;
    mins = ((mins % 1440) + 1440) % 1440;
    display.setTextSize(2);
    display.setCursor(0, 0);
    display.printf("%02d:%02d", mins / 60, mins % 60);
    display.setTextSize(1);
    display.printf(":%02d", gps.time.second());
  } else {
    display.setTextSize(2); display.setCursor(0, 0); display.print("--:--"); display.setTextSize(1);
  }
  display.setCursor(0, 18);
  display.printf("GPS %s %ds hdop%.1f", haveFix ? "fix" : "---", (int)gps.satellites.value(),
                 gps.hdop.isValid() ? gps.hdop.hdop() : 99.9);
  display.setCursor(0, 27);
  display.printf("IMU %s |a|=%.2fg", imuOk ? "ok" : "ERR", lastSample.accMag);
  display.setCursor(0, 36);
  if (osm.loaded) display.printf("Map %lu nodes", (unsigned long)osm.hdr.nodeCount);
  else display.printf("SD %s map: %s", sdOk ? "ok" : "ERR", sdOk ? "none" : "-");
  display.setCursor(0, 45);
  display.printf("Falls: %lu checked", (unsigned long)fall.eventCount);
  display.setCursor(0, 54);
  display.print("Hold 3s: set home");
}

// ---- Alert screens ---------------------------------------------------------
void drawAlert(uint32_t now) {
  bool blink = (now / 400) % 2;
  if (alertState == AL_COUNTDOWN) {
    int left = FALL_CANCEL_SECONDS - (int)((now - alertStart) / 1000);
    if (left < 0) left = 0;
    if (blink) display.fillRect(0, 0, 128, 20, SSD1306_WHITE);
    display.setTextColor(blink ? SSD1306_BLACK : SSD1306_WHITE);
    display.setTextSize(2);
    display.setCursor(4, 3); display.print("FALL?");
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(80, 26); display.printf("%2d", left);
    display.setTextSize(1);
    display.setCursor(0, 28); display.print("Are you OK?");
    display.setCursor(0, 44); display.print("Press button");
    display.setCursor(0, 53); display.print("to cancel alarm");
  } else {
    if (blink) display.fillRect(0, 0, 128, 20, SSD1306_WHITE);
    display.setTextColor(blink ? SSD1306_BLACK : SSD1306_WHITE);
    display.setTextSize(2);
    display.setCursor(4, 3); display.print("HELP!");
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(0, 24); display.print("Fall detected at:");
    display.setCursor(0, 34);
    if (alertFix) {
      display.printf("%.6f", alertLat);
      display.setCursor(0, 44); display.printf("%.6f", alertLon);
    } else display.print("No valid GPS fix");
    display.setCursor(0, 55); display.print("Hold 3s to clear");
  }
}
