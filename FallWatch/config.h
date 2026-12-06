// SPDX-License-Identifier: GPL-2.0-or-later
// FallWatch - Copyright (C) 2026 TECHBUDDY-1270
//
// This program is free software; you can redistribute it and/or modify it
// under the terms of the GNU General Public License as published by the Free
// Software Foundation; either version 2 of the License, or (at your option)
// any later version. It is distributed WITHOUT ANY WARRANTY; see the file
// LICENSE for details.

// ============================================================================
//  FallWatch - configuration
//  Board: Seeed Studio XIAO ESP32-S3  (Arduino core "esp32" by Espressif)
// ============================================================================
#pragma once
#include <Arduino.h>

// ---------------------------------------------------------------------------
//  Pin map (see README.md and docs/schematic.svg)
// ---------------------------------------------------------------------------
#define PIN_SD_CS      D0    // GPIO1  -> SD module CS
#define PIN_MOTOR      D1    // GPIO2  -> 100 ohm resistor -> MOSFET gate
#define PIN_BUTTON     D3    // GPIO4  -> push button -> GND (internal pull-up)
// D2/GPIO3 is a strapping pin; leave it and MPU INT disconnected.
#define PIN_I2C_SDA    D4    // GPIO5  <-> OLED SDA + MPU-6050 SDA
#define PIN_I2C_SCL    D5    // GPIO6  -> OLED SCL + MPU-6050 SCL
#define PIN_GPS_TX     D6    // GPIO43 (XIAO TX) -> GPS RX
#define PIN_GPS_RX     D7    // GPIO44 (XIAO RX) <- GPS TX
#define PIN_SPI_SCK    D8    // GPIO7  -> SD SCK
#define PIN_SPI_MISO   D9    // GPIO8  <- SD MISO
#define PIN_SPI_MOSI   D10   // GPIO9  -> SD MOSI

// ---------------------------------------------------------------------------
//  Devices
// ---------------------------------------------------------------------------
#define OLED_ADDR        0x3C     // try 0x3D if the screen stays blank
#define MPU_ADDR         0x68     // AD0 -> GND. (0x69 if AD0 -> 3V3)
#define GPS_BAUD         9600     // NEO-6M factory default
#define I2C_CLOCK_HZ     100000
#define SD_SPI_HZ        4000000

// ---------------------------------------------------------------------------
//  Files on the micro SD card (FAT32)
// ---------------------------------------------------------------------------
#define MAP_FILE         "/map.bin"     // made by tools/make_map.py
#define HOME_FILE        "/home.txt"    // "lat,lon" - used only when there is no map
#define FALL_LOG_FILE    "/falls.csv"
#define TRACK_LOG_FILE   "/track.csv"
#define TRACK_LOG_ENABLED   true
#define TRACK_LOG_EVERY_MS  10000

// ---------------------------------------------------------------------------
//  Local time (GPS gives UTC).  India = +330 minutes
// ---------------------------------------------------------------------------
#define TZ_OFFSET_MIN    330

// ---------------------------------------------------------------------------
//  Fall detection tuning   (watch the Serial Plotter with DEBUG_IMU = true)
// ---------------------------------------------------------------------------
#define DEBUG_IMU              false   // prints |a| for Serial Plotter
#define IMU_SAMPLE_MS          10      // 100 Hz

#define FF_THRESHOLD_G         0.55f   // |a| below this = free-fall
#define FF_MIN_MS              40      // free-fall must last at least this long
#define FF_TO_IMPACT_MS        1000    // impact must follow free-fall within this
#define IMPACT_G               2.5f    // impact spike after a free-fall
#define STRONG_IMPACT_G        3.5f    // impact this hard counts even without free-fall
#define SETTLE_MS              1000    // ignore movement right after the impact
#define STILL_WINDOW_MS        2500    // then watch for lying still this long
#define STILL_ACC_DEV_G        0.20f   // | |a| - 1g | below this = still
#define STILL_GYRO_DPS         35.0f   // rotation below this = still
#define STILL_FRACTION         0.70f   // share of still samples needed
#define REQUIRE_ORIENT_CHANGE  false   // orientation is optional supporting evidence
#define ORIENT_MIN_DEG         35.0f
#define STILL_WITH_TURN        0.55f   // exploratory threshold; validate with recorded data
#define IMU_STALE_MS           250
#define IMU_RETRY_MS           1000

#define FALL_CANCEL_SECONDS    30      // time to press the button before alarm

// ---------------------------------------------------------------------------
//  Navigation
// ---------------------------------------------------------------------------
#define ROUTE_LOOKAHEAD_M      40      // arrow points at the route this far ahead
#define OFF_ROAD_M             60      // farther than this from a road: go to road first
#define HEADING_MIN_KMPH       2.0f    // below this GPS course is unreliable -> north-up
#define HOME_MATCH_M           150     // custom home farther than this from map home -> direct arrow
#define CRUMB_COUNT            400     // breadcrumb trail points kept in RAM
#define CRUMB_SPACING_M        15
