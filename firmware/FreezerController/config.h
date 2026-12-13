// ============================================================================
//  Freezer controller: settings you might need to change before flashing.
//  Everything else (temperatures, defrost, alerts, ntfy topic...) is set from
//  the web app and saved on the board.
// ============================================================================
#pragma once

// ---- Feature stage -----------------------------------------------------------
// Bring it up one step at a time. Prove each stage for a few days, then raise
// the number and reflash.
//   1 = control + display only (WiFi off)
//   2 = + WiFi and the web app
//   3 = + ntfy phone alerts/commands and the healthchecks heartbeat
#define STAGE 3

// Start in simulation mode (relays stay off, a model freezer feeds the sensors).
// Handy for bench testing. Can also be toggled later in Settings > Advanced.
#define START_IN_SIM_MODE false

// ---- Optional hardware ------------------------------------------------------
// DS18B20 backup sensor support. Needs the "OneWire" and "DallasTemperature"
// libraries. Set to 0 if you're not using one and don't want the libraries.
#define USE_DS18B20 1

// ---- Pins (ESP32 DevKit, WROOM-32) -----------------------------------------
#define PIN_RELAY_COMP   27   // relay module IN (jumper on H = high trigger)
#define PIN_RELAY_HEAT   26
#define PIN_THERM_CAB    34   // ADC1 only (ADC2 doesn't work with WiFi on)
#define PIN_THERM_EVAP   35
#define PIN_CURRENT      32   // ACS712 output through a 10k/20k divider
#define PIN_DS18B20      25   // with a 4.7k pull-up to 3V3
#define PIN_BUTTON       13   // optional push button to GND (wakes the screen)
#define PIN_HALL         33   // 49E hall door sensor (ADC1)
#define PIN_V5           36   // 5 V rail through a 10k/10k divider (ADC1, input only)

#define PIN_TFT_CS        5
#define PIN_TFT_DC       17
#define PIN_TFT_RST       4
#define PIN_TFT_BL       21   // backlight (PWM dimming)
// TFT SCL -> GPIO 18, SDA -> GPIO 23 (the ESP32's hardware SPI pins)

// ---- Analog front end -------------------------------------------------------
#define VREF_MV          3300.0   // the 3V3 rail feeding the thermistor dividers
#define DIV_R_DEFAULT    22000.0  // divider resistor; 10k works too, set it in Settings
#define THERM_OPEN_MV    3000     // above this = thermistor disconnected
#define THERM_SHORT_MV   60       // below this = thermistor shorted
#define ACS_MV_PER_A     185.0    // ACS712-05B
// Default divider resistors (all changeable in Settings -> Advanced)
#define ACS_R_TOP_DEFAULT 10000.0  // current sensor: ribbon 9 -> top -> GPIO 32
#define ACS_R_BOT_DEFAULT 20000.0  //                 GPIO 32 -> bottom -> GND
#define V5_R_TOP_DEFAULT  10000.0  // 5 V monitor:    5 V -> top -> GPIO 36
#define V5_R_BOT_DEFAULT  10000.0  //                 GPIO 36 -> bottom -> GND
// Continuous ADC sampling (DMA): current measured every mains cycle (60/s), which
// the compressor start monitor needs. Set to 0 to fall back to the older
// 10-readings-a-second method if the continuous driver gives trouble.
#define USE_ADC_DMA      1

// ---- Crash protection ---------------------------------------------------------
#define SAFE_MODE_CRASHES  3      // this many crashes in a row -> safe mode (network off)
#define SAFE_MODE_HOURS    6      // then try normal mode again after this long

// ---- Time --------------------------------------------------------------------
// POSIX time zone string. Eastern US:
#define TZ_STRING "EST5EDT,M3.2.0,M11.1.0"

// ---- Network ----------------------------------------------------------------
#define HOSTNAME        "freezer"           // http://freezer.local
#define SETUP_AP_NAME   "Freezer-Setup"
#define SETUP_AP_PASS   "freezer123"        // 8+ characters
#define NTFY_POLL_S     20                  // how often to check for phone commands
#define HEARTBEAT_S     300                 // healthchecks.io ping interval

#define FW_VERSION "1.2.0"
