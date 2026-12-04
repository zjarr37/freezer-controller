// Shared declarations for the firmware files.
#pragma once
#include <Arduino.h>
#include "config.h"
#include "src/core/control.h"
#include "src/core/model.h"
#include "src/core/thermistor.h"

struct NetSettings {
  char ntfy_topic[64] = "";
  char ntfy_server[96] = "https://ntfy.sh";
  char hc_url[160] = "";
  uint32_t bright = 70;
  bool night_dim = true;
  double div_r = DIV_R_DEFAULT;
  bool sim_mode = START_IN_SIM_MODE;
  uint32_t sim_speed = 60;
};

struct CalData {
  fc::ThermCal cab, evap;
  double cab_ice_r = 0, evap_ice_r = 0;  // resistance recorded at 32°F, for 2-point fits
};

// One history point per minute (7 days in RAM, saved to flash hourly).
struct HistPt {
  int16_t cab10, evap10;  // °F x10, INT16_MIN = no reading
  uint8_t amps20;         // amps x20 (max in the minute), 255 = no reading
  uint8_t st;             // fc::State, 9 = power was out
};
constexpr int HIST_LEN = 7 * 24 * 60;
constexpr int16_t NO_T = INT16_MIN;

enum EvKind : uint8_t { EV_INFO = 0, EV_STATE, EV_ALERT, EV_CLEAR };
struct Event {
  uint32_t t;   // epoch seconds, or uptime seconds if the clock isn't set yet
  uint8_t k;
  char m[63];
};
constexpr int EV_LEN = 100;

struct Note {
  char title[48];
  char body[220];
  uint8_t prio;   // ntfy priority 1-5
  char tags[32];
};

struct Live {
  double cab = NAN, evap = NAN, bak = NAN, amps = NAN;
  double cab_r = NAN, evap_r = NAN;  // thermistor resistances (for calibration)
};

extern fc::Controller ctl;
extern fc::FreezerModel model;
extern NetSettings net;
extern CalData cal;
extern Live live;
extern SemaphoreHandle_t g_lock;
extern HistPt* hist;
extern int hist_count, hist_head;
extern Event events[EV_LEN];
extern int ev_count, ev_head;
extern const char* resetReason;
extern bool simActive;
extern volatile bool wifiUp, apMode;
extern volatile int wifiRssi;
extern char ipStr[16];
extern uint64_t simMs;
extern volatile bool historyDirty, settingsDirty;

// Recursive, so helpers like addEvent() can lock even when the caller already has.
struct Lock {
  Lock() { xSemaphoreTakeRecursive(g_lock, portMAX_DELAY); }
  ~Lock() { xSemaphoreGiveRecursive(g_lock); }
};

uint64_t uptimeMs();
bool timeValid();
uint32_t nowEpoch();      // 0 if not synced
uint32_t eventTime();     // epoch if synced, else uptime seconds

// storage.cpp
void storageBegin();
void loadSettings();
void saveSettings();
void savePersist();
bool loadPersist(fc::Persist& p, uint32_t& last_seen);
void saveHistory();
void loadHistory();
void addEvent(uint8_t kind, const char* fmt, ...);
void histPush(const HistPt& p);

// hardware.cpp
void hwBegin();
void hwRead(fc::Inputs& in);
void hwRelays(bool comp, bool heat);
void hwAllOff();

// display.cpp
void displayBegin();
void displayUpdate();
void displayWake();

// network.cpp
void netBegin();
void netLoop();
void notify(const char* title, const char* body, uint8_t prio, const char* tags);
