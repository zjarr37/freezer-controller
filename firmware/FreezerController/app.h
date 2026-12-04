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
  double door_closed_mv = 0, door_open_mv = 0;  // hall sensor calibration (0 = not done)
};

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
  double cab = NAN, evap = NAN, bak = NAN, amps = NAN, v5 = NAN;
  int8_t door = -1;
  double cab_r = NAN, evap_r = NAN, hall_mv = NAN;  // raw values for calibration
};

// One sample per second, fed to the history and the black box.
struct Sample {
  double cab, evap, amps;   // NAN = no reading
  uint8_t st;               // fc::State, 9 = power out (sim)
  bool comp, heat, test, outage;
  int8_t door;              // 1 open, 0 closed, <0 unknown
  uint8_t door_edges;       // openings this second
};

// Task heartbeat slots (black box shows which one stopped checking in)
enum TaskId : uint8_t { TK_CONTROL = 0, TK_NET, TK_LOOP, TK_SAMPLER, TK_COUNT };
// What the network side was last doing (black box)
enum NetAct : uint8_t { NA_IDLE = 0, NA_WEB, NA_NTFY_SEND, NA_NTFY_POLL, NA_HEARTBEAT, NA_WIFI };

extern fc::Controller ctl;
extern fc::FreezerModel model;
extern NetSettings net;
extern CalData cal;
extern Live live;
extern SemaphoreHandle_t g_lock;
extern Event events[EV_LEN];
extern int ev_count, ev_head;
extern const char* resetReason;
extern bool simActive, safeMode;
extern volatile bool wifiUp, apMode;
extern volatile int wifiRssi;
extern char ipStr[16];
extern uint64_t simMs;
extern volatile bool historyDirty, restartReq;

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
void saveEvents();
void loadEvents();
void addEvent(uint8_t kind, const char* fmt, ...);

// history.cpp
bool histBegin();                 // allocates ~100 KB
void histAdd(const Sample& s);    // once a second (lock held)
String histJson(double hours);    // /api/history
int histDoors24h();
void histSave();
void histLoad();

// blackbox.cpp
void bbBoot(const char* reason);  // call first thing in setup()
void bbSecond(const Sample& s);   // once a second
void bbFast(uint8_t amps20, uint8_t v5_25mv, uint8_t bits);  // 10x a second
void bbSnapshot();                // once a second, from the control task
void bbBeat(TaskId t);            // task heartbeat
void bbNet(NetAct a);             // network activity marker
void bbStable();                  // called once uptime passes 30 min
bool bbHave();
String bbJson();
void bbClear();
uint8_t bbStreak();
bool bbRecovered();               // true once after leaving safe mode
void bbLeaveSafeMode();
void bbRegisterTask(TaskId t, TaskHandle_t h);

// hardware.cpp
void hwBegin();
void hwStartSampler();
void hwRead(fc::Inputs& in);
void hwRelays(bool comp, bool heat);
void hwAllOff();
void hwSimAmps(double a);         // sim mode: feed the sampler a modelled current

// display.cpp
void displayBegin();
void displayUpdate();
void displayWake();

// network.cpp
void netBegin();
void netLoop();
void notify(const char* title, const char* body, uint8_t prio, const char* tags);
String testSummary(const fc::TestStats& t);
