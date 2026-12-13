// Shared declarations for the firmware files.
#pragma once
#include <Arduino.h>
#include "config.h"
#include "src/core/control.h"
#include "src/core/model.h"
#include "src/core/thermistor.h"
#include "src/core/health.h"

struct NetSettings {
  char ntfy_topic[64] = "";
  char ntfy_server[96] = "https://ntfy.sh";
  char hc_url[160] = "";
  uint32_t bright = 70;
  bool night_dim = true;
  double div_r = DIV_R_DEFAULT;
  double acs_r_top = ACS_R_TOP_DEFAULT, acs_r_bot = ACS_R_BOT_DEFAULT;  // current sensor divider
  double v5_r_top = V5_R_TOP_DEFAULT, v5_r_bot = V5_R_BOT_DEFAULT;      // 5 V monitor divider
  bool sim_mode = START_IN_SIM_MODE;
  uint32_t sim_speed = 60;
  char ota_pw[33] = "";        // firmware update password (blank = updates off)
  bool backup_ntfy = true;     // weekly settings backup to the ntfy topic
  bool use_https = false;      // encrypt ntfy/heartbeat (needs ~45 KB RAM per connection)
};

struct CalData {
  fc::ThermCal cab, evap;
  double cab_ice_r = 0, evap_ice_r = 0;  // resistance recorded at 32°F, for 2-point fits
  double door_closed_mv = 0, door_ajar_mv = 0;  // hall sensor: closed, and held barely ajar (0 = not done)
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
  double door_frac = NAN;  // 0 = closed, 1 = the calibrated "barely ajar" gap
};

// One sample per second, fed to the history and the black box.
struct Sample {
  double cab, evap, amps;   // NAN = no reading
  double v5;                // 5 V rail (NAN = monitor off)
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

// Streams JSON out in small pieces, so big answers never need one big String.
struct JsonOut {
  virtual void write(const char* s, size_t n) = 0;
  virtual ~JsonOut() {}
  void str(const char* s) { write(s, strlen(s)); }
  void num(double v, int dec) {
    if (isnan(v) || isinf(v)) { str("null"); return; }
    char b[24];
    int n = snprintf(b, sizeof b, "%.*f", dec, v);
    write(b, n);
  }
};
struct StringOut : JsonOut {
  String s;
  void write(const char* p, size_t n) override { s.concat(p, n); }
};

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
void histQuery(double a_ago, double b_ago, int n, JsonOut& o);  // /api/history (window in seconds ago)
void histTimeSync(uint32_t epoch); // once the clock is known (0 = never): fills the off-time gap (loop task)
void histPump();                  // loop task: writes finished buckets to flash
bool histSynced();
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
const char* bbReason();      // why the saved black box was recorded
void bbJson(JsonOut& o);       // streamed
void bbClear();
uint8_t bbStreak();
bool bbRecovered();               // true once after leaving safe mode
void bbLeaveSafeMode();
void bbRegisterTask(TaskId t, TaskHandle_t h);

// starts.cpp (compressor start monitor log)
bool startsBegin();
void startsFeed(double amps, bool relay, double dt);  // every mains cycle (sampler task)
int8_t startsHealth();            // -1 learning, 0 good, 1 watch, 2 bad
void startsReset();
void startsStateJson(JsonOut& o);
void startsJson(JsonOut& o);      // /api/starts
void startsLearnJson(JsonOut& o); // for the backup
void startsRestoreLearn(const fc::HealthLearn& L);
void startsSave();
void startsLoad();

// hardware.cpp
void hwBegin();
void hwStartSampler();
void hwRead(fc::Inputs& in);
void hwRelays(bool comp, bool heat);
void hwAllOff();
void hwSimAmps(double a);         // sim mode: feed the sampler a modelled current
bool hwFastAdc();                 // continuous ADC running (60 Hz current)

// display.cpp
void displayBegin();
void displayUpdate();
void displayWake();

// network.cpp
void netBegin();
void netLoop();
void notify(const char* title, const char* body, uint8_t prio, const char* tags);
String testSummary(const fc::TestStats& t);
void settingsToJson(JsonOut& o, bool secrets);  // by name, so new firmware keeps old settings
void settingsFromJson(const String& body);     // no save, no events
// ota.cpp
void otaBootCheck();              // early in setup(): roll back a new firmware that keeps crashing
void otaTick();                   // once a second: confirm good after 10 min with WiFi, or roll back
void otaSetPending();             // after a successful upload
