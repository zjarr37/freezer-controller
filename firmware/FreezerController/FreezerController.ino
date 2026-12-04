// ============================================================================
//  ESP32 freezer controller for a Whirlpool upright freezer (WZF34X16DW).
//
//  Three jobs run side by side:
//    control task (core 1, high priority)  sensors -> control core -> relays,
//                                          once a second, watched by a
//                                          hardware watchdog
//    loop()       (core 1, low priority)   web app, display, saving to flash
//    net task     (core 0)                 ntfy alerts/commands, heartbeat
//  If anything network-related hangs, the control task doesn't notice.
//
//  Settings you may need before flashing are in config.h.
// ============================================================================
#include "app.h"
#include <esp_task_wdt.h>
#include <time.h>

fc::Controller ctl;
fc::FreezerModel model;
NetSettings net;
CalData cal;
Live live;
SemaphoreHandle_t g_lock;
HistPt* hist = nullptr;
int hist_count = 0, hist_head = 0;
Event events[EV_LEN];
int ev_count = 0, ev_head = 0;
const char* resetReason = "other";
bool simActive = false;
volatile bool wifiUp = false, apMode = false;
volatile int wifiRssi = 0;
char ipStr[16] = "";
volatile bool historyDirty = false, settingsDirty = false;
uint32_t bootLastSeen = 0;
volatile bool simOutageReq = false;
volatile uint32_t simOutageMin = 30;
volatile bool restartReq = false;
uint64_t simMs = 0;

uint64_t uptimeMs() { return (uint64_t)(esp_timer_get_time() / 1000ULL); }
bool timeValid() { return time(nullptr) > 1700000000; }
uint32_t nowEpoch() { return timeValid() ? (uint32_t)time(nullptr) : 0; }
uint32_t eventTime() { return timeValid() ? nowEpoch() : (uint32_t)(uptimeMs() / 1000); }

static const char* resetName() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "poweron";
    case ESP_RST_BROWNOUT: return "brownout";
    case ESP_RST_PANIC: return "panic";
    case ESP_RST_TASK_WDT: case ESP_RST_INT_WDT: case ESP_RST_WDT: return "watchdog";
    case ESP_RST_SW: return "sw";
    default: return "other";
  }
}

// ---------------------------------------------------------------- per-step bookkeeping
// Called with the lock held, after every controller step (real or simulated).
struct MinuteAcc { double cab = 0, evap = 0, amps = -1; int nc = 0, ne = 0; };
static MinuteAcc acc;
static uint32_t prevMask = 0;
static fc::State prevState = fc::ST_STARTUP;
static uint64_t defrostStart = 0, lastMinute = 0, lastPersist = 0;
static bool persistDue = false;

static void afterStep(const fc::Inputs& in, uint64_t clock, bool outage) {
  live.cab = in.cab_f; live.evap = in.evap_f; live.bak = in.backup_f; live.amps = in.amps;
  if (outage) {
    live.cab = live.evap = live.bak = live.amps = NAN;
  } else {
    // State changes worth logging (not every cool/idle flip)
    fc::State st = ctl.state();
    if (st != prevState) {
      if (st == fc::ST_DEFROST) { addEvent(EV_STATE, "Defrost started"); defrostStart = clock; }
      else if (prevState == fc::ST_DEFROST) addEvent(EV_STATE, "Defrost ended after %u min", (unsigned)((clock - defrostStart) / 60000));
      else if (st == fc::ST_TEST) addEvent(EV_STATE, "Relay test");
      else if (prevState == fc::ST_STARTUP) addEvent(EV_STATE, "Startup delay over, control running");
      prevState = st;
    }
    // Alerts: log and push to the phone
    uint32_t mask = ctl.alertMask();
    if (mask != prevMask) {
      for (int i = 0; i < fc::AL_COUNT; i++) {
        bool on = mask & (1u << i), was = prevMask & (1u << i);
        fc::Alert a = (fc::Alert)i;
        if (on && !was) {
          addEvent(EV_ALERT, "%s", fc::alertText(a));
          notify(simActive ? "Freezer (sim)" : "Freezer problem", fc::alertText(a), fc::alertIsCritical(a) ? 5 : 4, "warning");
        }
        if (!on && was) {
          addEvent(EV_CLEAR, "Cleared: %s", fc::alertText(a));
          notify(simActive ? "Freezer (sim)" : "Freezer", (String("Cleared: ") + fc::alertText(a)).c_str(), 2, "white_check_mark");
        }
      }
      prevMask = mask;
    }
  }

  // Minute history
  if (!outage) {
    if (!isnan(in.cab_f)) { acc.cab += in.cab_f; acc.nc++; }
    if (!isnan(in.evap_f)) { acc.evap += in.evap_f; acc.ne++; }
    if (!isnan(in.amps) && in.amps > acc.amps) acc.amps = in.amps;
  }
  if (clock - lastMinute >= 60000) {
    lastMinute = clock;
    HistPt p;
    p.cab10 = acc.nc ? (int16_t)lround(acc.cab / acc.nc * 10) : NO_T;
    p.evap10 = acc.ne ? (int16_t)lround(acc.evap / acc.ne * 10) : NO_T;
    p.amps20 = acc.amps >= 0 ? (uint8_t)min(254L, lround(acc.amps * 20)) : 255;
    p.st = outage ? 9 : (uint8_t)ctl.state();
    histPush(p);
    acc = MinuteAcc();
  }
  if (clock - lastPersist >= 600000) { lastPersist = clock; persistDue = true; }
}

// ---------------------------------------------------------------- control task
static void controlTask(void*) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t wcfg = {.timeout_ms = 15000, .idle_core_mask = 0, .trigger_panic = true};
  esp_task_wdt_reconfigure(&wcfg);
#else
  esp_task_wdt_init(15, true);
#endif
  esp_task_wdt_add(nullptr);

  TickType_t last = xTaskGetTickCount();
  fc::Persist simSaved = ctl.persist();
  uint64_t outageUntil = 0, outageStart = 0;

  for (;;) {
    esp_task_wdt_reset();

    if (simActive) {
      hwAllOff();  // relays never move in sim mode
      uint32_t steps = constrain(net.sim_speed, 1u, 3600u);
      for (uint32_t i = 0; i < steps; i++) {
        if ((i & 255) == 255) esp_task_wdt_reset();
        Lock l;
        simMs += 1000;
        if (simOutageReq) {
          simOutageReq = false;
          simSaved = ctl.persist();
          outageStart = simMs;
          outageUntil = simMs + (uint64_t)simOutageMin * 60000;
          addEvent(EV_INFO, "Power cut for %u min (simulated)", (unsigned)simOutageMin);
        }
        fc::Inputs in;
        in.now_ms = simMs;
        if (outageUntil && simMs < outageUntil) {
          model.step(1.0, false, false);
          afterStep(in, simMs, true);
          continue;
        }
        if (outageUntil) {
          outageUntil = 0;
          fc::Settings s = ctl.s;
          ctl = fc::Controller();
          ctl.s = s;
          ctl.begin(simMs, &simSaved);
          prevState = fc::ST_STARTUP;
          addEvent(EV_INFO, "Power restored after %u min (simulated reboot)", (unsigned)((simMs - outageStart) / 60000));
        }
        fc::Outputs o = ctl.outputs();
        model.step(1.0, o.comp, o.heater);
        in.cab_f = model.readCab();
        in.evap_f = model.readEvap();
        in.backup_f = model.readBackup();
        in.amps = model.readAmps();
        ctl.step(in);
        afterStep(in, simMs, false);
        if (simMs % 600000 == 0) simSaved = ctl.persist();
      }
    } else {
      fc::Inputs in;
      hwRead(in);  // ~150 ms of sampling, outside the lock
      in.now_ms = uptimeMs();
      fc::Outputs o;
      {
        Lock l;
        o = ctl.step(in);
        afterStep(in, in.now_ms, false);
      }
      hwRelays(o.comp, o.heater);
    }

    if (persistDue) { persistDue = false; savePersist(); }
    vTaskDelayUntil(&last, pdMS_TO_TICKS(1000));
  }
}

// ---------------------------------------------------------------- setup / loop
void setup() {
  hwBegin();  // relays forced off before anything else
  Serial.begin(115200);
  resetReason = resetName();
  g_lock = xSemaphoreCreateRecursiveMutex();
  hist = (HistPt*)calloc(HIST_LEN, sizeof(HistPt));

  storageBegin();
  loadSettings();
  loadHistory();
  simActive = net.sim_mode;

  fc::Persist p;
  bool have = loadPersist(p, bootLastSeen);
  if (simActive) {
    model.reset();
    ctl.begin(simMs, nullptr);
  } else {
    ctl.begin(uptimeMs(), have ? &p : nullptr);
  }
  addEvent(EV_INFO, "Controller started (%s)%s", resetReason, simActive ? ", SIMULATION MODE" : "");

  displayBegin();
  xTaskCreatePinnedToCore(controlTask, "control", 8192, nullptr, 3, nullptr, 1);
  netBegin();  // may take ~15 s to join WiFi; control is already running
}

void loop() {
  netLoop();

  static uint32_t lastDisp = 0;
  if (millis() - lastDisp >= 1000) { lastDisp = millis(); displayUpdate(); }

  static uint32_t lastHistSave = millis();
  if (historyDirty && millis() - lastHistSave > 3600000UL) { lastHistSave = millis(); saveHistory(); }

  if (restartReq) {
    delay(800);  // let the HTTP reply go out
    hwAllOff();
    savePersist();
    saveHistory();
    ESP.restart();
  }
  delay(2);
}
