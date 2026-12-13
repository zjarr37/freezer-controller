// ============================================================================
//  ESP32 freezer controller for a Whirlpool upright freezer (WZF34X16DW).
//
//  Jobs that run side by side:
//    control task (core 1, high priority)  sensors -> control core -> relays,
//                                          once a second, hardware watchdog
//    sampler task (core 0)                 current every mains cycle, analog inputs
//    loop()       (core 1, low priority)   web app, display, saving to flash
//    net task     (core 0)                 ntfy alerts/commands, heartbeat
//  If anything network-related hangs, the control task doesn't notice.
//
//  Settings you may need before flashing are in config.h.
// ============================================================================
#include "app.h"
#include <esp_task_wdt.h>
#include <esp_heap_caps.h>
#include <time.h>

fc::Controller ctl;
fc::FreezerModel model;
NetSettings net;
CalData cal;
Live live;
SemaphoreHandle_t g_lock;
Event events[EV_LEN];
int ev_count = 0, ev_head = 0;
const char* resetReason = "other";
bool simActive = false, safeMode = false;
volatile bool wifiUp = false, apMode = false;
volatile int wifiRssi = 0;
char ipStr[16] = "";
volatile bool historyDirty = false, restartReq = false;
uint32_t bootLastSeen = 0;
volatile bool simOutageReq = false;
volatile uint32_t simOutageMin = 30;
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
static uint32_t prevMask = 0, prevDoorOpens = 0;
static fc::State prevState = fc::ST_STARTUP;
static bool prevTest = false;
static uint64_t defrostStart = 0, lastPersist = 0;
static bool persistDue = false;

static void afterStep(const fc::Inputs& in, uint64_t clock, bool outage) {
  live.cab = in.cab_f; live.evap = in.evap_f; live.bak = in.backup_f; live.amps = in.amps;
  live.v5 = in.v5; live.door = in.door;
  fc::Outputs o = ctl.outputs();
  Sample smp = {in.cab_f, in.evap_f, in.amps, ctl.s.v5_sensor ? in.v5 : NAN, (uint8_t)ctl.state(), o.comp, o.heater,
                ctl.baselineTest(), outage, ctl.s.door_sensor ? in.door : (int8_t)-1, 0};
  if (outage) {
    live.cab = live.evap = live.bak = live.amps = live.v5 = NAN;
    smp.cab = smp.evap = smp.amps = smp.v5 = NAN;
    smp.comp = smp.heat = false;
  } else {
    fc::State st = ctl.state();
    if (st != prevState) {
      if (st == fc::ST_DEFROST) { addEvent(EV_STATE, "Defrost started"); defrostStart = clock; }
      else if (prevState == fc::ST_DEFROST) addEvent(EV_STATE, "Defrost ended after %u min", (unsigned)((clock - defrostStart) / 60000));
      else if (st == fc::ST_TEST) addEvent(EV_STATE, "Relay test");
      else if (prevState == fc::ST_STARTUP) addEvent(EV_STATE, "Startup delay over, control running");
      prevState = st;
    }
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
    bool test = ctl.baselineTest();
    if (prevTest && !test) {
      String sum = testSummary(ctl.testStats());
      addEvent(EV_INFO, "Baseline test ended");
      notify(simActive ? "Freezer (sim)" : "Freezer baseline test", sum.c_str(), 3, "bar_chart");
    }
    prevTest = test;
    uint32_t opens = ctl.doorOpens();
    smp.door_edges = (uint8_t)(opens - prevDoorOpens);
    prevDoorOpens = opens;
  }
  histAdd(smp);
  bbSecond(smp);
  if (clock - lastPersist >= 600000) { lastPersist = clock; persistDue = true; }
}

// ---------------------------------------------------------------- control task
static void controlTask(void*) {
  bbRegisterTask(TK_CONTROL, xTaskGetCurrentTaskHandle());
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t wcfg = {.timeout_ms = 15000, .idle_core_mask = 0, .trigger_panic = true};
  esp_task_wdt_reconfigure(&wcfg);
#else
  esp_task_wdt_init(15, true);
#endif
  esp_task_wdt_add(nullptr);

  TickType_t last = xTaskGetTickCount();
  fc::Persist simSaved = ctl.persist();
  double simSinceOn = 99;
  bool simPrevComp = false;
  uint64_t outageUntil = 0, outageStart = 0;
  bool stableMarked = false;

  for (;;) {
    esp_task_wdt_reset();
    bbBeat(TK_CONTROL);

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
          prevTest = ctl.baselineTest();
          prevDoorOpens = 0;
          addEvent(EV_INFO, "Power restored after %u min (simulated reboot)", (unsigned)((simMs - outageStart) / 60000));
        }
        fc::Outputs o = ctl.outputs();
        model.step(1.0, o.comp, o.heater);
        in.cab_f = model.readCab();
        in.evap_f = model.readEvap();
        in.backup_f = model.readBackup();
        in.amps = model.readAmps();
        in.door = model.readDoor();
        in.v5 = model.readV5();
        // Start monitor at mains-cycle resolution, like the real sampler feeds it.
        if (o.comp && !simPrevComp) simSinceOn = 0;
        if (o.comp && simSinceOn < 31) {
          for (int k = 0; k < 60; k++) { startsFeed(model.startAmps(simSinceOn), true, 1.0 / 60); simSinceOn += 1.0 / 60; }
        } else if (!o.comp && simPrevComp) startsFeed(model.startAmps(simSinceOn), false, 1.0 / 60);
        simPrevComp = o.comp;
        in.comp_health = startsHealth();
        ctl.step(in);
        afterStep(in, simMs, false);
        if (simMs % 600000 == 0) simSaved = ctl.persist();
      }
      { Lock l; hwSimAmps(model.readAmps()); bbSnapshot(); }
    } else {
      fc::Inputs in;
      hwRead(in);  // a few ms of ADC reads, outside the lock
      in.now_ms = uptimeMs();
      fc::Outputs o;
      {
        Lock l;
        o = ctl.step(in);
        afterStep(in, in.now_ms, false);
        bbSnapshot();
      }
      hwRelays(o.comp, o.heater);
    }

    if (persistDue) { persistDue = false; savePersist(); }
    if (!stableMarked && uptimeMs() > 30ULL * 60 * 1000) { stableMarked = true; bbStable(); }
    otaTick();
    vTaskDelayUntil(&last, pdMS_TO_TICKS(1000));
  }
}

// ---------------------------------------------------------------- setup / loop
// Memory report on the Serial Monitor (bring-up diagnostics).
static void memReport(const char* where) {
  Serial.printf("[mem] %-16s free %3u KB, biggest block %3u KB, lowest %3u KB\n", where,
                (unsigned)(heap_caps_get_free_size(MALLOC_CAP_8BIT) / 1024),
                (unsigned)(heap_caps_get_largest_free_block(MALLOC_CAP_8BIT) / 1024),
                (unsigned)(heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT) / 1024));
}

void setup() {
  hwBegin();  // relays forced off before anything else
  Serial.begin(115200);
  memReport("boot");
  resetReason = resetName();
  g_lock = xSemaphoreCreateRecursiveMutex();

  storageBegin();
  bbBoot(resetReason);  // before anything writes the black box
  otaBootCheck();       // a fresh update that keeps crashing goes back to the old firmware
  safeMode = bbStreak() >= SAFE_MODE_CRASHES;
  bool histOk = histBegin() && startsBegin();
  memReport("after history");
  loadSettings();
  histLoad();
  startsLoad();
  loadEvents();
  simActive = net.sim_mode;

  fc::Persist p;
  bool have = loadPersist(p, bootLastSeen);
  if (simActive) {
    model.reset();
    ctl.begin(simMs, nullptr);
  } else {
    ctl.begin(uptimeMs(), have ? &p : nullptr);
  }
  prevTest = ctl.baselineTest();
  addEvent(EV_INFO, "Controller started (%s)%s%s", resetReason, simActive ? ", SIMULATION MODE" : "",
           safeMode ? ", SAFE MODE after repeated crashes" : "");
  if (!histOk) addEvent(EV_INFO, "Not enough memory for history");
  if (bbHave()) addEvent(EV_ALERT, "Black box saved from before the last restart (%s)", bbReason());

  displayBegin();
  bbRegisterTask(TK_LOOP, xTaskGetCurrentTaskHandle());
  xTaskCreatePinnedToCore(controlTask, "control", 8192, nullptr, 3, nullptr, 1);
  hwStartSampler();
  memReport("before WiFi");
  if (!safeMode) netBegin();  // may take ~15 s to join WiFi; control is already running
  memReport("after WiFi");
}

void loop() {
  bbBeat(TK_LOOP);
  // Memory safety net: if free RAM stays dangerously low for 30 s, save and do a
  // clean restart (never mid-defrost) rather than risk a crash.
  {
    static uint32_t lowSince = 0, lastChk = 0;
    if (millis() - lastChk >= 1000) {
      lastChk = millis();
      bool low = heap_caps_get_free_size(MALLOC_CAP_8BIT) < 12 * 1024 || heap_caps_get_largest_free_block(MALLOC_CAP_8BIT) < 6 * 1024;
      if (!low) lowSince = 0;
      else if (!lowSince) lowSince = millis();
      else if (millis() - lowSince > 30000 && !restartReq) {
        fc::State st;
        { Lock l; st = ctl.state(); }
        if (st != fc::ST_DEFROST && st != fc::ST_DRIP) {
          addEvent(EV_ALERT, "Memory ran low; restarting cleanly to recover");
          restartReq = true;
        }
      }
    }
  }
  static uint32_t lastMem = 0;
  if (millis() < 600000UL && millis() - lastMem > 60000UL) { lastMem = millis(); memReport("running"); }
  if (!safeMode) netLoop();
  histPump();

  // Either button: details on screen for 10 s, full brightness for a minute.
  if (digitalRead(PIN_BUTTON) == LOW || digitalRead(0) == LOW) displayWake();
  static uint32_t lastDisp = 0;
  if (millis() - lastDisp >= 1000) { lastDisp = millis(); displayUpdate(); }

  // History waits for the clock so the time the board was off can be filled in.
  if (!histSynced()) {
    if (simActive) histTimeSync(0);
    else if (timeValid()) histTimeSync(nowEpoch());
    else if (millis() > 120000) histTimeSync(0);  // no clock (no WiFi): carry on without
  }

  static uint32_t lastHistSave = millis();
  if (historyDirty && millis() - lastHistSave > 3600000UL) {
    lastHistSave = millis();
    historyDirty = false;
    histSave();
    startsSave();
    saveEvents();
  }

  // Safe mode: after a while (or a 5 s button hold), try normal mode again.
  if (safeMode) {
    static uint32_t held = 0;
    if (digitalRead(PIN_BUTTON) == LOW || digitalRead(0) == LOW) { if (!held) held = millis(); } else held = 0;  // either button
    if ((held && millis() - held > 5000) || uptimeMs() > (uint64_t)SAFE_MODE_HOURS * 3600000ULL) {
      bbLeaveSafeMode();
      restartReq = true;
    }
  }

  if (restartReq) {
    delay(800);  // let the HTTP reply go out
    hwAllOff();
    savePersist();
    histSave();
    startsSave();
    saveEvents();
    ESP.restart();
  }
  delay(2);
}
