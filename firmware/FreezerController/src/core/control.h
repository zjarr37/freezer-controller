// Freezer control core.
//
// This file and control.cpp are plain C++ with no Arduino or ESP32 code in
// them. The firmware feeds in sensor readings and gets back relay commands;
// the host simulator (sim/) feeds in readings from a freezer model instead.
// Because the same code runs in both places, what passes in the simulator
// is what runs on the board.
//
// Units: temperatures in °F, time in milliseconds (monotonic), current in amps.
// A sensor reading of NAN means "no valid reading".

#pragma once
#include <stdint.h>
#include <math.h>

namespace fc {

enum State : uint8_t {
  ST_STARTUP = 0,  // power-up wait, everything off
  ST_IDLE,         // compressor off, waiting
  ST_COOL,         // compressor + evap fan on
  ST_DEFROST,      // heater pulsing, compressor off
  ST_DRIP,         // everything off, meltwater draining
  ST_TEST,         // manual relay test from the web app
  ST_COUNT
};

enum Source : uint8_t { SRC_CAB = 0, SRC_BACKUP, SRC_BASELINE };

enum Alert : uint8_t {
  AL_SENSOR_CAB = 0,     // cabinet thermistor open/short/out of range
  AL_SENSOR_EVAP,        // evaporator thermistor open/short/out of range
  AL_SENSOR_BACKUP,      // backup DS18B20 enabled but not reading
  AL_SENSOR_MISMATCH,    // cabinet and backup disagree for a long time
  AL_FALLBACK,           // running the baseline pattern without sensors
  AL_WARM,               // cabinet too warm for too long
  AL_NOT_COOLING,        // compressor running but cabinet not dropping
  AL_LONG_RUN,           // compressor has run nonstop for hours
  AL_DEFROST_TIMEOUT,    // defrost keeps ending on the time limit
  AL_HEATER_NO_CURRENT,  // heater on but no current drawn
  AL_HEATER_STUCK,       // heater appears on when it should be off
  AL_COMP_NO_CURRENT,    // compressor on but no current drawn
  AL_COMP_STUCK,         // compressor appears on when it should be off
  AL_COMP_STALL,         // compressor repeatedly stalling on start
  AL_CURRENT_SENSOR,     // current sensor enabled but reading nonsense
  AL_DOOR_OPEN,          // door open longer than the alarm time
  AL_SENSOR_DOOR,        // door sensor enabled but reading nonsense
  AL_SUPPLY_LOW,         // 5 V supply sagging
  AL_COMP_START,         // compressor failing to start / hard starting (health monitor)
  AL_COUNT
};

struct Settings {
  // Thermostat
  double setpoint_f = 0.0;      // target cabinet temperature
  double diff_f = 4.0;          // swing: cut in at sp+diff/2, cut out at sp-diff/2
  uint32_t min_off_s = 300;     // compressor rest before restart (prevents stalls)
  uint32_t min_on_s = 120;      // shortest allowed compressor run
  uint32_t startup_delay_s = 180;  // wait after power-up before first start

  // Defrost (defaults follow the Whirlpool tech sheet's pulsed defrost)
  double defrost_interval_h = 8.0;  // compressor run hours between defrosts
  double defrost_max_gap_h = 48.0;  // defrost at least this often (wall clock)
  double defrost_end_f = 50.0;      // evap temp that ends defrost
  uint32_t defrost_max_min = 55;    // hard limit on a defrost
  uint32_t defrost_cont_min = 5;    // heater solid on for the first N minutes
  uint32_t pulse_on_s = 120;        // then pulses on...
  uint32_t pulse_off_s = 180;       // ...and off
  uint32_t drip_min = 5;            // drain time after defrost

  // Alarms
  double warm_alarm_f = 15.0;
  uint32_t warm_alarm_min = 45;
  double long_run_h = 6.0;

  // Sensors installed (unchecked = not fitted: no fault alerts, logic adapts)
  bool cab_sensor = true;       // stock cabinet thermistor
  bool evap_sensor = true;      // stock evap thermistor (off = defrost by time)
  bool backup_sensor = false;   // DS18B20
  bool current_sensor = true;   // ACS712
  bool door_sensor = false;     // 49E hall sensor
  bool v5_sensor = false;       // 5 V rail divider

  uint32_t door_alarm_min = 5;  // door open this long = alert
  double v5_low_v = 4.6;        // 5 V rail below this = alert

  // Baseline test (run the fallback pattern on purpose, while monitoring)
  double bltest_max_h = 24;     // 0 = no limit
  double bltest_hi_f = 8;       // end test if this far above target...
  double bltest_lo_f = 10;      // ...or this far below

  // Current thresholds (amps, RMS)
  double comp_min_a = 0.4;      // compressor running should draw at least this
  double comp_max_a = 2.2;      // compressor + fan normally under this
  double heater_min_a = 1.8;    // heater on should add at least this
  double off_max_a = 0.8;       // with everything off, more than this = stuck relay
  double stall_a = 4.5;         // sustained draw above this = stalled compressor
  uint32_t stall_s = 4;

  // Fallback
  double fallback_bias = 1.15;  // run longer / rest shorter than baseline

  // Defrost waits for a running compressor to finish its cycle, up to this long
  uint32_t defrost_wait_min = 60;
  // Baseline test: ignore the warm limit this long after a defrost (recovery)
  uint32_t bltest_grace_min = 30;

  // Energy estimate (not used by control)
  double mains_v = 120;         // assumed line voltage
  double pf_comp = 0.80;        // compressor power factor (Kill-A-Watt calibration adjusts it)
  double kwh_price = 0.15;      // $/kWh, 0 = don't show cost
  double ecal_t0 = 0;           // Kill-A-Watt calibration start (epoch s), 0 = none running
};

// Learned averages used when sensors fail.
struct Baseline {
  double on_s = 0, off_s = 0, heat_s = 0;
  uint32_t cycles = 0, defrosts = 0;
  bool ready() const { return cycles >= 20; }
};

enum TestEnd : uint8_t { TE_NONE = 0, TE_USER, TE_LIMIT, TE_WARM, TE_COLD, TE_FAULT, TE_SENSOR };

// Baseline test bookkeeping. Survives reboots so a weeks-long test isn't lost
// to a power blip.
struct TestStats {
  bool active = false;
  uint8_t end_reason = TE_NONE;
  uint8_t end_alert = 0;        // which alert ended it (TE_FAULT)
  double elapsed_s = 0, limit_s = 0;
  double t_sum = 0, t_time = 0, t_min = 1e9, t_max = -1e9;  // cabinet temp
  double out_band_s = 0;        // time outside target band (+/- 1°F margin)
  double comp_on_s = 0;         // compressor run time during the test
  uint32_t defrosts = 0;
  double def_peak_sum = 0, def_peak_min = 1e9, cur_peak = -1e9;  // evap peak per defrost
  double base_duty = 0;         // baseline duty when the test started
};

// The firmware saves this every few minutes and hands it back after a reboot,
// so a crash or power blip doesn't reset the defrost countdown (the stock
// board's problem) or forget the baseline.
struct Persist {
  double run_since_defrost_s = 0;   // compressor run time since last defrost
  double wall_since_defrost_s = 0;  // elapsed time since last defrost
  Baseline bl;
  TestStats test;
};

struct Inputs {
  uint64_t now_ms = 0;
  double cab_f = NAN;
  double evap_f = NAN;
  double backup_f = NAN;
  double amps = NAN;
  int8_t door = -1;   // 1 open, 0 closed, -1 unknown/uncalibrated, -2 sensor fault
  double v5 = NAN;    // 5 V rail, volts
  int8_t comp_health = -1;  // from the start monitor: -1 unknown, 0 good, 1 watch, 2 bad
};

struct Outputs {
  bool comp = false;
  bool heater = false;
};

const char* stateName(State s);
const char* alertCode(Alert a);
const char* alertText(Alert a);
bool alertIsCritical(Alert a);

class Controller {
 public:
  Settings s;

  void begin(uint64_t now_ms, const Persist* restore);
  Outputs step(const Inputs& in);

  // Commands (from web app / ntfy). Return false if refused.
  bool cmdDefrost();             // start a defrost now
  bool cmdEndDefrost();          // cut a defrost short
  bool cmdTest(bool comp, bool heater, uint32_t seconds);  // bench test
  void cmdEndTest();
  // Seconds left of the after-power-up delay (0 once past it).
  uint32_t startupLeft() const {
    if (state_ != ST_STARTUP) return 0;
    uint32_t ss = stateSeconds();
    return ss >= s.startup_delay_s ? 0 : s.startup_delay_s - ss;
  }
  // Owner's "I know it's safe": ends the startup delay and the compressor rest
  // now. Normal rules apply again from the compressor's next stop.
  void cmdSkipWait();
  bool cmdBaselineTest(bool on);  // start/stop the baseline test
  void restoreBaseline(const Baseline& b) { p_.bl = b; }  // from a settings backup
  bool defrostWaiting() const { return due_wait_s_ > 0; }  // due, letting the run finish
  void clearTestResult() { if (!p_.test.active) p_.test = TestStats(); }

  // Status
  State state() const { return state_; }
  uint32_t stateSeconds() const { return (uint32_t)((now_ - state_since_) / 1000); }
  Source source() const { return src_; }
  double controlTemp() const { return ctrl_t_; }
  double monitorTemp() const { return mon_t_; }   // real cabinet temp, even in test/fallback
  bool baselineTest() const { return p_.test.active; }
  const TestStats& testStats() const { return p_.test; }
  uint32_t doorOpens() const { return door_opens_; }   // running count of openings
  int8_t door() const { return door_; }
  bool alert(Alert a) const { return alerts_[a]; }
  uint32_t alertMask() const;
  Outputs outputs() const { return out_; }
  const Baseline& baseline() const { return p_.bl; }
  Persist persist() const { return p_; }
  double hoursToDefrost() const;
  uint32_t stallCount() const { return stalls_; }
  const char* lastRefusal() const { return refusal_; }
  // Seconds of compressor rest still owed (0 = rested, or it's running).
  uint32_t compRestLeft() const {
    if (comp_ || skip_rest_) return 0;
    uint64_t off = (now_ - comp_off_since_) / 1000;
    return off >= s.min_off_s ? 0 : (uint32_t)(s.min_off_s - off);
  }

 private:
  void enter(State s);
  void updateSensors(const Inputs& in, double dt);
  void updateCurrent(const Inputs& in, double dt);
  void updateTempAlarms(double dt);
  bool defrostDue() const;
  bool heaterScheduleOn() const;
  double defrostHeatLimitS() const;
  void recordOnTime(double s);
  void recordOffTime(double s);
  void recordHeatTime(double s);
  void updateDoorSupply(const Inputs& in, double dt);
  void updateTest(double dt);
  void endTest(uint8_t reason, uint8_t alert = 0);

  Persist p_;
  State state_ = ST_STARTUP;
  uint64_t now_ = 0, last_ = 0, state_since_ = 0;
  uint64_t comp_on_since_ = 0, comp_off_since_ = 0;
  bool comp_ = false;
  bool count_next_off_ = false;  // only learn off-times between normal cycles
  Outputs out_;
  bool alerts_[AL_COUNT] = {};

  // Sensors
  double cab_ = NAN, evap_ = NAN, bak_ = NAN, ctrl_t_ = NAN;
  bool cab_ok_ = false, evap_ok_ = false, bak_ok_ = false;
  double cab_bad_s_ = 0, cab_good_s_ = 0, evap_bad_s_ = 0, evap_good_s_ = 0;
  double bak_bad_s_ = 0, bak_good_s_ = 0, mismatch_s_ = 0;
  Source src_ = SRC_CAB;
  bool demand_ = false;
  double mon_t_ = NAN;

  // Door / supply
  int8_t door_ = -1;
  uint32_t door_opens_ = 0;
  double door_open_s_ = 0, door_bad_s_ = 0, idle_door_s_ = 0;
  double v5_low_s_ = 0, v5_ok_s_ = 0;
  double bt_warm_s_ = 0, bt_cold_s_ = 0;

  // Defrost
  bool force_defrost_ = false, end_defrost_ = false;
  double heat_on_s_ = 0;   // heater-on time in current defrost
  double due_wait_s_ = 0;  // defrost due but compressor still finishing its run
  uint64_t drip_end_ = 0;  // when the last drip ended (0 = none since boot)
  uint8_t timeouts_ = 0;

  // Current checks
  uint64_t heat_on_since_ = 0, heat_off_since_ = 0;
  bool heat_ = false;
  double comp_low_s_ = 0, heat_low_s_ = 0, heat_stuck_s_ = 0, comp_stuck_s_ = 0;
  double stall_s_ = 0, amps_bad_s_ = 0;
  bool heat_stuck_i_ = false, comp_stuck_i_ = false;
  uint32_t stalls_ = 0;
  bool stalled_ = false;
  bool skip_rest_ = false;  // set by cmdSkipWait, cleared when the compressor next starts or stops

  // Temperature alarms
  double warm_s_ = 0, evap_hot_s_ = 0, cold_idle_s_ = 0;
  bool heat_stuck_t_ = false, comp_stuck_t_ = false;
  double run_start_t_ = NAN;   // temp 10 min into a run
  bool run_mark_ = false, nc_checked_ = false;

  // Test
  bool test_comp_ = false, test_heat_ = false;
  uint64_t test_end_ = 0;
  const char* refusal_ = "";
};

}  // namespace fc
