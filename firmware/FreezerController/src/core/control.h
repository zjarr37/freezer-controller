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

  // Sensors present
  bool backup_sensor = false;   // DS18B20 installed
  bool current_sensor = true;   // ACS712 installed

  // Current thresholds (amps, RMS)
  double comp_min_a = 0.4;      // compressor running should draw at least this
  double comp_max_a = 2.2;      // compressor + fan normally under this
  double heater_min_a = 1.8;    // heater on should add at least this
  double off_max_a = 0.8;       // with everything off, more than this = stuck relay
  double stall_a = 4.5;         // sustained draw above this = stalled compressor
  uint32_t stall_s = 4;

  // Fallback
  double fallback_bias = 1.15;  // run longer / rest shorter than baseline
};

// Learned averages used when sensors fail.
struct Baseline {
  double on_s = 0, off_s = 0, heat_s = 0;
  uint32_t cycles = 0, defrosts = 0;
  bool ready() const { return cycles >= 20; }
};

// The firmware saves this every few minutes and hands it back after a reboot,
// so a crash or power blip doesn't reset the defrost countdown (the stock
// board's problem) or forget the baseline.
struct Persist {
  double run_since_defrost_s = 0;   // compressor run time since last defrost
  double wall_since_defrost_s = 0;  // elapsed time since last defrost
  Baseline bl;
};

struct Inputs {
  uint64_t now_ms = 0;
  double cab_f = NAN;
  double evap_f = NAN;
  double backup_f = NAN;
  double amps = NAN;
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

  // Status
  State state() const { return state_; }
  uint32_t stateSeconds() const { return (uint32_t)((now_ - state_since_) / 1000); }
  Source source() const { return src_; }
  double controlTemp() const { return ctrl_t_; }
  bool alert(Alert a) const { return alerts_[a]; }
  uint32_t alertMask() const;
  Outputs outputs() const { return out_; }
  const Baseline& baseline() const { return p_.bl; }
  Persist persist() const { return p_; }
  double hoursToDefrost() const;
  uint32_t stallCount() const { return stalls_; }
  const char* lastRefusal() const { return refusal_; }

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

  // Defrost
  bool force_defrost_ = false, end_defrost_ = false;
  double heat_on_s_ = 0;   // heater-on time in current defrost
  uint8_t timeouts_ = 0;

  // Current checks
  uint64_t heat_on_since_ = 0, heat_off_since_ = 0;
  bool heat_ = false;
  double comp_low_s_ = 0, heat_low_s_ = 0, heat_stuck_s_ = 0, comp_stuck_s_ = 0;
  double stall_s_ = 0, amps_bad_s_ = 0;
  bool heat_stuck_i_ = false, comp_stuck_i_ = false;
  uint32_t stalls_ = 0;
  bool stalled_ = false;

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
