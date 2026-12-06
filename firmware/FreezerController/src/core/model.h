// A simple freezer model for the simulator and the on-board sim mode.
// Not physics-grade: tuned so cycles, frost buildup, defrosts and failures
// look like a real upright freezer. Faults can be injected to test the
// controller's reactions.

#pragma once
#include <stdint.h>
#include <math.h>

namespace fc {

enum SensorFault : uint8_t { SF_OK = 0, SF_OPEN, SF_SHORT, SF_DRIFT, SF_STUCK };
enum CompFault : uint8_t { CF_OK = 0, CF_DEAD, CF_STALL };

struct ModelParams {
  double ambient_f = 70.0;
  double doors_per_day = 6.0;   // each opening adds heat and frost
  double humidity = 1.0;        // frost growth multiplier
};

struct Faults {
  uint8_t cab = SF_OK;       // SF_OK / OPEN / SHORT / DRIFT / STUCK
  double cab_drift_f = 10.0;
  uint8_t evap = SF_OK;      // SF_OK / OPEN / SHORT
  uint8_t backup = SF_OK;    // SF_OK / OPEN
  bool backup_present = false;
  bool current_dead = false;
  bool heater_open = false;
  uint8_t comp = CF_OK;
  bool comp_relay_stuck = false;
  bool heat_relay_stuck = false;
  uint8_t door_sensor = SF_OK;  // SF_OK / SF_OPEN (reads as a fault)
  bool door_stuck_open = false; // door left open
  bool v5_sag = false;          // 5 V supply sagging
  double start_slow = 1.0;      // >1 = hard starting (start relay / capacitor going)
};

class FreezerModel {
 public:
  ModelParams p;
  Faults f;
  double cab_t = 0.0;    // cabinet air/food, °F
  double evap_t = -5.0;  // evaporator coil, °F
  double frost = 0.3;    // frost load on the coil (1.0 ~ 8 h of running)

  void reset(double cab = 0.0, double evap = -5.0, double frost0 = 0.3);
  void step(double dt, bool relay_comp, bool relay_heat);
  void doorOpen();

  // Readings as the controller would see them (NAN = sensor fault detected).
  double readCab() const { return r_cab_; }
  double readEvap() const { return r_evap_; }
  double readBackup() const { return r_bak_; }
  double readAmps() const { return r_amps_; }
  int8_t readDoor() const { return r_door_; }
  double readV5() const { return r_v5_; }
  // Per-mains-cycle current during a compressor start, t s after the relay closed.
  double startAmps(double t);
  bool doorIsOpen() const { return door_s_ > 0 || f.door_stuck_open; }

  bool compRunning() const { return comp_run_; }
  bool heaterOn() const { return heat_on_; }

 private:
  double noise(double amp);
  uint32_t rng_ = 12345, rng2_ = 777;
  double start_var_ = 1.0;  // rng2_: start profiles, so they don't shift the main run
  bool comp_run_ = false, heat_on_ = false;
  double comp_run_s_ = 0, door_s_ = 0, next_door_s_ = 14400;
  double stuck_cab_ = 0;
  bool stuck_set_ = false;
  double r_cab_ = 0, r_evap_ = 0, r_bak_ = NAN, r_amps_ = 0, r_v5_ = 5.05;
  int8_t r_door_ = 0;
};

}  // namespace fc
