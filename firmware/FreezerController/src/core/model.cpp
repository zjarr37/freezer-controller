#include "model.h"

namespace fc {

// Deterministic noise so simulator runs are repeatable (and match the JS port).
double FreezerModel::noise(double amp) {
  rng_ = rng_ * 1664525u + 1013904223u;
  return (((double)(rng_ >> 8)) / 16777216.0 - 0.5) * 2.0 * amp;
}

void FreezerModel::reset(double cab, double evap, double frost0) {
  cab_t = cab;
  evap_t = evap;
  frost = frost0;
  rng_ = 12345;
  comp_run_ = heat_on_ = false;
  comp_run_s_ = door_s_ = 0;
  next_door_s_ = p.doors_per_day > 0 ? 86400.0 / p.doors_per_day : 1e12;
  stuck_set_ = false;
  r_cab_ = cab;
  r_evap_ = evap;
  r_bak_ = NAN;
  r_amps_ = 0;
  r_v5_ = 5.05;
  r_door_ = 0;
}

void FreezerModel::doorOpen() {
  cab_t += 1.5;           // warm air in
  frost += 0.02 * p.humidity;  // moisture in
  door_s_ = 30;           // light on for 30 s
}

double FreezerModel::startAmps(double t) {
  if (f.current_dead) return NAN;
  double a = 0.15;  // evap fan
  if (f.comp == CF_STALL) a += 6.0;
  else if (f.comp == CF_OK) {
    if (t <= 0) {  // new start: real starts vary a bit (line voltage, rest time, temperature)
      rng2_ = rng2_ * 1664525u + 1013904223u;
      start_var_ = 1.0 + 0.1 * ((rng2_ >> 8) / 8388608.0 - 1.0);
    }
    a += 1.0 + 4.35 * exp(-t / (0.12 * f.start_slow * start_var_));
  }
  if (door_s_ > 0 || f.door_stuck_open) a += 0.3;
  rng2_ = rng2_ * 1664525u + 1013904223u;
  a += 0.02 * ((rng2_ >> 8) / 8388608.0 - 1.0);
  return a < 0 ? 0 : a;
}

void FreezerModel::step(double dt_total, bool relay_comp, bool relay_heat) {
  while (dt_total > 0) {
    double dt = dt_total > 1.0 ? 1.0 : dt_total;
    dt_total -= dt;

    bool comp_power = relay_comp || f.comp_relay_stuck;
    bool heat_power = relay_heat || f.heat_relay_stuck;
    bool fan = comp_power;                       // fan shares the compressor relay
    comp_run_ = comp_power && f.comp == CF_OK;   // dead/stalled compressor doesn't pump
    heat_on_ = heat_power && !f.heater_open;
    comp_run_s_ = comp_power ? comp_run_s_ + dt : 0;

    // Scheduled door openings
    if (p.doors_per_day > 0) {
      next_door_s_ -= dt;
      if (next_door_s_ <= 0) { doorOpen(); next_door_s_ = 86400.0 / p.doors_per_day; }
    }
    if (door_s_ > 0) door_s_ -= dt;
    bool door_open = door_s_ > 0 || f.door_stuck_open;

    double eff = 1.0 / (1.0 + frost * 0.8);  // frost insulates the coil

    // Coil
    double de = 0;
    if (comp_run_) de += 0.01 * (-25.0 - evap_t);
    if (fan) de += 0.004 * eff * (cab_t - evap_t);
    else de += 0.0005 * (cab_t - evap_t);
    if (heat_on_) de += 0.15;
    double new_e = evap_t + de * dt;
    if (heat_on_ && frost > 0 && new_e >= 32.0) {  // melting holds the coil at 32°F
      double melt = dt / 480.0;
      frost = frost > melt ? frost - melt : 0;
      if (frost > 0) new_e = 32.0;
    }
    if (comp_run_ && evap_t < 32.0) frost += dt / (8.0 * 3600.0) * p.humidity;
    if (new_e > 80) new_e = 80;

    // Cabinet
    double dc = (p.ambient_f - cab_t) / 36000.0;
    if (fan) dc -= 0.0003 * eff * (cab_t - evap_t);
    else dc -= 0.00002 * (cab_t - evap_t);
    if (heat_on_) dc += 0.0004;
    if (door_open) {  // warm, humid room air pouring in
      dc += 0.002;
      frost += dt / 3600.0 * 0.3 * p.humidity;
    }
    cab_t += dc * dt;
    evap_t = new_e;
  }

  // Sensor readings with faults applied
  if (f.cab != SF_STUCK) stuck_set_ = false;
  switch (f.cab) {
    case SF_OPEN: case SF_SHORT: r_cab_ = NAN; break;
    case SF_DRIFT: r_cab_ = cab_t + f.cab_drift_f + noise(0.1); break;
    case SF_STUCK:
      if (!stuck_set_) { stuck_cab_ = r_cab_; stuck_set_ = true; }
      r_cab_ = stuck_cab_;
      break;
    default: r_cab_ = cab_t + noise(0.1); break;
  }
  r_evap_ = (f.evap == SF_OK) ? evap_t + noise(0.1) : NAN;
  if (!f.backup_present) r_bak_ = NAN;
  else r_bak_ = (f.backup == SF_OK) ? cab_t + 0.5 + noise(0.1) : NAN;

  double a = 0;
  bool comp_power = relay_comp || f.comp_relay_stuck;
  if (comp_power) {
    a += 0.15;  // evap fan
    if (f.comp == CF_STALL) a += 6.0;
    else if (f.comp == CF_OK) a += (comp_run_s_ <= 1.0) ? 5.5 : 1.0;  // start surge
  }
  if (heat_on_) a += 3.3;
  bool door_open = door_s_ > 0 || f.door_stuck_open;
  if (door_open) a += 0.3;  // door light
  a += noise(0.02);
  if (a < 0) a = 0;
  r_amps_ = f.current_dead ? NAN : a;
  r_door_ = f.door_sensor != SF_OK ? -2 : (door_open ? 1 : 0);
  r_v5_ = (f.v5_sag ? 4.30 : 5.05) - 0.01 * a + noise(0.01);
}

}  // namespace fc
