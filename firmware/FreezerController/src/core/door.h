// Door detection from a 49E hall sensor. Plain C++, shared with the simulator.
//
// Calibration takes two readings: door closed, and door held *barely ajar*
// (the smallest gap that should count as open). It trips halfway between
// them and releases at 30%, so it can be very sensitive without flickering.
//
// Auto-zero: while the door has been shut a while, the "closed" reading slowly
// follows the sensor, so cold and gasket creep don't turn into false alarms.
// It can only move a quarter of the way toward the ajar reading.
#pragma once
#include <math.h>

namespace fc {

struct DoorCalCheck {
  bool ok;
  const char* msg;
};

class DoorSensor {
 public:
  // Readings in mV. Returns 1 open, 0 closed, -1 not calibrated, -2 fault.
  int update(double mv, double closed_mv, double ajar_mv, double dt) {
    if (!(mv >= 50 && mv <= 3250)) { reset(); return -2; }  // unplugged / shorted / NaN
    if (closed_mv <= 0 || ajar_mv <= 0 || fabs(ajar_mv - closed_mv) < MIN_GAP_MV) { reset(); return -1; }
    if (closed_mv != cal_closed_ || ajar_mv != cal_ajar_) {  // new calibration: start over
      cal_closed_ = closed_mv; cal_ajar_ = ajar_mv; zero_ = closed_mv; filt_ = NAN; state_ = -1;
    }
    // Light smoothing on top of the median read (about 2 s to settle).
    filt_ = isnan(filt_) ? mv : filt_ + (mv - filt_) * (dt >= 2 ? 1.0 : dt / 2.0);
    const double span = ajar_mv - closed_mv;      // signed: either magnet pole works
    const double f = (filt_ - zero_) / span;      // 0 = closed, 1 = barely ajar, more = wider
    if (f >= 0.5) state_ = 1;
    else if (f <= 0.3) state_ = 0;
    else if (state_ < 0) state_ = f >= 0.4 ? 1 : 0;

    if (state_ == 0 && f < 0.25) closed_s_ += dt; else closed_s_ = 0;
    if (closed_s_ >= 600) {  // shut 10+ min: drift the zero toward the reading (30 min time constant)
      zero_ += (filt_ - zero_) * (dt / 1800.0);
      const double lim = 0.25 * fabs(span);
      if (zero_ > closed_mv + lim) zero_ = closed_mv + lim;
      if (zero_ < closed_mv - lim) zero_ = closed_mv - lim;
    }
    return state_;
  }

  double zero() const { return zero_; }        // current auto-zeroed closed reading
  double fraction() const {                    // 0 closed .. 1 ajar threshold reading (for the app)
    double span = cal_ajar_ - cal_closed_;
    return (isnan(filt_) || span == 0) ? NAN : (filt_ - zero_) / span;
  }

  // Checks for the calibration buttons.
  static DoorCalCheck checkClosed(double mv) {
    if (!(mv >= 50 && mv <= 3250)) return {false, "Door sensor isn't reading. Check the wiring"};
    if (mv > 2950 || mv < 350)
      return {true, "Saved, but the reading is near the rail (sensor saturated). Move the magnet a little farther away and redo it"};
    return {true, "Closed position saved. Now hold the door barely ajar and tap the other button"};
  }
  static DoorCalCheck checkAjar(double closed_mv, double mv) {
    if (!(mv >= 50 && mv <= 3250)) return {false, "Door sensor isn't reading. Check the wiring"};
    if (closed_mv <= 0) return {true, "Saved. Now calibrate the closed position"};
    if (fabs(mv - closed_mv) < MIN_GAP_MV)
      return {true, "Too close to the closed reading. Use a slightly bigger gap or move the magnet closer"};
    return {true, "Door calibrated"};
  }
  static constexpr double MIN_GAP_MV = 25;

 private:
  void reset() { filt_ = NAN; state_ = -1; closed_s_ = 0; }
  double cal_closed_ = 0, cal_ajar_ = 0, zero_ = 0, filt_ = NAN, closed_s_ = 0;
  int state_ = -1;
};

}  // namespace fc
