// Compressor start monitor. Plain C++, shared with the simulator.
//
// Every time the compressor relay closes, it watches the current (one value
// per mains cycle on the board) until it settles at the running level, and
// records the peak, how long the surge lasted, the average during the start,
// and the settled running current. After learning what normal looks like
// (first 30 starts), it compares each new start against that:
//
//   Good   starts look like they always have
//   Watch  starts trending longer, peak shifting, or running current creeping up
//   Bad    a failed start (overload trip / locked rotor) in the last day, or
//          5 slow starts in a row  -> raises the COMP_START alert
//
// Low wall voltage also slows starts, so single slow starts are ignored;
// it reacts to trends.
#pragma once
#include <stdint.h>
#include <math.h>

namespace fc {

enum StartFlags : uint8_t { SF_FAILED = 1, SF_SLOW = 2, SF_LOWRES = 4 };

struct StartRec {
  uint32_t t = 0;          // when (epoch seconds; set by the caller)
  uint16_t peak_ca = 0;    // peak, centiamps
  uint16_t start_ms = 0;   // surge duration, ms (capped)
  uint16_t avg_ca = 0;     // average during the start
  uint16_t run_ca = 0;     // settled running current
  uint8_t flags = 0;
};

// Learned state. The firmware saves it with the other settings.
struct HealthLearn {
  uint32_t n = 0;               // good starts seen
  double base_ms = 0, base_peak = 0, base_run = 0;   // normal (slow average)
  double rec_ms = 0, rec_peak = 0, rec_run = 0;      // recent (fast average)
  uint32_t slow_streak = 0, good_since_fail = 0, fails = 0;
  double since_fail_s = 1e9;    // time since the last failed start
};

class StartMonitor {
 public:
  static constexpr uint32_t LEARN_N = 30;

  // Feed every current sample. dt = seconds between samples (1/60 on the
  // board, 0.1 in the fallback). relay = compressor relay commanded on.
  // Returns true when a start has just been recorded (see last()).
  bool sample(double amps, bool relay, double dt) {
    L.since_fail_s += dt;
    bool done = false;
    if (relay && !prev_relay_) begin(dt);
    else if (!relay && prev_relay_ && cap_) {
      // Relay dropped mid-start: if it had been trying for a while, the
      // controller cut a stall (failed start); a short blip is ignored.
      if (t_ >= 2.0 && peak_ > 1.0) { finish(true, false); done = true; }
      cap_ = false;
    }
    prev_relay_ = relay;
    if (!cap_ || !relay) return done;
    if (isnan(amps)) { cap_ = false; return false; }  // sensor problem, not a start
    t_ += dt;
    if (t_ < 0.05) return false;  // relay contact closing
    if (amps > peak_) peak_ = amps;
    sum_ += amps; nsum_++;
    win_[wi_] = amps; wi_ = (wi_ + 1) % wn_; if (wfill_ < wn_) wfill_++;

    if (t_ > 0.5 && amps < 0.15 && peak_ > 1.0) { finish(true, false); return true; }  // overload tripped
    if (wfill_ == wn_) {
      double mn = 1e9, mx = -1e9, s = 0;
      for (int i = 0; i < wn_; i++) { double v = win_[i]; s += v; if (v < mn) mn = v; if (v > mx) mx = v; }
      double mean = s / wn_;
      // Flat and below stall level (a stalled compressor is flat too, but high).
      if (mean > 0.2 && mean < stall_a && mx - mn <= 0.12 * mean + 0.05) {
        settle_t_ = t_ - wn_ * dt_;
        double tail = 0; int nt = 0;  // running current = newest half of the window
        for (int k = 0; k < (wn_ + 1) / 2; k++) { tail += win_[(wi_ - 1 - k + 2 * wn_) % wn_]; nt++; }
        run_ = tail / nt;
        finish(false, false);
        return true;
      }
    }
    if (t_ >= 30.0) {  // never settled
      if (peak_ > 1.0) { finish(true, false); return true; }  // locked rotor
      cap_ = false;  // never drew start current: dead compressor/wiring, the controller handles that
    }
    return false;
  }

  const StartRec& last() const { return rec_; }
  bool capturing() const { return cap_; }

  // -1 unknown (still learning), 0 good, 1 watch, 2 bad
  int health() const {
    if (L.fails && L.since_fail_s < 86400 && L.good_since_fail < 20) return 2;
    if (L.slow_streak >= 5) return 2;
    if (L.n < LEARN_N) return -1;
    if (L.rec_ms > 1.5 * L.base_ms + 100) return 1;
    if (L.base_peak > 0 && fabs(L.rec_peak / L.base_peak - 1) > 0.3) return 1;
    if (L.base_run > 0 && L.rec_run > 1.25 * L.base_run) return 1;
    return 0;
  }
  static const char* healthName(int h) {
    return h == 2 ? "Bad" : h == 1 ? "Watch" : h == 0 ? "Good" : "Learning";
  }

  HealthLearn L;
  double stall_a = 4.5;  // flat current above this is a stall, not a run (firmware copies the setting)

 private:
  void begin(double dt) {
    cap_ = true; t_ = 0; peak_ = 0; sum_ = 0; nsum_ = 0; run_ = 0; settle_t_ = 0;
    dt_ = dt > 0 ? dt : 0.1;
    wn_ = (int)lround(0.5 / dt_); if (wn_ < 3) wn_ = 3; if (wn_ > 40) wn_ = 40;
    wi_ = 0; wfill_ = 0;
  }
  static uint16_t ca(double a) { double v = a * 100; return v < 0 ? 0 : v > 65535 ? 65535 : (uint16_t)lround(v); }

  void finish(bool failed, bool) {
    cap_ = false;
    StartRec r;
    r.peak_ca = ca(peak_);
    double sms = (failed ? t_ : settle_t_) * 1000.0;
    r.start_ms = sms > 65535 ? 65535 : (uint16_t)lround(sms < 0 ? 0 : sms);
    r.avg_ca = ca(nsum_ ? sum_ / nsum_ : 0);
    r.run_ca = failed ? 0 : ca(run_);
    r.flags = (failed ? SF_FAILED : 0) | (dt_ > 0.05 ? SF_LOWRES : 0);
    if (failed) {
      L.fails++; L.since_fail_s = 0; L.good_since_fail = 0;
    } else {
      double ms = r.start_ms, pk = peak_, run = run_;
      L.good_since_fail++;
      if (L.n < LEARN_N) {  // plain average while learning
        L.n++;
        L.base_ms += (ms - L.base_ms) / L.n; L.base_peak += (pk - L.base_peak) / L.n; L.base_run += (run - L.base_run) / L.n;
        L.rec_ms = L.base_ms; L.rec_peak = L.base_peak; L.rec_run = L.base_run;
      } else {
        L.n++;
        const double a = 0.005, b = 0.2;  // normal adapts over ~200 starts, recent over ~5
        L.base_ms += a * (ms - L.base_ms); L.base_peak += a * (pk - L.base_peak); L.base_run += a * (run - L.base_run);
        L.rec_ms += b * (ms - L.rec_ms); L.rec_peak += b * (pk - L.rec_peak); L.rec_run += b * (run - L.rec_run);
      }
      bool slow = L.n > LEARN_N && ms > 2.0 * L.base_ms + 150;
      if (slow) { r.flags |= SF_SLOW; L.slow_streak++; } else L.slow_streak = 0;
    }
    rec_ = r;
  }

  bool prev_relay_ = false, cap_ = false;
  double t_ = 0, peak_ = 0, sum_ = 0, run_ = 0, settle_t_ = 0, dt_ = 0.1;
  uint32_t nsum_ = 0;
  double win_[40] = {};
  int wn_ = 5, wi_ = 0, wfill_ = 0;
  StartRec rec_;
};

}  // namespace fc
