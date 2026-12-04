// Thermistor math (no hardware code, so the simulator can test it too).
//
// Wiring: 3V3 -- [divider resistor] --+-- ADC pin
//                                     |
//                                [thermistor]
//                                     |
//                                    GND
//
// Temperature uses the Beta model: two numbers (R at 77°F and Beta) describe
// the curve. Calibration adjusts them from known reference points.

#pragma once
#include <math.h>

namespace fc {

struct ThermCal {
  double r25 = 2700.0;   // ohms at 77°F (25°C); Whirlpool spec for these sensors
  double beta = 3950.0;  // curve steepness
};

inline double fToK(double f) { return (f - 32.0) * 5.0 / 9.0 + 273.15; }
inline double kToF(double k) { return (k - 273.15) * 9.0 / 5.0 + 32.0; }

// Thermistor resistance from the voltage at the ADC pin.
inline double thermResistance(double v_mv, double vref_mv, double r_div) {
  if (v_mv <= 0 || v_mv >= vref_mv) return NAN;
  return r_div * v_mv / (vref_mv - v_mv);
}

inline double thermTempF(double r, const ThermCal& c) {
  if (!(r > 0) || !(c.r25 > 0) || !(c.beta > 0)) return NAN;
  double invT = 1.0 / 298.15 + log(r / c.r25) / c.beta;
  return kToF(1.0 / invT);
}

inline double thermResAt(double temp_f, const ThermCal& c) {
  return c.r25 * exp(c.beta * (1.0 / fToK(temp_f) - 1.0 / 298.15));
}

// One known point (e.g. ice water = 32°F): keep Beta, solve R25.
inline ThermCal thermFitOne(const ThermCal& c, double r, double temp_f) {
  ThermCal o = c;
  o.r25 = r / exp(c.beta * (1.0 / fToK(temp_f) - 1.0 / 298.15));
  return o;
}

// Two known points at least ~15°F apart: solve both numbers.
inline bool thermFitTwo(double r1, double t1_f, double r2, double t2_f, ThermCal& out) {
  double d = 1.0 / fToK(t1_f) - 1.0 / fToK(t2_f);
  if (fabs(t1_f - t2_f) < 15 || !(r1 > 0) || !(r2 > 0)) return false;
  double beta = log(r1 / r2) / d;
  if (beta < 2000 || beta > 6000) return false;  // reject nonsense
  out.beta = beta;
  out.r25 = r1 / exp(beta * (1.0 / fToK(t1_f) - 1.0 / 298.15));
  return true;
}

}  // namespace fc
