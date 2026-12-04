// Tiered history: every second for an hour (RAM only), then minute, 10-minute,
// hourly and daily buckets going back two years. Coarse buckets keep min, max
// and average so short excursions don't vanish, plus compressor duty.
#include "app.h"
#include <LittleFS.h>

static const int16_t NO_T = INT16_MIN;
static const uint32_t H_MAGIC = 0x46524833;  // "FRH3"

struct SecPt { int16_t cab10, evap10; uint8_t amps20; uint8_t bits; };  // bits: comp,heat,test,door-open, st<<4
struct MinPt { int16_t cab10, evap10; uint8_t amps20, duty, doors, stflags; };  // st low nibble, flags high
struct CoarsePt { int16_t cab10, cmin10, cmax10, evap10, emax10; uint8_t amps20, duty, doors, flags; };
// flags: 1 defrost, 2 power out, 4 baseline test, 8 door open

struct Acc {
  uint32_t n = 0;
  double cab = 0, evap = 0;
  uint32_t cabn = 0, evapn = 0;
  double cmin = 1e9, cmax = -1e9, emax = -1e9, amps = -1;
  uint32_t comp = 0, doors = 0;
  uint8_t flags = 0, st = 0;
};

static const int SEC_LEN = 3600;
static const int MIN_LEN = 2 * 24 * 60;       // 2 days of minutes
static const int C_LENS[3] = {8 * 24 * 6, 92 * 24, 730};  // 8 days of 10-min, 92 days of hours, 2 years of days
static const uint32_t C_PERIOD[3] = {600, 3600, 86400};
static const char* C_NAME[3] = {"10m", "hour", "day"};

static SecPt* sec = nullptr;
static int sec_head = 0, sec_count = 0;
static MinPt* mins = nullptr;
static int min_head = 0, min_count = 0;
static Acc min_acc;
static uint32_t min_t = 0;
static CoarsePt* coarse[3] = {nullptr, nullptr, nullptr};
static int c_head[3] = {0, 0, 0}, c_count[3] = {0, 0, 0};
static Acc c_acc[3];
static uint32_t c_t[3] = {0, 0, 0};

static int16_t t10(double v) { return isnan(v) ? NO_T : (int16_t)lround(v * 10); }
static uint8_t a20(double v) { return v < 0 || isnan(v) ? 255 : (uint8_t)min(254L, lround(v * 20)); }

bool histBegin() {
  sec = (SecPt*)calloc(SEC_LEN, sizeof(SecPt));
  mins = (MinPt*)calloc(MIN_LEN, sizeof(MinPt));
  for (int i = 0; i < 3; i++) coarse[i] = (CoarsePt*)calloc(C_LENS[i], sizeof(CoarsePt));
  return sec && mins && coarse[0] && coarse[1] && coarse[2];
}

static void accAdd(Acc& a, const Sample& s) {
  a.n++;
  if (!isnan(s.cab)) { a.cab += s.cab; a.cabn++; a.cmin = min(a.cmin, s.cab); a.cmax = max(a.cmax, s.cab); }
  if (!isnan(s.evap)) { a.evap += s.evap; a.evapn++; a.emax = max(a.emax, s.evap); }
  if (!isnan(s.amps) && s.amps > a.amps) a.amps = s.amps;
  if (s.comp) a.comp++;
  a.doors += s.door_edges;
  a.flags |= (s.st == fc::ST_DEFROST ? 1 : 0) | (s.outage ? 2 : 0) | (s.test ? 4 : 0) | (s.door == 1 ? 8 : 0);
  a.st = s.outage ? 9 : s.st;
}

void histAdd(const Sample& s) {
  if (!sec) return;
  SecPt p;
  p.cab10 = t10(s.cab); p.evap10 = t10(s.evap); p.amps20 = a20(s.amps);
  p.bits = (s.comp ? 1 : 0) | (s.heat ? 2 : 0) | (s.test ? 4 : 0) | (s.door == 1 ? 8 : 0) | ((s.outage ? 9 : s.st) << 4);
  sec[sec_head] = p;
  sec_head = (sec_head + 1) % SEC_LEN;
  if (sec_count < SEC_LEN) sec_count++;

  accAdd(min_acc, s);
  if (++min_t >= 60) {
    min_t = 0;
    const Acc& a = min_acc;
    MinPt m;
    m.cab10 = a.cabn ? t10(a.cab / a.cabn) : NO_T;
    m.evap10 = a.evapn ? t10(a.evap / a.evapn) : NO_T;
    m.amps20 = a20(a.amps);
    m.duty = (uint8_t)(100 * a.comp / a.n);
    m.doors = (uint8_t)(a.doors > 255 ? 255 : a.doors);
    m.stflags = (a.st & 0x0F) | (a.flags << 4);
    mins[min_head] = m;
    min_head = (min_head + 1) % MIN_LEN;
    if (min_count < MIN_LEN) min_count++;
    min_acc = Acc();
    historyDirty = true;
  }
  for (int i = 0; i < 3; i++) {
    accAdd(c_acc[i], s);
    if (++c_t[i] >= C_PERIOD[i]) {
      c_t[i] = 0;
      const Acc& a = c_acc[i];
      CoarsePt c;
      c.cab10 = a.cabn ? t10(a.cab / a.cabn) : NO_T;
      c.cmin10 = a.cabn ? t10(a.cmin) : NO_T;
      c.cmax10 = a.cabn ? t10(a.cmax) : NO_T;
      c.evap10 = a.evapn ? t10(a.evap / a.evapn) : NO_T;
      c.emax10 = a.evapn ? t10(a.emax) : NO_T;
      c.amps20 = a20(a.amps);
      c.duty = (uint8_t)(100 * a.comp / a.n);
      c.doors = (uint8_t)(a.doors > 255 ? 255 : a.doors);
      c.flags = a.flags;
      coarse[i][c_head[i]] = c;
      c_head[i] = (c_head[i] + 1) % C_LENS[i];
      if (c_count[i] < C_LENS[i]) c_count[i]++;
      c_acc[i] = Acc();
    }
  }
}

int histDoors24h() {
  if (!mins) return 0;
  int n = min(1440, min_count), sum = min_acc.doors;
  for (int k = 0; k < n; k++) sum += mins[(min_head - 1 - k + MIN_LEN) % MIN_LEN].doors;
  return sum;
}

// JSON building helpers: arrays of numbers or null
static void put(String& s, bool& first, double v, int dec) {
  if (!first) s += ',';
  first = false;
  if (isnan(v)) { s += "null"; return; }
  char b[16];
  snprintf(b, sizeof b, "%.*f", dec, v);
  s += b;
}
static double fromT(int16_t v) { return v == NO_T ? NAN : v / 10.0; }
static double fromA(uint8_t v) { return v == 255 ? NAN : v / 20.0; }

// Same answer shape as the demo: pick a tier, merge down to <= 600 points.
String histJson(double h) {
  Lock l;
  String cab, cmin, cmax, evap, emax, amps, duty, doors, flags, st;
  bool f1 = true, f2 = true, f3 = true, f4 = true, f5 = true, f6 = true, f7 = true, f8 = true, f9 = true, f10 = true;
  const char* tier;
  int step = 1, periodS = 1;
  bool mm = false;
  if (h <= 1) {
    tier = "sec";
    int n = sec_count;
    step = max(1, (n + 599) / 600);
    periodS = 1;
    int start = (sec_head - n + SEC_LEN) % SEC_LEN;
    for (int i = 0; i < n; i += step) {
      const SecPt& p = sec[(start + i) % SEC_LEN];
      put(cab, f1, fromT(p.cab10), 1); put(evap, f4, fromT(p.evap10), 1); put(amps, f6, fromA(p.amps20), 2);
      put(duty, f7, (p.bits & 1) ? 100 : 0, 0); put(doors, f8, 0, 0);
      put(flags, f9, ((p.bits & 4) ? 4 : 0) | ((p.bits & 8) ? 8 : 0) | ((p.bits >> 4) == 9 ? 2 : 0), 0);
      put(st, f10, p.bits >> 4, 0);
    }
  } else if (h <= 48) {
    tier = "min";
    int n = min((int)ceil(h * 60), min_count);
    step = max(1, (n + 599) / 600);
    periodS = 60;
    int start = (min_head - n + MIN_LEN) % MIN_LEN;
    for (int i = 0; i < n; i += step) {
      double sc = 0, se = 0, am = -1, du = 0; int nc = 0, ne = 0, nd = 0, dr = 0; uint8_t fl = 0, last = 0;
      for (int k = i; k < i + step && k < n; k++) {
        const MinPt& p = mins[(start + k) % MIN_LEN];
        if (p.cab10 != NO_T) { sc += p.cab10 / 10.0; nc++; }
        if (p.evap10 != NO_T) { se += p.evap10 / 10.0; ne++; }
        if (p.amps20 != 255 && p.amps20 / 20.0 > am) am = p.amps20 / 20.0;
        du += p.duty; nd++; dr += p.doors; fl |= p.stflags >> 4; last = p.stflags & 0x0F;
      }
      put(cab, f1, nc ? sc / nc : NAN, 2); put(evap, f4, ne ? se / ne : NAN, 2); put(amps, f6, am >= 0 ? am : NAN, 2);
      put(duty, f7, du / nd, 0); put(doors, f8, dr, 0); put(flags, f9, fl, 0); put(st, f10, last, 0);
    }
  } else {
    int t = h <= 192 ? 0 : h <= 2208 ? 1 : 2;
    tier = C_NAME[t];
    mm = true;
    int n = min((int)ceil(h * 3600 / C_PERIOD[t]), c_count[t]);
    step = max(1, (n + 599) / 600);
    periodS = C_PERIOD[t];
    int start = (c_head[t] - n + C_LENS[t]) % C_LENS[t];
    for (int i = 0; i < n; i += step) {
      double sc = 0, se = 0, mn = 1e9, mx = -1e9, ex = -1e9, am = -1, du = 0; int nc = 0, ne = 0, nd = 0, dr = 0; uint8_t fl = 0;
      for (int k = i; k < i + step && k < n; k++) {
        const CoarsePt& p = coarse[t][(start + k) % C_LENS[t]];
        if (p.cab10 != NO_T) { sc += p.cab10 / 10.0; nc++; mn = min(mn, p.cmin10 / 10.0); mx = max(mx, p.cmax10 / 10.0); }
        if (p.evap10 != NO_T) { se += p.evap10 / 10.0; ne++; ex = max(ex, p.emax10 / 10.0); }
        if (p.amps20 != 255 && p.amps20 / 20.0 > am) am = p.amps20 / 20.0;
        du += p.duty; nd++; dr += p.doors; fl |= p.flags;
      }
      put(cab, f1, nc ? sc / nc : NAN, 2); put(cmin, f2, nc ? mn : NAN, 1); put(cmax, f3, nc ? mx : NAN, 1);
      put(evap, f4, ne ? se / ne : NAN, 2); put(emax, f5, ne ? ex : NAN, 1); put(amps, f6, am >= 0 ? am : NAN, 2);
      put(duty, f7, du / nd, 0); put(doors, f8, dr, 0); put(flags, f9, fl, 0);
      put(st, f10, (fl & 2) ? 9 : (fl & 1) ? 3 : 1, 0);
    }
  }
  String s;
  s.reserve(cab.length() * 6 + 512);
  s = "{\"tier\":\"" + String(tier) + "\",\"step\":" + String(step * periodS) + ",\"cab\":[" + cab + "]";
  if (mm) s += ",\"cab_min\":[" + cmin + "],\"cab_max\":[" + cmax + "],\"evap_max\":[" + emax + "]";
  else s += ",\"cab_min\":null,\"cab_max\":null,\"evap_max\":null";
  s += ",\"evap\":[" + evap + "],\"amps\":[" + amps + "],\"duty\":[" + duty + "],\"doors\":[" + doors +
       "],\"flags\":[" + flags + "],\"st\":[" + st + "]}";
  return s;
}

// Minute + coarse tiers go to flash hourly; the seconds ring doesn't (wear).
void histSave() {
  if (simActive || !mins) return;
  File f = LittleFS.open("/hist3.bin", "w");
  if (!f) return;
  Lock l;
  int32_t hdr[9] = {(int32_t)H_MAGIC, min_head, min_count, c_head[0], c_count[0], c_head[1], c_count[1], c_head[2], c_count[2]};
  f.write((const uint8_t*)hdr, sizeof hdr);
  f.write((const uint8_t*)mins, sizeof(MinPt) * MIN_LEN);
  for (int i = 0; i < 3; i++) f.write((const uint8_t*)coarse[i], sizeof(CoarsePt) * C_LENS[i]);
  f.close();
}

void histLoad() {
  if (!mins) return;
  File f = LittleFS.open("/hist3.bin", "r");
  if (!f) return;
  size_t want = 9 * 4 + sizeof(MinPt) * MIN_LEN;
  for (int i = 0; i < 3; i++) want += sizeof(CoarsePt) * C_LENS[i];
  int32_t hdr[9];
  if (f.size() == want && f.read((uint8_t*)hdr, sizeof hdr) == sizeof hdr && hdr[0] == (int32_t)H_MAGIC &&
      hdr[1] >= 0 && hdr[1] < MIN_LEN && hdr[2] >= 0 && hdr[2] <= MIN_LEN) {
    f.read((uint8_t*)mins, sizeof(MinPt) * MIN_LEN);
    min_head = hdr[1]; min_count = hdr[2];
    for (int i = 0; i < 3; i++) {
      f.read((uint8_t*)coarse[i], sizeof(CoarsePt) * C_LENS[i]);
      int hd = hdr[3 + 2 * i], ct = hdr[4 + 2 * i];
      if (hd >= 0 && hd < C_LENS[i] && ct >= 0 && ct <= C_LENS[i]) { c_head[i] = hd; c_count[i] = ct; }
    }
  }
  f.close();
}
