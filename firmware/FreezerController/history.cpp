// Tiered history: every second for an hour (RAM only), minutes for a day (RAM,
// saved hourly), then 10-minute, hourly and daily buckets going back two years.
// The 10-minute/hourly/daily tiers live in flash files, not RAM: each new
// bucket is written straight to its slot (a few per hour), which keeps ~65 KB
// of RAM free for WiFi and HTTPS. Coarse buckets keep min, max
// and average so short excursions don't vanish, plus compressor duty and the
// average current drawn by the compressor and the heater (for energy).
//
// Queries ask for a time window in "seconds ago" (a = older edge, b = newer
// edge). The finest tier that reaches back to a is used, merged down to at
// most n points, and streamed out in pieces so no big string is built.
#include "app.h"
#include <LittleFS.h>

static const int16_t NO_T = INT16_MIN;
static const uint32_t H_MAGIC = 0x46524835;  // "FRH5"
static const uint32_t C_MAGIC = 0x46524331;  // "FRC1" coarse tier files

struct SecPt { int16_t cab10, evap10; uint8_t amps20; uint8_t bits; };  // bits: comp,heat,test,door-open, st<<4
struct MinPt { int16_t cab10, evap10; uint8_t amps20, duty, doors, stflags, ac50, ah50; };  // st low nibble, flags high
struct CoarsePt { int16_t cab10, cmin10, cmax10, evap10, emax10; uint8_t amps20, duty, doors, flags, ac50, ah50; };
// flags: 1 defrost, 2 power out / no data, 4 baseline test, 8 door open
// ac50 / ah50: average current while the compressor / heater relay was on, in 0.02 A

struct Acc {
  uint32_t n = 0;
  double cab = 0, evap = 0;
  uint32_t cabn = 0, evapn = 0, an = 0;
  double cmin = 1e9, cmax = -1e9, emax = -1e9, amps = -1, ac = 0, ah = 0;
  uint32_t comp = 0, doors = 0;
  uint8_t flags = 0, st = 0;
};

static const int SEC_LEN = 3600;
static const int MIN_LEN = 24 * 60;           // a day of minutes
static const int C_LENS[3] = {8 * 24 * 6, 92 * 24, 730};  // 8 days of 10-min, 92 days of hours, 2 years of days
static const uint32_t C_PERIOD[3] = {600, 3600, 86400};

static SecPt* sec = nullptr;
static int sec_head = 0, sec_count = 0;
static MinPt* mins = nullptr;
static int min_head = 0, min_count = 0;
static Acc min_acc;
static uint32_t min_t = 0;
static File cfile[3];                 // coarse tiers: [magic, head, count] + C_LENS[i] points
static bool c_ok[3] = {false, false, false};
static int c_head[3] = {0, 0, 0}, c_count[3] = {0, 0, 0};
static const char* C_FILE[3] = {"/h10m.bin", "/hhour.bin", "/hday.bin"};
static const char* C_FILE_SIM[3] = {"/s10m.bin", "/shour.bin", "/sday.bin"};  // sim mode keeps its own
static Acc c_acc[3];
static uint32_t c_t[3] = {0, 0, 0};

// Until the clock is known after a boot, only the seconds ring records, so the
// gap while the board was off can be filled in first (keeps the time axis true).
static bool synced = false;
static uint32_t saved_epoch = 0, saved_min_t = 0, saved_c_t[3] = {0, 0, 0};

static int16_t t10(double v) { return isnan(v) ? NO_T : (int16_t)lround(v * 10); }
static uint8_t a20(double v) { if (v < 0 || isnan(v)) return 255; long x = lround(v * 20); return (uint8_t)(x > 254 ? 254 : x); }
static uint8_t a50(double v) { if (v < 0 || isnan(v)) return 255; long x = lround(v * 50); return (uint8_t)(x > 254 ? 254 : x); }

bool histBegin() {
  sec = (SecPt*)calloc(SEC_LEN, sizeof(SecPt));
  mins = (MinPt*)calloc(MIN_LEN, sizeof(MinPt));
  return sec && mins;
}

// Opens (or creates) a coarse tier file. Called from histLoad, once sim mode is known.
static void openCoarse(int i, bool sim) {
  const char* name = sim ? C_FILE_SIM[i] : C_FILE[i];
  const size_t want = 12 + sizeof(CoarsePt) * C_LENS[i];
  File f = LittleFS.open(name, "r+");
  int32_t hdr[3] = {0, 0, 0};
  bool good = f && f.size() == want && f.read((uint8_t*)hdr, sizeof hdr) == sizeof hdr && hdr[0] == (int32_t)C_MAGIC &&
              hdr[1] >= 0 && hdr[1] < C_LENS[i] && hdr[2] >= 0 && hdr[2] <= C_LENS[i];
  if (!good) {  // create it full size, empty
    if (f) f.close();
    f = LittleFS.open(name, "w+");
    if (!f) return;
    hdr[0] = (int32_t)C_MAGIC; hdr[1] = 0; hdr[2] = 0;
    f.write((const uint8_t*)hdr, sizeof hdr);
    uint8_t zero[256] = {0};
    for (size_t left = want - 12; left;) { size_t k = left < sizeof zero ? left : sizeof zero; f.write(zero, k); left -= k; }
    f.flush();
  }
  cfile[i] = f;
  c_head[i] = hdr[1];
  c_count[i] = hdr[2];
  c_ok[i] = true;
}

static CoarsePt readCoarse(int i, int slot) {
  CoarsePt c;
  memset(&c, 0, sizeof c);
  c.cab10 = c.cmin10 = c.cmax10 = c.evap10 = c.emax10 = NO_T; c.amps20 = c.ac50 = c.ah50 = 255; c.flags = 2;
  if (!c_ok[i]) return c;
  cfile[i].seek(12 + slot * sizeof(CoarsePt));
  cfile[i].read((uint8_t*)&c, sizeof c);
  return c;
}

static void accAdd(Acc& a, const Sample& s) {
  a.n++;
  if (!isnan(s.cab)) { a.cab += s.cab; a.cabn++; if (s.cab < a.cmin) a.cmin = s.cab; if (s.cab > a.cmax) a.cmax = s.cab; }
  if (!isnan(s.evap)) { a.evap += s.evap; a.evapn++; if (s.evap > a.emax) a.emax = s.evap; }
  if (!isnan(s.amps)) {
    if (s.amps > a.amps) a.amps = s.amps;
    a.an++;
    if (s.comp) a.ac += s.amps;
    if (s.heat) a.ah += s.amps;
  }
  if (s.comp) a.comp++;
  a.doors += s.door_edges;
  a.flags |= (s.st == fc::ST_DEFROST ? 1 : 0) | (s.outage ? 2 : 0) | (s.test ? 4 : 0) | (s.door == 1 ? 8 : 0);
  a.st = s.outage ? 9 : s.st;
}

static MinPt minFrom(const Acc& a) {
  MinPt m;
  m.cab10 = a.cabn ? t10(a.cab / a.cabn) : NO_T;
  m.evap10 = a.evapn ? t10(a.evap / a.evapn) : NO_T;
  m.amps20 = a20(a.amps);
  m.duty = a.n ? (uint8_t)(100 * a.comp / a.n) : 0;
  m.doors = (uint8_t)(a.doors > 255 ? 255 : a.doors);
  m.stflags = (a.st & 0x0F) | (a.flags << 4);
  m.ac50 = a.an ? a50(a.ac / a.an) : 255;
  m.ah50 = a.an ? a50(a.ah / a.an) : 255;
  return m;
}
static CoarsePt coarseFrom(const Acc& a) {
  CoarsePt c;
  c.cab10 = a.cabn ? t10(a.cab / a.cabn) : NO_T;
  c.cmin10 = a.cabn ? t10(a.cmin) : NO_T;
  c.cmax10 = a.cabn ? t10(a.cmax) : NO_T;
  c.evap10 = a.evapn ? t10(a.evap / a.evapn) : NO_T;
  c.emax10 = a.evapn ? t10(a.emax) : NO_T;
  c.amps20 = a20(a.amps);
  c.duty = a.n ? (uint8_t)(100 * a.comp / a.n) : 0;
  c.doors = (uint8_t)(a.doors > 255 ? 255 : a.doors);
  c.flags = a.flags;
  c.ac50 = a.an ? a50(a.ac / a.an) : 255;
  c.ah50 = a.an ? a50(a.ah / a.an) : 255;
  return c;
}
static void pushMin(const MinPt& m) {
  mins[min_head] = m;
  min_head = (min_head + 1) % MIN_LEN;
  if (min_count < MIN_LEN) min_count++;
}
static void pushCoarse(int i, const CoarsePt& c, bool flush = true) {
  if (!c_ok[i]) return;
  cfile[i].seek(12 + c_head[i] * sizeof(CoarsePt));
  cfile[i].write((const uint8_t*)&c, sizeof c);
  c_head[i] = (c_head[i] + 1) % C_LENS[i];
  if (c_count[i] < C_LENS[i]) c_count[i]++;
  if (flush) {
    int32_t hdr[3] = {(int32_t)C_MAGIC, c_head[i], c_count[i]};
    cfile[i].seek(0);
    cfile[i].write((const uint8_t*)hdr, sizeof hdr);
    cfile[i].flush();
  }
}
static void flushCoarse(int i) {
  if (!c_ok[i]) return;
  int32_t hdr[3] = {(int32_t)C_MAGIC, c_head[i], c_count[i]};
  cfile[i].seek(0);
  cfile[i].write((const uint8_t*)hdr, sizeof hdr);
  cfile[i].flush();
}

void histAdd(const Sample& s) {
  if (!sec) return;
  SecPt p;
  p.cab10 = t10(s.cab); p.evap10 = t10(s.evap); p.amps20 = a20(s.amps);
  p.bits = (s.comp ? 1 : 0) | (s.heat ? 2 : 0) | (s.test ? 4 : 0) | (s.door == 1 ? 8 : 0) | ((s.outage ? 9 : s.st) << 4);
  sec[sec_head] = p;
  sec_head = (sec_head + 1) % SEC_LEN;
  if (sec_count < SEC_LEN) sec_count++;
  if (!synced) return;

  accAdd(min_acc, s);
  if (++min_t >= 60) {
    min_t = 0;
    pushMin(minFrom(min_acc));
    min_acc = Acc();
    historyDirty = true;
  }
  for (int i = 0; i < 3; i++) {
    accAdd(c_acc[i], s);
    if (++c_t[i] >= C_PERIOD[i]) {
      c_t[i] = 0;
      pushCoarse(i, coarseFrom(c_acc[i]));
      c_acc[i] = Acc();
    }
  }
}

// Called once the clock is known (epoch), or with 0 if it never comes.
// Fills the time the board was off (since the last save) with "no data".
void histTimeSync(uint32_t now) {
  Lock l;
  if (synced || !mins) return;
  synced = true;
  if (!now || !saved_epoch || now <= saved_epoch) return;
  uint32_t up = (uint32_t)(uptimeMs() / 1000);
  if (now - saved_epoch <= up) return;
  uint32_t gap = now - saved_epoch - up;  // off time (plus up to an hour that wasn't saved yet)
  if (gap > 3u * 365 * 86400) return;     // clock nonsense
  Acc out; out.flags = 2; out.st = 9;
  MinPt m = minFrom(out); m.ac50 = m.ah50 = 255;
  uint32_t nmin = (saved_min_t + gap) / 60;
  for (uint32_t k = 0; k < nmin && k < (uint32_t)MIN_LEN; k++) pushMin(m);
  min_t = (saved_min_t + gap) % 60;
  for (int i = 0; i < 3; i++) {
    CoarsePt c = coarseFrom(out); c.ac50 = c.ah50 = 255;
    uint32_t n = (saved_c_t[i] + gap) / C_PERIOD[i];
    for (uint32_t k = 0; k < n && k < (uint32_t)C_LENS[i]; k++) pushCoarse(i, c, false);
    flushCoarse(i);
    c_t[i] = (saved_c_t[i] + gap) % C_PERIOD[i];
  }
  historyDirty = true;
}
bool histSynced() { return synced; }

int histDoors24h() {
  if (!mins) return 0;
  int n = min_count < 1440 ? min_count : 1440, sum = min_acc.doors;
  for (int k = 0; k < n; k++) sum += mins[(min_head - 1 - k + MIN_LEN) % MIN_LEN].doors;
  return sum;
}

// ------------------------------------------------------------------ queries

// One point in common form, whichever tier it came from.
struct U {
  double cab, cmin, cmax, evap, emax, amps, duty, ac, ah;
  int doors;
  uint8_t flags, st;
};
static double fromT(int16_t v) { return v == NO_T ? NAN : v / 10.0; }
static double fromA(uint8_t v) { return v == 255 ? NAN : v / 20.0; }
static double fromA50(uint8_t v) { return v == 255 ? NAN : v / 50.0; }

enum TierId { T_SEC = 0, T_MIN, T_10M, T_HOUR, T_DAY };
static const char* T_NAME[5] = {"sec", "min", "10m", "hour", "day"};

struct TierSnap { int id, len, head, count; uint32_t period, phase; };

static TierSnap snap(int id) {
  TierSnap t;
  t.id = id;
  if (id == T_SEC) { t.len = SEC_LEN; t.head = sec_head; t.count = sec_count; t.period = 1; t.phase = 0; }
  else if (id == T_MIN) { t.len = MIN_LEN; t.head = min_head; t.count = min_count; t.period = 60; t.phase = min_t; }
  else { int c = id - T_10M; t.len = C_LENS[c]; t.head = c_head[c]; t.count = c_count[c]; t.period = C_PERIOD[c]; t.phase = c_t[c]; }
  return t;
}

// i = index from the oldest point in the snapshot
static U getPoint(const TierSnap& t, int i) {
  U u;
  int slot = (t.head - t.count + i + 2 * t.len) % t.len;
  if (t.id == T_SEC) {
    const SecPt& p = sec[slot];
    uint8_t st = p.bits >> 4;
    double a = fromA(p.amps20);
    u.cab = u.cmin = u.cmax = fromT(p.cab10);
    u.evap = u.emax = fromT(p.evap10);
    u.amps = a; u.duty = (p.bits & 1) ? 100 : 0;
    u.ac = isnan(a) ? NAN : ((p.bits & 1) ? a : 0);
    u.ah = isnan(a) ? NAN : ((p.bits & 2) ? a : 0);
    bool prevDoor = i > 0 && (sec[(slot - 1 + t.len) % t.len].bits & 8);
    u.doors = ((p.bits & 8) && !prevDoor && i > 0) ? 1 : 0;
    u.flags = ((p.bits & 4) ? 4 : 0) | ((p.bits & 8) ? 8 : 0) | (st == 9 ? 2 : 0) | (st == fc::ST_DEFROST ? 1 : 0);
    u.st = st;
  } else if (t.id == T_MIN) {
    const MinPt& p = mins[slot];
    u.cab = u.cmin = u.cmax = fromT(p.cab10);
    u.evap = u.emax = fromT(p.evap10);
    u.amps = fromA(p.amps20); u.duty = p.duty; u.ac = fromA50(p.ac50); u.ah = fromA50(p.ah50);
    u.doors = p.doors; u.flags = p.stflags >> 4; u.st = p.stflags & 0x0F;
  } else {
    const CoarsePt p = readCoarse(t.id - T_10M, slot);
    u.cab = fromT(p.cab10); u.cmin = fromT(p.cmin10); u.cmax = fromT(p.cmax10);
    u.evap = fromT(p.evap10); u.emax = fromT(p.emax10);
    u.amps = fromA(p.amps20); u.duty = p.duty; u.ac = fromA50(p.ac50); u.ah = fromA50(p.ah50);
    u.doors = p.doors; u.flags = p.flags;
    u.st = (p.flags & 2) ? 9 : (p.flags & 1) ? 3 : 1;
  }
  return u;
}

// Merge points [i0, i1) into one.
static U merge(const TierSnap& t, int i0, int i1) {
  double sc = 0, se = 0, sd = 0, sac = 0, sah = 0, mn = 1e9, mx = -1e9, ex = -1e9, am = -1;
  int nc = 0, ne = 0, nd = 0, na = 0, dr = 0;
  uint8_t fl = 0, st = 1;
  for (int i = i0; i < i1; i++) {
    U p = getPoint(t, i);
    if (!isnan(p.cab)) { sc += p.cab; nc++; if (p.cmin < mn) mn = p.cmin; if (p.cmax > mx) mx = p.cmax; }
    if (!isnan(p.evap)) { se += p.evap; ne++; if (p.emax > ex) ex = p.emax; }
    if (!isnan(p.amps) && p.amps > am) am = p.amps;
    if (!isnan(p.ac)) { sac += p.ac; sah += isnan(p.ah) ? 0 : p.ah; na++; }
    sd += p.duty; nd++; dr += p.doors; fl |= p.flags; st = p.st;
  }
  U u;
  u.cab = nc ? sc / nc : NAN; u.cmin = nc ? mn : NAN; u.cmax = nc ? mx : NAN;
  u.evap = ne ? se / ne : NAN; u.emax = ne ? ex : NAN;
  u.amps = am >= 0 ? am : NAN; u.duty = nd ? sd / nd : 0;
  u.ac = na ? sac / na : NAN; u.ah = na ? sah / na : NAN;
  u.doors = dr; u.flags = fl; u.st = st;
  return u;
}

void histQuery(double a, double b, int n, JsonOut& o) {
  if (n < 10) n = 10;
  if (n > 2000) n = 2000;
  if (b < 0) b = 0;
  if (a < b + 1) a = b + 1;
  TierSnap t;
  {
    Lock l;
    int id = T_DAY;
    for (int k = T_SEC; k <= T_DAY; k++) {
      TierSnap s = snap(k);
      if (s.count && s.phase + (double)s.count * s.period >= a) { id = k; break; }
    }
    t = snap(id);
  }
  // index range covering [a, b]; point i's centre is phase + (count-1-i+0.5)*period seconds ago
  int i_old = 0, i_new = -1;
  if (t.count) {
    double fo = t.count - 1 - floor((a - t.phase) / t.period);
    double fn = t.count - 1 - floor((b > t.phase ? b - t.phase : 0) / t.period);
    i_old = fo < 0 ? 0 : (int)fo;
    i_new = fn > t.count - 1 ? t.count - 1 : (int)fn;
  }
  int cnt = i_new - i_old + 1;
  if (cnt < 0) cnt = 0;
  int k = cnt > n ? (cnt + n - 1) / n : 1;
  int nb = cnt ? (cnt + k - 1) / k : 0;
  bool mm = t.id >= T_10M || k > 1;
  double ago0 = t.phase + (t.count - 1 - i_old - (k - 1) / 2.0 + 0.5) * t.period;

  char hdr[160];
  int hl = snprintf(hdr, sizeof hdr, "{\"tier\":\"%s\",\"step\":%lu,\"ago\":%.1f,\"n\":%d", T_NAME[t.id],
                    (unsigned long)(k * t.period), ago0, nb);
  o.write(hdr, hl);
  // One array per field. Each pass locks briefly per small batch, never while sending.
  enum F { F_CAB, F_CMIN, F_CMAX, F_EVAP, F_EMAX, F_AMPS, F_DUTY, F_DOORS, F_FLAGS, F_ST, F_AC, F_AH, F_N };
  static const char* NAMES[F_N] = {"cab", "cab_min", "cab_max", "evap", "evap_max", "amps", "duty", "doors", "flags", "st", "ac", "ah"};
  static const int DECS[F_N] = {2, 1, 1, 2, 1, 2, 0, 0, 0, 0, 3, 3};
  for (int f = 0; f < F_N; f++) {
    o.str(",\""); o.str(NAMES[f]); o.str("\":");
    if (!mm && (f == F_CMIN || f == F_CMAX || f == F_EMAX)) { o.str("null"); continue; }
    o.str("[");
    for (int j = 0; j < nb; j += 25) {
      U batch[25];
      int m = nb - j < 25 ? nb - j : 25;
      {
        Lock l;
        for (int q = 0; q < m; q++) {
          int s0 = i_old + (j + q) * k, s1 = s0 + k;
          if (s1 > i_new + 1) s1 = i_new + 1;
          batch[q] = merge(t, s0, s1);
        }
      }
      for (int q = 0; q < m; q++) {
        if (j + q) o.str(",");
        const U& u = batch[q];
        double v = f == F_CAB ? u.cab : f == F_CMIN ? u.cmin : f == F_CMAX ? u.cmax : f == F_EVAP ? u.evap
                 : f == F_EMAX ? u.emax : f == F_AMPS ? u.amps : f == F_DUTY ? u.duty : f == F_DOORS ? u.doors
                 : f == F_FLAGS ? u.flags : f == F_ST ? u.st : f == F_AC ? u.ac : u.ah;
        o.num(v, DECS[f]);
      }
    }
    o.str("]");
  }
  o.str("}");
}

// ------------------------------------------------------------------ storage

// Minute tier + phases go to flash hourly (coarse tiers are already in their
// files; the seconds ring isn't saved, to spare flash wear).
void histSave() {
  if (simActive || !mins || !synced) return;
  File f = LittleFS.open("/hist5.bin", "w");
  if (!f) return;
  Lock l;
  int32_t hdr[8] = {(int32_t)H_MAGIC, min_head, min_count, (int32_t)nowEpoch(), (int32_t)min_t,
                    (int32_t)c_t[0], (int32_t)c_t[1], (int32_t)c_t[2]};
  f.write((const uint8_t*)hdr, sizeof hdr);
  f.write((const uint8_t*)mins, sizeof(MinPt) * MIN_LEN);
  f.close();
}

void histLoad() {
  if (!mins) return;
  LittleFS.remove("/hist3.bin");  // older formats
  LittleFS.remove("/hist4.bin");
  for (int i = 0; i < 3; i++) openCoarse(i, net.sim_mode);
  if (net.sim_mode) return;  // sim mode starts its fine tiers fresh
  File f = LittleFS.open("/hist5.bin", "r");
  if (!f) return;
  int32_t hdr[8];
  if (f.size() == sizeof hdr + sizeof(MinPt) * MIN_LEN && f.read((uint8_t*)hdr, sizeof hdr) == sizeof hdr &&
      hdr[0] == (int32_t)H_MAGIC && hdr[1] >= 0 && hdr[1] < MIN_LEN && hdr[2] >= 0 && hdr[2] <= MIN_LEN) {
    f.read((uint8_t*)mins, sizeof(MinPt) * MIN_LEN);
    min_head = hdr[1]; min_count = hdr[2];
    saved_epoch = (uint32_t)hdr[3];
    saved_min_t = (uint32_t)hdr[4] % 60;
    for (int i = 0; i < 3; i++) saved_c_t[i] = (uint32_t)hdr[5 + i] % C_PERIOD[i];
  }
  f.close();
}
