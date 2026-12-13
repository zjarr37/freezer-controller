// Tiered history: every second for 15 minutes (RAM only), then minute,
// 10-minute, hourly and daily buckets going back two years.
//
// RAM is the tight resource, so only the seconds ring lives in RAM. The four
// bucket tiers are flash files, and they're APPEND-ONLY: overwriting the middle
// of a LittleFS file rewrites everything after it (slow: it once blocked long
// enough to trip the watchdog). Each tier is two files, "old" and "current";
// points are appended to current, and when it holds a full tier's worth, old is
// deleted and current becomes old. So each tier keeps between 1x and 2x its
// length. Minute points are committed every 10 minutes, coarser tiers as each
// bucket finishes. Coarse buckets keep min, max and
// average so short excursions don't vanish, plus compressor duty and the
// average current drawn by the compressor and the heater (for energy).
//
// Queries ask for a time window in "seconds ago" (a = older edge, b = newer
// edge). The finest tier that reaches back to a is used, merged down to at
// most n points, and streamed out in pieces so no big string is built.
//
// Threads: the control task only touches RAM here (seconds ring, bucket
// accumulators). Finished buckets go into a small queue, and the loop task
// (histPump) writes them to flash, the same task that answers queries, so the
// control task never waits on flash.
#include "app.h"
#include <LittleFS.h>

static const int16_t NO_T = INT16_MIN;
static const uint32_t H_MAGIC = 0x46524836;  // "FRH6" phases file
static const uint32_t C_MAGIC = 0x46524331;  // "FRC1" tier files

struct SecPt { int16_t cab10, evap10; uint8_t amps20; uint8_t bits; uint8_t v5c; };  // bits: comp,heat,test,door-open, st<<4
struct Pt { int16_t cab10, cmin10, cmax10, evap10, emax10; uint8_t amps20, duty, doors, flags, ac50, ah50, v5a, v5m; };
// v5c / v5a / v5m: 5 V rail (average / lowest) as (V - 3.00) x 100, 0 = no reading
struct PtV1 { int16_t cab10, cmin10, cmax10, evap10, emax10; uint8_t amps20, duty, doors, flags, ac50, ah50; };  // before the 5 V fields
static_assert(sizeof(Pt) == 18 && sizeof(PtV1) == 16 && sizeof(SecPt) == 8, "history point sizes");
// flags: 1 defrost, 2 power out / no data, 4 baseline test, 8 door open
// ac50 / ah50: average current while the compressor / heater relay was on, in 0.02 A

struct Acc {
  uint32_t n = 0;
  double cab = 0, evap = 0;
  uint32_t cabn = 0, evapn = 0, an = 0;
  double cmin = 1e9, cmax = -1e9, emax = -1e9, amps = -1, ac = 0, ah = 0;
  double v5 = 0, v5min = 1e9;
  uint32_t v5n = 0;
  uint32_t comp = 0, doors = 0;
  uint8_t flags = 0;
};

static const int SEC_LEN = 15 * 60;  // 15 minutes of seconds
// File tiers: minute (1 day), 10-minute (8 days), hourly (92 days), daily (2 years)
static const int NT = 4;
static const int T_LEN[NT] = {24 * 60, 8 * 24 * 6, 92 * 24, 730};
static const uint32_t T_PERIOD[NT] = {60, 600, 3600, 86400};
static const char* T_TAG[NT] = {"min", "10m", "hour", "day"};

static SecPt* sec = nullptr;
static int sec_head = 0, sec_count = 0;
struct QItem { uint8_t tier; uint8_t commit; Pt p; };
static QueueHandle_t q = nullptr;
static File fOld[NT], fCur[NT];
static bool t_ok[NT] = {false, false, false, false};
static int nOld[NT] = {0}, nCur[NT] = {0};
static char nameOld[NT][16], nameCur[NT][16];
static Acc t_acc[NT];
static uint32_t t_t[NT] = {0};  // seconds into the current bucket

// Door opens over the last 24 h (hourly counts, RAM only)
static uint16_t doorHr[24] = {0};
static int doorHrIdx = 0;
static uint32_t doorHrT = 0;

// Until the clock is known after a boot, only the seconds ring records, so the
// gap while the board was off can be filled in first (keeps the time axis true).
static bool synced = false;
static uint32_t saved_epoch = 0, saved_t[NT] = {0};

static int16_t t10(double v) { return isnan(v) ? NO_T : (int16_t)lround(v * 10); }
static uint8_t a20(double v) { if (v < 0 || isnan(v)) return 255; long x = lround(v * 20); return (uint8_t)(x > 254 ? 254 : x); }
static uint8_t v5code(double v) { if (isnan(v)) return 0; long x = lround((v - 3.0) * 100); return (uint8_t)(x < 1 ? 1 : x > 255 ? 255 : x); }
static uint8_t a50(double v) { if (v < 0 || isnan(v)) return 255; long x = lround(v * 50); return (uint8_t)(x > 254 ? 254 : x); }

bool histBegin() {
  sec = (SecPt*)calloc(SEC_LEN, sizeof(SecPt));
  q = xQueueCreate(16, sizeof(QItem));
  return sec != nullptr && q != nullptr;
}

// ------------------------------------------------------------------ tier files

// Opens a tier's two files. Called from histLoad, once sim mode is known.
static void openTier(int i, bool sim) {
  snprintf(nameOld[i], sizeof nameOld[i], "/%c%s2_a.bin", sim ? 's' : 'h', T_TAG[i]);
  snprintf(nameCur[i], sizeof nameCur[i], "/%c%s2_b.bin", sim ? 's' : 'h', T_TAG[i]);
  {  // "old" is only opened while a query reads it; just get its size here
    File f = LittleFS.open(nameOld[i], "r");
    nOld[i] = f ? (int)(f.size() / sizeof(Pt)) : 0;
    if (f) f.close();
  }
  if (nOld[i] > T_LEN[i]) nOld[i] = T_LEN[i];
  fCur[i] = LittleFS.open(nameCur[i], "a+");
  if (!fCur[i]) return;
  nCur[i] = (int)(fCur[i].size() / sizeof(Pt));
  if (nCur[i] > T_LEN[i]) nCur[i] = T_LEN[i];
  t_ok[i] = true;
}

static int tierCount(int i) { return nOld[i] + nCur[i]; }

// Read cache: queries walk points in order, so read 64 at a time (1 KB) instead
// of one 16-byte seek+read per point (each of which pulled a whole 4 KB buffer
// from flash; a 24 h chart took long enough to starve the control task).
static Pt rc[64];
static int rcTier = -1, rcStart = 0, rcN = 0;
static void rcInvalidate() { rcTier = -1; }

// k = index from the oldest stored point
static Pt readPt(int i, int k) {
  if (rcTier == i && k >= rcStart && k < rcStart + rcN) return rc[k - rcStart];
  Pt c;
  memset(&c, 0, sizeof c);
  c.cab10 = c.cmin10 = c.cmax10 = c.evap10 = c.emax10 = NO_T; c.amps20 = c.ac50 = c.ah50 = 255; c.flags = 2; c.v5a = c.v5m = 0;
  if (!t_ok[i]) return c;
  bool old = k < nOld[i];
  if (old && !fOld[i]) {
    fOld[i] = LittleFS.open(nameOld[i], "r");
    static uint32_t lastErr = 0;
    if (!fOld[i] && millis() - lastErr > 600000UL) { lastErr = millis(); addEvent(EV_INFO, "History file %s couldn't be opened", nameOld[i]); }
  }
  File& f = old ? fOld[i] : fCur[i];
  int at = old ? k : k - nOld[i];
  int avail = (old ? nOld[i] : nCur[i]) - at;  // stay within one file
  if (!f || avail <= 0) return c;
  int n = avail < 64 ? avail : 64;
  f.seek(at * sizeof(Pt));
  int got = (int)(f.read((uint8_t*)rc, n * sizeof(Pt)) / sizeof(Pt));
  if (got <= 0) { rcInvalidate(); return c; }
  rcTier = i; rcStart = k; rcN = got;
  return rc[0];
}

static void commitTier(int i) { if (t_ok[i]) fCur[i].flush(); }

// Appends one point. commit: flush to flash now (minute points: every 10th).
static void pushPt(int i, const Pt& c, bool commit) {
  if (!t_ok[i]) return;
  rcInvalidate();
  if (nCur[i] >= T_LEN[i]) {  // current is full: it becomes old, start a new current
    fCur[i].flush();
    fCur[i].close();
    if (fOld[i]) fOld[i].close();
    LittleFS.remove(nameOld[i]);
    bool renamed = LittleFS.rename(nameCur[i], nameOld[i]);
    nOld[i] = renamed ? nCur[i] : 0;
    fCur[i] = LittleFS.open(nameCur[i], "a+");
    nCur[i] = 0;
    if (!fCur[i]) { t_ok[i] = false; return; }
  }
  fCur[i].write((const uint8_t*)&c, sizeof c);
  nCur[i]++;
  if (commit) fCur[i].flush();
}

// Remembers when the tiers were last committed and where each bucket was, so
// the time the board is off can be filled in after a reboot. Written with each
// minute-tier commit (every 10 min, 24 bytes).
static void savePhases() {
  if (simActive || !synced) return;
  File f = LittleFS.open("/hist6.bin", "w");
  if (!f) return;
  int32_t hdr[6] = {(int32_t)H_MAGIC, (int32_t)nowEpoch(), (int32_t)t_t[0], (int32_t)t_t[1], (int32_t)t_t[2], (int32_t)t_t[3]};
  f.write((const uint8_t*)hdr, sizeof hdr);
  f.close();
}

// ------------------------------------------------------------------ recording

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
  if (!isnan(s.v5)) { a.v5 += s.v5; a.v5n++; if (s.v5 < a.v5min) a.v5min = s.v5; }
  if (s.comp) a.comp++;
  a.doors += s.door_edges;
  a.flags |= (s.st == fc::ST_DEFROST ? 1 : 0) | (s.outage ? 2 : 0) | (s.test ? 4 : 0) | (s.door == 1 ? 8 : 0);
}

static Pt ptFrom(const Acc& a) {
  Pt c;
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
  c.v5a = a.v5n ? v5code(a.v5 / a.v5n) : 0;
  c.v5m = a.v5n ? v5code(a.v5min) : 0;
  return c;
}

void histAdd(const Sample& s) {
  if (!sec) return;
  SecPt p;
  p.cab10 = t10(s.cab); p.evap10 = t10(s.evap); p.amps20 = a20(s.amps); p.v5c = v5code(s.v5);
  p.bits = (s.comp ? 1 : 0) | (s.heat ? 2 : 0) | (s.test ? 4 : 0) | (s.door == 1 ? 8 : 0) | ((s.outage ? 9 : s.st) << 4);
  sec[sec_head] = p;
  sec_head = (sec_head + 1) % SEC_LEN;
  if (sec_count < SEC_LEN) sec_count++;

  doorHr[doorHrIdx] += s.door_edges;
  if (++doorHrT >= 3600) { doorHrT = 0; doorHrIdx = (doorHrIdx + 1) % 24; doorHr[doorHrIdx] = 0; }

  if (!synced) return;
  for (int i = 0; i < NT; i++) {
    accAdd(t_acc[i], s);
    if (++t_t[i] >= T_PERIOD[i]) {
      t_t[i] = 0;
      QItem it;
      it.tier = i;
      it.commit = 0;
      it.p = ptFrom(t_acc[i]);
      if (q) xQueueSend(q, &it, 0);  // written to flash by histPump (loop task)
      t_acc[i] = Acc();
    }
  }
}

// Loop task: writes finished buckets to flash.
void histPump() {
  QItem it;
  while (q && xQueueReceive(q, &it, 0) == pdTRUE) {
    bool commit = it.tier > 0 || nCur[it.tier] % 10 == 9;
    pushPt(it.tier, it.p, commit);
    if (it.tier == 0 && commit) savePhases();
  }
}

// Called once the clock is known (epoch), or with 0 if it never comes.
// Fills the time the board was off (since the last save) with "no data".
// Runs in the loop task (it owns the files); only the phase update takes the lock.
void histTimeSync(uint32_t now) {
  if (synced) return;
  uint32_t up = (uint32_t)(uptimeMs() / 1000);
  bool fill = now && saved_epoch && now > saved_epoch && now - saved_epoch > up && now - saved_epoch - up <= 3u * 365 * 86400;
  uint32_t gap = fill ? now - saved_epoch - up : 0;  // off time (plus up to 10 min that wasn't committed yet)
  if (fill) {
    Acc out; out.flags = 2;
    Pt c = ptFrom(out);
    c.ac50 = c.ah50 = 255;
    for (int i = 0; i < NT; i++) {
      uint32_t n = (saved_t[i] + gap) / T_PERIOD[i];
      for (uint32_t k = 0; k < n && k < (uint32_t)T_LEN[i]; k++) pushPt(i, c, false);
      commitTier(i);
    }
  }
  Lock l;
  if (fill)
    for (int i = 0; i < NT; i++) t_t[i] = (saved_t[i] + gap) % T_PERIOD[i];
  synced = true;
}
bool histSynced() { return synced; }

int histDoors24h() {
  int sum = 0;
  for (int i = 0; i < 24; i++) sum += doorHr[i];
  return sum;
}

// ------------------------------------------------------------------ queries

// One point in common form, whichever tier it came from.
struct U {
  double cab, cmin, cmax, evap, emax, amps, duty, ac, ah, v5, v5min;
  int doors;
  uint8_t flags, st;
};
static double fromT(int16_t v) { return v == NO_T ? NAN : v / 10.0; }
static double fromA(uint8_t v) { return v == 255 ? NAN : v / 20.0; }
static double fromA50(uint8_t v) { return v == 255 ? NAN : v / 50.0; }
static double fromV5(uint8_t v) { return v ? 3.0 + v / 100.0 : NAN; }

enum TierId { T_SEC = 0, T_MIN, T_10M, T_HOUR, T_DAY };
static const char* T_NAME[5] = {"sec", "min", "10m", "hour", "day"};

struct TierSnap { int id, len, head, count; uint32_t period, phase; };

static TierSnap snap(int id) {
  TierSnap t;
  t.id = id;
  if (id == T_SEC) { t.len = SEC_LEN; t.head = sec_head; t.count = sec_count; t.period = 1; t.phase = 0; }
  else { int c = id - T_MIN; t.len = 2 * T_LEN[c]; t.head = 0; t.count = tierCount(c); t.period = T_PERIOD[c]; t.phase = t_t[c]; }
  return t;
}

// i = index from the oldest point in the snapshot
static U getPoint(const TierSnap& t, int i) {
  U u;
  int slot = t.id == T_SEC ? (t.head - t.count + i + 2 * t.len) % t.len : i;
  if (t.id == T_SEC) {
    const SecPt& p = sec[slot];
    uint8_t st = p.bits >> 4;
    double a = fromA(p.amps20);
    u.cab = u.cmin = u.cmax = fromT(p.cab10);
    u.evap = u.emax = fromT(p.evap10);
    u.amps = a; u.duty = (p.bits & 1) ? 100 : 0;
    u.ac = isnan(a) ? NAN : ((p.bits & 1) ? a : 0);
    u.ah = isnan(a) ? NAN : ((p.bits & 2) ? a : 0);
    u.v5 = u.v5min = fromV5(p.v5c);
    bool prevDoor = i > 0 && (sec[(slot - 1 + t.len) % t.len].bits & 8);
    u.doors = ((p.bits & 8) && !prevDoor && i > 0) ? 1 : 0;
    u.flags = ((p.bits & 4) ? 4 : 0) | ((p.bits & 8) ? 8 : 0) | (st == 9 ? 2 : 0) | (st == fc::ST_DEFROST ? 1 : 0);
    u.st = st;
  } else {
    const Pt p = readPt(t.id - T_MIN, slot);
    u.cab = fromT(p.cab10); u.cmin = fromT(p.cmin10); u.cmax = fromT(p.cmax10);
    u.evap = fromT(p.evap10); u.emax = fromT(p.emax10);
    u.amps = fromA(p.amps20); u.duty = p.duty; u.ac = fromA50(p.ac50); u.ah = fromA50(p.ah50);
    u.v5 = fromV5(p.v5a); u.v5min = fromV5(p.v5m);
    u.doors = p.doors; u.flags = p.flags;
    u.st = (p.flags & 2) ? 9 : (p.flags & 1) ? 3 : 1;
  }
  return u;
}

// Merge points [i0, i1) into one.
static U merge(const TierSnap& t, int i0, int i1) {
  double sc = 0, se = 0, sd = 0, sac = 0, sah = 0, mn = 1e9, mx = -1e9, ex = -1e9, am = -1, sv = 0, vmn = 1e9;
  int nc = 0, ne = 0, nd = 0, na = 0, dr = 0, nv = 0;
  uint8_t fl = 0, st = 1;
  for (int i = i0; i < i1; i++) {
    U p = getPoint(t, i);
    if (!isnan(p.cab)) { sc += p.cab; nc++; if (p.cmin < mn) mn = p.cmin; if (p.cmax > mx) mx = p.cmax; }
    if (!isnan(p.evap)) { se += p.evap; ne++; if (p.emax > ex) ex = p.emax; }
    if (!isnan(p.amps) && p.amps > am) am = p.amps;
    if (!isnan(p.ac)) { sac += p.ac; sah += isnan(p.ah) ? 0 : p.ah; na++; }
    if (!isnan(p.v5)) { sv += p.v5; nv++; if (p.v5min < vmn) vmn = p.v5min; }
    sd += p.duty; nd++; dr += p.doors; fl |= p.flags; st = p.st;
  }
  U u;
  u.cab = nc ? sc / nc : NAN; u.cmin = nc ? mn : NAN; u.cmax = nc ? mx : NAN;
  u.evap = ne ? se / ne : NAN; u.emax = ne ? ex : NAN;
  u.amps = am >= 0 ? am : NAN; u.duty = nd ? sd / nd : 0;
  u.ac = na ? sac / na : NAN; u.ah = na ? sah / na : NAN;
  u.v5 = nv ? sv / nv : NAN; u.v5min = nv ? vmn : NAN;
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
    // Finest tier that reaches back to a; if none does yet (fresh start),
    // the one that reaches back furthest, so there's always something to show.
    int id = -1, best = T_SEC;
    double bestSpan = -1;
    for (int k = T_SEC; k <= T_DAY; k++) {
      TierSnap s = snap(k);
      double span = s.count ? s.phase + (double)s.count * s.period : 0;
      if (s.count && span >= a) { id = k; break; }
      if (span > bestSpan) { bestSpan = span; best = k; }
    }
    t = snap(id >= 0 ? id : best);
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
  rcInvalidate();
  int k = cnt > n ? (cnt + n - 1) / n : 1;
  int nb = cnt ? (cnt + k - 1) / k : 0;
  bool mm = t.id >= T_10M || k > 1;
  double ago0 = t.phase + (t.count - 1 - i_old - (k - 1) / 2.0 + 0.5) * t.period;

  char hdr[160];
  int hl = snprintf(hdr, sizeof hdr, "{\"tier\":\"%s\",\"step\":%lu,\"ago\":%.1f,\"n\":%d", T_NAME[t.id],
                    (unsigned long)(k * t.period), ago0, nb);
  o.write(hdr, hl);
  // One array per field. Each pass locks briefly per small batch, never while sending.
  enum F { F_CAB, F_CMIN, F_CMAX, F_EVAP, F_EMAX, F_AMPS, F_DUTY, F_DOORS, F_FLAGS, F_ST, F_AC, F_AH, F_V5, F_V5MIN, F_N };
  static const char* NAMES[F_N] = {"cab", "cab_min", "cab_max", "evap", "evap_max", "amps", "duty", "doors", "flags", "st", "ac", "ah", "v5", "v5_min"};
  static const int DECS[F_N] = {2, 1, 1, 2, 1, 2, 0, 0, 0, 0, 3, 3, 2, 2};
  for (int f = 0; f < F_N; f++) {
    o.str(",\""); o.str(NAMES[f]); o.str("\":");
    if (!mm && (f == F_CMIN || f == F_CMAX || f == F_EMAX || f == F_V5MIN)) { o.str("null"); continue; }
    o.str("[");
    for (int j = 0; j < nb; j += 25) {
      U batch[25];
      int m = nb - j < 25 ? nb - j : 25;
      {
        // The seconds ring is written by the control task: lock for it. File
        // tiers belong to this (loop) task: no lock, so control never waits on flash.
        if (t.id == T_SEC) xSemaphoreTakeRecursive(g_lock, portMAX_DELAY);
        for (int b2 = 0; b2 < m; b2++) {
          int s0 = i_old + (j + b2) * k, s1 = s0 + k;
          if (s1 > i_new + 1) s1 = i_new + 1;
          batch[b2] = merge(t, s0, s1);
        }
        if (t.id == T_SEC) xSemaphoreGiveRecursive(g_lock);
      }
      vTaskDelay(1);  // let other tasks in between batches
      for (int b2 = 0; b2 < m; b2++) {
        if (j + b2) o.str(",");
        const U& u = batch[b2];
        double v = f == F_CAB ? u.cab : f == F_CMIN ? u.cmin : f == F_CMAX ? u.cmax : f == F_EVAP ? u.evap
                 : f == F_EMAX ? u.emax : f == F_AMPS ? u.amps : f == F_DUTY ? u.duty : f == F_DOORS ? u.doors
                 : f == F_FLAGS ? u.flags : f == F_ST ? u.st : f == F_AC ? u.ac : f == F_AH ? u.ah
                 : f == F_V5 ? u.v5 : u.v5min;
        o.num(v, DECS[f]);
      }
    }
    o.str("]");
  }
  o.str("}");
  for (int i = 0; i < NT; i++) if (fOld[i]) fOld[i].close();  // keep few files open
  rcInvalidate();
}

// ------------------------------------------------------------------ storage

// Hourly and before a restart: commit the minute tier. (The seconds ring isn't saved.)
void histSave() {  // loop task
  if (simActive || !synced) return;
  histPump();
  commitTier(0);
  savePhases();
}

// Converts a tier file from before the 5 V fields (16-byte points) to the
// current format, so the history survives the update. Runs once, at boot.
static void migrateV1(const char* from, const char* to) {
  if (!LittleFS.exists(from)) return;
  File in = LittleFS.open(from, "r");
  File out = in && !LittleFS.exists(to) ? LittleFS.open(to, "w") : File();
  if (in && out) {
    PtV1 a[32];
    Pt b[32];
    int n;
    while ((n = (int)(in.read((uint8_t*)a, sizeof a) / sizeof(PtV1))) > 0) {
      for (int k = 0; k < n; k++) {
        memcpy(&b[k], &a[k], sizeof(PtV1));  // same layout up to ah50
        b[k].v5a = b[k].v5m = 0;
      }
      out.write((const uint8_t*)b, n * sizeof(Pt));
    }
  }
  if (out) out.close();
  if (in) in.close();
  LittleFS.remove(from);
}

void histLoad() {
  for (int i = 0; i < NT; i++)
    for (char m : {'h', 's'})
      for (char ab : {'a', 'b'}) {
        char f[20], t[20];
        snprintf(f, sizeof f, "/%c%s_%c.bin", m, T_TAG[i], ab);
        snprintf(t, sizeof t, "/%c%s2_%c.bin", m, T_TAG[i], ab);
        migrateV1(f, t);
      }
  // older formats
  static const char* OLD[] = {"/hist3.bin", "/hist4.bin", "/hist5.bin", "/hmin.bin", "/h10m.bin", "/hhour.bin", "/hday.bin",
                              "/smin.bin", "/s10m.bin", "/shour.bin", "/sday.bin"};
  for (const char* o : OLD) LittleFS.remove(o);
  for (int i = 0; i < NT; i++) openTier(i, net.sim_mode);
  if (net.sim_mode) return;
  File f = LittleFS.open("/hist6.bin", "r");
  if (!f) return;
  int32_t hdr[6];
  if (f.size() == sizeof hdr && f.read((uint8_t*)hdr, sizeof hdr) == sizeof hdr && hdr[0] == (int32_t)H_MAGIC) {
    saved_epoch = (uint32_t)hdr[1];
    for (int i = 0; i < NT; i++) saved_t[i] = (uint32_t)hdr[2 + i] % T_PERIOD[i];
  }
  f.close();
}
