/*
 * Two-port engine (see dt_twoport.h): the set-up of the user's leads, the error
 * correction and the live sweeps. Plain C and float maths, so the PC simulator
 * runs exactly this code on simulated readings.
 *
 * Included by the port (NANOVNA_F_V2/dipstick.c) and by tools/sim/dt_sim.c, after
 * they define:
 *   freq_t, TP_FLASH_SECTOR-free storage of the record (tp_hw_keep)
 *   static int  tp_hw_s21(freq_t f, float d[2], int slow);  raw S21 at f (slow: the set-up's long average); 0: no data,
 *                                                           2: PORT 2 clipped (too strong), 1: fine
 *   static int  tp_hw_input(void);                          a key or touch is waiting: stop a live pass early
 *   static void tp_hw_keep(void);                           keep tpz (and the settings) through power-off
 *   static void tp_hw_probe(float *db, uint8_t *clip);      Port 2 test: 2 + TP_P2_PATHS levels in dB, and clipping
 *   static int  tp_hw_both(freq_t f, float s11[2], float s21[2], float es[2]);   Balun Check: S11 through the loaded
 *                                                           calibration, raw S21 (returns as tp_hw_s21), and the
 *                                                           calibration's source match Es at f (0 without one)
 *   TP_BUF_A, TP_BUF_B                                      two float [TP_N][2] scratch buffers
 *   TP_OUT                                                  float [TP_N][2]: where corrected readings go (measured[1])
 *   TP_S11                                                  float [TP_N][2]: Balun Check's S11 (measured[0])
 *
 * The correction is the usual response and isolation one, S21a = (S21m - Ex) / Et,
 * with Ex the FLOOR (leads apart) and Et the THRU (ports joined) as measured, not
 * THRU - FLOOR: with clip leads most of the FLOOR is the leads coupling to each
 * other, which is there across a part but not with the reds joined. Inside the
 * unit the leakage is far too small (-70 dB or so) to matter either way.
 *
 * Balun Check reads S11 with each S21 and makes the correction "enhanced": the source
 * (PORT 1's bridge) is not quite 50 ohm, and a part that is far from 50 ohm, like a 4:1
 * read into 50 ohm, sends some power back that the source re-reflects. That changes
 * S21 by the factor 1 / (1 - Es S11), up to a dB or so with a 4:1, so S21 is multiplied
 * back by (1 - Es S11), with Es from the PORT 1 calibration. The THRU's own share of it
 * (Es times PORT 2's small mismatch) is left in: a few hundredths of a dB.
 *
 * Live readings are averaged, pass after pass, up to the last TP_AVG at each point, so
 * the numbers settle instead of flickering. A reading that jumps (2 %, about 0.17 dB, or
 * 5 times the noise; S11 by 0.015) means a part was changed: that point starts over, at once.
 * Smaller changes are followed within a few passes.
 * The set-up takes three readings at every point and averages them, or, if one stands
 * apart (interference, a glitch), the other two: a bad set-up point would otherwise be
 * in every later reading at that frequency.
 *
 * GPL v3 or later, same as NanoVNA-D.
 */
#define TP_MAGIC 0x50325444u                        // "DT2P"
typedef struct {
  uint32_t magic;
  uint16_t n, flags;                                // TP_N; TP_HAVE_*
  uint32_t f0, f1;                                  // the grid it was measured on
  float ks, ki;                                     // scales: value = stored x scale
  int16_t thru[TP_N][2];                            // raw S21, ports joined
  int16_t iso[TP_N][2];                             // raw S21, leads apart: the leakage
  uint8_t noise[TP_N];                              // a live reading's noise, dB under the THRU (0 = not known)
  uint8_t sep;                                      // typical FLOOR depth under the THRU, dB (median)
  float tau;                                        // the THRU's delay (s): taken out before mixing neighbours (zoom)
  uint32_t checksum;
} tp_zero_t;

static tp_zero_t tpz;                               // magic 0: none
static int16_t tp_lo = -1, tp_hi = -1, tp_at = -1;  // live two-port sweep, -1: off
static freq_t tz_f0, tz_f1;                         // zoom: TP_N points evenly from tz_f0 to tz_f1; tz_f1 0: the grid
static uint8_t tp_probing;
static uint8_t tp_s11_on;                           // Balun Check: S11 with S21, and the enhanced correction
static uint16_t tp_npass;                           // finished passes (and probe readings)
static float tp_probe_db[2 + TP_P2_PATHS];
static uint8_t tp_probe_clip[2 + TP_P2_PATHS];
static uint16_t tp_nclip, tp_lastclip;              // points that clipped: this pass so far, the last whole pass
#define TP_AVG 8                                    // live readings averaged at a point, at most
static uint8_t tp_navg[TP_N];                       // how many are in each point's average (0: none yet)
static void tp_avg_reset(void) { memset(tp_navg, 0, sizeof tp_navg); }

static bool tp_zero_ok(const tp_zero_t *z) {
  return z->magic == TP_MAGIC && z->n == TP_N && z->f0 == TP_F0 && z->f1 == TP_F1 && (z->flags & TP_HAVE_THRU);
}
uint8_t tp_flags(void) { return tpz.magic == TP_MAGIC ? (uint8_t)tpz.flags : 0; }
uint16_t tp_passes(void) { return tp_npass; }
float tp_sep_db(void) { return (tp_flags() & TP_HAVE_FLOOR) ? tpz.sep : 0; }
const float *tp_probe_levels(void) { return tp_probe_db; }
const uint8_t *tp_probe_clips(void) { return tp_probe_clip; }
uint16_t tp_clips(void) { return tp_lastclip; }

void tp_live(int i0, int i1) {
  if (i0 < 0 || i1 < i0) { tp_lo = tp_hi = tp_at = -1; tz_f1 = 0; tp_s11_on = 0; tp_avg_reset(); return; }
  if (i1 > TP_N - 1) i1 = TP_N - 1;
  if (i0 != tp_lo || i1 != tp_hi || tz_f1) { tp_at = (int16_t)i0; tp_avg_reset(); }
  tz_f1 = 0;
  tp_lo = (int16_t)i0; tp_hi = (int16_t)i1;
  tp_probing = 0;
}
void tp_live_span(freq_t f0, freq_t f1) {
  if (f0 < TP_F0) f0 = TP_F0;
  if (f1 > TP_F1) f1 = TP_F1;
  if (f1 <= f0) return;
  if (f0 != tz_f0 || f1 != tz_f1 || tp_lo != 0 || tp_hi != TP_N - 1) { tp_at = 0; tp_avg_reset(); }
  tz_f0 = f0; tz_f1 = f1; tp_lo = 0; tp_hi = TP_N - 1;
  tp_probing = 0;
}
void tp_live_s11(int on) { if ((uint8_t)(on != 0) != tp_s11_on) { tp_at = tp_lo; tp_avg_reset(); } tp_s11_on = (uint8_t)(on != 0); }
void tp_probe(int on) { tp_probing = (uint8_t)(on != 0); if (on) { tp_lo = tp_hi = tp_at = -1; tz_f1 = 0; tp_avg_reset(); } }
static freq_t tp_point_f(int i) {
  return tz_f1 ? tz_f0 + (freq_t)((uint64_t)(tz_f1 - tz_f0) * (uint32_t)i / (TP_N - 1)) : tp_freq(i);
}

// Error terms at grid point i: Ex (leakage) and Et (the THRU)
static void tp_terms(int i, float x[2], float t[2]) {
  x[0] = tpz.iso[i][0] * tpz.ki;  x[1] = tpz.iso[i][1] * tpz.ki;
  t[0] = tpz.thru[i][0] * tpz.ks; t[1] = tpz.thru[i][1] * tpz.ks;
}
// Sine of x in -pi .. pi, folded to -pi/2 .. pi/2 and a short series (better than 1e-5). The maths
// library's sinf / cosf would bring about 3 KB of range reduction the small flash can't spare.
static float tp_sin(float x) {
  if (x > 1.5707963f) x = 3.1415927f - x;
  else if (x < -1.5707963f) x = -3.1415927f - x;
  float x2 = x * x;
  return x * (1 - x2 / 6 * (1 - x2 / 20 * (1 - x2 / 42 * (1 - x2 / 72))));
}
// Turn v by a whole turns (any size): the turns are wrapped first, so the angle stays small
static void tp_rot(float v[2], float turns) {
  turns -= (float)(int32_t)(turns + (turns >= 0 ? 0.5f : -0.5f));   // -0.5 .. 0.5
  float a = turns * 6.2831853f, s = tp_sin(a), c = tp_sin(a + (a > 1.5707963f ? -4.712389f : 1.5707963f));
  float r = v[0] * c - v[1] * s;
  v[1] = v[0] * s + v[1] * c; v[0] = r;
}
// The terms at f between grid points (zoom). The THRU turns fast with frequency (cables, the
// unit's own paths): its delay is taken out, the two neighbours mixed, and the delay put back.
static void tp_terms_at(freq_t f, float x[2], float t[2]) {
  float p = tp_pos(f); int i = (int)p;
  if (i > TP_N - 2) i = TP_N - 2;
  float u = p - (float)i;
  float xa[2], ta[2], xb[2], tb[2];
  tp_terms(i, xa, ta); tp_terms(i + 1, xb, tb);
  float wa = (float)tp_freq(i) * tpz.tau, wb = (float)tp_freq(i + 1) * tpz.tau, wf = (float)f * tpz.tau;   // turns
  tp_rot(xa, wa); tp_rot(ta, wa); tp_rot(xb, wb); tp_rot(tb, wb);
  for (int c = 0; c < 2; c++) { x[c] = xa[c] * (1 - u) + xb[c] * u; t[c] = ta[c] * (1 - u) + tb[c] * u; }
  tp_rot(x, -wf); tp_rot(t, -wf);
}
// S21a = (S21m - Ex) / Et, at point i of the live sweep (the grid, or the zoom)
static void tp_apply(int i, float d[2]) {
  if (!(tp_flags() & TP_HAVE_THRU)) return;
  float x[2], t[2];
  if (tz_f1) tp_terms_at(tp_point_f(i), x, t);
  else tp_terms(i, x, t);
  float mr = d[0] - x[0], mi = d[1] - x[1], q = t[0] * t[0] + t[1] * t[1];
  if (q <= 0) return;
  d[0] = (mr * t[0] + mi * t[1]) / q;
  d[1] = (mi * t[0] - mr * t[1]) / q;
}
// Smallest |S21| that still reads true at grid point i: three times a live reading's noise,
// plus a tenth of the leakage (leads move a little between the set-up and the test)
float tp_floor(int i) {
  if (!(tp_flags() & TP_HAVE_FLOOR) || i < 0 || i >= TP_N) return 0;
  float x[2], t[2];
  tp_terms(i, x, t);
  float et = sqrtf(t[0] * t[0] + t[1] * t[1]), ex = sqrtf(x[0] * x[0] + x[1] * x[1]);
  if (et <= 0) return 1;
  float noise = tpz.noise[i] ? expf(-0.11512925f * tpz.noise[i]) : 0.0f;   // 10^(-dB / 20)
  return 3.0f * noise + 0.1f * ex / et;
}

// A live reading's noise at sweep point i, as a share of the THRU (the FLOOR step measured it; a guess without one)
static float tp_noise_at(int i) {
  int g = tz_f1 ? tp_index(tp_point_f(i)) : i;
  uint8_t db = (tp_flags() & TP_HAVE_FLOOR) ? tpz.noise[g] : 0;
  return db ? expf(-0.11512925f * db) : 1e-4f;      // 10^(-dB / 20)
}
// A reading into point i's average: S21, and S11 when Balun Check reads it. One that jumps away from
// the average (2 %, or 5 times the noise; S11 by 0.015) means a part was changed: the point starts over.
static void tp_avg_in(int i, const float d[2], const float g[2]) {
  float *o = TP_OUT[i], *q = TP_S11[i];
  int n = tp_navg[i];
  if (n) {
    float dx = d[0] - o[0], dy = d[1] - o[1], s = tp_noise_at(i);
    bool jump = dx * dx + dy * dy > 4e-4f * (o[0] * o[0] + o[1] * o[1]) + 25.0f * s * s;
    if (tp_s11_on) { float gx = g[0] - q[0], gy = g[1] - q[1]; jump = jump || gx * gx + gy * gy > 2.25e-4f; }
    if (jump) n = 0;
  }
  if (n < TP_AVG) n++;
  if (n == 1) {                                     // the first: as it is
    o[0] = d[0]; o[1] = d[1];
    if (tp_s11_on) { q[0] = g[0]; q[1] = g[1]; }
  } else {
    float w = 1.0f / (float)n;
    o[0] += (d[0] - o[0]) * w; o[1] += (d[1] - o[1]) * w;
    if (tp_s11_on) { q[0] += (g[0] - q[0]) * w; q[1] += (g[1] - q[1]) * w; }
  }
  tp_navg[i] = (uint8_t)n;
}

// Live: points tp_lo..tp_hi, carrying on where the last pass was cut short by a key
static bool tp_sweep(void) {
  if (tp_at < tp_lo || tp_at > tp_hi) { tp_at = tp_lo; tp_nclip = 0; }
  for (; tp_at <= tp_hi; tp_at++) {
    float d[2], g[2] = {0, 0}, es[2] = {0, 0};
    int r = tp_s11_on ? tp_hw_both(tp_point_f(tp_at), g, d, es) : tp_hw_s21(tp_point_f(tp_at), d, 0);
    if (r == 2) tp_nclip++;
    tp_apply(tp_at, d);
    if (tp_s11_on) {                                // S21 x (1 - Es S11): the source's re-reflection taken out
      float k0 = 1.0f - (es[0] * g[0] - es[1] * g[1]), k1 = -(es[0] * g[1] + es[1] * g[0]);
      float re = d[0] * k0 - d[1] * k1;
      d[1] = d[0] * k1 + d[1] * k0; d[0] = re;
    }
    tp_avg_in(tp_at, d, g);
    if (tp_hw_input()) { tp_at++; return false; }
  }
  tp_at = tp_lo;
  tp_lastclip = tp_nclip; tp_nclip = 0;
  tp_npass++;
  return true;
}
// Port 2 test: one set of levels
static bool tp_probe_run(void) {
  tp_hw_probe(tp_probe_db, tp_probe_clip);
  tp_npass++;
  return true;
}

// The whole grid, raw, with the set-up's long average: one reading a point, or three (the THRU). Of three,
// the mean; or, if one stands apart from the closest two (interference, a glitch), the mean of those two.
// Returns 0 if the receiver delivered nothing, else 1 + the number of points where PORT 2 clipped.
static int tp_sweep_raw(float (*out)[2], int reps) {
  int clips = 0;
  for (int i = 0; i < TP_N; i++) {
    float v[3][2];
    int clip = 0;
    for (int k = 0; k < reps; k++) {
      int r = tp_hw_s21(tp_freq(i), v[k], 1);
      if (!r) return 0;
      clip |= r == 2;
    }
    clips += clip;
    out[i][0] = v[0][0]; out[i][1] = v[0][1];
    if (reps < 3) continue;
    float e[3];                                     // e[k]: the squared distance between the two readings other than k
    for (int k = 0; k < 3; k++) {
      const float *a = v[(k + 1) % 3], *b = v[(k + 2) % 3];
      e[k] = (a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]);
    }
    int odd = e[0] <= e[1] ? (e[0] <= e[2] ? 0 : 2) : (e[1] <= e[2] ? 1 : 2);   // left out of the closest pair
    const float *a = v[(odd + 1) % 3], *b = v[(odd + 2) % 3], *c = v[odd];
    float m[2] = {(a[0] + b[0]) * 0.5f, (a[1] + b[1]) * 0.5f};
    float dx = c[0] - m[0], dy = c[1] - m[1], tol = 0.002f * 0.002f * (m[0] * m[0] + m[1] * m[1]);   // 0.2 %: 0.02 dB
    if (dx * dx + dy * dy <= 9.0f * e[odd] + tol) {  // it agrees: the mean of all three
      m[0] = (2.0f * m[0] + c[0]) / 3.0f; m[1] = (2.0f * m[1] + c[1]) / 3.0f;
    }
    out[i][0] = m[0]; out[i][1] = m[1];
  }
  return 1 + clips;
}
static float tp_pack(int16_t (*dst)[2], float (*src)[2]) {
  float m = 0;
  for (int i = 0; i < TP_N; i++)
    for (int c = 0; c < 2; c++) { float a = fabsf(src[i][c]); if (a > m) m = a; }
  float k = m > 0 ? m / 32000.0f : 1.0f;
  for (int i = 0; i < TP_N; i++)
    for (int c = 0; c < 2; c++) { float v = src[i][c] / k; dst[i][c] = (int16_t)(v < 0 ? v - 0.5f : v + 0.5f); }
  return k;
}
static float tp_mag(const float *v) { return sqrtf(v[0] * v[0] + v[1] * v[1]); }
// Delay of a THRU from the slope of its phase, followed up from the bottom of the grid while it turns under 90 degrees a point
static float tp_fit_tau(float (*v)[2]) {
  float prev = 0, unw = 0, sx = 0, sy = 0, sxx = 0, sxy = 0;
  int n = 0;
  for (int i = 0; i < TP_N; i++) {
    float ph = atan2f(v[i][1], v[i][0]);
    if (n) {
      float d = ph - prev;
      while (d > 3.14159265f) d -= 6.2831853f;
      while (d < -3.14159265f) d += 6.2831853f;
      if (d > 1.5707963f || d < -1.5707963f) break;
      unw += d;
    } else unw = ph;
    prev = ph;
    float x = tp_freq(i) * 1e-6f;
    sx += x; sy += unw; sxx += x * x; sxy += x * unw; n++;
  }
  float den = n * sxx - sx * sx;
  if (n < 8 || den <= 0) return 0;
  float tau = -(n * sxy - sx * sy) / den / 6.2831853f * 1e-6f;
  return tau > 0 ? tau : 0;
}

int tp_zero(int step) {
  float (*a)[2] = TP_BUF_A, (*b)[2] = TP_BUF_B;     // both are free while the set-up runs
  tp_lo = tp_hi = tp_at = -1; tz_f1 = 0;
  tp_probing = 0;
  tp_avg_reset();                                   // every later reading changes with the set-up
  if (step == 0) {                                  // THRU: the ports joined, three readings a point
    int r = tp_sweep_raw(b, 3);
    if (!r) return TP_ERR_NODATA;
    memset(&tpz, 0, sizeof tpz);
    tpz.magic = TP_MAGIC; tpz.n = TP_N; tpz.f0 = TP_F0; tpz.f1 = TP_F1;
    tpz.ks = tp_pack(tpz.thru, b);
    tpz.tau = tp_fit_tau(b);
    tpz.ki = 1.0f;                                  // iso all 0: no leakage taken off yet
    tpz.flags = TP_HAVE_THRU;
    tp_hw_keep();
    return r > 1 + TP_N / 20 ? TP_WARN_CLIP : TP_OK;  // a few odd points are not overload
  }
  if (!(tp_flags() & TP_HAVE_THRU)) return TP_ERR_NODATA;
  // FLOOR: the leads apart, twice. The mean is the leakage; the spread, how noisy a live reading is.
  if (!tp_sweep_raw(a, 1) || !tp_sweep_raw(b, 1)) return TP_ERR_NODATA;
  for (int i = 0; i < TP_N; i++) {
    float dr = a[i][0] - b[i][0], di = a[i][1] - b[i][1];
    a[i][0] = (a[i][0] + b[i][0]) * 0.5f; a[i][1] = (a[i][1] + b[i][1]) * 0.5f;
    b[i][0] = sqrtf(dr * dr + di * di);             // a live reading has half the samples: its noise is about |A - B|
    b[i][1] = 0;
  }
  tpz.ki = tp_pack(tpz.iso, a);
  uint8_t sep[TP_N];
  for (int i = 0; i < TP_N; i++) {
    float x[2], t[2];
    tp_terms(i, x, t);
    float et = tp_mag(t);
    float nz = b[i][0];                             // the biggest spread of the neighbours: one pair is a rough guess
    for (int j = i - 2; j <= i + 2; j++) if (j >= 0 && j < TP_N && b[j][0] > nz) nz = b[j][0];
    float n_db = nz > 0 && et > 0 ? 20.0f * log10f(et / nz) : 120.0f;
    tpz.noise[i] = (uint8_t)(n_db < 1 ? 1 : n_db > 120 ? 120 : n_db);
    float ex = tp_mag(x), s_db = ex > 0 && et > 0 ? 20.0f * log10f(et / ex) : 120.0f;
    sep[i] = (uint8_t)(s_db < 0 ? 0 : s_db > 120 ? 120 : s_db);
  }
  int med = 0;                                      // median: the deepest level that half the points reach
  for (int lv = 0; lv <= 120; lv++) {
    int k = 0;
    for (int i = 0; i < TP_N; i++) k += sep[i] >= lv;
    if (k * 2 >= TP_N) med = lv; else break;
  }
  tpz.sep = (uint8_t)med;
  tpz.flags |= TP_HAVE_FLOOR;
  tp_hw_keep();
  return med < 15 ? TP_WARN_NOSEP : TP_OK;
}
