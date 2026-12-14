// PC simulator for the Dude Tested interface. Compiles the real
// vna_modules/dt_analyzer.c, dt_ui.c, dt_screens.c, dt_gfx.c and dt_fonts.c
// against stand-ins for the NanoVNA hardware: a simulated antenna, calibration
// parts on PORT 1, jog switch, touch screen and LCD. A script then walks every
// path, checks where each action lands, and saves each screen.
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include <complex.h>
#include <stddef.h>
#include "golden.h"
#if defined(DT_FV2) && !defined(DT_SHOT)
#define DT_SHOT                 // the F V2's screenshots (NANOVNA_F_V2/shot.c), onto a simulated drive chip
#endif

//------------------------------------------------------------------------------
// Firmware stand-ins
//------------------------------------------------------------------------------
typedef uint32_t freq_t;
typedef uint32_t systime_t;
#define SWEEP_POINTS_MAX 201
#ifdef DT_V2
#define SAVEAREA_MAX 5        // the NanoVNA V2_2 port's slots
#else
#define SAVEAREA_MAX 7
#endif
#define TRACES_MAX 4
#define LCD_WIDTH 480
#define LCD_HEIGHT 320
#define SPI_BUFFER_SIZE 2048
#define INFINITY_F INFINITY
#define vna_isinff(x) isinf(x)
#define vna_sqrtf(x) sqrtf(x)
#define MS2ST(ms) ((systime_t)(ms))
#define __DT_ANALYZER__
#define __DT_UI__
#define __LCD_BRIGHTNESS__
enum { ST_START, ST_STOP, ST_CENTER, ST_SPAN, ST_CW };
#define SWEEP_POINTS_MIN 21
#define FREQUENCY_MIN 600
#define FREQUENCY_MAX 2700000000U
enum { TRC_LOGMAG = 0, TRC_SMITH = 3, TRC_SWR = 6, TRC_R = 9, TRC_X = 10 };
#define MEASURE_NONE 0
#define MEASURE_DT_ANALYZER 7
#define MEASURE_UPD_SWEEP 1
#define CALSTAT_APPLY 0x100
#define CAL_LOAD 0
#define CAL_OPEN 1
#define CAL_SHORT 2
#define CAL_THRU 3
#define CAL_ISOLN 4
#define CALSTAT_ED 0x01
#define CALSTAT_ES 0x20
#define CALSTAT_ER 0x40
#define REDRAW_PLOT 0x01
#define REDRAW_ALL  0x02
#define UI_NORMAL 0
#define OP_LEVER 1
#define OP_TOUCH 2
#define EVT_BUTTON_SINGLE_CLICK 0x01
#define EVT_BUTTON_DOWN_LONG    0x04
#define EVT_UP   0x10
#define EVT_DOWN 0x20
#define EVT_TOUCH_NONE     0
#define EVT_TOUCH_DOWN     1
#define EVT_TOUCH_PRESSED  2
#define EVT_TOUCH_RELEASED 3
#define BUTTON_UP   1
#define BUTTON_DOWN 2
#define BUTTON_PUSH 4
#define VNA_MODE(x) 0

typedef struct { freq_t lo, hi; const char *name; } dt_band_t;
#ifdef DT_V2
#define DT_BAND_COUNT     26
#else
#define DT_BAND_COUNT     24
#endif
#define DT_BAND_HF_FIRST    0
#define DT_BAND_VU_FIRST   10
#define DT_BAND_LORA_FIRST 16
#define DT_BAND_SVC_FIRST  19
enum {
  DT_MODE_BAND = 0, DT_MODE_CW, DT_MODE_DIGI, DT_MODE_SSB, DT_MODE_AM, DT_MODE_FM, DT_MODE_COUNT
};
enum { DT_ITU_R1 = 1, DT_ITU_R2 = 2, DT_ITU_R3 = 3 };
typedef struct { uint8_t flags, stamp; float swr, r, x; freq_t f_dip, bw_lo, bw_hi; } dt_result_t;
extern const dt_band_t dt_bands[DT_BAND_COUNT];
extern int8_t dt_mode;
extern int8_t dt_itu;
freq_t dt_band_lo(int b);
freq_t dt_band_hi(int b);
freq_t dt_band_center(int b);

typedef struct {
  freq_t _cal_frequency0, _cal_frequency1, _frequency0, _frequency1;
  uint16_t _cal_status, _sweep_points, _cal_sweep_points;
  uint8_t _reserved;
  float _cal_data[5][SWEEP_POINTS_MAX][2];
} properties_t;
#define DT_CAL_IMPORTED 0xD1
#define DT_LOG(...) do {} while (0)
#define DT_CAL_FROM_SD 0xD2
#define DT_CAL_STARTER 0xD3
static struct { uint8_t _reserved; float _cal_data[5][SWEEP_POINTS_MAX][2]; } current_props;
static int import_calls;
static int dt_import_old_cal(void) { import_calls++; return 0; }

static struct { uint8_t _reserved[4]; uint8_t _brightness; uint8_t _band_mode; } config = {{0}, 70, 0};
static int band_mode_set = -1;
static void si5351_set_band_mode(uint16_t t) { band_mode_set = t; }
static properties_t slots[SAVEAREA_MAX]; static bool slot_used[SAVEAREA_MAX];
static uint16_t cal_status; static freq_t cal_frequency0, cal_frequency1; static uint16_t cal_sweep_points;
static float cal_data[5][SWEEP_POINTS_MAX][2];
static freq_t frequency0 = 50000, frequency1 = 900000000; static int sweep_points = 101;
static float measured[2][SWEEP_POINTS_MAX][2];
static struct { bool enabled; int type; } trace[TRACES_MAX] = {{true, 0}, {true, 0}, {false, 0}, {false, 0}};
static int ui_mode = UI_NORMAL, measure_mode, rotation, brightness_set, touch_cal_runs, config_saves;
static uint16_t last_button, operation_requested;
static systime_t sim_now = 1000;
static uint16_t spi_buffer[SPI_BUFFER_SIZE];
static uint32_t scratch[8020 / 4];
#ifndef DT_SCALE2
#define DT_SCALE2 2             // 3: the NanoVNA-F V2's 480 x 720 (build with dt_fonts_x15.c)
#endif
#define SIM_DW (320 * DT_SCALE2 / 2)
#ifdef DT_FV2
#define SIM_DH (532 * DT_SCALE2 / 2)   // the F V2's taller layout (DT_H in dt_gfx.h)
#else
#define SIM_DH (480 * DT_SCALE2 / 2)
#endif
static uint8_t fb[SIM_DH][SIM_DW][3];

static systime_t chVTGetSystemTimeX(void) { return sim_now; }
static void chThdSleepMilliseconds(int ms) { sim_now += ms; }
static freq_t getFrequency(int i) { return frequency0 + (uint64_t)(frequency1 - frequency0) * i / (sweep_points - 1); }
static freq_t getFrequencyStep(void) { return (frequency1 - frequency0) / (sweep_points - 1); }
static freq_t get_sweep_frequency(int t) { return t == ST_CENTER ? frequency0 / 2 + frequency1 / 2 : t == ST_START ? frequency0 : frequency1; }
static float linear(const float *v) { return sqrtf(v[0] * v[0] + v[1] * v[1]); }
#define VNA_PI 3.14159265358979323846f
#define vna_atan2f atan2f
static inline void vna_sincosf(float a, float *sn, float *cs) { a *= 2 * VNA_PI; *sn = sinf(a); *cs = cosf(a); }
#define vna_log10f_x_10(x) (10.0f * log10f(x))
typedef struct { uint8_t flags; float delay; float loss_lo, loss_hi; freq_t f_lo, f_hi; } dt_cable_t;   // as in nanovna.h
#define DT_CABLE_VALID   0x01
#define DT_CABLE_SHORT   0x02
#define DT_CABLE_LOADED  0x04
#define DT_CABLE_ALIAS   0x08
#define DT_CFG_FLAGS_RAW  config._reserved[1]
#define DT_FLAG_Z75       0x10
float dt_port_z(void);
static void dt_rereference(const float *v, float *o);   // in dt_analyzer.c, as on the H4
static float swr(int i, const float *v) { (void)i; float g[2]; dt_rereference(v, g); float x = linear(g); return x > 0.99f ? INFINITY : (1 + x) / (1 - x); }
static float resistance(int i, const float *v) { (void)i; float complex g = v[0] + I * v[1]; return crealf(50 * (1 + g) / (1 - g)); }
static float reactance(int i, const float *v) { (void)i; float complex g = v[0] + I * v[1]; return cimagf(50 * (1 + g) / (1 - g)); }
static void set_trace_type(int t, int ty, int ch) { (void)ch; trace[t].type = ty; }
static void set_trace_enable(int t, bool e) { trace[t].enabled = e; }
static void plot_set_measure_mode(int m) { measure_mode = m; }
static void request_to_redraw(int f) { (void)f; }
static const properties_t *get_properties(int id) { return slot_used[id] ? &slots[id] : NULL; }
static void set_sweep_points(int n) { sweep_points = n; }
static void set_sweep_frequency(int t, freq_t f) {
  if (t == ST_CW) { frequency0 = frequency1 = f; return; }
  if (t == ST_START) { frequency0 = f; if (frequency1 < f) frequency1 = f; }
  else { frequency1 = f; if (frequency0 > f) frequency0 = f; }
}
static int load_properties(int id) {
  const properties_t *p = &slots[id];
  cal_status = p->_cal_status; cal_frequency0 = p->_cal_frequency0; cal_frequency1 = p->_cal_frequency1;
  cal_sweep_points = p->_cal_sweep_points; frequency0 = p->_frequency0; frequency1 = p->_frequency1; sweep_points = p->_sweep_points;
  current_props._reserved = p->_reserved;
  return 0;
}
static int sim_flash_bad;              // pretend flash did not keep a calibration
static bool caldata_verify(int id) { return slot_used[id] && !sim_flash_bad; }
static int caldata_save(int id) {
  slots[id] = (properties_t){cal_frequency0, cal_frequency1, frequency0, frequency1, cal_status, sweep_points, cal_sweep_points, current_props._reserved};
  memcpy(slots[id]._cal_data, cal_data, sizeof cal_data);
  slot_used[id] = true;
  return 0;
}
static int adc_vbat_read(void) { return 3950; }
static int config_save(void) { config_saves++; return 0; }
static void lcd_set_rotation(uint8_t r) { rotation = r; }
static void lcd_set_flip(bool f) { rotation = f ? 2 : 0; }
static void lcd_setBrightness(int b) { brightness_set = b; }
static void ui_mode_normal(void) { ui_mode = UI_NORMAL; }
static int sim_finger_down(void);
static int touch_cal_finger_down;   // times the routine was entered with a finger still on the screen
void dt_ui_landscape(bool on);
static int touch_cal_rotation;      // the screen rotation while the routine ran
// as ui.c: the routine turns the screen to landscape itself, and back
static void ui_touch_cal_exec(void) {
  dt_ui_landscape(true);
  touch_cal_runs++; if (sim_finger_down()) touch_cal_finger_down++;
  touch_cal_rotation = rotation;
  dt_ui_landscape(false);
}
static void *plot_scratch_memory(uint32_t *size) { *size = sizeof scratch; return scratch; }
static void lcd_bulk(int x, int y, int w, int h) {
  for (int r = 0; r < h; r++)
    for (int c = 0; c < w; c++) {
      uint16_t v = spi_buffer[r * w + c]; v = (uint16_t)((v >> 8) | (v << 8));
      fb[y + r][x + c][0] = ((v >> 11) & 31) * 255 / 31; fb[y + r][x + c][1] = ((v >> 5) & 63) * 255 / 63; fb[y + r][x + c][2] = (v & 31) * 255 / 31;
    }
}

//------------------------------------------------------------------------------
// Simulated world: an antenna (sum of series-RLC resonances) and the cal parts
//------------------------------------------------------------------------------
enum { PART_ANTENNA, PART_OPEN, PART_SHORT, PART_LOAD, PART_NOTHING, PART_CABLE, PART_CLIP_OPEN, PART_CLIP_SHORT };
// Cable on PORT 1: length, velocity factor, far end (+1 open, -1 short, 0.1 an antenna), loss k*sqrt(MHz) dB per 10 m
static double cab_len = 10, cab_vf = 0.78, cab_end = 1, cab_k = 0.05, cab_z0 = 50; static int cab_disp;
static int attached = PART_ANTENNA;
static struct { double fr, rr, q; } res[4] = {{14.05e6, 60, 12}}; static int n_res = 1;

static double complex antenna_gamma(double f) {
  // Parallel combination of series resonances (a fan dipole / multiband vertical)
  double complex y = 0;
  for (int k = 0; k < n_res; k++) y += 1.0 / (res[k].rr + I * res[k].rr * res[k].q * (f / res[k].fr - res[k].fr / f));
  double complex z = 1.0 / y;
  return (z - 50) / (z + 50);
}
// Clip leads: 50 cm of RG-316, then two 30 cm clip wires (a 300 ohm pair), apart (with 1.5 pF across)
// or clamped together. Open and short are no longer opposite at the clip tips: about 120 degrees
// apart at 15 MHz, under 90 at 31 MHz, and the short reads a little smaller. DipStick V0.14's
// check took that for a LOAD (it happened on a Rev.C with clip leads); V0.15's lets it through.
static double complex clip_gamma(int shorted, double f) {
  double b = 2 * M_PI * f / 299792458.0, zc = 300, len = 0.30, t = tan(b * len);
  double complex zin = I * zc * t;                 // shorted: the pair is an inductive stub
  if (!shorted) { double complex zl = 1.0 / (I * 2 * M_PI * f * 1.5e-12); zin = zc * (zl + I * zc * t) / (zc + I * zl * t); }
  double loss = shorted ? 0.97 : 0.995;            // the short's current meets the wires' resistance; the open barely loses
  return loss * (zin - 50) / (zin + 50) * cexp(-I * 2 * 2 * M_PI * f * 0.5 / (0.69 * 299792458.0));
}
static double complex part_gamma(int part, double f) {
  switch (part) {
    case PART_CLIP_OPEN: return clip_gamma(0, f);
    case PART_CLIP_SHORT: return clip_gamma(1, f);
    case PART_OPEN: case PART_NOTHING: return 1;
    case PART_SHORT: return -1;
    case PART_LOAD: return 0;
    case PART_CABLE: {
      double loss_db = cab_k * sqrt(f / 1e6) * cab_len / 10;          // one way
      // Real coax: skin-effect loss comes with an equal extra phase lag (alpha = beta_extra, in nepers)
      double extra = cab_disp * 2 * loss_db / 8.686;
      if (cab_z0 != 50 && (cab_end == 1 || cab_end == -1)) {
        double complex gl = loss_db / 8.686 + I * (2 * M_PI * f * cab_len / (cab_vf * 299792458.0) + extra / 2);
        double complex t = ctanh(gl), zin = cab_end > 0 ? cab_z0 / t : cab_z0 * t;
        return (zin - 50) / (zin + 50);
      }
      return cab_end * pow(10, -2 * loss_db / 20) * cexp(-I * (4 * M_PI * f * cab_len / (cab_vf * 299792458.0) + extra));
    }
  }
  return antenna_gamma(f);
}
// Raw (uncalibrated) reading: 0.93 gain and the internal path delay rotate the phase
// weak_uhf: like a real H4 above 900 MHz, where the generator runs on harmonics and the raw signal is far weaker
// weak_all: a unit whose raw signal is small on every band (an OPEN reads about 0.09)
static int weak_uhf, weak_all;
// real_h4: raw readings recorded from a real NanoVNA-H4 (hardware 4.3_MS, DT-1.12) over USB, at the
// OPEN, SHORT and LOAD steps of the three calibration ranges. Between the listed points: straight lines.
// load_scale makes the LOAD read that much larger, for a unit with a worse bridge than the one measured.
static int real_h4; static double load_scale = 1.0;
static const double h4_raw[][7] = {   // Hz, open re im, short re im, load re im
  {1.5e6, 0.6606, -0.0001, -0.8798, -0.0051, 0.0088, -0.0012},
  {31e6, 0.6589, -0.0609, -0.8747, 0.0874, 0.0087, -0.0052},
  {45e6, 0.6564, -0.0884, -0.8697, 0.1262, 0.0146, -0.0083},
  {152.5e6, 0.5961, -0.2726, -0.7656, 0.3772, 0.0070, -0.0268},
  {260e6, 0.4918, -0.4483, -0.5944, 0.5897, -0.0086, -0.0416},
  {367.5e6, 0.3243, -0.5658, -0.3425, 0.6930, -0.0288, -0.0480},
  {475e6, 0.1641, -0.6363, -0.1328, 0.7086, -0.0507, -0.0490},
  {800e6, -0.3129, -0.5914, 0.2461, 0.4881, -0.1092, -0.0102},
  {850e6, -0.3685, -0.5612, 0.2674, 0.4497, -0.1161, -0.0032},
  {900e6, -0.4159, -0.5338, 0.2809, 0.4175, -0.1223, 0.0032},
  {901e6, -0.4454, -0.4631, 0.2982, 0.3621, -0.1181, 0.0128},
  {950e6, -0.4763, -0.4105, 0.3013, 0.3210, -0.1199, 0.0214},
  {1000e6, -0.4975, -0.3659, 0.3004, 0.2858, -0.1206, 0.0286},
};
static double complex h4_reading(int col, double f) {
  int n = (int)(sizeof h4_raw / sizeof h4_raw[0]), k = 0;
  while (k < n - 2 && f > h4_raw[k + 1][0]) k++;
  double t = (f - h4_raw[k][0]) / (h4_raw[k + 1][0] - h4_raw[k][0]);
  if (t < 0) t = 0;
  if (t > 1) t = 1;
  return (h4_raw[k][col] + t * (h4_raw[k + 1][col] - h4_raw[k][col])) + I * (h4_raw[k][col + 1] + t * (h4_raw[k + 1][col + 1] - h4_raw[k][col + 1]));
}
static double complex raw_reading(int part, double f) {
  if (real_h4 && part == PART_OPEN) return h4_reading(1, f);
  if (real_h4 && part == PART_SHORT) return h4_reading(3, f);
  if (real_h4 && part == PART_LOAD) return load_scale * h4_reading(5, f);
  double gain = weak_all ? 0.09 : weak_uhf && f > 900e6 ? 0.15 : 0.93;
  return gain * part_gamma(part, f) * cexp(-I * 2 * M_PI * f * 1.2e-9) + 0.02;
}

static int glitch;
static void sim_sweep(void) {
  for (int i = 0; i < sweep_points; i++) {
    double f = getFrequency(i);
    double complex g = (cal_status & CALSTAT_APPLY) ? part_gamma(attached, f) : raw_reading(attached, f);
    if (glitch && sweep_points > 50 && (i == 23 || i == 117)) g = -g;   // one-point spikes, as at a generator mode change
    measured[0][i][0] = creal(g); measured[0][i][1] = cimag(g);
  }
}
static void cal_collect(int type) {
  if (cal_frequency0 != frequency0 || cal_frequency1 != frequency1 || cal_sweep_points != sweep_points) {
    cal_status = 0; cal_frequency0 = frequency0; cal_frequency1 = frequency1; cal_sweep_points = sweep_points;
  }
  for (int i = 0; i < sweep_points; i++) {
    double complex g = raw_reading(attached, getFrequency(i));
    cal_data[type][i][0] = creal(g); cal_data[type][i][1] = cimag(g);
  }
  sim_now += 800;
}
static void cal_done(void) { cal_status |= CALSTAT_APPLY; }
static void dt_sweep_now(freq_t lo, freq_t hi, uint16_t points) {
  set_sweep_points(points); set_sweep_frequency(ST_START, lo); set_sweep_frequency(ST_STOP, hi); sim_sweep();
}

// Scripted input
static uint16_t q_btn, q_release; static int q_touch_x = -1, q_touch_y = -1, q_touch_phase;
// Jog held: get_buttons reports the direction until sim_now passes hold_until
static systime_t hold_until; static int hold_mask;
static int get_buttons(void) { return sim_now < hold_until ? hold_mask : 0; }
static systime_t last_button_down_ticks;
static uint16_t btn_check(void) { uint16_t v = q_btn; q_btn = 0; return v; }
static uint16_t btn_wait_release(void) { return q_release; }
// A tap as the firmware sees it: PRESSED once, DOWN while the finger rests, RELEASED once, then NONE
static int q_touch_hold;
static int sim_finger_down(void) { return q_touch_phase == 2; }
static int sim_console_waiting;                     // a console command is queued for the sweep thread
static bool dt_console_waiting(void) { return sim_console_waiting != 0; }
static int sim_touch_stuck;                          // a touch sent over USB: it stays down until `release`
static int q_touch_hold_n = 3;                       // polls a tap stays down (10 ms each)
static int q_touch_gap_at = -1, q_touch_gap_n;        // a held finger that the panel misses for a few polls
static int touch_check(void) {
  if (q_touch_phase == 1) { q_touch_phase = 2; q_touch_hold = q_touch_hold_n; return EVT_TOUCH_PRESSED; }
  if (q_touch_phase == 2 && q_touch_hold == q_touch_gap_at && q_touch_gap_n > 0) {   // missed: up, then pressed again
    if (q_touch_gap_n-- == 2) return EVT_TOUCH_RELEASED;
    if (q_touch_gap_n == 0) { q_touch_hold--; return EVT_TOUCH_PRESSED; }
    return EVT_TOUCH_NONE;
  }
  if (q_touch_phase == 2) { if (sim_touch_stuck || q_touch_hold-- > 0) return EVT_TOUCH_DOWN; q_touch_phase = 0; return EVT_TOUCH_RELEASED; }
  return EVT_TOUCH_NONE;
}
static void touch_position(int *x, int *y) { *x = q_touch_x; *y = q_touch_y; }

// Saved-results flash page: starts full of leftovers from an old calibration slot
#define DT_RESULTS_SIZE 0x800
static uint16_t fake_flash[DT_RESULTS_SIZE / 2];
static int flash_writes;
static void sim_flash_write(const void *buf) { memcpy(fake_flash, buf, DT_RESULTS_SIZE); flash_writes++; }
#define DT_SAVED_AREA ((const dt_saved_t *)fake_flash)
#define DT_SAVED_WRITE(buf) sim_flash_write(buf)
#ifdef DT_2PORT
//------------------------------------------------------------------------------
// PORT 2: a simulated receiver path, leakage between the clip leads, and parts
// between the ports. The engine follows NANOVNA_F_V2/dipstick.c's sums.
//------------------------------------------------------------------------------
#include "dt_twoport.h"
enum { P2_APART, P2_THRU, P2_CHOKE, P2_COAX, P2_LPF, P2_NOTCH, P2_AMP, P2_DEAD, P2_FMSTOP, P2_BALUN, P2_SHORT1 };
static int attached2 = P2_APART;
static double p2_lead_pf = 0.4;                   // red leads near each other
static double p2_coax_m = 30, p2_coax_vf = 0.66, p2_coax_k = 0.12;   // loss k*sqrt(MHz) dB per 10 m (RG-58 like)
// Ferrite choke: parallel R, L and C (about a #31 toroid choke: fair on 160m, excellent mid-HF)
static double choke_r = 9000, choke_l = 150e-6, choke_c = 1.2e-12;
static double complex choke_z(double f) {
  double w = 2 * M_PI * f;
  return 1.0 / (1.0 / choke_r + 1.0 / (I * w * choke_l) + I * w * choke_c);
}
static double complex part_s21(int part, double f) {   // the part alone
  double w = 2 * M_PI * f;
  switch (part) {
    case P2_THRU: return 1;
    case P2_CHOKE: return 100.0 / (100.0 + choke_z(f));
    case P2_COAX: {
      double db = p2_coax_k * sqrt(f / 1e6) * p2_coax_m / 10;
      return pow(10, -db / 20) * cexp(-I * w * p2_coax_m / (p2_coax_vf * 299792458.0));
    }
    case P2_LPF: { double x = f / 34e6; return 0.97 / csqrt(1 + pow(x, 10)) * cexp(-I * 2.5 * atan(x)); }   // 5-pole, 34 MHz
    case P2_NOTCH: { double x = (f - 146e6) / 1.5e6; return 0.98 * (I * x) / (1 + I * x); }
    case P2_AMP: return 10.0 / (1 + I * f / 400e6);                                   // +20 dB preamp
    case P2_FMSTOP: { double x = 2.5 * (f / 98e6 - 98e6 / f); return 0.97 * (I * x) / (1 + I * x); }   // FM broadcast band-stop
    default: return 0;                                                                // apart, or a dead receiver
  }
}
// Balun Check's world. A balun or unun between the ports: from its high side, series copper and
// leakage, then the winding's inductance, core loss and capacitance across it, then an ideal
// transformer (impedance ratio n). high: PORT 1 is on its high side. pair: two of them back to back,
// high sides joined (PORT 1 and PORT 2 both on low sides). The ports are not quite 50 ohm: PORT 1's
// source has the calibration's source match sim_es, and PORT 2's input reads about 46.6 ohm.
// rq: more series loss as the frequency climbs (rs + rq (f / 10 MHz)^3: long windings, poor joints, the leads);
// cs: a capacitor in series at PORT 1, which is what a miswired unun looks like from its low side (0: none).
static struct { double n; int high, pair; double lm, rc, ll, cw, rs, rq, cs; } bl = {4, 1, 0, 70e-6, 4000, 0.25e-6, 10e-12, 0.2, 0, 0};
static double complex sim_es = 0.12 * cexp(I * 0.7), sim_e22 = -0.035;
typedef struct { double complex a, b, c, d; } abcd_t;
static abcd_t abcd_mul(abcd_t x, abcd_t y) {
  return (abcd_t){x.a * y.a + x.b * y.c, x.a * y.b + x.b * y.d, x.c * y.a + x.d * y.c, x.c * y.b + x.d * y.d};
}
static abcd_t balun_high_first(double f) {          // from the high side to the low side
  double w = 2 * M_PI * f, t = sqrt(bl.n);
  abcd_t ser = {1, bl.rs + bl.rq * pow(f / 1e7, 3) + I * w * bl.ll, 0, 1};
  abcd_t shu = {1, 0, 1.0 / (I * w * bl.lm) + 1.0 / bl.rc + I * w * bl.cw, 1};
  abcd_t xf = {t, 0, 0, 1.0 / t};                   // V1 = t V2: impedance ratio t^2 = n
  return abcd_mul(abcd_mul(ser, shu), xf);
}
static abcd_t balun_abcd(double f) {
  abcd_t h = balun_high_first(f), r = {h.d, h.b, h.c, h.a};   // reciprocal: turned round
  if (bl.pair) return abcd_mul(r, h);                // low to high, then high to low
  abcd_t m = bl.high ? h : r;
  if (bl.cs > 0) m = abcd_mul((abcd_t){1, 1.0 / (I * 2 * M_PI * f * bl.cs), 0, 1}, m);
  return m;
}
static double complex sim_zl(void) { return 50.0 * (1 + sim_e22) / (1 - sim_e22); }
static double complex sim_zs(void) { return 50.0 * (1 + sim_es) / (1 - sim_es); }
// What the bench would see: S11 (against 50 ohm) with PORT 2 as the load, S21 against the THRU, and
// the power the part itself turns to heat, as a share of what goes in
static void balun_truth(double f, double complex *g, double complex *s21n, double *eta) {
  abcd_t m = balun_abcd(f);
  double complex zl = sim_zl(), zs = sim_zs(), zin = (m.a * zl + m.b) / (m.c * zl + m.d);
  double complex i1 = 1.0 / (zs + zin), v1 = zin * i1, v2 = v1 / (m.a + m.b / zl), v2t = zl / (zs + zl);
  *g = (zin - 50) / (zin + 50);
  *s21n = v2 / v2t;
  *eta = cabs(v2) * cabs(v2) * creal(1.0 / zl) / creal(v1 * conj(i1));
}
// The leads couple to each other across whatever sits between the reds (not with the reds joined)
static double complex true_s21(int part, double f) {
  if (part == P2_THRU) return 1;
  if (part == P2_BALUN) { double complex g, t; double e; balun_truth(f, &g, &t, &e); return t; }
  if (part == P2_SHORT1) return 0;
  double complex c = 100.0 / (100.0 + 1.0 / (I * 2 * M_PI * f * p2_lead_pf * 1e-12));
  if (part == P2_CHOKE) { double complex z = 1.0 / (1.0 / choke_z(f) + I * 2 * M_PI * f * p2_lead_pf * 1e-12); return 100.0 / (100.0 + z); }
  return part_s21(part, f) + c;
}
static int sim_p2_path;                           // which path the "hardware" really uses (the right one hears PORT 2)
static int sim_path_now;                          // the path the engine asked for
static double complex raw_s21(double f) {         // through the receiver: unknown gain and delay, plus leakage inside
  double complex h = 0.35 * cexp(-I * 2 * M_PI * f * 2.7e-9), leak = 2e-5 * sqrt(f / 1e6) * cexp(I * 0.7);
  if (sim_path_now != sim_p2_path) return leak * 3;    // a wrong switch: PORT 2 is not heard
  return h * true_s21(attached2, f) + leak;
}
// Receiver noise: about -90 dB under the THRU on a live reading, 3 dB less with the set-up's longer average
static double sim_noise = 3e-5 * 0.35;
static uint32_t sim_rng = 12345;
static double sim_gauss(void) {
  double a = 0;
  for (int k = 0; k < 4; k++) { sim_rng = sim_rng * 1664525u + 1013904223u; a += (sim_rng >> 8) / 16777216.0 - 0.5; }
  return a * 1.732;                               // unit variance
}
static freq_t sim_glitch_f; static int sim_glitch_n;   // the set-up's next sim_glitch_n readings at sim_glitch_f come out 30 % high
static int sim_clip;                              // PORT 2 overloads above sim_clip_at (|raw S21|), if set
static double sim_clip_at = 0.3;
static int tps_path;
int tp_p2_path(void) { return tps_path; }
void tp_set_p2_path(int k) { tps_path = k >= 0 && k < TP_P2_PATHS ? k : 0; config_saves++; }
// The engine's hooks (see vna_modules/dt_tpengine.c)
static int tp_hw_s21(freq_t f, float d[2], int slow) {
  sim_path_now = tps_path;
  if (attached2 == P2_DEAD) { d[0] = d[1] = 0; return 0; }
  double n = slow ? sim_noise / 1.414 : sim_noise;
  double complex r = raw_s21(f) + n * (sim_gauss() + I * sim_gauss()) / 1.414;
  if (slow && f == sim_glitch_f && sim_glitch_n > 0) { r *= 1.3; sim_glitch_n--; }
  d[0] = (float)creal(r); d[1] = (float)cimag(r);
  sim_now += slow ? 12 : 6;
  return sim_clip && cabs(r) > sim_clip_at ? 2 : 1;
}
static int sim_bl_calls;
static int tp_hw_both(freq_t f, float s11[2], float s21[2], float es[2]) {
  int r = tp_hw_s21(f, s21, 0);
  double complex g = attached2 == P2_BALUN ? 0 : attached2 == P2_APART ? 1 : attached2 == P2_SHORT1 ? -1 : 0;
  if (attached2 == P2_BALUN) { double complex t; double e; balun_truth(f, &g, &t, &e); }
  else if (attached2 == P2_THRU) g = sim_e22;
  g += 1e-4 * (sim_gauss() + I * sim_gauss());
  bool cal = (cal_status & CALSTAT_APPLY) != 0;
  if (!cal) g = 0.93 * g * cexp(-I * 2 * M_PI * f * 1.2e-9) + 0.02;   // raw, as the S11 sweep's
  s11[0] = (float)creal(g); s11[1] = (float)cimag(g);
  es[0] = cal ? (float)creal(sim_es) : 0; es[1] = cal ? (float)cimag(sim_es) : 0;
  sim_now += 3; sim_bl_calls++;
  return r;
}
static int tp_hw_input(void) { return 0; }
static void tp_hw_keep(void) { config_saves++; }
static void tp_hw_probe(float *db, uint8_t *clip) {
  double f = TP_PROBE_HZ;
  db[0] = -14.2f; db[1] = -31.5f; clip[0] = clip[1] = 0;
  for (int k = 0; k < TP_P2_PATHS; k++) {
    sim_path_now = k; double a = cabs(raw_s21(f));
    db[2 + k] = (float)(-14.2 + 20 * log10(a / 0.35)); clip[2 + k] = sim_clip && a > sim_clip_at;
  }
}
#define TP_BUF_A measured[0]
#define TP_BUF_B measured[1]
#define TP_OUT   measured[1]
#define TP_S11   measured[0]
#include "dt_tpengine.c"
static bool sim_tp_pass(void) {                   // one pass of the port's main loop, the two-port part:
  if (tp_probing) tp_probe_run();                  // instead of the S11 sweep, as on the unit (Balun Check's
  else if (tp_lo >= 0) tp_sweep();                 // S11 average lives where that sweep would write)
  else return false;
  return true;
}
#else
static bool sim_tp_pass(void) { return false; }
#endif
#define main dt_unused_main
// Real firmware sources
#include "../../vna_modules/dt_analyzer.c"
#include "../../vna_modules/dt_ui.c"
#undef main
#ifdef DT_SHOT
//------------------------------------------------------------------------------
// The update drive's flash chip for screenshots: 16 MB of NOR flash. An erase sets 4 KB to FF; a
// program only clears bits, inside one 256-byte page. Anything else is counted in sim_nor_bad.
//------------------------------------------------------------------------------
#define SIM_NOR_SIZE (16u << 20)
static uint8_t *sim_nor;
static int sim_nor_wp;                            // the chip ignores erases and programs (and doesn't say so)
static int sim_nor_bp;                            // its block-protect bits are set (it says so)
static int sim_nor_bad, sim_nor_erases, sim_nor_progs, sim_busy_n;
static void sim_nor_need(void) { if (!sim_nor) { sim_nor = malloc(SIM_NOR_SIZE); memset(sim_nor, 0xFF, SIM_NOR_SIZE); } }
static void shot_hw_read(uint32_t a, uint8_t *b, uint32_t n) {
  sim_nor_need();
  for (uint32_t i = 0; i < n; i++) b[i] = a + i < SIM_NOR_SIZE ? sim_nor[a + i] : 0xFF;
}
static int shot_hw_erase(uint32_t a) {
  sim_nor_need();
  if ((a & 4095) || a >= SIM_NOR_SIZE) { sim_nor_bad++; return 0; }
  sim_nor_erases++;
  if (!sim_nor_wp) memset(sim_nor + a, 0xFF, 4096);
  return 1;
}
static int shot_hw_program(uint32_t a, const uint8_t *b, uint32_t n) {
  sim_nor_need();
  if ((a & 255) + n > 256 || a + n > SIM_NOR_SIZE) { sim_nor_bad++; return 0; }
  sim_nor_progs++;
  for (uint32_t i = 0; i < n; i++) {
    if (!sim_nor_wp && (b[i] & ~sim_nor[a + i])) sim_nor_bad++;   // a 0 that should be a 1: not erased first
    if (!sim_nor_wp) sim_nor[a + i] &= b[i];
  }
  return 1;
}
static int shot_hw_protected(void) { return sim_nor_bp; }
static void shot_hw_busy(int pct) { (void)pct; sim_busy_n++; }
static uint16_t sim_shot_band[4 * DT_DW];
static uint8_t sim_shot_mem[4096 + 2 * DT_DW + 4096 + 64];   // exactly what shot.c asks for
#define SHOT_BAND      sim_shot_band
#define SHOT_BAND_PX   (4 * DT_DW)
#define SHOT_MEM       sim_shot_mem
#define SHOT_MEM_SIZE  sizeof sim_shot_mem
#include "shot.c"
#endif

//------------------------------------------------------------------------------
// Test driver
//------------------------------------------------------------------------------
static int fails, shot_n;
static const char *view_name[] = {"MENU", "CHECK", "MULTI", "GROUPS", "BANDS", "CAL_SETUP", "CAL_STEP", "CAL_DONE", "SETTINGS", "ABOUT", "SAVED", "TUNE", "KEYPAD", "CHART", "CABLE", "HELP", "CABLE_TBL", "COAXT", "ADV",
                                  "CHOKE", "LOSS", "FILTER", "TPSETUP", "P2TEST", "BALUN"};

static void loop_once(void) {           // one pass of the firmware's main loop
  if (!sim_tp_pass()) sim_sweep();
  if (!dt_ui_draw(REDRAW_PLOT)) {}
  sim_now += 300;
}
static void shot(const char *name) {
  char path[256];
  snprintf(path, sizeof path, "out/%02d_%s.ppm", ++shot_n, name);   // screenshots go to ./out
  FILE *f = fopen(path, "wb"); fprintf(f, "P6 %d %d 255\n", SIM_DW, SIM_DH); fwrite(fb, 1, sizeof fb, f); fclose(f);
  { char gn[64]; snprintf(gn, sizeof gn, "%02d_%s", shot_n, name); golden_add(gn, fb, sizeof fb); }
}
static void expect(const char *what, int ok) { printf("  %s %s\n", ok ? "ok  " : "FAIL", what); if (!ok) fails++; }
static void expect_view(int v, int sel) {
  char b[96]; snprintf(b, sizeof b, "view %s sel %d (got %s sel %d)", view_name[v], sel, view_name[U.view], U.sel);
  expect(b, U.active && U.view == v && (sel < 0 || U.sel == sel));
}
static void act(void) { operation_requested |= OP_LEVER; dt_ui_input(); loop_once(); }
static void push(void)      { q_btn = EVT_BUTTON_SINGLE_CLICK; q_release = EVT_BUTTON_SINGLE_CLICK; act(); }
static void long_push(void) { q_btn = EVT_BUTTON_SINGLE_CLICK; q_release = EVT_BUTTON_DOWN_LONG; act(); }
static void jog(int d)      { q_btn = d > 0 ? EVT_UP : EVT_DOWN; act(); }
static void jog_hold(int d, int ms) { hold_mask = d > 0 ? BUTTON_UP : BUTTON_DOWN; hold_until = sim_now + ms; jog(d); hold_until = 0; }   // d > 0: down the screen (wheel signal is swapped in portrait)
static void tap(int x, int y) {   // portrait coordinates -> landscape touch (default orientation)
  q_touch_x = y; q_touch_y = LCD_HEIGHT - 1 - x; q_touch_phase = 1;
  operation_requested |= OP_TOUCH; dt_ui_input(); loop_once();
}
// Press the soft key with this label (by name, so a test still presses the same key when the layout changes)
static void keyl(const char *label) {
  dt_build_model();
  int k = -1, x = -1;
  for (int i = 0; i < 5 && M.keys[i]; i++) if (!strcmp(M.keys[i], label)) k = i;
  for (int px = 0; k >= 0 && px < 320; px++) if (dt_key_at(&M, px) == k) { x = px + 10; break; }
  if (x < 0) { printf("  FAIL no key \"%s\" on view %s\n", label, view_name[U.view]); fails++; return; }
  tap(x, DT_KEYS_Y + 16);
}
static void row(int i, int row_h) { tap(160, DT_STATUS_H + i * row_h + row_h / 2); }
static int list_row_h(void) {    // as build_list() lays a settings-style list out
  dt_build_model();
  return M.n_items * DT_LIST_ROW_H > DT_KEYS_Y - DT_STATUS_H ? (DT_KEYS_Y - DT_STATUS_H) / M.n_items : DT_LIST_ROW_H;
}

// Every help page: all of its text on the page, no paragraph cut for length
static void help_pages(void) {
#ifdef DT_2PORT
  static const int hv[] = {V_MENU, V_CHECK, V_MULTI, V_COAXT, V_TUNE, V_CABLE, V_CHART, V_SAVED, V_SETTINGS, V_ADV, V_CHOKE, V_BALUN, V_LOSS, V_FILTER, V_P2TEST};
#else
  static const int hv[] = {V_MENU, V_CHECK, V_MULTI, V_COAXT, V_TUNE, V_CABLE, V_CHART, V_SAVED, V_SETTINGS, V_ADV};
#endif
  for (unsigned i = 0; i < sizeof hv / sizeof hv[0]; i++) {
    U.help_from = hv[i]; U.view = V_HELP; dt_render();
    char n[48]; snprintf(n, sizeof n, "help_%d", hv[i]); shot(n);
    snprintf(n, sizeof n, "help page for %s: all of it shows", view_name[hv[i]]);
    expect(n, !dt_gfx_overflow() && !dt_help_clipped);
  }
}

#ifdef DT_V2
//------------------------------------------------------------------------------
// NanoVNA V2_2 port (build with -DDT_V2): what differs from the H4
//------------------------------------------------------------------------------
static int dt_sim_v2(void) {
  printf("V2. NanoVNA V2_2 build\n");
  dt_ui_start(); loop_once();
  expect("no starter calibrations: every slot empty", !slot_used[0] && !slot_used[1] && !slot_used[2] && !slot_used[3] && !slot_used[4]);
  expect_view(V_MENU, M_CAL);
  dt_build_model(); expect("Calibrate says START HERE", !strcmp(M.items[M_CAL].value, "START HERE"));
  expect("no spike repair (the V2 stores raw readings)", dt_cal_repair() == 0);

  dt_go(V_CAL_SETUP, 0); dt_build_model(); shot("v2_cal_setup");
  expect("four ranges, the fourth 1 to 3 GHz", M.n_items == 4 && !strcmp(M.items[3].label, "1 to 3 GHz"));
  dt_go(V_CAL_SETUP, 3); dt_select();
  expect("sweep set to 1-3 GHz, 201 points", frequency0 == 1000000000U && frequency1 == 3000000000U && sweep_points == 201);
  attached = PART_OPEN; push(); attached = PART_SHORT; push(); attached = PART_LOAD; push();
  expect_view(V_CAL_DONE, -1);
  expect("saved to slot 3", slot_used[3] && slots[3]._cal_frequency0 == 1000000000U);

  dt_select_band(5); dt_band = 5;
  dt_go(V_CAL_SETUP, 0); dt_build_model();
  expect("This band only is the fifth row", M.n_items == 5 && !strcmp(M.items[4].label, "This band only"));
  dt_go(V_CAL_SETUP, 4); dt_select();
  attached = PART_OPEN; push(); attached = PART_SHORT; push(); attached = PART_LOAD; push();
  expect("band calibration saved to the last slot", slot_used[SAVEAREA_MAX - 1]);

  // ADS-B (from pull request #104): no range of its own here, the 1-3 GHz one covers 1090 and LoRa / 33cm covers 978
  expect("26 bands, ADS-B 978 and 1090 last", DT_BAND_COUNT == 26 && !strcmp(dt_bands[24].name, "ADS-B 978") && !strcmp(dt_bands[25].name, "ADS-B 1090"));
  attached = PART_ANTENNA; dt_select_band(25);
  expect("ADS-B 1090 uses the 1-3 GHz calibration, target 1090", dt_band == 25 && dt_band_cal_slot(25) == 3 && dt_target_freq == 1090000000U);
  expect("its sweep is 1070 to 1110 MHz", frequency0 == 1070000000U && frequency1 == 1110000000U);
  expect("ADS-B 978 is not covered by the 1-3 GHz range", dt_band_cal_slot(24) != 3);
  dt_select_band(24); expect("ADS-B 978: target 978, sweep 958 to 998 MHz", dt_target_freq == 978000000U && frequency0 == 958000000U && frequency1 == 998000000U);
  dt_go(V_CHECK, 0); dt_select_band(25); loop_once(); dt_build_model(); shot("v2_check_adsb_1090");
  dt_go(V_GROUPS, 3); push(); dt_build_model(); shot("v2_bands_services");

  dt_go(V_SETTINGS, 0); dt_build_model(); shot("v2_settings");
  int h4_only = 0;
  for (int i = 0; i < M.n_items; i++)
    if (strstr(M.items[i].label, "SD") || !strcmp(M.items[i].label, "Brightness") || !strcmp(M.items[i].label, "Generator chip")) h4_only++;
  expect("eight settings (ITU region added), none for H4-only hardware", M.n_items == 8 && h4_only == 0);
  DT_CFG_FLAGS |= DT_FLAG_ROT_ALT; dt_build_model();
  expect("the alternative rotation is the V2's upright: Normal", !strcmp(M.items[S_SCREEN].value, "Normal"));
  dt_go(V_ABOUT, 0); dt_build_model(); shot("v2_about");
  expect("About names the V2 port", strstr(M.version, "V2_2") != NULL);
  help_pages();

  printf("\n%s: %d failure(s)\n", fails ? "FAILED" : "ALL PASSED", fails);
  return fails != 0;
}
#endif

#ifdef DT_FV2
//------------------------------------------------------------------------------
// NanoVNA-F V2 port: build with -DDT_V2 -DDT_FV2 -DDT_SCALE2=3 and
// NANOVNA_F_V2/dt_fonts_x15.c in place of dt_fonts.c. Checks what differs from
// the H4, and draws every screen at 480 x 720 (the pictures in its manual).
//------------------------------------------------------------------------------
#ifdef DT_GLYPH_CHECK
extern int dt_gfx_missing;
extern const char *dt_gfx_missing_text;
static void snap(const char *name) {
  dt_gfx_missing = 0; dt_msg_clipped = 0;
  dt_build_model(); dt_render(); expect(name, !dt_gfx_overflow());
  if (dt_msg_clipped) printf("    message runs past its space: \"%s\"\n", M.tp_msg);
  expect("  its message fits its space", !dt_msg_clipped);
  if (dt_gfx_missing) printf("    missing glyphs in \"%s\"\n", dt_gfx_missing_text);
  expect("  every character has a glyph in its font", !dt_gfx_missing);
  shot(name);
}
#else
static void snap(const char *name) {
  dt_msg_clipped = 0; dt_build_model(); dt_render(); expect(name, !dt_gfx_overflow() && !dt_msg_clipped); shot(name);
}
#endif
static void fv2_cal(int range) {
  dt_go(V_CAL_SETUP, range); dt_select();
  attached = PART_OPEN; push(); attached = PART_SHORT; push(); attached = PART_LOAD; push();
}
// callsign.txt: a small FAT drive in memory (made-up call sign)
#include "callsign.c"
static uint8_t cs_disk[64 * 512], cs_sec[512];
static void cs_disk_read(uint32_t n, uint8_t *b) { if (n < 64) memcpy(b, cs_disk + n * 512, 512); else memset(b, 0xFF, 512); }
static void cs_w16(uint8_t *p, int v) { p[0] = v; p[1] = v >> 8; }
// vol: the volume's first sector (0 = no partition table). Layout: 1 reserved, 2 x 2 FAT, 2 root, then 4-sector clusters
static uint8_t *cs_mkdisk(int vol, const char *name, const void *txt, int len) {
  memset(cs_disk, 0, sizeof cs_disk);
  uint8_t *v = cs_disk + vol * 512;
  if (vol) { cs_disk[0x1BE + 8] = vol; cs_disk[510] = 0x55; cs_disk[511] = 0xAA; }
  v[0] = 0xEB; cs_w16(v + 11, 512); v[13] = 4; cs_w16(v + 14, 1); v[16] = 2; cs_w16(v + 17, 32); cs_w16(v + 22, 2);
  v[510] = 0x55; v[511] = 0xAA;
  uint8_t *e = v + 5 * 512;
  memcpy(e, "DRIVE      ", 11); e[11] = 0x08;
  e += 32; memcpy(e, "CALLSIGNTXT", 11); e[0] = 0xE5;              // deleted
  e += 32; memcpy(e, "CALLSIGNTXT", 11); e[11] = 0x0F;             // long name
  e += 32; memcpy(e, "CALLSIGNTXT", 11); e[11] = 0x10;             // folder
  for (int i = 0; i < 14; i++) { e += 32; memcpy(e, "UPDATE  BIN", 11); }   // into the second sector
  e += 32; memcpy(e, name, 11); e[11] = 0x20; cs_w16(e + 26, 3); cs_w16(e + 28, len);
  if (len > 512) len = 512;
  memcpy(v + (7 + 4) * 512, txt, len);
  return v;
}
static int cs_is(const char *want) {
  strcpy(dt_owner, "old"); callsign_read(cs_disk_read, cs_sec);
  return !strcmp(dt_owner, want);
}
static void cs_file(const void *txt, int len) { cs_mkdisk(0, "CALLSIGNTXT", txt, len); }
static void cs_shot(const char *txt, const char *name) {
  cs_file(txt, strlen(txt)); callsign_read(cs_disk_read, cs_sec);
  dt_go(V_MENU, M_CHECK); snap(name);
}
static void fv2_callsign(void) {
  static const char ex[] = "N0CALL Alexander Example alex@example.com", fifty[] = "12345678901234567890123456789012345678901234567890!";
  printf("callsign.txt\n");
  cs_file(ex, strlen(ex)); expect("read from a plain drive", cs_is(ex));
  cs_mkdisk(8, "CALLSIGNTXT", ex, strlen(ex)); expect("read from a drive with a partition table", cs_is(ex));
  cs_mkdisk(0, "CALLSIG2TXT", ex, strlen(ex)); expect("another file is not shown", cs_is(""));
  cs_file(fifty, 50); { char w[51]; memcpy(w, fifty, 50); w[50] = 0; expect("50 characters are shown", cs_is(w)); }
  cs_file(fifty, 51); expect("51 are not", cs_is(""));
  cs_file("", 0); expect("an empty file shows nothing", cs_is(""));
  { const char *t = "\xEF\xBB\xBF N0CALL\r\nAl\xC3\xA9x\t\x01 X\r\n"; cs_file(t, strlen(t));
    expect("BOM, line breaks and accents are cleaned up", cs_is("N0CALL Alx X")); }
  memset(cs_disk, 0xFF, sizeof cs_disk); expect("a blank chip shows nothing", cs_is(""));
  memset(cs_disk, 0, sizeof cs_disk); expect("no chip shows nothing", cs_is(""));
  { uint8_t *v = cs_mkdisk(0, "CALLSIGNTXT", ex, strlen(ex)); cs_w16(v + 11, 4096); expect("odd sector size shows nothing", cs_is("")); }
  { uint8_t *v = cs_mkdisk(0, "CALLSIGNTXT", ex, strlen(ex)); cs_w16(v + 5 * 512 + 18 * 32 + 26, 0xFFFF); expect("a bad file position shows nothing", cs_is("")); }
  srand(1);                                             // damaged drives: must end, inside its buffers
  for (int i = 0; i < 20000; i++) {
    cs_mkdisk(i & 1 ? 8 : 0, "CALLSIGNTXT", ex, strlen(ex));
    for (int k = 0; k < 6; k++) cs_disk[rand() % (k < 3 ? 64 : (int)sizeof cs_disk)] = rand();
    callsign_read(cs_disk_read, cs_sec);
    if (strlen(dt_owner) > DT_OWNER_MAX) { expect("damaged drive", 0); break; }
  }
  dt_owner[0] = 0; dt_go(V_MENU, M_CHECK); dt_build_model(); expect("no file: no line on the menu", !M.owner);
  cs_shot(ex, "fv2_menu_callsign"); expect("the menu shows it", M.owner && !strcmp(M.owner, ex));
  cs_shot("N0CALL ALEXANDER EXAMPLE ALEX@EXAMPLE.COM", "fv2_menu_callsign_caps");
  cs_shot("WWWWWWWWWWWWWWWWWWWWWWWWWWWWWWWWWWWWWWWWWWWWWWWWWW", "fv2_menu_callsign_wide");
  dt_go(V_SETTINGS, 0); dt_build_model(); expect("only on the main menu", !M.owner);
  dt_owner[0] = 0;
}
#ifdef DT_SHOT
//------------------------------------------------------------------------------
// Screenshots: drives laid out as a PC or the bootloader leaves them, read back with the tests' own
// FAT reader, PNG chunk walk and inflater (fixed Huffman), and compared pixel for pixel with the
// screen drawn again from the same display list
//------------------------------------------------------------------------------
static struct { uint32_t fat, spf, nfat, root, nroot, data, nclus, cbytes, fat16, vol, tot; } sd;
static uint16_t sd_u16(const uint8_t *p) { return (uint16_t)(p[0] | p[1] << 8); }
static void sd_w16(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void sd_w32(uint8_t *p, uint32_t v) { sd_w16(p, v); sd_w16(p + 2, v >> 16); }
static uint32_t sd_fat_get_k(uint32_t k, uint32_t c) {
  const uint8_t *f = sim_nor + sd.fat + k * sd.spf * 512;
  if (sd.fat16) return sd_u16(f + 2 * c);
  uint32_t v = sd_u16(f + c + c / 2);
  return (c & 1) ? v >> 4 : v & 0xFFF;
}
static uint32_t sd_fat_get(uint32_t c) { return sd_fat_get_k(0, c); }
static void sd_fat_set(uint32_t c, uint32_t v) {   // in every FAT
  for (uint32_t k = 0; k < sd.nfat; k++) {
    uint8_t *f = sim_nor + sd.fat + k * sd.spf * 512;
    if (sd.fat16) { sd_w16(f + 2 * c, v); continue; }
    uint8_t *p = f + c + c / 2;
    if (c & 1) { p[0] = (uint8_t)((p[0] & 0x0F) | (v << 4)); p[1] = (uint8_t)(v >> 4); }
    else { p[0] = (uint8_t)v; p[1] = (uint8_t)((p[1] & 0xF0) | ((v >> 8) & 0x0F)); }
  }
}
static uint32_t sd_eoc(void) { return sd.fat16 ? 0xFFFF : 0xFFF; }
static int sd_is_eoc(uint32_t v) { return v >= (sd.fat16 ? 0xFFF8u : 0xFF8u); }
// A drive: vol = the volume's first sector (0: no partition table), tot sectors (0: to the chip's end),
// sectors per cluster, reserved sectors, root entries, FATs. Old data (not FF) everywhere else, as on a
// drive that has been used: free clusters are not erased.
static void sim_format(uint32_t vol, uint32_t tot, uint32_t spc, uint32_t res, uint32_t nroot, uint32_t nfat) {
  sim_nor_need();
  for (uint32_t i = 0; i < SIM_NOR_SIZE; i++) sim_nor[i] = (uint8_t)((i * 2654435761u) >> 24);
  if (!tot) tot = 32768 - vol;
  uint32_t rs = nroot * 32 / 512, spf = 1, nclus;
  int fat16;
  for (;;) {
    nclus = (tot - res - nfat * spf - rs) / spc;
    fat16 = nclus >= 4085;
    if ((fat16 ? (nclus + 2) * 2 : ((nclus + 2) * 3 + 1) / 2) <= spf * 512) break;
    spf++;
  }
  memset(sim_nor + vol * 512, 0, (res + nfat * spf + rs) * 512);   // boot, reserved, FATs, root folder
  uint8_t *b = sim_nor + vol * 512;
  b[0] = 0xEB; b[1] = 0x3C; b[2] = 0x90; memcpy(b + 3, "MSDOS5.0", 8);
  sd_w16(b + 11, 512); b[13] = (uint8_t)spc; sd_w16(b + 14, res); b[16] = (uint8_t)nfat; sd_w16(b + 17, nroot);
  if (tot < 65536) sd_w16(b + 19, tot); else sd_w32(b + 32, tot);
  b[21] = 0xF8; sd_w16(b + 22, spf); sd_w16(b + 24, 63); sd_w16(b + 26, 255); sd_w32(b + 28, vol);
  b[36] = 0x80; b[38] = 0x29; sd_w32(b + 39, 0x1234ABCD); memcpy(b + 43, "NO NAME    ", 11);
  memcpy(b + 54, fat16 ? "FAT16   " : "FAT12   ", 8); b[510] = 0x55; b[511] = 0xAA;
  if (vol) {                                       // a partition table in front of it
    memset(sim_nor, 0, 512);
    uint8_t *e = sim_nor + 0x1BE;
    e[4] = fat16 ? 0x06 : 0x01; sd_w32(e + 8, vol); sd_w32(e + 12, tot);
    sim_nor[510] = 0x55; sim_nor[511] = 0xAA;
  }
  sd.vol = vol; sd.tot = tot; sd.fat16 = (uint32_t)fat16; sd.nfat = nfat; sd.spf = spf; sd.nroot = nroot;
  sd.fat = (vol + res) * 512; sd.root = sd.fat + nfat * spf * 512; sd.data = sd.root + rs * 512;
  sd.nclus = nclus; sd.cbytes = spc * 512;
  sd_fat_set(0, fat16 ? 0xFFF8 : 0xFF8); sd_fat_set(1, sd_eoc());
}
static uint8_t *sd_entry(uint32_t i) { return sim_nor + sd.root + 32 * i; }
static uint8_t *sd_cluster(uint32_t c) { return sim_nor + sd.data + (c - 2) * sd.cbytes; }
static uint8_t sd_pat(uint8_t seed, uint32_t i) { return (uint8_t)(seed + i * 7 + (i >> 9)); }
// A file in the root folder: n bytes of a pattern, on the free clusters from 'from' on, one in every 'step'
static void sim_put_file(const char *name83, uint32_t n, uint32_t from, uint32_t step, uint8_t seed) {
  uint32_t slot = 0;
  while (sd_entry(slot)[0] && sd_entry(slot)[0] != 0xE5) slot++;
  uint8_t *e = sd_entry(slot);
  memset(e, 0, 32); memcpy(e, name83, 11); e[11] = 0x20; sd_w32(e + 28, n);
  uint32_t prev = 0, c = from, done = 0;
  while (done < n) {
    while (sd_fat_get(c)) c++;
    if (prev) sd_fat_set(prev, c); else sd_w16(e + 26, c);
    sd_fat_set(c, sd_eoc());
    uint8_t *d = sd_cluster(c);
    for (uint32_t i = 0; i < sd.cbytes; i++, done++) d[i] = done < n ? sd_pat(seed, done) : 0;
    prev = c; c += step;
  }
}
// The tests' own reader: a file's bytes, following its chain (NULL if it isn't there or its chain is wrong)
static uint8_t *sim_get_file(const char *name83, uint32_t *n) {
  for (uint32_t i = 0; i < sd.nroot; i++) {
    uint8_t *e = sd_entry(i);
    if (!e[0]) break;
    if (e[0] == 0xE5 || (e[11] & 0x0F) == 0x0F || memcmp(e, name83, 11)) continue;
    uint32_t len = sd_u16(e + 28) | (uint32_t)sd_u16(e + 30) << 16, c = sd_u16(e + 26), got = 0;
    uint8_t *buf = malloc(len + 1);
    while (got < len) {
      if (c < 2 || c >= sd.nclus + 2) { free(buf); return NULL; }
      uint32_t k = len - got < sd.cbytes ? len - got : sd.cbytes;
      memcpy(buf + got, sd_cluster(c), k); got += k;
      uint32_t next = sd_fat_get(c);
      if (got < len) c = next;
      else if (!sd_is_eoc(next)) { free(buf); return NULL; }   // the chain ends with the file
    }
    *n = len;
    return buf;
  }
  return NULL;
}
static uint32_t sim_free_clusters(void) { uint32_t n = 0; for (uint32_t c = 2; c < sd.nclus + 2; c++) n += !sd_fat_get(c); return n; }
// Every FAT the same; every file's chain its right length; no cluster in two chains, none in use outside one
static int sim_fat_ok(void) {
  uint8_t *seen = calloc(sd.nclus + 2, 1);
  int ok = 1;
  for (uint32_t c = 0; c < sd.nclus + 2 && ok; c++)
    for (uint32_t k = 1; k < sd.nfat; k++) if (sd_fat_get_k(k, c) != sd_fat_get(c)) { printf("    FAT %u differs at %u\n", k, c); ok = 0; }
  for (uint32_t i = 0; i < sd.nroot && ok; i++) {
    uint8_t *e = sd_entry(i);
    if (!e[0]) break;
    if (e[0] == 0xE5 || (e[11] & 0x18)) continue;
    uint32_t len = sd_u16(e + 28) | (uint32_t)sd_u16(e + 30) << 16, need = (len + sd.cbytes - 1) / sd.cbytes, c = sd_u16(e + 26), n = 0;
    while (need) {
      if (c < 2 || c >= sd.nclus + 2 || seen[c] || !sd_fat_get(c)) { printf("    %.11s: bad cluster %u\n", e, c); ok = 0; break; }
      seen[c] = 1; n++;
      uint32_t next = sd_fat_get(c);
      if (sd_is_eoc(next)) break;
      c = next;
    }
    if (ok && n != need) { printf("    %.11s: %u clusters, needs %u\n", e, n, need); ok = 0; }
  }
  for (uint32_t c = 2; c < sd.nclus + 2 && ok; c++)
    if (sd_fat_get(c) && !seen[c]) { printf("    cluster %u in use but in no file\n", c); ok = 0; }
  free(seen);
  return ok;
}
// PNG: the tests' own CRC (a bit at a time), chunk walk and inflater (fixed Huffman blocks only)
static uint32_t sim_crc(const uint8_t *p, uint32_t n) {
  uint32_t c = 0xFFFFFFFFu;
  while (n--) { c ^= *p++; for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1))); }
  return c ^ 0xFFFFFFFFu;
}
static uint32_t sim_be32(const uint8_t *p) { return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3]; }
typedef struct { const uint8_t *p; uint32_t n, pos, bit; int bad; } inf_t;
static int inf_bit(inf_t *s) {
  if (s->pos >= s->n) { s->bad = 1; return 0; }
  int b = (s->p[s->pos] >> s->bit) & 1;
  if (++s->bit == 8) { s->bit = 0; s->pos++; }
  return b;
}
static int inf_bits(inf_t *s, int n) { int v = 0; for (int i = 0; i < n; i++) v |= inf_bit(s) << i; return v; }
static int inf_sym(inf_t *s) {                    // the fixed literal / length code, read from its top bit
  int c = 0;
  for (int i = 0; i < 7; i++) c = (c << 1) | inf_bit(s);
  if (c <= 23) return 256 + c;
  c = (c << 1) | inf_bit(s);
  if (c >= 0x30 && c <= 0xBF) return c - 0x30;
  if (c >= 0xC0 && c <= 0xC7) return 280 + c - 0xC0;
  c = (c << 1) | inf_bit(s);
  return c >= 0x190 && c <= 0x1FF ? 144 + c - 0x190 : -1;
}
static long sim_inflate(const uint8_t *z, uint32_t zn, uint8_t *out, uint32_t cap) {
  static const int lb[29] = {3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258};
  static const int le[29] = {0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0};
  static const int db[30] = {1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577};
  if (zn < 6 || (z[0] & 15) != 8 || ((z[0] << 8) | z[1]) % 31) return -1;
  inf_t s = {z + 2, zn - 6, 0, 0, 0};
  uint32_t o = 0;
  int last;
  do {
    last = inf_bit(&s);
    if (inf_bits(&s, 2) != 1) return -1;
    for (;;) {
      int sym = inf_sym(&s);
      if (sym < 0 || s.bad) return -1;
      if (sym < 256) { if (o >= cap) return -1; out[o++] = (uint8_t)sym; continue; }
      if (sym == 256) break;
      if (sym > 285) return -1;
      int len = lb[sym - 257] + inf_bits(&s, le[sym - 257]), dc = 0;
      for (int k = 0; k < 5; k++) dc = (dc << 1) | inf_bit(&s);
      if (dc > 29) return -1;
      uint32_t dist = (uint32_t)db[dc] + (uint32_t)inf_bits(&s, dc < 4 ? 0 : (dc >> 1) - 1);
      if (s.bad || dist > o || o + (uint32_t)len > cap) return -1;
      for (int k = 0; k < len; k++, o++) out[o] = out[o - dist];
    }
  } while (!last);
  uint32_t a = 1, b = 0;
  for (uint32_t i = 0; i < o; i++) { a = (a + out[i]) % 65521; b = (b + a) % 65521; }
  return (b << 16 | a) == sim_be32(z + zn - 4) ? (long)o : -1;
}
static uint16_t sim_ref[DT_DH * DT_DW];           // the screen drawn again, RGB565, to compare with
static void sim_ref_flush(int y, int h, const uint16_t *buf) {
  for (int i = 0; i < h * DT_DW; i++) sim_ref[y * DT_DW + i] = (uint16_t)(buf[i] >> 8 | buf[i] << 8);
}
// 1 if the bytes are a PNG of exactly the screen in sim_ref
static int sim_png_is_screen(const uint8_t *f, uint32_t n) {
  if (n < 8 || memcmp(f, "\x89PNG\r\n\x1a\n", 8)) { printf("    not a PNG\n"); return 0; }
  uint8_t *z = malloc(n);
  uint32_t pos = 8, zn = 0;
  int ihdr = 0, iend = 0;
  while (pos + 12 <= n && !iend) {
    uint32_t len = sim_be32(f + pos);
    const uint8_t *t = f + pos + 4;
    if (pos + 12 + len > n || sim_crc(t, 4 + len) != sim_be32(t + 4 + len)) { printf("    bad chunk at %u\n", pos); free(z); return 0; }
    if (!memcmp(t, "IHDR", 4)) ihdr = len == 13 && sim_be32(t + 4) == DT_DW && sim_be32(t + 8) == DT_DH && t[12] == 8 && t[13] == 2 && !t[14] && !t[15] && !t[16];
    if (!memcmp(t, "IDAT", 4)) { memcpy(z + zn, t + 4, len); zn += len; }
    if (!memcmp(t, "IEND", 4)) iend = 1;
    pos += 12 + len;
  }
  uint32_t line = 3 * DT_DW + 1, want = DT_DH * line;
  uint8_t *raw = malloc(want);
  long got = ihdr && iend && pos == n ? sim_inflate(z, zn, raw, want) : -1;
  int ok = got == (long)want, bad = -1;
  for (uint32_t y = 0; ok && y < DT_DH; y++) {
    const uint8_t *r = raw + y * line;
    if (r[0]) { ok = 0; bad = (int)y; break; }
    for (uint32_t x = 0; x < DT_DW; x++) {
      const uint8_t *q = r + 1 + 3 * x;
      uint16_t s = sim_ref[y * DT_DW + x];
      if (q[0] != ((s >> 11) << 3 | s >> 13) || q[1] != (((s >> 5) & 63) << 2 | ((s >> 9) & 3)) || q[2] != ((s & 31) << 3 | ((s >> 2) & 7))) {
        ok = 0; bad = (int)y; break;
      }
    }
  }
  if (!ok) printf("    PNG: ihdr %d iend %d, ends at %u of %u, inflated %ld of %u, first wrong line %d\n", ihdr, iend, pos, n, got, want, bad);
  free(z); free(raw);
  return ok;
}
// Take one: the file it made, checked against the screen drawn again, and the FAT
static int sim_shot(const char *want, uint32_t *size) {
  char name[13] = "", n83[12];
  int bad0 = sim_nor_bad, r = shot_take(name);
  if (r != SHOT_OK) { printf("    shot_take: %d\n", r); return 0; }
  dt_gfx_render(0, DT_H, sim_shot_band, 4 * DT_DW, sim_ref_flush);
  memset(n83, ' ', 11); n83[11] = 0;
  const char *dot = strchr(name, '.');
  if (dot) { memcpy(n83, name, (size_t)(dot - name)); memcpy(n83 + 8, dot + 1, 3); }
  uint32_t n = 0;
  uint8_t *f = sim_get_file(n83, &n);
  int ok = !strcmp(name, want) && f && sim_png_is_screen(f, n) && sim_nor_bad == bad0 && sim_fat_ok();
  if (!ok) printf("    %s (wanted %s): file %s, %u bytes, NOR misuse %d\n", name, want, f ? "found" : "missing", n, sim_nor_bad - bad0);
  if (size) *size = n;
  free(f);
  return ok;
}
static int sim_file_is(const char *name83, uint32_t n, uint8_t seed) {   // put by sim_put_file, unchanged
  uint32_t got = 0;
  uint8_t *f = sim_get_file(name83, &got);
  int ok = f && got == n;
  for (uint32_t i = 0; ok && i < n; i++) ok = f[i] == sd_pat(seed, i);
  free(f);
  return ok;
}
static void fv2_shots(void) {
  printf("Screenshots\n");
  uint32_t sz = 0, free0;
  char nm[13];
  dt_go(V_MENU, M_CHECK); dt_render();
  // FAT12, 8 KB clusters, the stock update.bin and callsign.txt on it
  sim_format(0, 0, 16, 1, 512, 2);
  expect("drive 1 is FAT12", !sd.fat16);
  sim_put_file("UPDATE  BIN", 166512, 2, 1, 11); sim_put_file("CALLSIGNTXT", 6, 2, 1, 22);
  free0 = sim_free_clusters();
  int erases = sim_nor_erases, busy = sim_busy_n;
  expect("FAT12, 8 KB clusters: the main menu as SHOT001.PNG, pixel for pixel, the FAT in order", sim_shot("SHOT001.PNG", &sz));
  printf("    %u bytes, %u clusters, %d 4 KB erases\n", sz, free0 - sim_free_clusters(), sim_nor_erases - erases);
  expect("...small (under 120 KB), progress shown along the way", sz > 1000 && sz < 120000 && sim_busy_n - busy > 50);
  expect("...update.bin and callsign.txt untouched", sim_file_is("UPDATE  BIN", 166512, 11) && sim_file_is("CALLSIGNTXT", 6, 22));
  dt_select_band(5); dt_band = 5; dt_go(V_CHECK, 0); loop_once(); dt_render();
  expect("Antenna Check, curve and all: SHOT002.PNG", sim_shot("SHOT002.PNG", &sz));
  printf("    %u bytes\n", sz);
  // FAT16, 4 KB clusters (a 16 MB drive formatted on a PC)
  sim_format(0, 0, 8, 1, 512, 2);
  expect("drive 2 is FAT16", sd.fat16);
  sim_put_file("UPDATE  BIN", 166512, 2, 1, 11);
  expect("FAT16, 4 KB clusters: SHOT001.PNG", sim_shot("SHOT001.PNG", NULL) && sim_file_is("UPDATE  BIN", 166512, 11));
  // FAT16 behind a partition table, 2 KB clusters, every other one in use: the file hops over other
  // files' clusters, and keeps what shares a 4 KB block with them
  sim_format(63, 0, 4, 4, 512, 2);
  sim_put_file("UPDATE  BIN", 200000, 2, 2, 33); sim_put_file("NOTES   TXT", 70000, 3, 3, 44);
  expect("FAT16 with a partition table, scattered free clusters: SHOT001.PNG", sim_shot("SHOT001.PNG", NULL));
  expect("...the other files untouched", sim_file_is("UPDATE  BIN", 200000, 33) && sim_file_is("NOTES   TXT", 70000, 44));
  // FAT16, 512-byte clusters (eight to a 4 KB block), every third one taken, one FAT, data off the 4 KB grid
  sim_format(0, 0, 1, 3, 256, 1);
  sim_put_file("UPDATE  BIN", 150000, 2, 3, 55);
  expect("FAT16, 512-byte clusters, one FAT: SHOT001.PNG, update.bin untouched", sim_shot("SHOT001.PNG", NULL) && sim_file_is("UPDATE  BIN", 150000, 55));
  // FAT12, 4 KB clusters on an 8 MB volume (its entries cross bytes and blocks), a short root folder that
  // shares a block with the data; what lies past the volume's end stays as it was
  sim_format(0, 16000, 8, 1, 112, 2);
  expect("drive 5 is FAT12", !sd.fat16);
  sim_put_file("UPDATE  BIN", 166512, 2, 2, 66);
  uint8_t *tail = malloc(SIM_NOR_SIZE - 16000 * 512);
  memcpy(tail, sim_nor + 16000 * 512, SIM_NOR_SIZE - 16000 * 512);
  expect("FAT12 8 MB volume, 4 KB clusters, every other one used: SHOT001.PNG", sim_shot("SHOT001.PNG", NULL) && sim_file_is("UPDATE  BIN", 166512, 66));
  expect("...and past the volume, the chip unchanged", !memcmp(tail, sim_nor + 16000 * 512, SIM_NOR_SIZE - 16000 * 512));
  free(tail);
  // Numbering: after the highest SHOT on the drive, into a deleted entry's slot
  sim_format(0, 0, 16, 1, 512, 2);
  sim_put_file("SHOT009 PNG", 100, 2, 1, 1); sim_put_file("SHOT003 PNG", 100, 2, 1, 2); sim_put_file("OTHER   TXT", 100, 2, 1, 3);
  sd_fat_set(sd_u16(sd_entry(1) + 26), 0); sd_entry(1)[0] = 0xE5;   // SHOT003 deleted on a PC
  expect("after SHOT009 comes SHOT010.PNG", sim_shot("SHOT010.PNG", NULL));
  expect("...in the deleted entry's slot", !memcmp(sd_entry(1), "SHOT010 PNG", 11));
  // Full, not a drive, write-protected, a chip that ignores writes: an answer, and the drive as it was
  sim_format(0, 0, 16, 1, 512, 2);
  sim_put_file("BIG     DAT", (sd.nclus - 3) * sd.cbytes, 2, 1, 5);
  uint8_t *before = malloc(sd.data);
  memcpy(before, sim_nor, sd.data);
  expect("three clusters free (24 KB): DRIVE FULL", shot_take(nm) == SHOT_FULL);
  expect("...the FATs and the folder as they were, the file intact", !memcmp(before, sim_nor, sd.data) && sim_file_is("BIG     DAT", (sd.nclus - 3) * sd.cbytes, 5));
  free(before);
  memset(sim_nor, 0xFF, SIM_NOR_SIZE);
  expect("a blank chip: NO DRIVE", shot_take(nm) == SHOT_NODRIVE);
  sim_format(0, 0, 16, 1, 512, 2);
  sim_nor_bp = 1; expect("its block protection on: COULDN'T SAVE, nothing written", shot_take(nm) == SHOT_WRITE && sim_free_clusters() == sd.nclus);
  sim_nor_bp = 0; sim_nor_wp = 1;
  expect("a chip that ignores writes: COULDN'T SAVE (found on reading back)", shot_take(nm) == SHOT_WRITE && sim_free_clusters() == sd.nclus);
  sim_nor_wp = 0;
  // On the unit: hold the top bar
  sim_format(0, 0, 16, 1, 512, 2);
  sim_put_file("UPDATE  BIN", 166512, 2, 1, 11);
  dt_go(V_MENU, M_CHECK); loop_once(); dt_render();
  q_touch_hold_n = 100; tap(250, 8); q_touch_hold_n = 3;   // a second, on the right of the top bar
  dt_render();
  expect("held a second: saved, the top bar says SAVED SHOT001.PNG in green", U.view == V_MENU && U.note && M.title && !strcmp(M.title, "SAVED SHOT001.PNG") && M.title_note == 1);
  { uint32_t n = 0; uint8_t *f = sim_get_file("SHOT001 PNG", &n); expect("...and it's on the drive", f && n > 1000); free(f); }
  snap("fv2_shot_saved");
  sim_now += 3500; dt_ui_draw(0);
  expect("three seconds on, the title is back", !U.note && !strcmp(M.title, "MAIN MENU") && !M.title_note);
  q_touch_hold_n = 100; q_touch_gap_at = 60; q_touch_gap_n = 2; tap(40, 8); q_touch_hold_n = 3; q_touch_gap_at = -1;
  expect("held on the title, the panel missing it for 20 ms: still SHOT002.PNG, no help page", U.view == V_MENU && U.note && strstr(U.note, "SHOT002"));
  sim_now += 3500; dt_ui_draw(0);
  tap(40, 8);
  expect("a tap on the title still opens help", U.view == V_HELP);
  keyl("BACK");
  memset(sim_nor, 0xFF, SIM_NOR_SIZE);
  q_touch_hold_n = 100; tap(250, 8); q_touch_hold_n = 3; dt_render();
  expect("no drive: NO DRIVE FOUND, in the warning colour", M.title && !strcmp(M.title, "NO DRIVE FOUND") && M.title_note == 2);
  snap("fv2_shot_nodrive");
  sim_now += 3500; dt_ui_draw(0);
  if (getenv("SIM_DRIVE_OUT")) {                   // for checks with outside tools (fsck.fat, mtools, an image viewer)
    sim_format(63, 0, 4, 4, 512, 2);
    sim_put_file("UPDATE  BIN", 200000, 2, 2, 33);
    dt_go(V_MENU, M_CHECK); loop_once(); dt_render(); shot_take(nm);
    dt_select_band(5); dt_band = 5; dt_go(V_CHECK, 0); loop_once(); dt_render(); shot_take(nm);
    FILE *o = fopen(getenv("SIM_DRIVE_OUT"), "wb");
    if (o) { fwrite(sim_nor, 1, SIM_NOR_SIZE, o); fclose(o); printf("    drive image written to %s\n", getenv("SIM_DRIVE_OUT")); }
  }
}
#endif
#ifdef DT_2PORT
//------------------------------------------------------------------------------
// PORT 2 tests: set-up, Choke Check, Loss / Gain, Filter Check, Port 2 test
//------------------------------------------------------------------------------
static double model_choke_ohms(double f) {         // what the screen should read: the FLOOR takes the leads' coupling off
  return cabs(choke_z(f));
}
static double shown_ohms(const char *v) {           // "4.2k" -> 4200, ">39k" -> 39000
  if (*v == '>') v++;
  double x = atof(v);
  return strchr(v, 'k') ? x * 1000 : x;
}
// Balun Check: what the screen should read for the simulated balun at f (each one's loss in PAIR)
static double model_balun_loss(double f) { double complex g, t; double e; balun_truth(f, &g, &t, &e); return -10 * log10(e) / (bl.pair ? 2 : 1); }
static double model_balun_ratio(double f) {
  double complex g, t; double e; balun_truth(f, &g, &t, &e);
  double z = cabs(50 * (1 + g) / (1 - g));
  return z >= 50 ? z / 50 : 50 / z;
}
// The loss as the spec first had it, without the source match: S21 in dB less the mismatch loss
static double naive_balun_loss(double f) {
  double complex g, t; double e; balun_truth(f, &g, &t, &e);
  return -10 * log10(cabs(t) * cabs(t) / (1 - cabs(g) * cabs(g)));
}
static int cells_match_balun(double tol) {          // every band's cell against the model
  int ok = 1;
  for (int k = 0; k < DT_BALUN_N; k++) {
    double want = model_balun_loss(dt_band_center(dt_balun_band[k])), got = atof(M.tp_v[k]);
    if (want < 0) want = 0;
    if (fabs(got - want) > tol) { ok = 0; printf("    %s: shown %s, model %.3f dB\n", M.tp_l[k], M.tp_v[k], want); }
  }
  return ok;
}
static void fv2_balun(void) {
  printf("Balun Check\n");
  bool used[SAVEAREA_MAX]; memcpy(used, slot_used, sizeof used);
  memset(slot_used, 0, sizeof slot_used);           // no calibration at all yet
  dt_go(V_ADV, A_BALUN); push(); expect_view(V_BALUN, -1); dt_build_model();
  expect("no calibration on HF: asks for one, CALIBRATE offered, nothing swept", M.bl_nocal && !strcmp(M.keys[1], "CALIBRATE") && tp_lo < 0);
  snap("bl_nocal");
  keyl("CALIBRATE"); expect_view(V_CAL_SETUP, 0);
  memcpy(slot_used, used, sizeof used);
  expect("HF ALL is calibrated for the rest", dt_cal_slot_for(1800000, 29700000) >= 0);
  dt_go(V_ADV, A_BALUN); dt_select(); expect_view(V_BALUN, -1);
  expect("sweeps 1.5 to 31 MHz, reading S11 too", tp_lo == tp_index(DT_BALUN_F0) && tp_hi == tp_index(DT_BALUN_F1) && tp_s11_on
         && tp_freq(tp_lo) >= 1500000 && tp_freq(tp_hi) <= 31000000);
  expect("through the HF calibration", (cal_status & CALSTAT_APPLY) && cal_frequency0 <= 1800000 && cal_frequency1 >= 29700000);
  dt_build_model(); expect("no reading until a pass is in", !M.tp_have && M.tp_head && strstr(M.tp_head, "160m"));

  // A good 4:1 unun, hooked up as the screen says: coax side (50 ohm, its high side) on PORT 2, its
  // 12.5 ohm side on PORT 1, which then sees about 12.5 ohm
  attached2 = P2_BALUN; bl = (typeof(bl)){4, 0, 0, 70e-6, 4000, 0.25e-6, 10e-12, 0.2};
  int calls = sim_bl_calls; loop_once(); dt_build_model();
  expect("a pass reads S11 with every point", sim_bl_calls - calls == tp_hi - tp_lo + 1);
  expect("4:1, for 12.5 ohm loads", M.tp_have && !strcmp(M.bl_ratio, "4:1") && strstr(M.bl_for, "12.5") && M.bl_ref == 4.0f);
  expect("PAIR is off: its key is drawn plain, not lit", !strcmp(M.keys[4], "PAIR") && M.key_plain_last);
  expect("every band's loss within 0.06 dB of the model", cells_match_balun(0.06));
  { double worst = 0; int k = 0;
    for (int i = 0; i < DT_BALUN_N; i++) { double f = dt_band_center(dt_balun_band[i]), d = fabs(naive_balun_loss(f) - model_balun_loss(f)); if (d > worst) { worst = d; k = i; } }
    printf("    without the source match the loss would be off by up to %.2f dB (%s)\n", worst, dt_bands[dt_balun_band[k]].name);
    expect("the source-match correction matters here: over 0.2 dB somewhere", worst > 0.2); }
  printf("    160m: %s dB, model %.3f; ratio row %s %s, PORT 1 sees %s\n", M.tp_big, model_balun_loss(dt_band_center(0)), M.bl_ratio, M.bl_for, M.bl_z);
  expect("160m picked first, rated, with % through and heat at 100 W", !strcmp(M.band, "160m") && M.tp_stars >= 4 && strstr(M.tp_sub, "% through") && strstr(M.tp_sub, "100 W"));
  expect("the chart follows the ratio", M.chart_n == tp_hi - tp_lo + 1 && fabs(M.ca[M.chart_n / 2] - model_balun_ratio(tp_freq(tp_lo + M.chart_n / 2))) < 0.15);
  snap("bl_4to1_160m");
  for (int i = 0; i < 5; i++) jog(1);
  dt_build_model(); expect("right key x5: 20m", !strcmp(M.band, "20m"));
  snap("bl_4to1_20m");
  tap(250, DT_BALUN_CELL_Y + 4 * DT_CHOKE_CELL_H + 10); dt_build_model(); expect("tap a cell: 10m", !strcmp(M.band, "10m"));
  tap(40, 8); expect_view(V_HELP, -1); keyl("BACK"); expect_view(V_BALUN, -1);
  expect("the help page keeps it sweeping", tp_lo >= 0 && tp_s11_on);

  // The same unun turned round: its coax side on PORT 1. It works at four times its impedances then,
  // so it reads as a 4:1 for 200 ohm and its core loss shows bigger than in use
  { double before = model_balun_loss(dt_band_center(0));
    bl.high = 1; loop_once(); dt_build_model();
    expect("turned round: 4:1 for 200 ohm loads", !strcmp(M.bl_ratio, "4:1") && strstr(M.bl_for, "200"));
    expect("turned round: losses still within 0.06 dB of what it does then", cells_match_balun(0.06));
    printf("    160m: %.3f dB the right way round, %.3f dB turned round\n", before, model_balun_loss(dt_band_center(0)));
    expect("...which is more than the right way round", model_balun_loss(dt_band_center(0)) > before + 0.05); }
  snap("bl_4to1_turned");
  // A lossy one: too little core for 160m, and a lossy mix
  bl = (typeof(bl)){4, 0, 0, 3e-6, 150, 0.25e-6, 10e-12, 0.4};
  U.bl_band = 0; loop_once(); dt_build_model();
  printf("    lossy 160m: %s dB (model %.2f), %s, %s\n", M.tp_big, model_balun_loss(dt_band_center(0)), M.tp_tag, M.tp_msg);
  expect("a lossy one: within 0.1 dB, rated low, the ratio not rounded to a standard one", cells_match_balun(0.1) && M.tp_stars <= 2 && strstr(M.bl_for, "lossy"));
  expect("too little core: inductive on 160m, says more turns (not a warning)", M.tp_msg && strstr(M.tp_msg, "Inductive") && strstr(M.tp_msg, "turns") && !M.tp_msg_warn);
  snap("bl_lossy");
  // A Rev.C unit's screen on 2P.2: a good 4:1 whose top bands lose a lot (6 of 10 bands over 1 dB) read
  // "3.1:1 lossy, so not exact" under EXCELLENT. The ratio now comes from the bands where it works.
  bl = (typeof(bl)){4, 0, 0, 70e-6, 4000, 0.25e-6, 10e-12, 0.2, 15, 0};
  U.bl_band = 0; loop_once(); dt_build_model();
  { int over = 0; for (int k = 0; k < DT_BALUN_N; k++) over += atof(M.tp_v[k]) > 1.0;
    printf("    lossy top bands: %d of 10 over 1 dB (160m %s, 40m %s, 30m %s, 10m %s); ratio row %s %s\n", over, M.tp_v[0], M.tp_v[3], M.tp_v[4], M.tp_v[9], M.bl_ratio, M.bl_for);
    expect("6 of the 10 bands lose over 1 dB, as on that unit's screen", over == 6);
    expect("...it still reads 4:1, for 12.5 ohm loads (from the bands under 1 dB), reference line at 4", !strcmp(M.bl_ratio, "4:1") && strstr(M.bl_for, "12.5") && M.bl_ref == 4.0f);
    expect("...and 160m is EXCELLENT", M.tp_stars == 5 && !strcmp(M.tp_tag, "EXCELLENT")); }
  snap("bl_4to1_lossy_top");
  // Miswired, as one was on a Rev.C unit (about 12 - j29 ohm on 160m): from its low side, a capacitor in series
  bl = (typeof(bl)){4, 0, 0, 70e-6, 4000, 0.25e-6, 10e-12, 0.2, 0, 2.9e-9};
  U.bl_band = 0; loop_once(); dt_build_model();
  printf("    miswired, 160m: PORT 1 sees %s; %s\n", M.bl_z, M.tp_msg ? M.tp_msg : "-");
  expect("capacitive on 160m from the low side: a warning to check the wiring", M.tp_msg && strstr(M.tp_msg, "Capacitive") && strstr(M.tp_msg, "wiring") && M.tp_msg_warn);
  snap("bl_miswired");
  // The other two leanings: long leads on a 4:1 (inductive on 10m, a high band), and a 9:1 with a lot of
  // winding capacitance read from its high side on 40m
  bl = (typeof(bl)){4, 0, 0, 70e-6, 4000, 1.2e-6, 10e-12, 0.2, 0, 0};
  U.bl_band = 9; loop_once(); dt_build_model();
  printf("    long leads, 10m: PORT 1 sees %s; %s\n", M.bl_z, M.tp_msg ? M.tp_msg : "-");
  expect("reactive on a high band: the leads and windings, not a warning", M.tp_msg && strstr(M.tp_msg, "leads") && !M.tp_msg_warn);
  snap("bl_reactive_10m");
  bl = (typeof(bl)){9, 1, 0, 120e-6, 9000, 0.3e-6, 60e-12, 0.3, 0, 0};
  U.bl_band = 3; loop_once(); dt_build_model();
  printf("    9:1 with 60 pF, 40m: PORT 1 sees %s; %s\n", M.bl_z, M.tp_msg ? M.tp_msg : "-");
  expect("capacitive from the high side: the windings' capacitance (or wiring), not a warning", M.tp_msg && strstr(M.tp_msg, "windings' own") && !M.tp_msg_warn);
  snap("bl_capacitive_high");
  // 1:1 and 9:1
  bl = (typeof(bl)){1, 1, 0, 40e-6, 8000, 0.1e-6, 5e-12, 0.1};
  loop_once(); dt_build_model();
  expect("a 1:1: for 50 ohm loads, under 0.3 dB", !strcmp(M.bl_ratio, "1:1") && strstr(M.bl_for, "50 ") && cells_match_balun(0.06) && M.tp_stars == 5);
  snap("bl_1to1");
  bl = (typeof(bl)){9, 1, 0, 120e-6, 9000, 0.3e-6, 6e-12, 0.3};   // a random-wire unun: PORT 1 on its wire (450 ohm) side
  U.bl_band = 3; loop_once(); dt_build_model();
  printf("    9:1, 40m: %s dB (model %.3f), %s %s\n", M.tp_big, model_balun_loss(dt_band_center(3)), M.bl_ratio, M.bl_for);
  expect("a 9:1: for 450 ohm loads, losses within 0.12 dB", !strcmp(M.bl_ratio, "9:1") && strstr(M.bl_for, "450") && cells_match_balun(0.12));
  snap("bl_9to1");
  // An end-fed's 49:1: too far from 50 ohm to read its loss
  bl = (typeof(bl)){49, 1, 0, 2.5e-3, 1e5, 2e-6, 8e-12, 0.5};
  loop_once(); dt_build_model();
  printf("    49:1: ratio %s, tag %s, msg %s\n", M.bl_ratio, M.tp_tag, M.tp_msg);
  expect("49:1: no loss shown, HIGH, the resistor test suggested (2450 ohm)", !strcmp(M.tp_tag, "HIGH RATIO") && M.tp_v[3][0] == '-'
         && !strcmp(M.bl_ratio, "HIGH") && strstr(M.tp_msg, "2450"));
  snap("bl_49to1");
  // Two 4:1s back to back, high sides joined: PAIR shows each one's loss
  bl = (typeof(bl)){4, 0, 1, 70e-6, 4000, 0.25e-6, 10e-12, 0.2};
  U.bl_band = 3; loop_once(); keyl("PAIR"); dt_build_model();
  printf("    pair, 40m: %s dB each (model %.3f), %s %s\n", M.tp_big, model_balun_loss(dt_band_center(3)), M.bl_ratio, M.bl_for);
  expect("PAIR ON is lit; off, it was drawn plain", !M.key_plain_last);
  expect("PAIR on: each one's loss within 0.04 dB, the pair reads 1:1", U.bl_pair && !strcmp(M.keys[4], "PAIR ON") && cells_match_balun(0.04)
         && !strcmp(M.bl_ratio, "1:1") && M.tp_head && strstr(M.tp_head, "EACH"));
  snap("bl_pair");
  keyl("PAIR ON"); dt_build_model(); expect("PAIR off again, drawn plain (not lit as if on)", !U.bl_pair && M.key_plain_last);
  // Averaging: readings settle pass after pass; a part changed starts over at once
  printf("Averaging\n");
  { double keep = sim_noise; sim_noise = 3e-3;     // a noisy receiver (about 0.1 dB of jitter in one reading on 160m),
    attached2 = P2_THRU; tp_zero(0); attached2 = P2_APART; tp_zero(1);   // set up with it: the FLOOR measures the noise
    dt_go(V_ADV, A_BALUN); dt_select(); expect_view(V_BALUN, -1);
    attached2 = P2_BALUN; bl = (typeof(bl)){4, 0, 0, 70e-6, 4000, 0.25e-6, 10e-12, 0.2, 0, 0};
    double sf = 0, sf2 = 0, sa = 0, sa2 = 0;
    const int N = 64;
    dt_balun_t b;
    for (int k = 0; k < N; k++) { tp_avg_reset(); sim_tp_pass(); dt_balun_at(dt_band_center(0), &b); sf += b.eta; sf2 += b.eta * b.eta; }
    tp_avg_reset(); for (int k = 0; k < 16; k++) sim_tp_pass();
    for (int k = 0; k < N; k++) {                  // settled, 16 passes apart (twice an average's span)
      for (int j = 0; j < 16; j++) sim_tp_pass();
      dt_balun_at(dt_band_center(0), &b); sa += b.eta; sa2 += b.eta * b.eta;
    }
    double mf = sf / N, ma = sa / N, jf = sqrt(sf2 / N - mf * mf), ja = sqrt(sa2 / N - ma * ma);
    printf("    160m, share of power through: one reading %.4f +- %.4f, averaged %.4f +- %.4f\n", mf, jf, ma, ja);
    expect("averaged readings are over 3 times steadier (an 8-reading average: about 3.9)", ja * 3 < jf);
    expect("...and the same on average (within 0.005)", fabs(ma - mf) < 0.005);
    int resets = 0; for (int k = 0; k < 40; k++) { sim_tp_pass(); for (int i = tp_lo; i <= tp_hi; i++) resets += tp_navg[i] == 1; }
    printf("    noise alone restarted %d of %d point averages\n", resets, 40 * (tp_hi - tp_lo + 1));
    expect("...noise alone hardly ever restarts an average (under 1 in 500)", resets * 500 < 40 * (tp_hi - tp_lo + 1));
    sim_noise = keep;
    attached2 = P2_THRU; tp_zero(0); attached2 = P2_APART; tp_zero(1);   // set up again, quiet
    dt_go(V_ADV, A_BALUN); dt_select(); attached2 = P2_BALUN;
    for (int k = 0; k < 10; k++) loop_once();
    int n8 = 0; for (int i = tp_lo; i <= tp_hi; i++) n8 += tp_navg[i] == TP_AVG;
    expect("settled: every point averages 8 readings", n8 == tp_hi - tp_lo + 1);
    bl = (typeof(bl)){4, 0, 0, 3e-6, 150, 0.25e-6, 10e-12, 0.4, 0, 0};   // swap in the lossy one
    loop_once(); dt_build_model();
    expect("a part swapped: the very next pass reads the new one (within 0.1 dB)", cells_match_balun(0.1));
    bl = (typeof(bl)){4, 0, 0, 70e-6, 4000, 0.25e-6, 10e-12, 0.2, 0, 0};
    for (int k = 0; k < 10; k++) loop_once();
    for (int pass = 0; pass < 2; pass++) {         // a poor joint, in place: about 0.15 dB more, then 0.05 dB more
      double rs = pass ? 0.8 : 2.0;
      bl.rs = 0.2; for (int k = 0; k < 12; k++) loop_once();
      bl.rs = rs; loop_once(); dt_balun_at(dt_band_center(0), &b);
      double one = b.loss;
      for (int k = 0; k < 30; k++) loop_once();
      dt_balun_at(dt_band_center(0), &b);
      double later = b.loss;
      tp_avg_reset(); loop_once(); dt_balun_at(dt_band_center(0), &b);   // a fresh reading of it, to compare
      printf("    rs %.1f ohm on 160m: %.3f dB after one pass, %.3f after 30; one fresh reading %.3f\n", rs, one, later, b.loss);
      if (!pass) expect("a 0.15 dB change is followed: within 0.01 dB after 30 passes", fabs(later - b.loss) < 0.01);
      else expect("a 0.05 dB change is followed: within 0.01 dB after 30 passes", fabs(later - b.loss) < 0.01);
    }
    bl.rs = 0.2; for (int k = 0; k < 12; k++) loop_once(); }
  // Nothing clipped in, or PORT 1's clips shorted
  attached2 = P2_APART; loop_once(); dt_build_model();
  expect("nothing between the ports: NOTHING?, with advice, no impedance shown", !strcmp(M.tp_tag, "NOTHING?") && M.tp_msg_warn && strstr(M.tp_msg, "Nothing gets through")
         && !M.bl_z[0] && M.bl_ref == 0);
  snap("bl_nothing");
  attached2 = P2_SHORT1; loop_once(); dt_build_model();
  expect("shorted: SHORTED?", !strcmp(M.tp_tag, "SHORTED?") && strstr(M.tp_msg, "short"));
  // Out of Balun Check: back to plain S21 for the others
  attached2 = P2_BALUN; bl = (typeof(bl)){4, 0, 0, 70e-6, 4000, 0.25e-6, 10e-12, 0.2};
  keyl("SET UP"); expect_view(V_TPSETUP, -1); expect("the set-up stops the S11 readings", !tp_s11_on || tp_lo < 0);
  keyl("BACK"); expect_view(V_BALUN, -1); expect("and BACK starts them again", tp_s11_on && tp_lo >= 0);
  keyl("MENU"); expect_view(V_ADV, A_BALUN);
  loop_once(); expect("leaving: back to S11 sweeps", tp_lo < 0 && !tp_s11_on);
  dt_go(V_ADV, A_CHOKE); push(); expect("Choke Check after it reads S21 only", U.view == V_CHOKE && tp_lo >= 0 && !tp_s11_on);
  keyl("MENU");
}

static void fv2_twoport(void) {
  printf("PORT 2 tests\n");
  dt_go(V_MENU, 0); dt_build_model();
  expect("main menu: upstream's nine, Advanced says it has the PORT 2 tests", M.n_items == M_COUNT && strstr(M.items[M_ADV].value, "port 2"));
  dt_go(V_MENU, M_ADV); push(); expect_view(V_ADV, 0); dt_build_model();
  expect("Advanced: seven entries, the four PORT 2 tests asking for the set-up",
         M.n_items == 7 && !strcmp(M.items[A_CHOKE].label, "Choke Check") && !strcmp(M.items[A_BALUN].label, "Balun Check")
         && !strcmp(M.items[A_CHOKE].value, "SET UP") && M.items[A_LOSS].value_warn && M.items[A_FILTER].value_warn);
  snap("tp_adv_not_set_up");
  dt_go(V_ADV, A_CHOKE); push(); expect_view(V_CHOKE, -1); dt_build_model();
  expect("Choke Check first asks for the set-up", !M.tp_ready && M.tp_msg && !strcmp(M.keys[1], "SET UP"));
  expect("nothing is swept for it yet", tp_lo < 0);
  snap("tp_choke_first");
  tap(40, 8); expect_view(V_HELP, -1); keyl("BACK"); expect_view(V_CHOKE, -1);

  printf("Set-up\n");
  keyl("SET UP"); expect_view(V_TPSETUP, -1); expect("step 1: THRU", U.tp_step == 0);
  snap("tp_setup_thru");
  attached2 = P2_DEAD; keyl("MEASURE"); dt_build_model();
  expect("no data: says so and stays on THRU", U.tp_step == 0 && U.tp_err == TP_ERR_NODATA && M.tp_msg_warn);
  snap("tp_setup_nodata");
  attached2 = P2_THRU; keyl("MEASURE"); expect("THRU measured: now FLOOR", U.tp_step == 1 && (tp_flags() & TP_HAVE_THRU));
  snap("tp_setup_floor");
  long_push(); expect("BACK from FLOOR goes to THRU", U.view == V_TPSETUP && U.tp_step == 0);
  push(); expect("the middle key measures", U.tp_step == 1);
  attached2 = P2_APART; keyl("MEASURE"); dt_build_model();
  expect("FLOOR measured, well under the THRU", U.tp_step == 2 && (tp_flags() & TP_HAVE_FLOOR) && tp_sep_db() > 40 && !M.tp_msg_warn);
  snap("tp_setup_done");
  keyl("DONE"); expect_view(V_CHOKE, -1);
  expect("DONE goes back to Choke Check, which now sweeps 1 to 60 MHz", tp_lo == tp_index(1000000) && tp_hi == tp_index(60000000));

  printf("Choke Check\n");
  attached2 = P2_CHOKE; loop_once(); dt_build_model();
  expect("readings show once a pass is in", M.tp_ready && M.tp_have && M.tp_n == 10);
  { int ok = 1;
    for (int k = 0; k < 10; k++) {
      double want = model_choke_ohms(dt_band_center(dt_choke_band[k])), got = shown_ohms(M.tp_v[k]);
      if (fabs(got - want) > 0.06 * want + 2) { ok = 0; printf("    %s: shown %s, model %.0f\n", M.tp_l[k], M.tp_v[k], want); }
    }
    expect("every band's |Z| within 6% of the model choke", ok); }
  expect("160m picked first: FAIR (between 1k and 2k)", !strcmp(M.band, "160m") && M.tp_stars == 3 && !strcmp(M.tp_tag, "FAIR"));
  snap("tp_choke_160m");
  for (int i = 0; i < 4; i++) jog(1);
  dt_build_model(); expect("right key: 20m, EXCELLENT", !strcmp(M.band, "20m") && M.tp_stars == 5);
  snap("tp_choke_20m");
  tap(250, DT_CHOKE_CELL_Y + 4 * DT_CHOKE_CELL_H + 10); dt_build_model(); expect("tap a cell: 6m", !strcmp(M.band, "6m"));
  attached2 = P2_APART; loop_once(); dt_build_model();
  expect("nothing clipped in: says so, readings at the setup's limit", M.tp_msg_warn && M.tp_v[0][0] == '>');
  snap("tp_choke_nothing");
  attached2 = P2_THRU; loop_once(); dt_build_model(); expect("reds joined: says so", M.tp_msg_warn && strstr(M.tp_msg, "joined"));
  attached2 = P2_CHOKE; choke_r = 400; loop_once(); dt_go(V_CHOKE, 0); U.tp_cband = 0; dt_build_model();
  expect("a poor choke rates POOR or WEAK", M.tp_stars <= 2);
  snap("tp_choke_poor");
  keyl("HOLD"); dt_build_model(); expect("HOLD keeps it: CLEAR offered, the hero says what it was", U.tp_hold == V_CHOKE && !strcmp(M.keys[4], "CLEAR") && M.tp_hold);
  choke_r = 9000; loop_once(); dt_build_model();
  expect("a better choke against the held one: was 391", strstr(M.tp_sub, "was 39") != NULL && M.tp_stars == 3);
  snap("tp_choke_hold");
  keyl("CLEAR"); dt_build_model(); expect("CLEAR drops it", !U.tp_hold && !M.tp_hold && !strcmp(M.keys[4], "HOLD"));
  loop_once(); dt_build_model();
  expect("the peak is named", M.tp_msg && strstr(M.tp_msg, "Best:"));

  printf("Loss / Gain\n");
  keyl("MENU"); expect_view(V_ADV, A_CHOKE);
  dt_go(V_ADV, A_LOSS); dt_select(); expect_view(V_LOSS, -1);
  expect("sweeps 1.6 MHz to 960 MHz", tp_lo == tp_index(1600000) && tp_hi == tp_index(960000000));
  dt_build_model(); expect("no reading until a pass is in", !M.tp_have);
  attached2 = P2_COAX; loop_once(); dt_build_model();
  { double want_2m = p2_coax_k * sqrt(146) * p2_coax_m / 10;
    int k2 = 7;                                     // 2m in the list
    double got = atof(M.tp_v[k2]);
    expect("2m row is 2m", !strcmp(M.tp_l[k2], "2m"));
    printf("    2m: shown %s, model %.2f dB\n", M.tp_v[k2], want_2m);
    expect("coax loss at 2m within 0.05 dB", fabs(got - want_2m) < 0.05); }
  { float d = dt_tp_delay(), want = p2_coax_m / (p2_coax_vf * 299792458.0);
    printf("    delay %.2f ns, model %.2f ns\n", d * 1e9, want * 1e9);
    expect("delay within 1%", fabsf(d - want) < 0.01f * want); }
  { DT_CFG_THEME = (uint8_t)(DT_CFG_THEME & 0x0F); DT_CFG_FLAGS &= ~(DT_FLAG_VF_CUSTOM | DT_FLAG_METRES);   // RG-58 (VF 0.66), feet
    dt_build_model();
    expect("length as RG-58: 98.4 ft", M.tp_xn == 2 && strstr(M.tp_xv[1], "98.") && strstr(M.tp_xv[1], "RG-58")); }
  snap("tp_loss_coax");
  for (int i = 0; i < 7; i++) jog(1);
  dt_build_model(); expect("right key x7: 2m in the hero", !strcmp(M.band, "2m") && M.tp_big && atof(M.tp_big) > 1.5);
  snap("tp_loss_2m");
  expect("Loss / Gain: PAIR off is drawn plain", M.key_plain_last);
  keyl("PAIR"); dt_build_model(); expect("PAIR halves it, and is lit", U.tp_pair && strstr(M.keys[4], "ON") && !M.key_plain_last);
  snap("tp_loss_pair");
  keyl("PAIR ON");
  attached2 = P2_AMP; loop_once(); dt_build_model();
  expect("a preamp reads as GAIN", !strcmp(M.tp_tag, "GAIN") && M.tp_v[0][0] == '+');
  snap("tp_loss_gain");
  sim_clip = 1; sim_clip_at = 0.5; attached2 = P2_AMP; loop_once(); dt_build_model();
  expect("too strong for PORT 2: says so", tp_clips() > 0 && M.tp_msg_warn && strstr(M.tp_msg, "Too strong"));
  snap("tp_loss_overload");
  sim_clip = 0; loop_once();
  attached2 = P2_APART; loop_once(); dt_build_model();
  expect("nothing between: losses shown as past the floor (>)", M.tp_v[0][0] == '>');

  printf("Filter Check\n");
  keyl("MENU"); expect_view(V_ADV, A_LOSS); jog(1); push(); expect_view(V_FILTER, -1);
  expect("sweeps the whole grid", tp_lo == 0 && tp_hi == TP_N - 1);
  attached2 = P2_LPF; loop_once(); dt_build_model();
  { dt_filter_t r; dt_filter_analyze(&r);
    printf("    type %d, cutoff %.2f MHz\n", r.type, r.hi / 1e6);
    expect("low-pass, cutoff 34 MHz within 3%", r.type == DT_FT_LOW && fabs(r.hi / 1e6 - 34.0) < 1.0); }
  expect("summary says LOW-PASS: CUTOFF", strstr(M.tp_sub, "LOW-PASS") && strstr(M.tp_sub, "CUTOFF"));
  expect("marker starts at the cutoff", fabs(M.mk_f / 1e6 - 34) < 2.5);
  snap("tp_filter_lpf");
  keyl("TOP"); dt_build_model(); expect("TOP: the top 12 dB", U.tp_scale == 1 && M.tp_top - M.tp_bot == 12);
  snap("tp_filter_lpf_scale");
  keyl("FULL");
  keyl("HOLD"); expect("HOLD the filter's curve", U.tp_hold == V_FILTER);
  attached2 = P2_FMSTOP; loop_once(); dt_build_model();
  expect("another filter over the held one", M.tp_hold && M.tp_was);
  snap("tp_filter_hold");
  keyl("CLEAR"); attached2 = P2_LPF; loop_once(); expect("CLEAR", !U.tp_hold);
  { int mk = U.tp_mk; jog(1); expect("right key moves the marker", U.tp_mk == mk + 1 && U.tp_mk_set); }
  tap(DT_FILT_X + 20, DT_FILT_Y + 50); expect("tap the chart: marker there", U.tp_mk < 10);
  attached2 = P2_FMSTOP; U.tp_mk_set = 0; loop_once(); dt_build_model();
  { dt_filter_t r; dt_filter_analyze(&r);
    printf("    notch %.1f MHz %.1f dB\n", r.notch_f / 1e6, r.notch);
    expect("FM band-stop: found near 98 MHz", r.type == DT_FT_NOTCH && fabs(r.notch_f / 1e6 - 98) < 5 && r.notch < -20); }
  snap("tp_filter_fmstop");
  printf("Filter Check zoom\n");
  attached2 = P2_NOTCH; U.tp_mk_set = 0; loop_once();
  { dt_filter_t r; dt_filter_analyze(&r);
    expect("a narrow 146 MHz notch slips between the grid's points", r.type != DT_FT_NOTCH); }
  U.tp_mk = (uint8_t)((tp_index(146000000) + 1) / 2); U.tp_mk_set = 1;
  push(); expect("middle key: ZOOM 30% around the marker", U.tp_zoom == 1 && tz_f1 > tz_f0 && fabs((tz_f0 + tz_f1) / 2e6 - 146) < 8);
  loop_once(); dt_build_model();
  { int lo = 0; for (int k = 1; k < M.chart_n; k++) if (M.ca[k] < M.ca[lo]) lo = k;   // the user moves the marker into the dip
    while (U.tp_mk != lo) jog(lo > U.tp_mk ? 1 : -1); }
  snap("tp_filter_zoom30");
  push(); expect("again: ZOOM 6%, around the marker", U.tp_zoom == 2 && (tz_f1 - tz_f0) < 20000000 && fabs((tz_f0 + tz_f1) / 2e6 - 146) < 1.5);
  loop_once(); dt_build_model();
  { dt_filter_t r; dt_filter_analyze(&r);
    printf("    zoomed: %.3f to %.3f MHz, notch %.3f MHz %.1f dB\n", tz_f0 / 1e6, tz_f1 / 1e6, r.notch_f / 1e6, r.notch);
    expect("zoomed in, the notch shows: 146 MHz within 100 kHz, deeper than 25 dB", r.type == DT_FT_NOTCH && fabs(r.notch_f / 1e6 - 146) < 0.1 && r.notch < -25); }
  { int ok = 1;                                     // away from the notch it reads flat: the set-up mixes right between grid points
    for (int i = 0; i < TP_N; i++) { double v = dt_db(measured[1][i]), want = 20 * log10(cabs(part_s21(P2_NOTCH, dt_ff(i))));
      if (want > -20 && fabs(v - want) > 0.05) { ok = 0; printf("    %.3f MHz: %.3f dB, part %.3f dB\n", dt_ff(i) / 1e6, v, want); break; } }
    expect("zoomed readings match the part within 0.05 dB", ok); }
  snap("tp_filter_zoom_notch");
  push(); expect("third press: back to the whole grid", U.tp_zoom == 0 && tz_f1 == 0 && fabs(dt_ff(2 * U.tp_mk) / 1e6 - 146) < 6);
  attached2 = P2_LPF; loop_once();
  attached2 = P2_APART; loop_once(); dt_build_model();
  expect("nothing connected: BLOCKS EVERYTHING, with advice", strstr(M.tp_sub, "BLOCKS") && M.tp_msg_warn);
  keyl("MENU"); expect_view(V_ADV, A_FILTER);
  loop_once(); expect("leaving: back to S11 sweeps", tp_lo < 0);

  fv2_balun();

  printf("Calibrate list and Port 2 test\n");
  dt_go(V_CAL_SETUP, 0); dt_build_model();
  expect("Calibrate lists the PORT 2 set-up last", !strcmp(M.items[M.n_items - 1].label, "PORT 2 set-up") && M.items[M.n_items - 1].value_good);
  U.sel = M.n_items - 1; dt_build_model(); snap("tp_cal_list");
  push(); expect_view(V_TPSETUP, -1);
  long_push(); expect_view(V_CAL_SETUP, M.n_items - 1);
  push(); attached2 = P2_THRU; push(); push(); dt_build_model();
  expect("joined both times: a warning, not Ready", U.tp_step == 2 && M.tp_msg_warn);
  snap("tp_setup_nosep");
  keyl("AGAIN"); attached2 = P2_THRU; push(); keyl("SKIP"); dt_build_model();
  expect("SKIP the FLOOR: done, floor skipped", U.tp_step == 2 && U.tp_skipped && !(tp_flags() & TP_HAVE_FLOOR));
  snap("tp_setup_skipped");
  keyl("DONE"); expect_view(V_CAL_SETUP, -1);
  push(); sim_clip = 1; sim_clip_at = 0.3; attached2 = P2_THRU; push(); dt_build_model();
  expect("a THRU too strong for PORT 2: warned at the FLOOR step", U.tp_step == 1 && U.tp_clip && M.tp_msg_warn && strstr(M.tp_msg, "attenuator"));
  snap("tp_setup_clip");
  sim_clip = 0; keyl("BACK"); keyl("BACK"); push(); attached2 = P2_THRU; push(); attached2 = P2_APART; push();
  expect("set up again without overload: ready", U.tp_step == 2 && !U.tp_clip && (tp_flags() & TP_HAVE_FLOOR));
  keyl("DONE");
  dt_go(V_SETTINGS, S_P2TEST); dt_build_model(); expect("Settings lists Port 2 test, path A", !strcmp(M.items[S_P2TEST].label, "Port 2 test") && !strcmp(M.items[S_P2TEST].value, "path A"));
  push(); expect_view(V_P2TEST, 2); expect("probing", tp_probing);
  attached2 = P2_THRU; loop_once(); dt_build_model();
  expect("levels shown, path A in use, in the plain colour (the coloured one read badly on a Rev.C)", strstr(M.items[2].value, "IN USE") && !M.items[2].value_good);
  expect("the note no longer promises a level near Reference", M.note && !strstr(M.note, "near Reference"));
  snap("tp_p2test");
  sim_p2_path = 1; loop_once(); jog(1); keyl("USE"); dt_build_model();
  expect("USE path B", tp_p2_path() == 1 && strstr(M.items[3].value, "IN USE"));
  snap("tp_p2test_b");
  long_push(); expect_view(V_SETTINGS, S_P2TEST); loop_once(); expect("leaving stops the probe", !tp_probing);
  tp_set_p2_path(0); sim_p2_path = 0;
  dt_go(V_ADV, A_CHOKE); snap("tp_adv_menu");

  printf("Calibrating HF ALL at the clip tips\n");     // Balun Check wants it there; a short on clip leads must pass
  { properties_t keep = slots[0]; bool used = slot_used[0];
    dt_go(V_CAL_SETUP, 0); push(); expect_view(V_CAL_STEP, -1);
    attached = PART_CLIP_OPEN; push(); expect("OPEN on clip leads accepted", U.cal_step == 1 && !U.cal_warn);
    attached = PART_CLIP_SHORT; push(); expect("SHORT on clip leads accepted (the wires' own inductance turns it)", U.cal_step == 2 && !U.cal_warn);
    attached = PART_LOAD; push(); expect_view(V_CAL_DONE, -1);
    attached = PART_ANTENNA;
    slots[0] = keep; slot_used[0] = used; }
  dt_select_band(5); dt_band = 5; dt_go(V_CHECK, 0); loop_once(); dt_build_model();
  expect("Antenna Check measures again afterwards", U.have && fabs((double)M.f_dip - 14.05e6) < 5e3);

  printf("Set-up: a glitch during the THRU\n");
  { int i = tp_index(3750000);
    static float clean[TP_N];                     // the THRU read back after a clean set-up (the leads' coupling shows at UHF)
    attached2 = P2_THRU; tp_zero(0); attached2 = P2_APART; tp_zero(1);
    dt_go(V_ADV, A_LOSS); dt_select(); expect_view(V_LOSS, -1);
    attached2 = P2_THRU; loop_once();
    for (int j = 0; j < TP_N; j++) clean[j] = dt_db(measured[1][j]);
    keyl("MENU");
    sim_glitch_f = tp_freq(i); sim_glitch_n = 1;   // now one of the three readings at 80m comes out 30 % high
    attached2 = P2_THRU; int r0 = tp_zero(0); attached2 = P2_APART; int r1 = tp_zero(1);
    expect("set up (THRU, FLOOR), and the glitch was hit", r0 == TP_OK && r1 == TP_OK && sim_glitch_n == 0);
    dt_go(V_ADV, A_LOSS); dt_select(); attached2 = P2_THRU; loop_once();
    double worst = 0; int wj = tp_lo;
    for (int j = tp_lo; j <= tp_hi; j++) { double v = fabs(dt_db(measured[1][j]) - clean[j]); if (v > worst) { worst = v; wj = j; } }
    printf("    THRU against a clean set-up: %.4f dB at %.3f MHz, worst %.4f dB (%.1f MHz); one reading alone would be off %.2f dB\n",
           dt_db(measured[1][i]) - clean[i], tp_freq(i) / 1e6, worst, tp_freq(wj) / 1e6, 20 * log10(1.3));
    expect("the odd reading was left out: the same as a clean set-up, within 0.01 dB everywhere", worst < 0.01);
    sim_glitch_f = 0; keyl("MENU"); }
}
#endif
static int dt_sim_fv2(void) {
  printf("FV2. NanoVNA-F V2 build\n");
  dt_ui_start(); loop_once();
  expect("no starter calibrations: every slot empty", !slot_used[0] && !slot_used[1] && !slot_used[2] && !slot_used[3] && !slot_used[4]);
  expect_view(V_MENU, M_CAL);
  dt_build_model(); expect("Calibrate says START HERE", !strcmp(M.items[M_CAL].value, "START HERE"));
  snap("fv2_menu_first_run");

  printf("Calibrate\n");
  dt_go(V_CAL_SETUP, 0); dt_build_model();
#ifdef DT_2PORT
  expect("four ranges, the fourth 1 to 3 GHz, then the PORT 2 set-up", M.n_items == 5 && !strcmp(M.items[3].label, "1 to 3 GHz") && !strcmp(M.items[4].label, "PORT 2 set-up"));
#else
  expect("four ranges, the fourth 1 to 3 GHz", M.n_items == 4 && !strcmp(M.items[3].label, "1 to 3 GHz"));
#endif
  snap("fv2_cal_setup");
  dt_select(); expect_view(V_CAL_STEP, -1);
  expect("sweep set to 1.5-31 MHz, 201 points", frequency0 == 1500000 && frequency1 == 31000000 && sweep_points == 201);
  snap("fv2_cal_open");
  attached = PART_LOAD; push(); expect("a LOAD on the OPEN step is not judged alone on the F V2", U.cal_step == 1 && !U.cal_warn);
  attached = PART_SHORT; push(); expect("...the SHORT step catches it", U.cal_warn == 4);
  snap("fv2_cal_open_was_load");
  dt_go(V_CAL_SETUP, 0); dt_select();
  attached = PART_OPEN; push();
  attached = PART_OPEN; push(); expect("OPEN again on the SHORT step is caught", U.cal_warn == 1);
  snap("fv2_cal_wrong_part");
  attached = PART_SHORT; push(); attached = PART_LOAD; push(); expect_view(V_CAL_DONE, -1);
  expect("HF saved to slot 0", slot_used[0] && slots[0]._cal_frequency0 == 1500000);
  snap("fv2_cal_done");
  fv2_cal(1); expect("VHF/UHF saved to slot 1", slot_used[1]);
  fv2_cal(2); expect("LoRa/33cm saved to slot 2", slot_used[2]);
  fv2_cal(3); expect("1 to 3 GHz saved to slot 3", slot_used[3] && slots[3]._cal_frequency0 == 1000000000U);
  snap("fv2_cal_done_ghz");

  printf("Antenna Check\n");
  attached = PART_ANTENNA; res[0] = (typeof(res[0])){14.05e6, 60, 12}; n_res = 1;
  dt_go(V_MENU, M_CHECK); dt_band = -1; push(); expect_view(V_GROUPS, 0); snap("fv2_groups");
  push(); expect_view(V_BANDS, 0);
  for (int i = 0; i < 5; i++) jog(1);
  snap("fv2_bands_hf");
  push(); expect_view(V_CHECK, -1); loop_once(); dt_build_model();
  expect("20m: dip near 14.050 MHz, SWR 1.20", dt_band == 5 && fabs((double)M.f_dip - 14.05e6) < 5e3 && fabs(M.swr - 1.20f) < 0.02f);
  snap("fv2_check_20m");
  tap(40, 8); expect_view(V_HELP, -1); snap("fv2_help_check"); keyl("BACK"); expect_view(V_CHECK, -1);
  push(); dt_build_model(); expect("middle key steps MODE", U.view == V_CHECK && dt_mode == DT_MODE_CW);
  loop_once(); snap("fv2_check_mode_cw");
  dt_mode = DT_MODE_BAND; dt_mode_apply(); loop_once();
  keyl("SAVE"); expect_view(V_SAVED, 0); expect("one result saved", dt_saved_count() == 1);
  snap("fv2_saved_list");
  push(); expect_view(V_CHECK, -1);
  res[0] = (typeof(res[0])){14.175e6, 52, 12}; loop_once(); loop_once();
  snap("fv2_check_compare");
  keyl("CLEAR"); loop_once(); snap("fv2_check_on_target");

  printf("23cm on the 1 to 3 GHz calibration\n");
  res[0] = (typeof(res[0])){1270.0e6, 55, 20};
  dt_select_band(15); dt_band = 15; dt_go(V_CHECK, 0); loop_once(); loop_once(); dt_build_model();
  expect("23cm is calibrated", M.cal && !M.uncal);
  snap("fv2_check_23cm");
  // ADS-B on the F V2 (from pull request #104): covered by the ranges it already has
  { int b0 = dt_band;
    expect("F V2: 26 bands with ADS-B 978 and 1090", DT_BAND_COUNT == 26 && !strcmp(dt_bands[25].name, "ADS-B 1090"));
    dt_select_band(25); loop_once();
    expect("F V2: ADS-B 1090 targets 1090 and sweeps 1070 to 1110 MHz", dt_target_freq == 1090000000U && frequency0 == 1070000000U && frequency1 == 1110000000U);
    dt_go(V_CHECK, 0); loop_once(); dt_build_model(); snap("fv2_check_adsb_1090");
    dt_go(V_GROUPS, 3); push(); dt_build_model(); snap("fv2_bands_services");
    dt_select_band(b0); dt_go(V_CHECK, 0); loop_once(); }

  printf("Multi-band Scan\n");
  n_res = 3; res[0] = (typeof(res[0])){7.10e6, 55, 14}; res[1] = (typeof(res[1])){14.20e6, 65, 14}; res[2] = (typeof(res[2])){21.30e6, 70, 14};
  dt_select_band(5); dt_band = 5;
  dt_go(V_MENU, M_MULTI); push(); expect_view(V_MULTI, 0);
  expect("10 HF bands scanned", U.multi_n == 10 && U.multi_state[9] == 1);
  snap("fv2_multi_hf");
  n_res = 1; res[0] = (typeof(res[0])){14.05e6, 60, 12};

  printf("Tune Mode\n");
  dt_select_band(5); dt_band = 5; dt_go(V_CHECK, 0); loop_once();
  dt_go(V_MENU, M_TUNE); push(); expect_view(V_TUNE, 0); loop_once();
  snap("fv2_tune");
  { const char *t = "14.074"; dt_build_model(); keyl("FREQ");
    for (; *t; t++) { char c = *t; int done = 0;
      for (int ky = DT_KP_Y; ky < DT_KP_Y + 4 * DT_KP_ROW_H && !done; ky += DT_KP_ROW_H)
        for (int kx = 20; kx < 320 && !done; kx += 106) if (dt_kp_key_at(kx, ky + 30) == c) { tap(kx, ky + 30); done = 1; } } }
  expect("number pad open with 14.074 typed", U.view == V_KEYPAD && !strcmp(U.kp, "14.074"));
  snap("fv2_keypad");
  keyl("MHz"); expect_view(V_TUNE, 0);

  printf("Charts\n");
  dt_select_band(5); dt_band = 5;
  dt_go(V_MENU, M_SWR); push(); expect_view(V_CHART, -1); loop_once(); snap("fv2_chart_swr");
  push(); loop_once(); snap("fv2_chart_smith");
  keyl("CHART"); loop_once(); snap("fv2_chart_rx");

  printf("Cable Check and Coax Test\n");
  dt_go(V_MENU, M_CABLE); push(); expect_view(V_CABLE, -1);
  jog(1);
  attached = PART_CABLE; cab_len = 10; cab_end = 1; cab_vf = 0.78; cab_k = 0.05;
  push(); dt_build_model();
  expect("10 m cable reads within 1%", (M.cab_flags & DT_CABLE_VALID) && fabs(M.cab_len - 10) < 0.1);
  snap("fv2_cable_10m");
  keyl("TABLE"); expect_view(V_CABLE_TBL, -1); snap("fv2_cable_table");
  push(); expect_view(V_CABLE, -1);
  dt_go(V_ADV, A_COAXT); push(); expect_view(V_COAXT, -1);
  if (DT_CFG_FLAGS & DT_FLAG_METRES) DT_CFG_FLAGS &= ~DT_FLAG_METRES;
  U.cx_len10 = 0; U.cx_lstep = 2; for (int i = 0; i < 5; i++) jog(1); U.cx_lstep = 0;
  snap("fv2_coaxt_length");
  keyl("NEXT"); snap("fv2_coaxt_open");
  cab_len = 15.24; cab_vf = 0.66; cab_k = 0.173; cab_z0 = 50; cab_end = 1; keyl("MEASURE");
  cab_end = -1; keyl("MEASURE"); expect("Coax Test: results", U.cx_step == 3);
  dt_build_model(); expect("Coax Test: Z0 50 within 3%, VF 0.66 within 0.02", fabsf(M.cx_z0 - 50) < 1.5f && fabsf(M.cx_vf - 0.66f) < 0.02f);
  snap("fv2_coaxt_result");
  attached = PART_ANTENNA;

  printf("Settings and About\n");
  dt_go(V_SETTINGS, 0); dt_build_model();
  { int other = 0;
    for (int i = 0; i < M.n_items; i++)
      if (strstr(M.items[i].label, "SD") || !strcmp(M.items[i].label, "Brightness") || !strcmp(M.items[i].label, "Generator chip") ||
          !strcmp(M.items[i].label, "Screen") || !strcmp(M.items[i].label, "Firmware update")) other++;
#ifdef DT_2PORT
    expect("seven settings (Port 2 test added), none for hardware the F V2 lacks", M.n_items == 7 && other == 0); }
#else
    expect("six settings, none for hardware the F V2 lacks", M.n_items == 6 && other == 0); }
#endif
  expect("touch calibration is the F V2's own", !strcmp(M.items[S_TOUCH].value, "3 crosses"));
  snap("fv2_settings");
  dt_go(V_ABOUT, 0); dt_build_model();
#ifdef DT_FV2_REVC
  expect("About names the F V2 revision", strstr(M.version, "Rev.C") != NULL);
#endif
  expect("About names the F V2 port and its version", strstr(M.version, DT_FV2_NAME) && strstr(M.version, DT_FV2_VERSION));
  { static const uint8_t id[3] = {0x00, 0x80, 0x00};
    dt_fv2_set_lcd(id); dt_build_model();
    expect("About shows the screen ID once the port has read it", strstr(M.version, DT_FV2_NAME) && strstr(M.version, DT_FV2_VERSION) && strstr(M.version, "LCD 008000"));
    snap("fv2_about_lcd_id"); }
  help_pages();
  dt_go(V_MENU, 0); U.help_from = V_MENU; U.view = V_HELP; dt_build_model();
  expect("main menu help talks about the keys, and no starter calibrations", M.note && strstr(M.note, "middle key") && !strstr(M.note, "STARTER"));
  U.help_from = V_SETTINGS; dt_build_model();
  expect("settings help does not mention an SD card", M.note && !strstr(M.note, "SD"));
  dt_go(V_SETTINGS, S_TOUCH); dt_build_model();
  { int runs = touch_cal_runs; row(S_TOUCH, list_row_h());
    expect("touch calibration by a tap starts only once the finger is up", touch_cal_runs == runs + 1 && touch_cal_finger_down == 0); }
  dt_select_band(5); dt_band = 5; dt_go(V_CHECK, 0); loop_once(); dt_tune_open(); loop_once(); keyl("FREQ");
  strcpy(U.kp, "9000"); keyl("MHz"); dt_build_model();
  expect("too high a frequency: the message does not name the H4", U.view == V_KEYPAD && U.kp_err && !strstr(U.kp_err, "H4"));
  keyl("BACK");
  snap("fv2_about");
  dt_select_band(5); dt_band = 5; dt_go(V_MENU, M_CHECK); snap("fv2_menu");
  fv2_callsign();
#ifdef DT_2PORT
  fv2_twoport();
#endif
#ifdef DT_SHOT
  fv2_shots();
#endif

  printf("\n%s: %d failure(s)\n", fails ? "FAILED" : "ALL PASSED", fails);
  return fails != 0;
}
#endif

int main(int argc, char **argv) {
  setvbuf(stdout, NULL, _IOLBF, 0);      // in order with any sanitizer report
#if defined(DT_FV2)
  return dt_sim_fv2();
#elif defined(DT_V2)
  return dt_sim_v2();
#else
  printf("1. First power-on, nothing calibrated\n");
  dt_ui_start(); loop_once();
  expect("first start looks for stock-layout calibrations once", import_calls == 1 && (DT_CFG_FLAGS & DT_FLAG_IMPORTED));
  expect_view(V_MENU, M_CAL);
  expect("rotation set to portrait", rotation == DT_ROT_PORTRAIT);
  dt_build_model(); expect("Calibrate says START HERE", !strcmp(M.items[M_CAL].value, "START HERE"));
  shot("menu_first_run");
  expect("starter calibrations installed in the 3 preset slots", slot_used[0] && slot_used[1] && slot_used[2] &&
         slots[0]._reserved == DT_CAL_STARTER && slots[1]._cal_frequency0 == 45000000 && slots[2]._cal_sweep_points == 51);
  expect("named STARTER", !strcmp(dt_slot_name(0), "STARTER"));
  expect("HF starter: OPEN and SHORT the right way round (ER > 0, ES < 0 at the H4's HF)",
         slots[0]._cal_data[CAL_SHORT][0][0] > 0.5f && slots[0]._cal_data[CAL_OPEN][0][0] < -0.1f);
  { properties_t keep = slots[0];                       // a DT-1.02 starter: OPEN and SHORT swapped
    for (int t = 1; t <= 2; t++) for (int i = 0; i < 51; i++) { slots[0]._cal_data[t][i][0] *= -1; slots[0]._cal_data[t][i][1] *= -1; }
    dt_install_starters();
    expect("an old swapped starter is replaced on start", slots[0]._cal_data[CAL_SHORT][0][0] == keep._cal_data[CAL_SHORT][0][0]);
    slots[0]._reserved = 0; slots[0]._cal_data[CAL_SHORT][0][0] = -0.75f; dt_install_starters();
    expect("a calibration of your own is never touched", slots[0]._reserved == 0 && slots[0]._cal_data[CAL_SHORT][0][0] == -0.75f);
    slots[0] = keep; }
  dt_select_band(5); dt_band = 5; dt_go(V_CHECK, 0); loop_once(); dt_build_model();
  expect("20m measures straight away on the starter: STARTER CAL in the bar", M.cal == 2 && !M.uncal);
  dt_render(); shot("check_starter");
  dt_band = -1; dt_go(V_MENU, M_CAL);
  { int n0 = config_saves; dt_ui_start(); expect("no reinstall when starters are there", slots[0]._reserved == DT_CAL_STARTER); (void)n0; }
  dt_go(V_MENU, M_CAL);

  printf("2. Calibrate HF ALL with the jog, including a wrong part\n");
  push(); expect_view(V_CAL_SETUP, 0); shot("cal_setup");
  push(); expect_view(V_CAL_STEP, -1); expect("step 1 OPEN", U.cal_step == 0);
  expect("sweep set to 1.5-31 MHz, 201 points", frequency0 == 1500000 && frequency1 == 31000000 && sweep_points == 201);
  shot("cal_open");
  attached = PART_OPEN; push(); expect("OPEN accepted, now SHORT", U.cal_step == 1 && !U.cal_warn);
  attached = PART_OPEN; push(); expect("OPEN again on SHORT step is caught", U.cal_warn == 1); shot("cal_wrong_part");
  attached = PART_SHORT; push(); expect("SHORT accepted after re-measure", U.cal_step == 2 && !U.cal_warn);
  attached = PART_SHORT; push(); expect("SHORT on LOAD step is caught", U.cal_warn == 2);
  attached = PART_LOAD; push(); expect_view(V_CAL_DONE, -1);
  expect("saved to slot 0", slot_used[0] && slots[0]._cal_frequency0 == 1500000 && (slots[0]._cal_status & CALSTAT_APPLY));
  expect("your calibration replaced the HF starter", slots[0]._reserved != DT_CAL_STARTER && slots[0]._cal_sweep_points == 201);
  shot("cal_done");

  printf("3. Calibration on VHF/UHF and at UHF with a wrong part (phase rotates a lot at 900 MHz)\n");
  dt_go(V_CAL_SETUP, 2); dt_select(); expect("LoRa/33cm range", frequency0 == 800000000);
  attached = PART_OPEN; push(); attached = PART_LOAD; push(); expect("LOAD on SHORT step caught at UHF", U.cal_warn == 3);
  attached = PART_SHORT; push(); attached = PART_LOAD; push(); expect("slot 2 saved", slot_used[2]);
  printf("3a. Weak signal above 900 MHz (23cm on a real H4)\n");
  weak_uhf = 1;
  dt_go(V_CAL_SETUP, 2); dt_select();
  attached = PART_OPEN; push(); expect("weak OPEN accepted (not called a LOAD)", U.cal_step == 1 && !U.cal_warn);
  attached = PART_SHORT; push(); expect("weak SHORT accepted", U.cal_step == 2 && !U.cal_warn);
  attached = PART_LOAD; push(); expect_view(V_CAL_DONE, -1);
  dt_go(V_CAL_SETUP, 2); dt_select();
  attached = PART_LOAD; push(); expect("LOAD on the OPEN step can't be told apart yet: accepted", U.cal_step == 1);
  attached = PART_SHORT; push(); dt_build_model();
  expect("...but the SHORT step catches it", U.cal_warn == 4 && !strcmp(M.keys[2], "REDO OPEN")); shot("cal_open_was_load");
  keyl("REDO OPEN"); expect("REDO OPEN goes back to step 1", U.cal_step == 0 && !U.cal_warn && U.view == V_CAL_STEP);
  attached = PART_OPEN; push(); attached = PART_SHORT; push(); attached = PART_LOAD; push();
  expect("then saves cleanly", U.view == V_CAL_DONE && slot_used[2]);
  weak_uhf = 0;
  printf("3b. A unit with a small raw signal on every band (issue #45)\n");
  weak_all = 1;
  dt_go(V_CAL_SETUP, 1); dt_select();
  attached = PART_OPEN; push(); expect("small OPEN accepted (not called a LOAD)", U.cal_step == 1 && !U.cal_warn);
  attached = PART_SHORT; push(); expect("small SHORT accepted", U.cal_step == 2 && !U.cal_warn);
  attached = PART_SHORT; push(); expect("SHORT on the LOAD step is still caught", U.cal_warn == 2);
  attached = PART_LOAD; push(); expect_view(V_CAL_DONE, -1);
  weak_all = 0;
  dt_go(V_CAL_SETUP, 1); dt_select(); attached = PART_LOAD; push(); expect("a LOAD on the OPEN step is not judged alone", U.cal_step == 1 && !U.cal_warn);
  attached = PART_SHORT; push(); expect("...the SHORT step catches it", U.cal_warn == 4);
  keyl("BACK");
  dt_go(V_CAL_SETUP, 1); dt_select(); attached = PART_OPEN; push(); attached = PART_SHORT; push(); attached = PART_LOAD; push();
  expect("slot 1 saved", slot_used[1]);

  printf("3c. The wrong-part check against readings recorded from a real H4, all three ranges\n");
  real_h4 = 1;
  for (int r = 0; r < 3; r++) {
    static const char *const rn[3] = {"HF ALL", "VHF/UHF", "LoRa"};
    char t[96];
    for (int worse = 0; worse < 2; worse++) {
      load_scale = worse ? 1.3 : 1.0;                // a unit whose LOAD reads 30% larger than the one measured
#define CALSTART() (dt_go(V_CAL_SETUP, r), dt_select())
#define T(x) (snprintf(t, sizeof t, "%s%s: %s", rn[r], worse ? " (worse unit)" : "", x), t)
      CALSTART(); attached = PART_OPEN; push(); attached = PART_SHORT; push();
      expect(T("OPEN then SHORT accepted"), U.cal_step == 2 && !U.cal_warn);
      attached = PART_LOAD; push(); expect(T("LOAD accepted, calibration done"), U.view == V_CAL_DONE);
      CALSTART(); attached = PART_LOAD; push(); expect(T("LOAD at the OPEN step passes for now"), U.cal_step == 1 && !U.cal_warn);
      attached = PART_SHORT; push();
      if (U.cal_warn == 4) expect(T("...and is caught at the SHORT step"), 1);
      else {                                         // not clear yet on this range: the LOAD step settles it
        expect(T("...SHORT step says nothing where it is not clear"), U.cal_step == 2 && !U.cal_warn);
        attached = PART_LOAD; push(); expect(T("...and is caught at the LOAD step"), U.cal_step == 2 && U.cal_warn == 4);
        dt_build_model(); expect(T("...with REDO OPEN offered"), !strcmp(M.keys[2], "REDO OPEN"));
      }
      keyl("BACK");
      CALSTART(); attached = PART_OPEN; push(); attached = PART_LOAD; push(); dt_build_model();
      expect(T("LOAD at the SHORT step caught"), U.cal_warn == 3);
      keyl("BACK");
      CALSTART(); attached = PART_OPEN; push(); push(); expect(T("OPEN left on at the SHORT step caught"), U.cal_warn == 1);
      keyl("BACK");
      CALSTART(); attached = PART_OPEN; push(); attached = PART_SHORT; push(); push();
      expect(T("SHORT left on at the LOAD step caught"), U.cal_warn == 2);
      attached = PART_OPEN; push(); expect(T("OPEN at the LOAD step caught"), U.cal_warn == 1);
      keyl("BACK");
#undef T
#undef CALSTART
    }
  }
  real_h4 = 0; load_scale = 1.0;
  dt_go(V_CAL_SETUP, 1); dt_select(); attached = PART_OPEN; push(); attached = PART_SHORT; push(); attached = PART_LOAD; push();
  dt_go(V_CAL_SETUP, 0); dt_select(); attached = PART_OPEN; push(); attached = PART_SHORT; push(); attached = PART_LOAD; push();
  dt_go(V_CAL_SETUP, 2); dt_select(); attached = PART_OPEN; push(); attached = PART_SHORT; push(); attached = PART_LOAD; push();

  printf("3d. Main menu notes line up with their entries\n");
  for (int i = 0; i < M_COUNT; i++) {
    dt_go(V_MENU, i); dt_build_model();
    if (!M.note) { expect("every menu entry has a note", 0); break; }
  }
  dt_go(V_MENU, M_ADV); dt_build_model(); expect("Advanced's note names the charts", M.note && strstr(M.note, "Smith"));
  dt_go(V_MENU, M_SWR); dt_build_model(); expect("SWR Chart's note is about SWR across the band", M.note && strstr(M.note, "SWR across the band"));
  for (int i = 0; i < A_COUNT; i++) {
    dt_go(V_ADV, i); dt_build_model();
    if (!M.note) { expect("every Advanced entry has a note", 0); break; }
  }
  dt_go(V_ADV, A_COAXT); dt_build_model(); expect("Coax Test's note is about Z0", M.note && strstr(M.note, "Z0"));
  dt_go(V_MENU, M_SETTINGS); dt_build_model(); expect("Settings' note is about settings", M.note && strstr(M.note, "Theme"));

  printf("4. Antenna Check: 20m dipole resonant at 14.050 MHz\n");
  attached = PART_ANTENNA;
  dt_go(V_MENU, M_CHECK); dt_band = -1; push(); expect_view(V_GROUPS, 0);
  push(); expect_view(V_BANDS, 0);
  for (int i = 0; i < 5; i++) jog(1);
  expect_view(V_BANDS, 5); shot("bands_hf");
  push(); expect_view(V_CHECK, -1); expect("20m selected", dt_band == 5);
  expect("HF ALL calibration loaded", (cal_status & CALSTAT_APPLY) && cal_frequency0 == 1500000);
  loop_once(); dt_build_model();
  expect("dip near 14.050 MHz", fabs((double)M.f_dip - 14.05e6) < 5e3);
  expect("SWR 1.20", fabs(M.swr - 1.20f) < 0.02f);
  expect("trim hint is SHORTEN (dip below target)", M.f_dip < M.target);
  shot("check_20m");
  freq_t t0 = dt_target_freq; jog(1); expect("jog moves target up", dt_target_freq > t0);
  printf("4a. Typing the TARGET (issue #68)\n");
  tap(160, DT_CHECK_TARGET_Y + 10); dt_build_model();
  expect("tapping TARGET opens the number pad, titled for it", U.view == V_KEYPAD && U.kp_target && !strcmp(M.title, "ENTER TARGET") && !U.kp[0]);
  expect("keys: BACK, RESET, kHz, MHz", !strcmp(M.keys[0], "BACK") && !strcmp(M.keys[1], "RESET") && !strcmp(M.keys[2], "kHz") && !strcmp(M.keys[3], "MHz"));
  expect("the opening tap typed nothing", !U.kp[0]);
  { const char *t = "14.2"; for (; *t; t++) { char c = *t; int done = 0;
      for (int ky = DT_KP_Y; ky < DT_KP_Y + 4 * DT_KP_ROW_H && !done; ky += DT_KP_ROW_H)
        for (int kx = 20; kx < 320 && !done; kx += 106) if (dt_kp_key_at(kx, ky + 30) == c) { tap(kx, ky + 30); done = 1; } } }
  expect("typed 14.2", !strcmp(U.kp, "14.2"));
  dt_build_model(); dt_render(); expect("keypad_target fits its display list", !dt_gfx_overflow()); shot("keypad_target");
  keyl("MHz"); expect("MHz: back in Antenna Check with the target at 14.200", U.view == V_CHECK && dt_target_freq == 14200000);
  loop_once(); dt_build_model();
  expect("the screen shows it, and the hint still says SHORTEN", M.target == 14200000 && M.f_dip < M.target);
  tap(160, DT_CHECK_TARGET_Y + 10); strcpy(U.kp, "14150"); keyl("kHz");
  expect("kHz: 14150 kHz is 14.150 MHz", U.view == V_CHECK && dt_target_freq == 14150000);
  tap(160, DT_CHECK_TARGET_Y + 10); strcpy(U.kp, "7.1"); keyl("MHz"); dt_build_model();
  expect("a frequency outside the sweep is refused, with a reason", U.view == V_KEYPAD && U.kp_err && M.kp_err && dt_target_freq == 14150000);
  dt_render(); shot("keypad_target_error");
  keyl("BACK"); expect("BACK leaves the target unchanged", U.view == V_CHECK && dt_target_freq == 14150000);
  tap(160, DT_CHECK_TARGET_Y + 10); keyl("MHz"); expect("nothing typed, MHz: back unchanged", U.view == V_CHECK && dt_target_freq == 14150000);
  tap(160, DT_CHECK_TARGET_Y + 10); long_push(); expect("holding the push in the number pad goes back to Antenna Check", U.view == V_CHECK && dt_target_freq == 14150000);
  tap(160, DT_CHECK_TARGET_Y + 10); keyl("RESET"); expect("RESET: back to the mode center", U.view == V_CHECK && dt_target_freq == 14175000);
  jog(1); tap(160, DT_CHECK_TARGET_Y + 10); keyl("RESET"); expect("RESET after a jog nudge too", dt_target_freq == 14175000);
  dt_build_model(); expect("MODE starts as BAND", M.mode && !strcmp(M.mode, "BAND"));
  tap(160, DT_CHECK_MODE_Y + 10); dt_build_model();
  expect("tap MODE -> CW", dt_mode == DT_MODE_CW && dt_target_freq == 14035000 && M.mode && !strcmp(M.mode, "CW"));
  tap(160, DT_CHECK_MODE_Y + 10); dt_build_model();
  expect("tap MODE -> DIGITAL", dt_mode == DT_MODE_DIGI && dt_target_freq == 14082500);
  tap(160, DT_CHECK_MODE_Y + 10); dt_build_model();
  expect("tap MODE -> SSB", dt_mode == DT_MODE_SSB && dt_target_freq == 14250000 && M.mode && !strcmp(M.mode, "SSB"));
  jog(1); tap(160, DT_CHECK_TARGET_Y + 10); keyl("RESET"); expect("RESET snaps back to SSB center", U.view == V_CHECK && dt_target_freq == 14250000);
  push(); dt_build_model();
  expect("jog push -> AM, stays in Antenna Check", U.view == V_CHECK && dt_mode == DT_MODE_AM && M.mode && !strcmp(M.mode, "AM"));
  shot("check_mode_am");
  dt_mode = DT_MODE_BAND; dt_mode_apply();
  dt_build_model(); expect("keys: MENU, down, BAND, up, SAVE", !strcmp(M.keys[0], "MENU") && !strcmp(M.keys[1], DT_KEY_DOWN) && !strcmp(M.keys[2], "BAND") &&
         !strcmp(M.keys[3], DT_KEY_UP) && !strcmp(M.keys[4], "SAVE"));
  printf("4a. Band up / down\n");
  int writes0 = config_saves;
  keyl(DT_KEY_UP); expect("BAND up: 20m -> 17m", U.view == V_CHECK && dt_band == 6 && frequency0 == 18018000);
  expect("target follows the band", dt_target_freq == 18118000);
  keyl(DT_KEY_UP); keyl(DT_KEY_UP); expect("up twice more: 12m", dt_band == 8);
  expect("no flash write while stepping", config_saves == writes0);
  for (int i = 0; i < 20; i++) loop_once();
  expect("remembered once it settles: one write", DT_CFG_BAND == 9 && config_saves == writes0 + 1);
  keyl(DT_KEY_DOWN); keyl(DT_KEY_DOWN); keyl(DT_KEY_DOWN); keyl(DT_KEY_DOWN); expect("down four: 30m", dt_band == 4);
  dt_select_band(9); dt_band = 9; keyl(DT_KEY_UP); expect("10m steps up to 6m (VHF/UHF cal)", dt_band == 10);
  dt_select_band(0); dt_band = 0; keyl(DT_KEY_DOWN); expect("160m is the bottom: stays", dt_band == 0);
  dt_select_band(18); dt_band = 18; keyl(DT_KEY_DOWN); expect("LoRa 915 steps down to LoRa 868, not 33cm", dt_band == 17);
  dt_select_band(19); dt_band = 19; keyl(DT_KEY_UP); expect("Airband up: MURS (services by frequency)", dt_band == 20);
  dt_select_band(23); dt_band = 23; keyl(DT_KEY_UP); expect("CB up: Airband", dt_band == 19);
  dt_select_band(14); dt_band = 14; keyl(DT_KEY_UP); loop_once(); dt_build_model();
  expect("33cm up opens uncalibrated 23cm anyway", U.view == V_CHECK && dt_band == 15 && frequency0 == 1210000000U);
  expect("...showing NO CAL and the CAL key", M.cal == 0 && M.uncal && !strcmp(M.keys[4], "CAL") && !M.stars); shot("check_step_nocal");
  keyl(DT_KEY_DOWN); loop_once(); dt_build_model(); expect("back down to 33cm: calibrated again", dt_band == 14 && M.cal == 1 && !M.uncal);
  keyl("MENU"); expect_view(V_MENU, M_CHECK);
  dt_select_band(5); dt_band = 5; dt_go(V_CHECK, 0); loop_once();

  printf("4f. Target SWR is the big number, best SWR in its own row\n");
  dt_build_model();
  expect("big number is the SWR at the 14.175 target, worse than the dip", M.t_swr > M.swr + 0.1f && fabsf(M.swr - 1.20f) < 0.02f);
  expect("stars rate the target SWR", M.stars == dt_stars(M.t_swr) && M.stars < 5);
  dt_target_freq = 14050000; dt_build_model();
  expect("target on the dip: big number 1.20, 5 stars", fabsf(M.t_swr - 1.20f) < 0.03f && M.stars == 5);
  dt_render(); shot("check_target_on_dip");
  res[0] = (typeof(res[0])){13.70e6, 50, 12}; loop_once(); dt_build_model();
  expect("dip below the sweep: flagged, target SWR still shown", (M.flags & DTM_DIP_BELOW) && M.t_swr > M.swr);
  shot("check_dip_below");
  res[0] = (typeof(res[0])){14.05e6, 60, 12}; dt_target_freq = 14175000; loop_once();
  expect("star scale", dt_stars(1.0f) == 5 && dt_stars(1.21f) == 4 && dt_stars(1.5f) == 4 && dt_stars(1.9f) == 3 &&
         dt_stars(2.4f) == 2 && dt_stars(2.9f) == 1 && dt_stars(3.1f) == 0 && dt_stars(INFINITY) == 0 && dt_stars(NAN) == 0);
  printf("4b. Save and compare\n");
  for (unsigned i = 0; i < DT_RESULTS_SIZE / 2; i++) fake_flash[i] = (uint16_t)(i * 2654435761u >> 7);   // old cal leftovers
  expect("leftover flash reads as nothing saved", dt_saved_count() == 0);
  flash_writes = 0;
  dt_build_model(); expect("the last key is SAVE", !strcmp(M.keys[4], "SAVE"));
  keyl("SAVE"); expect_view(V_SAVED, 0); expect("one result saved", dt_saved_count() == 1 && flash_writes == 1);
  expect("saved SWR 1.20 at 14.050", DT_SAVED_AREA[0].swr100 == 120 && fabs((double)DT_SAVED_AREA[0].f_dip - 14.05e6) < 5e3);
  expect("saved on 20m with a full curve", DT_SAVED_AREA[0].band == 5 && DT_SAVED_AREA[0].curve_n == DT_CURVE_MAX);
  dt_build_model(); expect("list row reads #1 20m", !strcmp(M.items[0].label, "#1  20m") && !strcmp(M.items[0].value, "1.20 \x80 14.050"));
  expect("saved row gets 5 stars at 1.20", M.items[0].stars == 5);
  shot("saved_list");
  push(); expect_view(V_CHECK, -1); expect("COMPARE draws #1", U.cmp_seq == 1);
  res[0] = (typeof(res[0])){14.20e6, 52, 12}; loop_once();          // trimmed: dip moves up
  dt_build_model(); expect("compare title and saved curve", !strcmp(M.title, "COMPARE #1") && M.ref_curve && M.ref_n == DT_CURVE_MAX);
  expect("the BAND key is CLEAR while comparing", !strcmp(M.keys[2], "CLEAR"));
  shot("check_compare");
  keyl("CLEAR"); dt_build_model(); expect("CLEAR removes it", !U.cmp_seq && !M.ref_curve && !strcmp(M.keys[2], "BAND"));
  for (int i = 0; i < 10; i++) { dt_go(V_CHECK, 0); keyl("SAVE"); }
  expect("only the newest 10 are kept", dt_saved_count() == 10 && DT_SAVED_AREA[0].seq == 2 && DT_SAVED_AREA[9].seq == 11);
  expect("new save is selected", U.view == V_SAVED && U.sel == 9);
  keyl("DELETE"); expect("DELETE asks first", U.del_armed && dt_saved_count() == 10);
  dt_build_model(); expect("key reads DELETE?", !strcmp(M.keys[1], "DELETE?"));
  keyl("DELETE?"); expect("second press deletes #11", dt_saved_count() == 9 && DT_SAVED_AREA[8].seq == 10 && U.sel == 8);
  keyl("DELETE"); jog(-1); expect("moving disarms DELETE", !U.del_armed);
  dt_go(V_SAVED, 0); push(); dt_build_model(); expect("compare from the list", U.view == V_CHECK && U.cmp_seq == 2 && M.ref_curve);
  keyl(DT_KEY_UP); expect("BAND up clears the compare", U.view == V_CHECK && dt_band == 6 && !U.cmp_seq);
  dt_select_band(5); dt_band = 5; dt_go(V_MENU, M_SAVED); push(); expect_view(V_SAVED, 8);
  dt_build_model(); expect("menu shows the count", 1);
  dt_go(V_MENU, 0); dt_build_model(); expect("menu says 9 saved", !strcmp(M.items[M_SAVED].value, "9 saved"));
  long_push(); res[0] = (typeof(res[0])){14.05e6, 60, 12}; dt_go(V_CHECK, 0); loop_once();

  printf("4d. Calibration spike repair\n");
  cal_sweep_points = 201;
  for (int k = 0; k < 3; k++) for (int i = 0; i < 201; i++) {
    current_props._cal_data[k][i][0] = 0.1f * k + 0.0005f * i; current_props._cal_data[k][i][1] = -0.05f + 0.0002f * i; }
  current_props._cal_data[0][119][0] = 0.45f; current_props._cal_data[1][120][0] = -0.9f; current_props._cal_data[1][120][1] = -0.2f;
  current_props._cal_data[2][121][0] = 1.45f; current_props._cal_data[2][122][0] = 1.30f;
  int fixed = dt_cal_repair();
  expect("4 spiked points repaired, nothing else", fixed == 4);
  expect("repaired values sit on the line", fabsf(current_props._cal_data[0][119][0] - 0.0005f * 119) < 1e-4f &&
         fabsf(current_props._cal_data[2][122][0] - (0.2f + 0.0005f * 122)) < 1e-4f);
  for (int i = 0; i < 201; i++) current_props._cal_data[0][i][0] = (i < 100 ? 0.0f : 0.02f);   // a real small step stays
  expect("a small real step is left alone", dt_cal_repair() == 0);

  printf("4c. Tune mode\n");
  dt_go(V_MENU, M_TUNE); push();
  expect_view(V_TUNE, 0);
  expect("starts at the dip, 10 kHz steps", U.tune_f == 14050000 && dt_tune_steps[U.tune_step] == 10000);
  expect("one-frequency sweep", frequency0 == 14050000 && frequency1 == 14050000 && sweep_points == SWEEP_POINTS_MIN);
  loop_once(); dt_build_model();
  expect("live SWR, R and X", U.tune_have && fabsf(U.tune_swr - 1.20f) < 0.03f && fabsf(U.tune_r - 60.0f) < 1.5f && fabsf(U.tune_x) < 3.0f);
  expect("best seen starts at the reading", fabsf(U.tune_best - U.tune_swr) < 1e-4f);
  expect("1.20 in Tune Mode earns 5 stars", M.stars == 5);
  shot("tune");
  jog(1); expect("jog moves 10 kHz and restarts best", U.tune_f == 14060000 && frequency0 == 14060000 && fabsf(U.tune_best - U.tune_swr) < 1e-4f);
  loop_once(); dt_build_model(); expect("above resonance reads inductive", U.tune_x > 0 && !strcmp(M.keys[2], "\x81"));
  push(); expect("jog push changes the step to 100 kHz", dt_tune_steps[U.tune_step] == 100000);
  keyl("\x81"); expect("- key steps down", U.tune_f == 13960000);
  loop_once(); expect("below resonance reads capacitive", U.tune_x < 0);
  shot("tune_capacitive");
  keyl("STEP"); keyl("STEP"); keyl("STEP"); keyl("STEP"); expect("STEP wraps round to 10 kHz", dt_tune_steps[U.tune_step] == 10000);
  U.tune_f = 600000000; dt_tune_apply(); loop_once(); dt_build_model();
  expect("no calibration at 600 MHz: warned", U.tune_cal < 0 && M.uncal);
  shot("tune_uncal");
  printf("4e. Typing a frequency\n");
  keyl("FREQ"); expect_view(V_KEYPAD, 0);
  dt_build_model(); expect("Tune's number pad: its own title, no RESET key", !U.kp_target && !strcmp(M.title, "ENTER FREQUENCY") && !M.keys[3]);
  expect("still sweeping one frequency (Tune Mode kept)", sweep_points == SWEEP_POINTS_MIN);
  { const char *t = "14.0744"; for (; *t; t++) { char c = *t; int done = 0;
      for (int ky = DT_KP_Y; ky < DT_KP_Y + 4 * DT_KP_ROW_H && !done; ky += DT_KP_ROW_H)
        for (int kx = 20; kx < 320 && !done; kx += 106) if (dt_kp_key_at(kx, ky + 30) == c) { tap(kx, ky + 30); done = 1; } } }
  expect("typed text", !strcmp(U.kp, "14.0744"));
  tap(266, DT_KP_Y + 3 * DT_KP_ROW_H + 30); expect("backspace", !strcmp(U.kp, "14.074"));
  tap(20, DT_KP_Y + 3 * DT_KP_ROW_H + 30); expect("only one decimal point", !strcmp(U.kp, "14.074"));
  dt_build_model(); shot("keypad");
  keyl("MHz"); expect_view(V_TUNE, 0);
  expect("MHz: 14.074 MHz", U.tune_f == 14074000 && frequency0 == 14074000);
  expect("step kept at 10 kHz", dt_tune_steps[U.tune_step] == 10000);
  loop_once(); expect("measures there", U.tune_have && U.tune_cal >= 0);
  tap(160, DT_STATUS_H + 100 + 10); expect_view(V_KEYPAD, 0);
  strcpy(U.kp, "7150"); keyl("kHz"); expect("kHz: 7.150 MHz", U.view == V_TUNE && U.tune_f == 7150000);
  keyl("FREQ"); strcpy(U.kp, "5"); keyl("kHz"); dt_build_model();
  expect("5 kHz refused with a reason", U.view == V_KEYPAD && U.kp_err && M.kp_err && U.tune_f == 7150000); shot("keypad_error");
  strcpy(U.kp, "9000"); keyl("MHz"); expect("9 GHz refused", U.view == V_KEYPAD && U.kp_err);
  strcpy(U.kp, "0.05"); keyl("MHz"); expect("0.05 MHz = 50 kHz, step shrinks to fit", U.tune_f == 50000 && dt_tune_steps[U.tune_step] <= 5000);
  keyl("FREQ"); keyl("BACK"); expect("BACK leaves it unchanged", U.view == V_TUNE && U.tune_f == 50000);
  keyl("FREQ"); strcpy(U.kp, "146.52"); push(); expect("jog push enters MHz", U.view == V_TUNE && U.tune_f == 146520000);
  keyl("FREQ"); long_push(); expect("long press backs out to Tune", U.view == V_TUNE);
  keyl("MENU"); expect_view(V_MENU, M_TUNE);
  expect("leaving restores the 20m sweep", sweep_points == SWEEP_POINTS_MAX && frequency0 == 13825000 && frequency1 == 14525000);
  dt_go(V_CHECK, 0); loop_once();

  printf("5. A perfect match no longer flashes the easter egg\n");
  res[0] = (typeof(res[0])){14.12e6, 50, 12}; loop_once(); loop_once();
  dt_build_model(); expect("no DUDE APPROVED on Antenna Check", !M.stamp);
  { uint8_t v = U.view, s = U.sel;
    dt_go(V_ABOUT, 0);
    for (int i = 0; i < 4; i++) tap(160, 300);
    dt_build_model(); expect("About: 4 taps, nothing yet", !M.stamp);
    tap(160, 300); dt_build_model(); dt_render(); shot("about_stamp");
    expect("About: 5 taps show DUDE APPROVED", M.stamp && !dt_gfx_overflow());
    dt_go(V_SETTINGS, 0); dt_go(V_ABOUT, 0); dt_build_model();
    expect("leaving resets it", !M.stamp);
    dt_go(v, s); loop_once(); }

  printf("6. Nothing connected and a dummy load\n");
  attached = PART_NOTHING; loop_once(); dt_build_model(); expect("open detected", M.flags & DTM_OPEN); shot("check_open");
  attached = PART_LOAD; loop_once(); dt_build_model(); expect("flat response detected", M.flags & DTM_FLAT);
  expect("dummy load does not earn the stamp", !M.stamp);
  attached = PART_ANTENNA; res[0] = (typeof(res[0])){14.05e6, 60, 12};

  printf("7. Multi-band scan: fan dipole on 40/20/15m\n");
  n_res = 3; res[0] = (typeof(res[0])){7.10e6, 55, 14}; res[1] = (typeof(res[1])){14.20e6, 65, 14}; res[2] = (typeof(res[2])){21.30e6, 70, 14};
  dt_go(V_MENU, M_MULTI); push(); expect_view(V_MULTI, 0);
  expect("10 HF bands scanned", U.multi_n == 10 && U.multi_state[0] == 1 && U.multi_state[9] == 1);
  expect("40m best near 7.10", fabs((double)U.multi_f[3] - 7.10e6) < 30e3 && U.multi_swr[3] < 1.5f);
  expect("20m best near 14.20", fabs((double)U.multi_f[5] - 14.20e6) < 30e3);
  expect("15m best at the true dip 21.252 (other elements pull it down)", fabs((double)U.multi_f[7] - 21.252e6) < 15e3);
  expect("back on 20m after the scan", dt_band == 5 && frequency0 == 13825000);
  dt_build_model();
  expect("40m row has stars, a band with no dip has none", M.items[3].stars >= 4 && !M.items[0].stars && !strcmp(M.items[0].value, "HIGH"));
  shot("multi_hf");
  keyl("GROUP"); expect("GROUP -> VHF/UHF, 2m etc scanned with slot 1", U.multi_group == 1 && U.multi_state[1] == 1);
  shot("multi_vhf");
  keyl("GROUP"); keyl("GROUP"); keyl("GROUP"); expect("GROUP wraps to HF", U.multi_group == 0);
  row(3, DT_LIST_ROW_H); expect_view(V_CHECK, -1); expect("tapping 40m opens it", dt_band == 3);
  n_res = 1; res[0] = (typeof(res[0])){14.05e6, 60, 12};

  printf("8. A band with no calibration goes to calibration\n");
  keyl("BAND"); expect_view(V_GROUPS, 0); jog(1); jog(1); push();       // LoRa / ISM
  expect_view(V_BANDS, 0); push();                                 // LoRa 433: VHF/UHF cal covers 433
  expect_view(V_CHECK, -1); expect("LoRa 433 uses VHF/UHF slot", dt_band == 16);
  keyl("BAND"); jog(1); jog(1); jog(1); push(); expect_view(V_BANDS, 0);  // Other services
  push(); expect_view(V_CHECK, -1); expect("Airband 118-137 inside VHF/UHF cal", dt_band == 19);
  // wipe VHF slot: Airband now has no calibration
  slot_used[1] = false;
  keyl("BAND"); jog(1); jog(1); jog(1); push(); push();
  expect_view(V_CAL_SETUP, 1); shot("nocal_to_setup");
  slot_used[1] = true;

  printf("8b. CB and 23cm presets\n");
  dt_go(V_GROUPS, 3); push(); for (int i = 0; i < 4; i++) jog(1);
  expect_view(V_BANDS, 4); push(); expect("CB opens with the HF ALL calibration", U.view == V_CHECK && dt_band == 23 && cal_frequency0 == 1500000);
  dt_go(V_GROUPS, 1); push(); for (int i = 0; i < 5; i++) jog(1);
  expect_view(V_BANDS, 5); push(); expect("23cm has no preset cal: goes to This band only", U.view == V_CAL_SETUP && U.sel == 3);
  push(); expect("23cm cal sweeps 1210-1330 MHz", frequency0 == 1210000000U && frequency1 == 1330000000U);
  attached = PART_OPEN; push(); attached = PART_SHORT; push(); attached = PART_LOAD; push();
  expect("23cm calibrated into a band slot", U.view == V_CAL_DONE && slot_used[3 + (15 & 3)]);
  attached = PART_ANTENNA; push(); expect("then Antenna Check on 23cm", U.view == V_CHECK && dt_band == 15);
  shot("check_23cm");

  printf("8c. Power-on returns to the last band\n");
  dt_go(V_GROUPS, 0); push(); for (int i = 0; i < 3; i++) jog(1); push();     // 40m
  expect("40m chosen and remembered", dt_band == 3 && DT_CFG_BAND == 4);
  memset(&U, 0, sizeof U); dt_band = -1; frequency0 = 50000; frequency1 = 900000000;  // power cycle
  dt_ui_start(); loop_once();
  expect("powers up in Antenna Check on 40m", U.view == V_CHECK && dt_band == 3 && frequency0 == 6850000);
  shot("poweron_40m");
  { properties_t keep = slots[0];
    slot_used[0] = false; memset(&U, 0, sizeof U); dt_band = -1;
    dt_ui_start(); loop_once(); dt_build_model();
    expect("if that calibration is gone, the HF starter fills in and 40m still opens", U.view == V_CHECK && dt_band == 3 && slots[0]._reserved == DT_CAL_STARTER && M.cal == 2);
    slots[0] = keep; slot_used[0] = true; dt_select_band(3); }

  printf("9. Not calibrated warning on Antenna Check\n");
  cal_status = 0; dt_go(V_CHECK, 0); loop_once(); dt_build_model();
  expect("uncal flag and CAL key", M.uncal && !strcmp(M.keys[4], "CAL")); shot("check_uncal");
  keyl("CAL"); expect_view(V_CAL_SETUP, -1);
  long_push(); expect_view(V_MENU, M_CAL);

  printf("10. Settings\n");
  dt_go(V_MENU, M_SETTINGS); push(); expect_view(V_SETTINGS, 0); shot("settings");
  int saves = config_saves; push(); expect("theme changed and saved", DT_CFG_THEME == 1 && config_saves > saves);
  for (int i = 0; i < 4; i++) push();
  expect("theme cycles back", DT_CFG_THEME == 0);
  jog(1); push(); expect("brightness 70 -> 75", config._brightness == 75 && brightness_set == 75);
  push(); push(); expect("brightness 100 -> 25 wraps", config._brightness == 25); push(); push(); push();
  jog(1); push(); expect("screen flipped", rotation == DT_ROT_PORTRAIT_ALT);
  jog(1); expect("flipped screen: same wheel turn now moves up", U.sel == S_SCREEN - 1);
  jog(-1); expect("and back down", U.sel == S_SCREEN);
  push(); expect("screen back", rotation == DT_ROT_PORTRAIT);
  jog(1); push(); expect("jog reversed", DT_CFG_FLAGS & DT_FLAG_JOG_REV);
  jog(1); expect("reversed jog moves up instead", U.sel == S_JOG - 1);
  jog(-1); push(); expect("jog normal again", !(DT_CFG_FLAGS & DT_FLAG_JOG_REV));
  jog(1); push(); expect("touch calibration ran and portrait restored", touch_cal_runs == 1 && rotation == DT_ROT_PORTRAIT);
  expect("and it ran in landscape", touch_cal_rotation != DT_ROT_PORTRAIT && touch_cal_rotation != DT_ROT_PORTRAIT_ALT);
  // issue #19: started by tapping its row, it must wait for that finger to lift before it asks for its first point
  row(S_TOUCH, list_row_h());
  expect("touch calibration by a tap starts only once the finger is up", touch_cal_runs == 2 && touch_cal_finger_down == 0 && U.view == V_SETTINGS && U.sel == S_TOUCH);
  jog(1); expect("the jog still works after it (nothing left waiting for a release)", U.sel == S_TOUCH + 1); jog(-1);
  // a long list is drawn with tighter rows: a tap must land on the row it is over, all the way down
  { int rh = list_row_h(), wrong = 0;
    expect("the Settings list is long enough to be tightened", rh < DT_LIST_ROW_H);
    row(S_ABOUT, rh); expect_view(V_ABOUT, -1); long_push(); expect_view(V_SETTINGS, S_ABOUT);
    int itu0 = dt_itu; row(S_ITU, rh); if (U.sel != S_ITU || dt_itu == itu0) wrong++;
    while (dt_itu != itu0) row(S_ITU, rh);
    expect("tapping ITU region changes the ITU region, not the row above", !wrong && !(DT_CFG_FLAGS & DT_FLAG_Z75));
    dt_go(V_SETTINGS, S_TOUCH); }
  jog(1); expect_view(V_SETTINGS, S_REF); dt_build_model(); expect("Reference 50 ohm", !strcmp(M.items[S_REF].value, "50 " OHM));
  push(); dt_build_model(); expect("Reference 75 ohm", (DT_CFG_FLAGS & DT_FLAG_Z75) && !strcmp(M.items[S_REF].value, "75 " OHM) && M.z75);
  push(); expect("back to 50 ohm", !(DT_CFG_FLAGS & DT_FLAG_Z75));
  jog(1); expect_view(V_SETTINGS, S_ITU); dt_build_model(); expect("ITU starts Region 2", dt_itu == DT_ITU_R2 && !strcmp(M.items[S_ITU].value, "Region 2"));
  push(); dt_build_model(); expect("ITU -> Region 3", dt_itu == DT_ITU_R3 && dt_band_hi(3) == 7200000 && !strcmp(M.items[S_ITU].value, "Region 3"));
  push(); dt_build_model(); expect("ITU -> Region 1", dt_itu == DT_ITU_R1 && dt_band_hi(1) == 3800000 && dt_band_lo(0) == 1810000);
  { dt_mode = DT_MODE_SSB; dt_select_band(5); expect("R1 20m SSB midpoint", dt_target_freq == 14231000); }
  { int keep = dt_band, km = dt_mode;
    expect("band 2 is 60m", !strcmp(dt_bands[2].name, "60m"));
    expect("Region 1 60m: 5.2585-5.4065 MHz (the UK segments)", dt_band_lo(2) == 5258500 && dt_band_hi(2) == 5406500);
    dt_select_band(2); dt_band = 2; dt_mode = DT_MODE_BAND; dt_mode_apply();
    expect("...swept 5.1845-5.4805, BAND target its centre 5.3325", frequency0 == 5184500 && frequency1 == 5480500 && dt_target_freq == 5332500);
    dt_mode = DT_MODE_CW; dt_mode_apply(); expect("...CW target unchanged at 5.3605", dt_target_freq == 5360500);
    dt_select_band(keep); dt_band = keep; dt_mode = km; dt_mode_apply(); }
  push(); dt_build_model(); expect("ITU wraps to Region 2", dt_itu == DT_ITU_R2 && dt_band_hi(3) == 7300000);
  { dt_mode = DT_MODE_SSB; dt_select_band(5); expect("R2 20m SSB midpoint", dt_target_freq == 14250000); dt_mode = DT_MODE_BAND; dt_mode_apply(); }
  expect("Region 2 60m keeps the US channels, 5.3305-5.4065", dt_band_lo(2) == 5330500 && dt_band_hi(2) == 5406500);
  jog(1); expect_view(V_SETTINGS, S_GEN); dt_build_model(); expect("generator chip shown", !strcmp(M.items[S_GEN].value, "Si5351"));
  push(); dt_build_model(); expect("generator chip MS5351, applied", config._band_mode == 1 && band_mode_set == 1 && !strcmp(M.items[S_GEN].value, "MS5351"));
  push(); push(); expect("cycles back to Si5351", config._band_mode == 0 && band_mode_set == 0);
  jog(1); expect_view(V_SETTINGS, S_BACKUP); push();
  dt_build_model(); expect("Back up with no card says so", !strcmp(M.items[S_BACKUP].value, "no card"));
  jog(1); expect("moving on clears the message", U.sel == S_RESTORE && !U.sd_msg);
  push(); dt_build_model(); expect("Restore asks first", U.sd_armed && !strcmp(M.items[S_RESTORE].value, "press again"));
  push(); dt_build_model(); expect("second press tries, no card", !U.sd_armed && !strcmp(M.items[S_RESTORE].value, "no card"));
  push(); jog(-1); jog(1); expect("moving away disarms Restore", !U.sd_armed);
  jog(1); expect_view(V_SETTINGS, S_DFU); push(); dt_build_model();
  expect("Firmware update asks first", U.dfu_armed && !strcmp(M.items[S_DFU].value, "press again"));
  shot("settings_dfu_armed");
  jog(1); expect("moving away disarms it", !U.dfu_armed);
  push(); expect_view(V_ABOUT, -1); shot("about");
  push(); expect_view(V_SETTINGS, S_ABOUT);
  long_push(); expect_view(V_MENU, M_SETTINGS);

  printf("11. Charts (DipStick's own, portrait)\n");
  attached = PART_ANTENNA; dt_select_band(5); dt_band = 5;
  dt_go(V_MENU, M_SWR); push(); expect_view(V_CHART, -1);
  expect("SWR chart, still DipStick, portrait", U.active && U.chart == DT_CHART_SWR && rotation == DT_ROT_PORTRAIT);
  loop_once(); dt_build_model();
  expect("101 samples over the band view", M.chart_n == DT_CHART_MAX && M.f0 == frequency0);
  expect("marker starts on the dip (~14.050 MHz, SWR 1.20)", fabs((double)M.mk_f - 14.05e6) < 40e3 && fabsf(M.swr - 1.2f) < 0.05f);
  dt_render(); expect("chart_swr fits its display list", !dt_gfx_overflow()); shot("chart_swr");
  int mk0 = U.mk; jog(1); jog(1); expect("jog moves the marker", U.mk == mk0 + 2 && U.mk_set);
  loop_once(); expect("a moved marker stays put", U.mk == mk0 + 2);
  tap(DT_CHART_PX + 10, DT_CHART_PY + 100); expect("tap jumps the marker", U.mk <= 4);
  push(); expect("jog push: Smith chart", U.chart == DT_CHART_SMITH && U.view == V_CHART);
  loop_once(); dt_build_model();
  expect("Smith data is gamma (|g| <= 1)", fabsf(M.ca[50]) <= 1.01f && fabsf(M.cb[50]) <= 1.01f);
  dt_render(); expect("chart_smith fits its display list", !dt_gfx_overflow()); shot("chart_smith");
  keyl("CHART"); expect("CHART key: R + jX chart", U.chart == DT_CHART_RX);
  loop_once(); dt_build_model();
  expect("R/X data: R near 60 at the marker sample nearest the dip", M.ca[mk0] > 40 && M.ca[mk0] < 80);
  dt_render(); expect("chart_rx fits its display list", !dt_gfx_overflow()); shot("chart_rx");
  keyl(DT_KEY_UP); loop_once(); expect("band up from the chart: 17m, marker back on the dip", dt_band == 6 && U.view == V_CHART && !U.mk_set);
  keyl("MENU"); expect("MENU from a chart opened on the main menu goes back there, even after CHART moved to R + jX", U.view == V_MENU && U.sel == M_SWR);
  push(); long_push(); expect_view(V_MENU, M_SWR);
  { int b = dt_band; dt_band = -1; dt_go(V_MENU, M_SWR); push(); expect_view(V_GROUPS, 0); dt_band = b; }
  expect("no Classic Mode in the menu", M_COUNT == 9 && A_COUNT == 3 && S_COUNT == 12);

  printf("11a. Advanced: the Smith and R + jX charts and Coax Test, one level down\n");
  dt_go(V_MENU, M_ADV); dt_build_model();
  expect("main menu: 9 entries, Advanced 8th, Settings last", M.n_items == 9 && !strcmp(M.items[M_ADV].label, "Advanced") && M_ADV == M_COUNT - 2 && !strcmp(M.items[M_SETTINGS].label, "Settings") && M_SETTINGS == M_COUNT - 1);
  expect("...the SWR Chart is on it, after Tune Mode, with the band in use", !strcmp(M.items[M_SWR].label, "SWR Chart") && M_SWR == M_TUNE + 1 && M.items[M_SWR].value && !strcmp(M.items[M_SWR].value, dt_bands[dt_band].name));
  expect("...and no other chart, and no Coax Test", ({ int bad = 0; for (int i = 0; i < M.n_items; i++) if (i != M_SWR && (strstr(M.items[i].label, "Chart") || strstr(M.items[i].label, "Coax"))) bad = 1; !bad; }));
  dt_render(); expect("menu with Advanced fits its display list", !dt_gfx_overflow()); shot("menu_advanced_row");
  push(); expect_view(V_ADV, 0); dt_build_model();
  expect("Advanced: titled, 3 entries in order", !strcmp(M.title, "ADVANCED") && M.n_items == 3 &&
         !strcmp(M.items[A_SMITH].label, "Smith Chart") && !strcmp(M.items[A_RX].label, "R + jX Chart") && !strcmp(M.items[A_COAXT].label, "Coax Test"));
  expect("...charts show the band in use", M.items[A_SMITH].value && !strcmp(M.items[A_SMITH].value, dt_bands[dt_band].name));
  expect("...keys: MENU, UP, DOWN, OPEN", !strcmp(M.keys[0], "MENU") && !strcmp(M.keys[1], "UP") && !strcmp(M.keys[2], "DOWN") && !strcmp(M.keys[3], "OPEN"));
  dt_render(); expect("Advanced fits its display list", !dt_gfx_overflow()); shot("advanced");
  keyl("UP"); expect("UP wraps to Coax Test", U.sel == A_COAXT); keyl("DOWN"); expect("DOWN wraps to Smith Chart", U.sel == A_SMITH);
  jog(1); expect("jog moves down the list", U.sel == A_RX);
  push(); expect("push opens that chart", U.view == V_CHART && U.chart == DT_CHART_RX);
  long_push(); expect_view(V_ADV, A_RX);
  row(A_SMITH, DT_MENU_ROW_H); expect("tap a row: Smith chart", U.view == V_CHART && U.chart == DT_CHART_SMITH);
  dt_build_model(); expect("a chart opened from Advanced: the way out reads BACK", !strcmp(M.keys[0], "BACK"));
  keyl("BACK"); expect_view(V_ADV, A_SMITH);
  push(); keyl("CHART"); keyl("CHART"); expect("CHART twice from Smith: the SWR chart", U.view == V_CHART && U.chart == DT_CHART_SWR);
  long_push(); expect("...and back still returns to Advanced, where it was opened", U.view == V_ADV && U.sel == A_SMITH);
  { int b = dt_band; dt_band = -1; dt_go(V_ADV, A_SMITH); push(); expect_view(V_GROUPS, 0); dt_band = b; dt_go(V_ADV, A_SMITH); }
  row(A_COAXT, DT_MENU_ROW_H); expect_view(V_COAXT, -1); long_push(); expect_view(V_ADV, A_COAXT);
  tap(160, DT_STATUS_H + A_COUNT * DT_MENU_ROW_H + 20); expect("tap below the list does nothing", U.view == V_ADV);
  keyl("MENU"); expect_view(V_MENU, M_ADV);
  push(); long_push(); expect_view(V_MENU, M_ADV);
  tap(40, 8); expect("tap the title: Advanced has a help page", U.view == V_ADV || U.view == V_HELP);
  DT_CFG_FLAGS |= DT_FLAG_CLASSIC; dt_ui_start(); expect("power-on starts DipStick even with the old Classic flag set", U.active);
  expect("old Classic flag alone keeps Region 2", dt_itu == DT_ITU_R2);
  DT_CFG_FLAGS &= ~DT_FLAG_CLASSIC;
  expect("later starts do not import again", import_calls == 1);
  slots[6] = slots[0]; slots[6]._reserved = DT_CAL_IMPORTED; slot_used[6] = true;
  expect("an imported slot is named IMPORTED", !strcmp(dt_slot_name(6), "IMPORTED"));
  // Issue #95: a narrower imported calibration must not beat one made on this unit
  { properties_t keep0 = slots[0]; bool used0 = slot_used[0];
    slots[0]._reserved = 0; slots[0]._cal_status |= CALSTAT_APPLY; slots[0]._cal_frequency0 = 1500000; slots[0]._cal_frequency1 = 31000000; slot_used[0] = true;
    slots[6]._cal_frequency0 = 1000000; slots[6]._cal_frequency1 = 8000000; slots[6]._cal_status |= CALSTAT_APPLY;
    expect("40m uses the HF ALL made here, not the narrower imported one", dt_band_cal_slot(3) == 0);
    expect("160m too", dt_band_cal_slot(0) == 0);
    expect("30m, outside the imported one, uses HF ALL as before", dt_band_cal_slot(4) == 0);
    slots[0]._reserved = DT_CAL_STARTER;
    expect("an imported calibration still beats a built-in starter", dt_band_cal_slot(3) == 6);
    slot_used[0] = false;
    expect("and is used when it is the only one that covers the band", dt_band_cal_slot(3) == 6);
    slots[0] = keep0; slots[0]._reserved = 0; slots[0]._cal_status |= CALSTAT_APPLY; slots[0]._cal_frequency0 = 1500000; slots[0]._cal_frequency1 = 31000000; slot_used[0] = true;
    slots[6]._reserved = 0; slots[6]._cal_frequency0 = 6900000; slots[6]._cal_frequency1 = 7400000;
    expect("a This-band-only calibration made here still beats HF ALL", dt_band_cal_slot(3) == 6 && dt_band_cal_slot(5) == 0);
    slots[0] = keep0; slot_used[0] = used0; }
  slot_used[6] = false;

  printf("11a. Cable Check\n");
  dt_go(V_MENU, M_CABLE); push(); expect_view(V_CABLE, -1); dt_build_model();
  expect("starts with nothing measured, feet, RG-58", !M.cab_flags && M.cab_feet && !strcmp(M.cab_coax, "RG-58"));
  shot("cable_start");
  jog(1); expect("jog picks RG-8X (VF 0.78)", DT_COAX_IDX == 1);
  dt_build_model(); expect("theme kept", M.theme == 0);
  attached = PART_CABLE; cab_len = 10; cab_end = 1; dt_select_band(5); dt_band = 5;   // 20m in use
  push(); dt_build_model();
  expect("measured: valid, open end", (M.cab_flags & DT_CABLE_VALID) && !(M.cab_flags & DT_CABLE_SHORT) && !(M.cab_flags & DT_CABLE_LOADED));
  printf("     length %.3f m (true 10.000)\n", M.cab_len);
  expect("10 m cable reads within 1%", fabs(M.cab_len - 10) < 0.1);
  expect("loss at 28 and 146 MHz, more at 146", M.cab_loss_hf > 0.15f && M.cab_loss_vhf > M.cab_loss_hf);
  printf("     loss %.2f dB at 28 MHz (true %.2f), %.2f dB at 146 MHz (true %.2f)\n", M.cab_loss_hf, 0.05 * sqrt(28.0), M.cab_loss_vhf, 0.05 * sqrt(146.0));
  expect("loss within 0.05 dB", fabs(M.cab_loss_hf - 0.05 * sqrt(28.0)) < 0.05 && fabs(M.cab_loss_vhf - 0.05 * sqrt(146.0)) < 0.05);
  expect("back on the band's calibration afterwards", cal_frequency0 == slots[dt_band_cal_slot(dt_band)]._cal_frequency0);
  dt_render(); expect("cable screen fits", !dt_gfx_overflow()); shot("cable_10m");
  dt_build_model(); expect("20m in use: LOSS ON 20m shown", M.cab_band && !strcmp(M.cab_band, "20m") && fabs(M.cab_loss_band - 0.05 * sqrt(14.175)) < 0.05);
  keyl("TABLE"); expect_view(V_CABLE_TBL, -1); dt_build_model();
  expect("loss table: 12 bands, all measured, LoRa too", M.n_items == 12 && strcmp(M.items[0].value, "-") && strcmp(M.items[9].value, "-")
         && strcmp(M.items[10].value, "-") && strcmp(M.items[11].value, "-"));
  printf("     table: 160m %s | 20m %s | 70cm %s | LoRa 915 %s\n", M.items[0].value, M.items[3].value, M.items[9].value, M.items[11].value);
  expect("LoRa 915 loss within 0.1 dB", fabs(atof(M.items[11].value) - 0.05 * sqrt(915.0)) < 0.1);
  expect("per 100 ft from the length", strstr(M.items[3].value, "/100ft") != NULL);
  dt_render(); expect("table fits", !dt_gfx_overflow()); shot("cable_table");
  push(); expect_view(V_CABLE, -1);
  keyl("TABLE"); keyl("BACK"); expect_view(V_CABLE, -1);
  keyl("M"); dt_build_model(); expect("units: metres", !M.cab_feet && (DT_CFG_FLAGS & DT_FLAG_METRES)); keyl("FT");
  cab_len = 0.8; push(); dt_build_model(); printf("     short jumper %.3f m (true 0.800)\n", M.cab_len);
  expect("0.8 m jumper within 3 cm", fabs(M.cab_len - 0.8) < 0.03);
  cab_len = 60; push(); dt_build_model(); printf("     long run %.2f m (true 60.00)\n", M.cab_len);
  expect("60 m run within 1%", fabs(M.cab_len - 60) < 0.6);
  cab_len = 25; cab_end = -1; push(); dt_build_model(); printf("     short at %.2f m (true 25.00)\n", M.cab_len);
  expect("shorted far end: flagged, distance to it", (M.cab_flags & DT_CABLE_SHORT) && fabs(M.cab_len - 25) < 0.25);
  dt_render(); shot("cable_short");
  cab_end = 0.1; push(); dt_build_model(); expect("antenna still on the end: says so", (M.cab_flags & DT_CABLE_LOADED));
  { int ci = DT_COAX_IDX; while (DT_COAX_IDX != 0) jog(1);
    double L[] = {0.3, 5, 10, 14.2, 15.4, 50}; for (int d = 0; d < 3; d++) for (int i = 0; i < 6; i++) {
    cab_disp = d; glitch = d >= 5; cab_vf = 0.66; cab_k = 0.173; cab_end = 1; cab_len = L[i]; push(); dt_build_model();
    printf("     RG-58 %5.1f m open, disp %d glitch %d: %.2f m %s\n", L[i], d % 5, glitch, M.cab_len, (M.cab_flags & DT_CABLE_SHORT) ? "SHORT" : "open");
    expect("open far end reads open", !(M.cab_flags & DT_CABLE_SHORT));
    cab_end = -1; push(); dt_build_model(); expect("shorted far end reads short", (M.cab_flags & DT_CABLE_SHORT) != 0); }
    glitch = 0;
    cab_disp = 0; cab_vf = 0.78; cab_k = 0.05; (void)ci; }
  cab_end = 1; cab_len = 10;
  { properties_t s0 = slots[0], s1 = slots[1], s2 = slots[2]; bool u0 = slot_used[0], u1 = slot_used[1], u2 = slot_used[2];
    slot_used[0] = slot_used[1] = false;
    push(); dt_build_model(); expect("only a LoRa calibration: still measures", !M.cab_nocal);
    slot_used[2] = false;
    push(); dt_build_model(); expect("no calibration: asks for one", M.cab_nocal && !M.cab_flags);
    slots[0] = s0; slots[1] = s1; slots[2] = s2; slot_used[0] = u0; slot_used[1] = u1; slot_used[2] = u2; }
  DT_CFG_THEME = (DT_CFG_THEME & 0x0F) | (1 << 4);          // RG-8X, same VF as the simulated cable
  cab_vf = 0.78; cab_k = 0.05; cab_end = 1; cab_len = 10; cab_disp = 0; glitch = 0;

  printf("11c. Coax Test\n");
  uint8_t cx_saved_view = U.view, cx_saved_theme = DT_CFG_THEME, cx_saved_flags = DT_CFG_FLAGS, cx_saved_band = DT_CFG_BAND;
  dt_go(V_ADV, A_COAXT); push(); expect_view(V_COAXT, -1); shot("coaxt_length");
  if (DT_CFG_FLAGS & DT_FLAG_METRES) { DT_CFG_FLAGS &= ~DT_FLAG_METRES; }
  U.cx_len10 = 0; U.cx_lstep = 2; for (int i = 0; i < 5; i++) jog(1); U.cx_lstep = 0; jog(1); jog(-1);
  expect("Coax Test: length 50.0 ft", U.cx_len10 == 500); shot("coaxt_length_set");
  dt_build_model(); expect("Coax Test: BACK key on the length step (it goes to Advanced)", M.keys[0] && !strcmp(M.keys[0], "BACK"));
  keyl("BACK"); expect_view(V_ADV, A_COAXT); push(); expect("Coax Test: back in, length kept", U.view == V_COAXT && U.cx_len10 == 500);
  keyl("NEXT"); expect("Coax Test: on to the open step", U.cx_step == 1); shot("coaxt_open");
  attached = PART_CABLE; cab_len = 15.24; cab_vf = 0.66; cab_k = 0.173; cab_z0 = 50; cab_end = -1;
  keyl("MEASURE"); expect("Coax Test: open step refuses a shorted far end", U.cx_step == 1 && U.cx_err == DT_CX_SHORTED); shot("coaxt_open_shorted");
  cab_end = 1; keyl("MEASURE"); expect("Coax Test: open measured", U.cx_step == 2 && !U.cx_err);
  keyl("MEASURE"); expect("Coax Test: short step warns when still open", U.cx_step == 2 && U.cx_err == DT_CX_NOSHORT); shot("coaxt_not_shorted");
  cab_end = -1; keyl("MEASURE"); expect("Coax Test: results", U.cx_step == 3);
  dt_build_model(); printf("     Z0 %.2f (50), VF %.3f (0.66)\n", M.cx_z0, M.cx_vf);
  expect("Coax Test: Z0 50 within 3%", fabsf(M.cx_z0 - 50) < 1.5f);
  expect("Coax Test: VF 0.66 within 0.02", fabsf(M.cx_vf - 0.66f) < 0.02f);
  expect("Coax Test: keys BACK, FT, AGAIN, USE VF", !strcmp(M.keys[0], "BACK") && !strcmp(M.keys[2], "AGAIN") && M.keys[3] && !strcmp(M.keys[3], "USE VF"));
  shot("coaxt_result");
  keyl("USE VF"); expect("USE VF: Cable Check now uses custom VF 0.66", U.view == V_CABLE && dt_vf_on() && dt_vf_hh() == 66);
  dt_vf_clear();
  dt_go(V_ADV, A_COAXT); push(); U.cx_len10 = 0; keyl("NEXT");
  cab_len = 20; cab_vf = 0.85; cab_k = 0.12; cab_z0 = 75; cab_end = 1; keyl("MEASURE"); cab_end = -1; keyl("MEASURE");
  dt_build_model(); printf("     75 ohm: Z0 %.2f\n", M.cx_z0);
  expect("Coax Test: Z0 75 within 3%", fabsf(M.cx_z0 - 75) < 2.25f);
  expect("Coax Test: no VF without a length", M.cx_vf == 0 && !strcmp(M.keys[0], "BACK") && !strcmp(M.keys[2], "AGAIN") && !M.keys[3]);
  shot("coaxt_result_75");
  keyl("AGAIN"); expect("Coax Test: AGAIN starts over at the length step", U.view == V_COAXT && U.cx_step == 0);
  U.cx_step = 3; keyl("BACK"); expect_view(V_ADV, A_COAXT);
  cab_z0 = 50; cab_vf = 0.78; cab_k = 0.05; cab_end = 1; cab_len = 10; attached = PART_ANTENNA;
  DT_CFG_THEME = cx_saved_theme; DT_CFG_FLAGS = cx_saved_flags; DT_CFG_BAND = cx_saved_band; dt_go(cx_saved_view, 0);
  attached = PART_CABLE; push(); dt_build_model();
  float len78 = M.cab_len;
  expect("measured on RG-8X before the list", (M.cab_flags & DT_CABLE_VALID) && fabs(len78 - 10) < 0.15);
  keyl("COAX"); dt_build_model();
  expect("COAX opens the list on the current cable", U.cab_pick && M.coax_open && M.coax_n == DT_COAX_COUNT && M.coax_sel == 1
         && !strcmp(M.coax_name[4], "LMR-400") && !strcmp(M.keys[0], "CANCEL") && !strcmp(M.keys[1], "CUSTOM") && !strcmp(M.keys[2], "SELECT"));
  expect("opening the list does not change the cable", DT_COAX_IDX == 1);
  dt_render(); expect("coax list fits", !dt_gfx_overflow()); shot("cable_coax");
  jog(-1); dt_build_model();
  expect("jog previews RG-58, not saved yet", U.cab_pick_sel == 0 && DT_COAX_IDX == 1 && fabs(M.cab_len - len78 * 0.66 / 0.78) < 0.02);
  keyl("CANCEL"); dt_build_model();
  expect("CANCEL restores the cable", !U.cab_pick && DT_COAX_IDX == 1 && fabs(M.cab_len - len78) < 0.01);
  tap(200, DT_CABLE_COAX_Y + 8); expect("tap the COAX row opens the list", U.cab_pick);
  { int y4 = -1; dt_build_model();
    for (int y = 0; y < DT_KEYS_Y; y++) if (dt_coax_hit(&M, 160, y) == 4) { y4 = y; break; }
    expect("LMR-400 has a row", y4 > DT_CABLE_COAX_Y);
    tap(160, y4); }
  dt_build_model();
  expect("tap selects LMR-400 and closes the list", !U.cab_pick && DT_COAX_IDX == 4 && !strcmp(M.cab_coax, "LMR-400"));
  keyl("COAX"); tap(160, 70); expect("tap above the box cancels", !U.cab_pick && DT_COAX_IDX == 4);
  keyl("COAX"); jog(1); push(); dt_build_model();
  expect("jog push selects the highlighted cable", !U.cab_pick && DT_COAX_IDX == 5 && !strcmp(M.cab_coax, "RG-174"));
  keyl("COAX"); long_push(); expect("long press closes the list", U.view == V_CABLE && !U.cab_pick && DT_COAX_IDX == 5);
  { int s0; keyl("COAX"); s0 = U.cab_pick_sel; jog_hold(1, 800);
    expect("holding the jog scrolls the list", U.cab_pick && U.cab_pick_sel != s0 && DT_COAX_IDX == 5);
    keyl("CANCEL"); }
  expect("CUSTOM fits a Cancel-sized key", dt_text_width(&dt_font_bodyb, "CUSTOM") < 76 && dt_text_width(&dt_font_bodyb, "CANCEL") < 76);
  { int band0 = DT_CFG_BAND & 0x1F;
    keyl("COAX"); jog(-1); keyl("CUSTOM"); dt_build_model();
    expect("CUSTOM opens a blank 0.XX", U.vf_edit && M.vf_edit && M.vf_n == 0
           && !strcmp(M.title, "CUSTOM VF") && !strcmp(M.keys[0], "CANCEL") && !strcmp(M.keys[1], "OK"));
    dt_render(); expect("custom keypad fits", !dt_gfx_overflow()); shot("cable_vf");
    jog(1); dt_build_model();
    expect("jog moves the keypad highlight", U.vf_edit && U.vf_key == 1 && M.vf_n == 0);
    push(); dt_build_model();
    expect("push types the highlighted digit", U.vf_n == 1 && M.vf_d0 == 2);
    keyl("CANCEL"); dt_build_model();
    expect("CANCEL returns to the list without saving", U.cab_pick && !U.vf_edit && !(DT_CFG_FLAGS & DT_FLAG_VF_CUSTOM) && DT_COAX_IDX == 5);
    keyl("CUSTOM"); keyl("OK"); dt_build_model();
    expect("OK with nothing returns the last cable", !U.vf_edit && !U.cab_pick && !(DT_CFG_FLAGS & DT_FLAG_VF_CUSTOM)
           && DT_COAX_IDX == 5 && !strcmp(M.cab_coax, "RG-174"));
    keyl("COAX"); keyl("CUSTOM");
    { int xb = -1, yb = -1, x7 = -1, y7 = -1, x2 = -1, y2 = -1, xok = -1, yok = -1;
      for (int y = DT_KP_Y; y < DT_KP_Y + 4 * DT_KP_ROW_H; y++)
        for (int x = 4; x < DT_W; x += 20) {
          int k = dt_vf_key_at(x, y);
          if (k == 9 && yb < 0) { xb = x; yb = y; }
          if (k == 6 && y7 < 0) { x7 = x; y7 = y; }
          if (k == 1 && y2 < 0) { x2 = x; y2 = y; }
          if (k == 11 && yok < 0) { xok = x; yok = y; }
        }
      expect("keypad keys can be tapped", xb > 0 && x7 > 0 && x2 > 0 && xok > 0);
      tap(x7, y7); tap(x2, y2); dt_build_model();
      expect("typed 0.72 and the 0. stayed", U.vf_edit && M.vf_n == 2 && M.vf_d0 == 7 && M.vf_d1 == 2 && U.vf_key == 1);
      tap(x7, y7); dt_build_model();
      expect("a third digit is ignored", U.vf_edit && M.vf_n == 2 && M.vf_d0 == 7 && M.vf_d1 == 2);
      tap(xok, yok); }
    dt_build_model();
    expect("OK saves Custom 0.72", !U.vf_edit && !U.cab_pick && (DT_CFG_FLAGS & DT_FLAG_VF_CUSTOM)
           && fabs(M.cab_vf - 0.72f) < 0.001f && !strcmp(M.cab_coax, "Custom")
           && fabs(M.cab_len - len78 * 0.72f / 0.78f) < 0.02f && (DT_CFG_BAND & 0x1F) == band0);
    dt_go(V_MENU, M_CABLE); dt_build_model();
    expect("menu shows Custom", !strcmp(M.items[M_CABLE].value, "Custom"));
    dt_go(V_CABLE, 0); keyl("COAX"); keyl("CUSTOM"); dt_build_model();
    expect("CUSTOM reopens blank", U.vf_edit && M.vf_n == 0 && U.cab_pick_sel == 0);
    for (int i = 0; i < 6; i++) jog(1);
    push(); keyl("OK"); dt_build_model();
    expect("OK wants both digits", U.vf_edit && M.vf_err && M.vf_n == 1 && M.vf_d0 == 7);
    long_push(); dt_build_model();
    expect("long press leaves the editor and keeps Custom", U.cab_pick && !U.vf_edit && (DT_CFG_FLAGS & DT_FLAG_VF_CUSTOM) && dt_vf_hh() == 72);
    keyl("CANCEL"); dt_build_model();
    expect("back on Custom 0.72", !U.cab_pick && fabs(M.cab_vf - 0.72f) < 0.001f);
    jog(1); dt_build_model();
    expect("jog steps the custom velocity factor", !U.cab_pick && fabs(M.cab_vf - 0.73f) < 0.001f && (DT_CFG_FLAGS & DT_FLAG_VF_CUSTOM));
    keyl("COAX"); keyl("CUSTOM"); dt_vf_digit(2); dt_vf_digit(5); dt_vf_commit(); dt_build_model(); dt_render(); shot("cable_vf_low");
    expect("0.25 is refused: 0.30 or more", U.vf_edit && M.vf_err == 2 && dt_vf_hh() == 73);
    long_push(); keyl("CANCEL"); dt_build_model();
    expect("still Custom 0.73 after the refusal", !U.cab_pick && !U.vf_edit && fabs(M.cab_vf - 0.73f) < 0.001f);
    for (int i = 0; i < 60; i++) jog(-1);
    dt_build_model();
    expect("the jog stops at 0.30", fabs(M.cab_vf - 0.30f) < 0.001f);
    keyl("COAX"); keyl("SELECT"); dt_build_model();
    expect("SELECT clears Custom for the named cable", !U.cab_pick && !(DT_CFG_FLAGS & DT_FLAG_VF_CUSTOM)
           && DT_COAX_IDX == 0 && !strcmp(M.cab_coax, "RG-58") && !(DT_CFG_BAND & 0x60) && !(DT_CFG_FLAGS & DT_FLAG_VF_B4));
  }
  DT_CFG_FLAGS &= (uint8_t)~(DT_FLAG_VF_CUSTOM | DT_FLAG_VF_B4);
  DT_CFG_BAND &= (uint8_t)~0x60;
  DT_CFG_THEME &= 0x0F;
  keyl("MENU"); expect_view(V_MENU, M_CABLE);
  DT_CFG_THEME &= 0x0F; attached = PART_ANTENNA;

  printf("11b. Help pages, 75 ohm reference, Tune data\n");
  dt_select_band(5); dt_band = 5; dt_go(V_CHECK, 0); loop_once();
  dt_build_model(); expect("Antenna Check has help", M.help);
  tap(40, 8); expect_view(V_HELP, -1); dt_build_model();
  expect("help page for Antenna Check", M.note && strstr(M.note, "SHORTEN"));
  dt_render(); expect("help fits", !dt_gfx_overflow()); shot("help_check");
  keyl("BACK"); expect_view(V_CHECK, -1);
  help_pages();
  dt_go(V_CHECK, 0);
  dt_tune_open(); loop_once(); tap(40, 8); expect_view(V_HELP, -1);
  push(); expect("back from help to Tune, still in Tune Mode", U.view == V_TUNE && sweep_points == SWEEP_POINTS_MIN);
  dt_build_model(); dt_render(); shot("tune_data");
  keyl("MENU");
  { float s50; dt_go(V_CHECK, 0); loop_once(); dt_build_model(); s50 = M.swr;
    DT_CFG_FLAGS |= DT_FLAG_Z75; loop_once(); dt_build_model();
    printf("     SWR at the 60 ohm dip %.3f (50 ohm) -> %.3f (75 ohm, expect 1.250)\n", s50, M.swr);
    expect("75 ohm: status bar says so, SWR against 75", M.z75 && fabsf(s50 - 1.2f) < 0.01f && fabsf(M.swr - 1.25f) < 0.01f);
    float gr, gi, r, x; dt_point(100, &gr, &gi, &r, &x);
    float complex z = 75 * (1 + (gr + I * gi)) / (1 - (gr + I * gi));
    expect("75 ohm gamma maps back to the same impedance", fabsf(crealf(z) - r) < 0.1f && fabsf(cimagf(z) - x) < 0.1f);
    dt_render(); shot("check_75ohm");
    DT_CFG_FLAGS &= ~DT_FLAG_Z75; }

  printf("11c. Busiest status bar\n");
  { int b = dt_band; dt_band = 18; U.chart = DT_CHART_RX; dt_go(V_CHART, 0); DT_CFG_FLAGS |= DT_FLAG_Z75;
    current_props._reserved = DT_CAL_STARTER; dt_render(); shot("status_busiest");
    DT_CFG_FLAGS &= ~DT_FLAG_Z75; current_props._reserved = 0; dt_band = b; }

  printf("11d. Holding the jog keeps moving\n");
  dt_select_band(5); dt_band = 5; dt_go(V_CHECK, 0); loop_once();
  { freq_t t0 = dt_target_freq; jog(1); freq_t step = dt_target_freq - t0;
    t0 = dt_target_freq; jog_hold(1, 300);
    expect("a short press (under 0.4 s) moves once", dt_target_freq - t0 == step);
    t0 = dt_target_freq; jog_hold(-1, 1400);
    printf("     held 1.4 s: %d steps\n", (int)((t0 - dt_target_freq) / step));
    expect("held 1.4 s: keeps moving (about 8 steps)", t0 - dt_target_freq >= 6 * step && t0 - dt_target_freq <= 12 * step); }
  dt_tune_open(); loop_once();
  { freq_t f0 = U.tune_f; jog_hold(1, 5000); int n = (int)((U.tune_f - f0) / dt_tune_steps[U.tune_step]);
    printf("     Tune held 5 s: %d steps\n", n);
    expect("held 5 s in Tune: speeds up (more than 50 steps)", n > 50); }
  keyl("MENU");
  dt_go(V_CABLE, 0); { int c = DT_COAX_IDX; jog_hold(1, 2000); expect("Cable Check coax: no repeat (each step is saved)", DT_COAX_IDX == (c + 1) % DT_COAX_COUNT); }
  DT_CFG_THEME &= 0x0F;

  printf("11z. A touch held over USB does not block a console command (issue #93)\n");
  dt_go(V_MENU, M_CHECK); loop_once();
  sim_touch_stuck = 1; sim_console_waiting = 1;    // `touch` held, and a command queued behind it for this thread
  tap(160, DT_STATUS_H + M_SETTINGS * DT_MENU_ROW_H + 10);   // would spin for ever if the wait ignored the command
  expect("the tap was handled, and the wait for it to lift ended for the command", U.view == V_SETTINGS && sim_finger_down());
  operation_requested |= OP_TOUCH; dt_ui_input();
  expect("a touch that is still down does nothing more", U.view == V_SETTINGS);
  sim_touch_stuck = 0; sim_console_waiting = 0; operation_requested |= OP_TOUCH; dt_ui_input(); dt_ui_input(); dt_ui_input(); dt_ui_input(); dt_ui_input();
  expect("`release`: lifted, nothing else happened", U.view == V_SETTINGS && !sim_finger_down());
  dt_go(V_MENU, 0);
  printf("11y. A panel that reads pressed for good does not freeze the screen (pull request 37)\n");
  dt_go(V_MENU, M_CHECK); loop_once();
  sim_touch_stuck = 1;                             // stuck panel, and no console command to end the wait
  tap(160, DT_STATUS_H + M_SETTINGS * DT_MENU_ROW_H + 10);   // would spin for ever without the time limit
  expect("the tap was handled, and the wait gave up", U.view == V_SETTINGS && U.sel == 0 && sim_finger_down());
  jog(1); expect("the jog still works with the panel stuck", U.view == V_SETTINGS && U.sel == 1);
  operation_requested |= OP_TOUCH; dt_ui_input();
  expect("the stuck touch does nothing more", U.view == V_SETTINGS && U.sel == 1);
  sim_touch_stuck = 0; operation_requested |= OP_TOUCH; dt_ui_input(); dt_ui_input(); dt_ui_input(); dt_ui_input(); dt_ui_input();
  expect("freed: lifted, nothing else happened", U.view == V_SETTINGS && U.sel == 1 && !sim_finger_down());
  dt_go(V_MENU, 0);
  printf("12. Touch: menu rows and soft keys\n");
  dt_go(V_MENU, 0); loop_once();
  row(M_ADV, DT_MENU_ROW_H); expect_view(V_ADV, 0);
  keyl("MENU"); expect_view(V_MENU, M_ADV);
  row(M_SETTINGS, DT_MENU_ROW_H); expect_view(V_SETTINGS, 0);
  keyl("MENU"); expect_view(V_MENU, M_SETTINGS);
  keyl("DOWN"); expect("DOWN wraps to top", U.sel == M_CHECK);
  keyl("UP"); expect("UP wraps to bottom", U.sel == M_SETTINGS);
  tap(160, DT_STATUS_H + M_COUNT * DT_MENU_ROW_H + 20); expect("tap below the list does nothing", U.view == V_MENU);

  printf("13. Long-press back from every screen\n");
  dt_band = 5;                                     // a band is in use
  int views[] = {V_CHECK, V_MULTI, V_GROUPS, V_BANDS, V_CAL_SETUP, V_CAL_STEP, V_CAL_DONE, V_SETTINGS, V_ABOUT, V_SAVED, V_TUNE, V_CHART, V_COAXT, V_ADV};
  int expect_after[] = {V_MENU, V_MENU, V_CHECK, V_GROUPS, V_MENU, V_CAL_SETUP, V_MENU, V_MENU, V_SETTINGS, V_MENU, V_MENU, V_ADV, V_ADV, V_MENU};
  _Static_assert(sizeof expect_after == sizeof views, "one expected result for each screen");
  for (unsigned i = 0; i < sizeof views / sizeof views[0]; i++) {
    dt_go(views[i], 0); long_push();
    char b[64]; snprintf(b, sizeof b, "%s -> %s", view_name[views[i]], view_name[expect_after[i]]);
    expect(b, U.view == expect_after[i]);
  }

  printf("14. Every screen fits its display list\n");
  for (int v = V_MENU; v <= V_ADV; v++) {
    dt_go(v, 0); dt_render();
    char b[48]; snprintf(b, sizeof b, "%s: %d items, no overflow", view_name[v], dt_gfx_prim_count());
    expect(b, !dt_gfx_overflow());
  }
  // The rating is five squares a row: the fullest lists are 10 rated bands and 10 rated saved results
  { dt_go(V_MULTI, 0); U.multi_group = 0; U.multi_n = dt_groups[0].count < DT_LIST_MAX ? dt_groups[0].count : DT_LIST_MAX; U.multi_busy = 0;
    for (int i = 0; i < U.multi_n; i++) { U.multi_state[i] = 1; U.multi_swr[i] = 1.10f; U.multi_f[i] = 14200000; }
    dt_render();
    char b[64]; snprintf(b, sizeof b, "Multi-band Scan, every band rated: %d items, no overflow", dt_gfx_prim_count());
    expect(b, !dt_gfx_overflow() && U.multi_n >= 10);
    dt_multi_reset();
    while (dt_saved_count() < DT_SAVED_MAX) { dt_go(V_CHECK, 0); loop_once(); if (dt_saved_add() < 0) break; }
    dt_go(V_SAVED, 0); dt_render();
    snprintf(b, sizeof b, "Saved Results, %d rated rows: %d items, no overflow", dt_saved_count(), dt_gfx_prim_count());
    expect(b, !dt_gfx_overflow() && dt_saved_count() == DT_SAVED_MAX); }

  printf("15. Soft keys in every theme\n");
  dt_select_band(5); dt_band = 5; dt_go(V_CHECK, 0); loop_once();
  for (int t = 0; t < DT_THEME_COUNT; t++) {
    DT_CFG_THEME = t; dt_render();
    char n[24]; snprintf(n, sizeof n, "keys_theme%d", t); shot(n);
    expect("check screen fits", !dt_gfx_overflow());
  }
  DT_CFG_THEME = 0;

  printf("16. A calibration that doesn't save says so\n");
  sim_flash_bad = 1;
  dt_go(V_CAL_SETUP, 0); dt_select();
  attached = PART_OPEN; push(); attached = PART_SHORT; push(); attached = PART_LOAD; push();
  dt_render(); shot("cal_not_saved");
  expect("flash didn't keep it: Not saved", U.view == V_CAL_DONE && M.cal_save_bad && !dt_gfx_overflow());
  sim_flash_bad = 0;
  dt_go(V_CAL_SETUP, 0); dt_select();
  attached = PART_OPEN; push(); attached = PART_SHORT; push(); attached = PART_LOAD; push();
  dt_build_model();
  expect("saved normally: Calibrated", U.view == V_CAL_DONE && !M.cal_save_bad);

  printf("17. A band's own calibration is used before the wide one (asked in pull request 37)\n");
  { int wide = dt_select_band(4);                  // 30m, with only the wide HF calibration saved above
    expect("30m uses the wide HF calibration when it has none of its own", wide >= 0 && slots[wide]._cal_frequency1 - slots[wide]._cal_frequency0 > 20000000U);
    dt_band = 4; dt_go(V_CAL_SETUP, 0); dt_build_model();
    dt_go(V_CAL_SETUP, M.n_items - 1); dt_select();  // "This band only"
    attached = PART_OPEN; push(); attached = PART_SHORT; push(); attached = PART_LOAD; push();
    int own = dt_select_band(4);
    expect("after This band only, 30m uses its own calibration", own >= 0 && own != wide && slots[own]._cal_frequency1 - slots[own]._cal_frequency0 < 1000000U);
    expect("the wide calibration is still there", slot_used[wide] && slots[wide]._cal_frequency1 - slots[wide]._cal_frequency0 > 20000000U);
    int other = dt_select_band(5);
    expect("20m still uses the wide one", other == wide); }

  printf("18. Stock screens (touch calibration, touch test, firmware update, message box): landscape and back\n");
  { U.active = true; U.dirty = false; rotation = DT_ROT_PORTRAIT;
    dt_ui_landscape(true);
    expect("turned to landscape", rotation != DT_ROT_PORTRAIT && rotation != DT_ROT_PORTRAIT_ALT);
    dt_ui_landscape(false);
    expect("back to portrait, full redraw asked", rotation == DT_ROT_PORTRAIT && U.dirty);
    U.dirty = false; dt_ui_redraw();
    expect("after the message box a full redraw is asked, still portrait", U.dirty && rotation == DT_ROT_PORTRAIT);
    U.active = false; U.dirty = false; rotation = 0;
    dt_ui_landscape(true); dt_ui_landscape(false);
    expect("the classic screens are left alone", rotation == 0 && !U.dirty);
    U.active = true; }
  printf("19. The way out is the far right key on every screen: MENU goes to the main menu, BACK one step back (issue 100)\n");
  {
#define WAYOUT(what, setup, label, ok) do { setup; loop_once(); dt_build_model(); \
      expect(what ": the far right key is " label, M.keys[0] && !strcmp(M.keys[0], label) && dt_key_at(&M, DT_W - 2) == 0); \
      keyl(label); expect(what ": " label " leads to " #ok, (ok)); } while (0)
    dt_band = 5; dt_select_band(5); U.multi_busy = 0; U.cab_busy = 0; U.cx_busy = 0; U.cal_busy = 0;
    WAYOUT("Main menu",                dt_go(V_MENU, 0),                              "BACK",   U.view == V_CHECK);
    WAYOUT("Advanced",                 dt_go(V_ADV, 0),                               "MENU",   U.view == V_MENU && U.sel == M_ADV);
    WAYOUT("Antenna Check",            dt_go(V_CHECK, 0),                             "MENU",   U.view == V_MENU && U.sel == M_CHECK);
    WAYOUT("Multi-band Scan",          dt_go(V_MULTI, 0),                             "MENU",   U.view == V_MENU && U.sel == M_MULTI);
    WAYOUT("Band groups, band in use", dt_go(V_GROUPS, 0),                            "BACK",   U.view == V_CHECK);
    WAYOUT("Band groups, no band yet", (dt_band = -1, dt_go(V_GROUPS, 0)),            "MENU",   U.view == V_MENU);
    dt_band = 5; dt_select_band(5);
    WAYOUT("Band list",                dt_go(V_BANDS, 0),                             "BACK",   U.view == V_GROUPS);
    WAYOUT("Calibrate",                dt_go(V_CAL_SETUP, 0),                         "MENU",   U.view == V_MENU && U.sel == M_CAL);
    WAYOUT("Calibration step",         (U.cal_warn = 0, dt_go(V_CAL_STEP, 0)),        "BACK",   U.view == V_CAL_SETUP);
    WAYOUT("Calibrated",               dt_go(V_CAL_DONE, 0),                          "MENU",   U.view == V_MENU);
    WAYOUT("Settings",                 dt_go(V_SETTINGS, 0),                          "MENU",   U.view == V_MENU && U.sel == M_SETTINGS);
    WAYOUT("About",                    dt_go(V_ABOUT, 0),                             "BACK",   U.view == V_SETTINGS);
    WAYOUT("Saved Results",            dt_go(V_SAVED, 0),                             "MENU",   U.view == V_MENU && U.sel == M_SAVED);
    WAYOUT("Tune Mode",                dt_tune_open(),                                "MENU",   U.view == V_MENU && U.sel == M_TUNE);
    WAYOUT("Frequency keypad",         (dt_tune_open(), dt_kp_open()),                "BACK",   U.view == V_TUNE);
    WAYOUT("Target keypad",            (dt_go(V_CHECK, 0), dt_kp_open_target()),      "BACK",   U.view == V_CHECK);
    WAYOUT("Chart from the main menu", (U.chart_adv = 0, dt_go(V_CHART, 0)),          "MENU",   U.view == V_MENU && U.sel == M_SWR);
    WAYOUT("Chart from Advanced",      (U.chart_adv = 1, U.chart = DT_CHART_SMITH, dt_go(V_CHART, 0)), "BACK", U.view == V_ADV && U.sel == A_SMITH);
    U.chart_adv = 0; U.chart = DT_CHART_SWR;
    WAYOUT("Cable Check",              dt_go(V_CABLE, 0),                             "MENU",   U.view == V_MENU && U.sel == M_CABLE);
    WAYOUT("Cable Check, coax list",   (dt_go(V_CABLE, 0), dt_coax_open()),           "CANCEL", U.view == V_CABLE && !U.cab_pick);
    WAYOUT("Cable Check, custom VF",   (dt_go(V_CABLE, 0), dt_coax_open(), dt_vf_open()), "CANCEL", U.view == V_CABLE && !U.vf_edit);
    WAYOUT("Cable loss table",         dt_go(V_CABLE_TBL, 0),                         "BACK",   U.view == V_CABLE);
    WAYOUT("Coax Test, length step",   (U.cx_step = 0, dt_go(V_COAXT, 0)),            "BACK",   U.view == V_ADV && U.sel == A_COAXT);
    WAYOUT("Coax Test, open step",     (U.cx_step = 1, dt_go(V_COAXT, 0)),            "BACK",   U.view == V_COAXT && U.cx_step == 0);
    WAYOUT("Coax Test, result",        (U.cx_step = 3, dt_go(V_COAXT, 0)),            "BACK",   U.view == V_ADV && U.sel == A_COAXT);
    WAYOUT("Help",                     (dt_go(V_CHECK, 0), dt_help_open()),           "BACK",   U.view == V_CHECK);
#undef WAYOUT
    U.cx_step = 0; dt_go(V_MENU, 0); loop_once();
  }
  printf("Coax Test: which sweep reads the open step (found with issue #113)\n");
  {
    static const double m[] = {0.6, 3, 8, 9.5, 11, 13, 14.9, 15.24, 16.5, 30};
    attached = PART_CABLE; cab_vf = 0.66; cab_k = 0.173; cab_z0 = 50; cab_end = 1; cab_disp = 0;
    for (unsigned i = 0; i < sizeof m / sizeof *m; i++) {
      dt_cable_t c; cab_len = m[i];
      int s = dt_coaxtest_open(&c);
      float got = 299792458.0f * 0.66f * c.delay / 2;
      char name[64]; sprintf(name, "%g m of RG-58, far end open, reads right", m[i]);
      expect(name, s >= 0 && (c.flags & (DT_CABLE_VALID | DT_CABLE_ALIAS | DT_CABLE_SHORT | DT_CABLE_LOADED)) == DT_CABLE_VALID && fabsf(got - (float)m[i]) < 0.02f * (float)m[i] + 0.03f);
    }
    attached = PART_ANTENNA;
  }
  fails += golden_finish(argc, argv);
  printf("\n%s: %d failure(s)\n", fails ? "FAILED" : "ALL PASSED", fails);
  return fails != 0;
#endif
}
