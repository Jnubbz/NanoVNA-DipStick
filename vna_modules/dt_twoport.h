/*
 * Two-port tests (PORT 1 to PORT 2): what a port supplies to dt_ui.c.
 * Built only where DT_2PORT is defined (the NanoVNA-F V2: NANOVNA_F_V2/dipstick.c;
 * the PC simulator: tools/sim/dt_sim.c).
 *
 * Every two-port screen uses one fixed grid of TP_N frequencies, evenly spaced on a
 * log scale from TP_F0 to TP_F1. So one "set-up" of the user's leads (THRU with the
 * ports joined, then FLOOR with the leads apart) serves Choke Check, Loss / Gain and
 * Filter Check alike, and is kept through power-off.
 *
 * While a two-port screen is open the port sweeps grid points [i0, i1] over and over
 * instead of the S11 sweep, and leaves the corrected S21 of point i in measured[1][i]
 * (real, imaginary), averaged over the last few passes (a part changed starts it over).
 * A finished pass is reported like a finished S11 sweep (REDRAW_PLOT).
 *
 * GPL v3 or later, same as NanoVNA-D.
 */
#pragma once

#define TP_N          201
#define TP_F0         500000u          // 0.5 MHz (the AM broadcast band, for BCB filters)
#define TP_F1         1000000000u      // 1 GHz (33cm / LoRa 915)
#define TP_PROBE_HZ   10000000u        // Settings > Port 2 test measures here
#define TP_P2_PATHS   3                // ways to switch the receiver to PORT 2 (A is the one seen in the stock firmware)

#define TP_HAVE_THRU  0x01             // the ports were joined and measured: readings are corrected
#define TP_HAVE_FLOOR 0x02             // the leads were measured apart too: leakage removed, setup limit known

enum { TP_OK = 0, TP_ERR_NODATA, TP_WARN_NOSEP, TP_WARN_CLIP };

#include <math.h>
// ln(TP_F1 / TP_F0) / (TP_N - 1): the log step between grid points
static float tp_lnstep(void) { static float k; if (!(k > 0)) k = logf((float)TP_F1 / (float)TP_F0) / (TP_N - 1); return k; }
// Frequency of grid point i
static freq_t tp_freq(int i) {
  if (i <= 0) return TP_F0;
  if (i >= TP_N - 1) return TP_F1;
  return (freq_t)((float)TP_F0 * expf((float)i * tp_lnstep()) + 0.5f);
}
// Grid position of f, as a fraction (0 .. TP_N - 1)
static float tp_pos(freq_t f) {
  if (f <= TP_F0) return 0;
  if (f >= TP_F1) return TP_N - 1;
  return logf((float)f / (float)TP_F0) / tp_lnstep();
}
// Nearest grid point
static int tp_index(freq_t f) { return (int)(tp_pos(f) + 0.5f); }

void   tp_live(int i0, int i1);        // sweep [i0, i1] over and over; i0 < 0: back to the S11 sweeps
void   tp_live_span(freq_t f0, freq_t f1);   // Filter Check zoom: TP_N points evenly from f0 to f1 (the set-up interpolated between grid points)
uint16_t tp_passes(void);              // counts finished two-port passes (and Port 2 test readings): tells them from S11 sweeps
uint8_t tp_flags(void);                // TP_HAVE_*
int    tp_zero(int step);              // 0: THRU (ports joined), 1: FLOOR (leads apart). Measures and keeps it.
                                       // TP_WARN_CLIP: the THRU overloads PORT 2 (kept, but readings near 0 dB are off)
float  tp_floor(int i);                // smallest |S21| that still reads true at point i (0: no FLOOR)
float  tp_sep_db(void);                // how far the FLOOR sits under the THRU, typical (median) dB; 0 = not known
void   tp_live_s11(int on);            // Balun Check: each point also reads S11 (into TP_S11) and S21 gets the enhanced correction
void   tp_probe(int on);               // Settings > Port 2 test: levels at TP_PROBE_HZ instead of sweeps
const float *tp_probe_levels(void);    // dB below full scale: reference, PORT 1, PORT 2 by path A, B, C
const uint8_t *tp_probe_clips(void);   // the same five: 1 = the receiver's converter clipped (too strong)
uint16_t tp_clips(void);               // live points that clipped in the last pass (too strong for PORT 2)
int    tp_p2_path(void);               // 0..TP_P2_PATHS-1
void   tp_set_p2_path(int k);          // kept with the settings
