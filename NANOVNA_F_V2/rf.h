/*
 * DipStick for NanoVNA-F V2: signal source, receiver switching and sampling.
 * Written from scratch for this board. GPL v3 or later, like DipStick.
 */
#pragma once
#include <stdint.h>

typedef struct { float re, im; } cf_t;
typedef struct {
  cf_t ref, dut, aux;      /* receiver reading on the reference path, the test port, the internal standard */
  int lo, hi;              /* smallest and largest raw sample seen on the reference reading */
  int ok;                  /* 0 if the sampler did not deliver data */
} rf_meas_t;

#define RF_SI5351_FOUND 1
#define RF_ADC_RUNNING  2
int  rf_init(void);                       /* returns RF_* flags */
void rf_set_freq(uint32_t hz);            /* 50 kHz .. 3 GHz; waits for the source to settle */
void rf_measure(rf_meas_t *m, uint32_t nsamp);   /* nsamp is a multiple of 10 (1500 = 1 ms; Rev.C 750) */
int  rf_measure_s11(cf_t *g, uint32_t nsamp);    /* raw reflection (test port / reference); 0 if no data */
float rf_level_db(const cf_t *z, uint32_t nsamp);   /* signal level, dB below full scale */
#ifndef DT_FV3
/* PORT 2 (transmission). Path 0 ("A") switches the receiver to PORT 2 with the bridge set as for
   the test port, as the stock firmware was seen to do on a Rev.D unit. Paths 1 and 2 keep the
   receiver on PORT 2 but set the bridge as for its reference or its internal standard: only so
   that Settings > Port 2 test can try them on a unit where A turns out not to work. */
#define RF_P2_PATHS 3
void rf_set_p2_path(int k);
int  rf_measure_s21(cf_t *g, uint32_t nsamp);    /* raw transmission (PORT 2 / reference); 0 if no data, 2 if PORT 2 clipped */
int  rf_measure_both(cf_t *g, cf_t *t, uint32_t nsamp);   /* raw S11 into g and S21 into t from one reference reading; as rf_measure_s21 */
/* Levels, dB below full scale: reference, PORT 1 (bridge), PORT 2 by each path, and which of them clipped */
void rf_probe(float *db, uint8_t *clip, uint32_t nsamp);
#endif
#ifdef DT_FV3
int  rf_v3_lmx(void);                     /* 1: LMX2572-type synthesizers, 0: MAX2870-type (known after rf_init) */
#endif
