#ifndef EID_H
#define EID_H

#include <math.h>
#include <stdbool.h>

extern const float EID_M;
extern const float EID_L;
extern const float EID_J;
extern const float EID_G;
extern const float EID_K2;
extern const float EID_K3;

extern const float K0;
extern const float K1;
extern const float INER;
extern const float L1;
extern const float L2;

extern const float BP_B0;
extern const float BP_B2;
extern const float BP_A1;
extern const float BP_A2;

extern const float KA;
extern const float F_HZ;
extern const float KP;
extern const float EID_PI;
extern const float EID_DELAY_S;

typedef struct {
  float Ts;
  float xh0;
  float xh1;
  float d_raw;
  float s0;
  float s1;
  float d_band;
  float amp;
  float phi;
  float d_ahead;
  int   cnt;
  float tau;
  float tau_prev;
  float tau_final;
} EID;

bool eid_input_ok(float th, float w);
float eid_feedforward_uf(float th);
void eid_observer_reset(EID *e, float ts);
void eid_observer(EID *e, float w, float uf);
float eid_disturbance_raw(const EID *e, float w);
float eid_bandpass(EID *e, float x);
float eid_amplitude(EID *e, float d);
float eid_phase(EID *e, float d);
float eid_ahead(const EID *e);
float eid_control(EID *e, float uf, float d_band);
float eid_limit(EID *e, float tau);

#endif