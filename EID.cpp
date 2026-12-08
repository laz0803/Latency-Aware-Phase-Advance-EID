#include "EID.h"

const float EID_M  = 0.43f;
const float EID_L  = 0.18f;
const float EID_J  = 0.01f;
const float EID_G  = 9.8f;
const float EID_K2 = 0.5f;
const float EID_K3 = -1.3f;

const float K0   = 0.0f;
const float K1   = 0.0f;
const float INER = 0.01f;
const float L1   = -101.005f;
const float L2   = 2.0f;

const float BP_B0 = 0.2049f;
const float BP_B2 = -0.2049f;
const float BP_A1 = -1.4785f;
const float BP_A2 = 0.5902f;

const float KA          = 2.0f;
const float F_HZ        = 6.0f;
const float KP          = 1.0f;
const float EID_PI      = 3.14159265f;
const float EID_DELAY_S = 0.03f;

bool eid_input_ok(float th, float w) {
  if (!isfinite(th) || !isfinite(w)) return false;
  if (fabsf(th) > 2.0f) return false;
  if (fabsf(w) > 40.0f) return false;
  return true;
}

float eid_feedforward_uf(float th) {
  float gravity_term = (0.5f * EID_M * EID_G * EID_L / EID_J) * cosf(th);
  float wrist_term   = (EID_K2 / EID_J) * (expf(EID_K3 * th) - 1.0f);
  return gravity_term + wrist_term;
}

void eid_observer_reset(EID *e, float ts) {
  e->Ts        = ts;
  e->xh0       = 0.0f;
  e->xh1       = 0.0f;
  e->d_raw     = 0.0f;
  e->s0        = 0.0f;
  e->s1        = 0.0f;
  e->d_band    = 0.0f;
  e->amp       = 0.001f;
  e->phi       = 0.0f;
  e->d_ahead   = 0.0f;
  e->cnt       = 0;
  e->tau       = 0.0f;
  e->tau_prev  = 0.0f;
  e->tau_final = 0.0f;
}

void eid_observer(EID *e, float w, float uf) {
  const float dt = e->Ts / 10.0f;

  for (int i = 0; i < 10; i++) {
    float err = w - e->xh1;
    float d0  = e->xh1 + L1 * err;
    float d1  = -(K0 / INER) * e->xh0 - (K1 / INER) * e->xh1 + uf + L2 * err;

    e->xh0 += dt * d0;
    e->xh1 += dt * d1;
  }
}

float eid_disturbance_raw(const EID *e, float w) {
  return INER * L2 * (w - e->xh1);
}

float eid_bandpass(EID *e, float x) {
  float y = BP_B0 * x + e->s0;
  e->s0 = -BP_A1 * y + e->s1;
  e->s1 = BP_B2 * x - BP_A2 * y;
  return y;
}

float eid_amplitude(EID *e, float d) {
  float target = 1.5708f * fabsf(d);
  e->amp += KA * e->Ts * (target - e->amp);
  if (e->amp < 0.001f) e->amp = 0.001f;
  if (e->amp > 1.0f) e->amp = 1.0f;
  return e->amp;
}

float eid_phase(EID *e, float d) {
  float den = fmaxf(fabsf(e->amp), 0.1f);
  e->phi += 2.0f * EID_PI * F_HZ * e->Ts + KP * e->Ts * d * cosf(e->phi) / den;
  if (e->phi > EID_PI) e->phi -= 2.0f * EID_PI;
  if (e->phi < -EID_PI) e->phi += 2.0f * EID_PI;
  return e->phi;
}

float eid_ahead(const EID *e) {
  float shift = 2.0f * EID_PI * F_HZ * EID_DELAY_S;
  return e->amp * sinf(e->phi + shift);
}

float eid_control(EID *e, float uf, float d_band) {
  if (e->amp > 0.01f) {
    if (e->cnt < 100) e->cnt++;
  } else {
    e->cnt = 0;
  }
  float d_cmd = (e->cnt >= 100) ? eid_ahead(e) : d_band;
  return INER * uf - d_cmd;
}

float eid_limit(EID *e, float tau) {
  if (!isfinite(tau)) tau = 0.0f;
  if (tau > 1.5f) tau = 1.5f;
  if (tau < -1.5f) tau = -1.5f;
  float dmax = 100.0f * e->Ts;
  if (tau > e->tau_prev + dmax) tau = e->tau_prev + dmax;
  if (tau < e->tau_prev - dmax) tau = e->tau_prev - dmax;
  e->tau_prev = tau;
  return tau;
}