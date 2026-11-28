#include "ZonePID.h"
#include <math.h>

static inline double clampDouble(double val, double lo, double hi) {
  if (val < lo) return lo;
  if (val > hi) return hi;
  return val;
}

ZonePIDConfig ZonePIDController::defaultConfig() {
  ZonePIDConfig cfg;
  cfg.oMaxPct             = 100.0;
  cfg.heatEnterErrC       = 12.0;
  cfg.heatExitErrC        = 8.0;
  cfg.brakeOvershootC     = 1.5;
  cfg.brakeApproachErrC   = 5.0;
  cfg.brakeRateThreshCs   = 0.70;
  cfg.brakeExitOvershootC = 0.8;
  cfg.brakeExitRateCs     = 0.35;
  return cfg;
}

PlantModel ZonePIDController::defaultPlantModel() {
  // Baseline lumped-parameter estimate for a 20 L, 1280 W, 230 V AC toaster oven
  // before hardware step-test calibration: L = 10 s, T = 140 s, K_pl = 320 C
  // (max ramp ~2.3 C/s <= 3 C/s limit; 245 C steady duty ~69%).
  return identifyPlantFromStep(10.0, 140.0, 160.0, 0.50, 100.0);
}

const char* ZonePIDController::zoneName(ControlZone z) {
  switch (z) {
    case ZONE_HEATING:  return "HEATING";
    case ZONE_TRACKING: return "TRACKING";
    case ZONE_BRAKING:  return "BRAKING";
    case ZONE_COOLING:  return "COOLING";
    case ZONE_FAULT:    return "FAULT";
    default:            return "UNKNOWN";
  }
}

ZonePIDController::ZonePIDController(const ZonePIDConfig& cfg)
    : cfg_(cfg),
      plant_(defaultPlantModel()),
      currentZone_(ZONE_COOLING),
      lastTempC_(25.0),
      eta_(0.0),
      hasLastTemp_(false),
      zoneTransitions_(0) {}

void ZonePIDController::reset(double initialTempC, ControlZone initialZone) {
  lastTempC_       = initialTempC;
  hasLastTemp_     = true;
  eta_             = 0.0;
  currentZone_     = initialZone;
  zoneTransitions_ = 0;
}

void ZonePIDController::resetIntegral() {
  eta_ = 0.0;
}

void ZonePIDController::setPlantModel(const PlantModel& model) {
  plant_ = model;
}

ControlZone ZonePIDController::classifyZone(double e_k,
                                            double dTdt,
                                            bool allowHeating,
                                            bool faultActive) const {
  if (faultActive) return ZONE_FAULT;
  if (!allowHeating) return ZONE_COOLING;

  // Hysteresis-protected zone transitions to prevent gain chatter near boundaries
  if (currentZone_ == ZONE_HEATING) {
    if (e_k > cfg_.heatExitErrC) return ZONE_HEATING;
  } else {
    if (e_k > cfg_.heatEnterErrC) return ZONE_HEATING;
  }

  // Braking zone: overshooting or rapidly approaching set-point
  if (e_k < -cfg_.brakeOvershootC) return ZONE_BRAKING;
  if (e_k >= 0.0 && e_k <= cfg_.brakeApproachErrC && dTdt >= cfg_.brakeRateThreshCs) {
    return ZONE_BRAKING;
  }
  if (currentZone_ == ZONE_BRAKING) {
    if (e_k < -cfg_.brakeExitOvershootC || dTdt >= cfg_.brakeExitRateCs) {
      return ZONE_BRAKING;
    }
  }

  return ZONE_TRACKING;
}

PIDGains ZonePIDController::getZoneGains(ControlZone zone,
                                         uint8_t modeId,
                                         double T_k,
                                         double T_sp) {
  // All gains are expressed in % controller output [0, 100%],
  // tuned to satisfy Theorem 1 (Kp > 0, Ki > 0 in TRACKING, Kd >= 0)
  // and overdamped condition A^2 >= 4C on the 1280 W oven plant.
  if (zone == ZONE_FAULT || zone == ZONE_COOLING) {
    return { 0.0, 0.0, 0.0 };
  }

  // Low-temp Bismuth profile uses gentler gains to protect lower-melting alloys
  const bool lowTempMode = (modeId == 3);

  if (zone == ZONE_HEATING) {
    // Pure P/PD high-ramp zone: Ki MUST be 0 to prevent integral wind-up during saturation
    if (lowTempMode) {
      return (T_k < 90.0) ? PIDGains{ 8.0, 0.0, 4.0 } : PIDGains{ 9.5, 0.0, 5.0 };
    }
    if (T_k < 100.0) return { 12.0, 0.0, 4.0 };
    if (T_sp > 200.0) return { 14.0, 0.0, 5.0 };
    return { 11.0, 0.0, 5.0 };
  }

  if (zone == ZONE_BRAKING) {
    // Braking zone: Ki = 0 (Section 4.6), elevated derivative action suppresses overshoot
    if (lowTempMode) return { 3.5, 0.0, 22.0 };
    if (T_sp > 200.0) return { 4.5, 0.0, 38.0 };
    return { 4.0, 0.0, 30.0 };
  }

  // ZONE_TRACKING: Full PID with conditional-integration anti-windup
  // Verified overdamped (A^2 >= 4C) for nominal 1280 W oven parameters
  if (lowTempMode) {
    return { 6.5, 0.090, 14.0 };
  }
  if (T_sp > 200.0) {
    return { 9.0, 0.140, 18.0 };
  }
  return { 7.8, 0.115, 16.0 };
}

unsigned long ZonePIDController::computeTpcOnTimeMs(double outputPct,
                                                      unsigned long t_cycle_ms,
                                                      unsigned long halfCycleMs) {
  if (outputPct <= 0.0 || t_cycle_ms == 0) return 0UL;
  if (outputPct >= 100.0) return t_cycle_ms;

  // Eq. (1): t_on = (t_cycle * Output) / 100
  double rawMs = ((double)t_cycle_ms * outputPct) / 100.0;
  if (halfCycleMs > 0) {
    // Align ON-time to integer number of 50 Hz mains half-cycles (10 ms)
    double halfCycles = floor((rawMs / (double)halfCycleMs) + 0.5);
    rawMs = halfCycles * (double)halfCycleMs;
  }
  if (rawMs < 0.0) return 0UL;
  if (rawMs > (double)t_cycle_ms) return t_cycle_ms;
  return (unsigned long)rawMs;
}

LyapunovResult ZonePIDController::checkLyapunovStability(const PlantModel& plant,
                                                         const PIDGains& gains) {
  LyapunovResult res;
  res.denom            = 1.0 + plant.beta * gains.Kd;
  res.A                = 0.0;
  res.C                = 0.0;
  res.omega_n          = 0.0;
  res.zeta             = 0.0;
  res.overdampedMargin = 0.0;
  res.theorem1Valid    = false;
  res.isOverdamped     = false;

  if (plant.beta <= 0.0 || plant.alpha < 0.0 || res.denom <= 0.0) {
    return res;
  }

  res.A = (plant.alpha + plant.beta * gains.Kp) / res.denom;
  res.C = (plant.beta * gains.Ki) / res.denom;

  if (gains.Ki > 0.0) {
    res.omega_n          = (res.C > 0.0) ? sqrt(res.C) : 0.0;
    res.zeta             = (res.C > 0.0) ? (res.A / (2.0 * res.omega_n)) : 0.0;
    res.overdampedMargin = (res.A * res.A) - (4.0 * res.C);
    res.theorem1Valid    = (gains.Kp > 0.0 && gains.Ki > 0.0 && res.A > 0.0 && res.C > 0.0);
    res.isOverdamped     = (res.overdampedMargin >= 0.0);
  } else {
    // HEATING / BRAKING (Ki = 0 -> C = 0): Section 4.6 bounded error stability
    res.omega_n          = 0.0;
    res.zeta             = 99.9;
    res.overdampedMargin = res.A * res.A;
    res.theorem1Valid    = (gains.Kp > 0.0 && res.A > 0.0);
    res.isOverdamped     = true;
  }
  return res;
}

PlantModel ZonePIDController::identifyPlantFromStep(double L_s,
                                                    double T_s,
                                                    double dT_ss,
                                                    double du,
                                                    double oMaxPct) {
  PlantModel m;
  m.L_s   = (L_s > 0.1) ? L_s : 0.1;
  m.T_s   = (T_s > 0.1) ? T_s : 0.1;
  m.valid = (L_s > 0.0 && T_s > 0.0 && dT_ss > 0.0 && du > 0.0 && oMaxPct > 0.0);

  if (!m.valid) {
    m.K_pl  = 0.0;
    m.alpha = 0.0;
    m.beta  = 0.0;
    return m;
  }

  // Section 4.7:
  // K_pl  = delta_theta_ss / delta_u
  // alpha = 1 / T
  // beta  = alpha * K_pl / O_max
  m.K_pl  = dT_ss / du;
  m.alpha = 1.0 / m.T_s;
  m.beta  = (m.alpha * m.K_pl) / oMaxPct;
  return m;
}

PIDGains ZonePIDController::computeZieglerNicholsGains(const PlantModel& plant,
                                                       double oMaxPct) {
  if (!plant.valid || plant.L_s <= 0.0 || plant.K_pl <= 0.0 || oMaxPct <= 0.0) {
    return { 0.0, 0.0, 0.0 };
  }
  // Process gain in degC/% = K_pl / O_max
  const double kProc = plant.K_pl / oMaxPct;
  const double kp = (1.2 * plant.T_s) / (kProc * plant.L_s);
  const double ki = kp / (2.0 * plant.L_s);
  const double kd = 0.5 * plant.L_s * kp;
  return { kp, ki, kd };
}

ZonePIDStep ZonePIDController::step(double T_k,
                                    double T_sp,
                                    double dt_s,
                                    bool allowHeating,
                                    bool faultActive,
                                    uint8_t modeId,
                                    unsigned long t_cycle_ms,
                                    unsigned long halfCycleMs,
                                    double aiBiasPct) {
  ZonePIDStep out;
  if (dt_s <= 0.0) dt_s = 1.0;

  if (!hasLastTemp_) {
    lastTempC_   = T_k;
    hasLastTemp_ = true;
  }

  // Eq. (5) & Eq. (7): error and derivative-on-measurement (no derivative kick)
  const double e_k     = T_sp - T_k;
  const double delta_k = -(T_k - lastTempC_) / dt_s;
  const double dTdt    = -delta_k;
  lastTempC_           = T_k;

  // Classify zone and detect zone transitions
  const ControlZone nextZone = classifyZone(e_k, dTdt, allowHeating, faultActive);
  const bool zoneChanged     = (nextZone != currentZone_);
  bool integralReset         = false;

  if (zoneChanged) {
    // Section 4.2 & 4.6: Reset integral state upon zone transitions so stale
    // integral history never carries from one zone into the next.
    eta_         = 0.0;
    currentZone_ = nextZone;
    zoneTransitions_++;
    integralReset = true;
  }

  const PIDGains gains = getZoneGains(currentZone_, modeId, T_k, T_sp);

  // FAULT or COOLING: force heater strictly OFF (0%)
  if (currentZone_ == ZONE_FAULT || currentZone_ == ZONE_COOLING) {
    eta_              = 0.0;
    out.e_k           = e_k;
    out.eta           = 0.0;
    out.delta_k       = delta_k;
    out.zone          = currentZone_;
    out.zoneChanged   = zoneChanged;
    out.integralReset = integralReset;
    out.gains         = gains;
    out.O_raw         = 0.0;
    out.O_clamped     = 0.0;
    out.t_on_ms       = 0UL;
    out.windupActive  = false;
    out.saturated     = false;
    out.lyapunov      = checkLyapunovStability(plant_, gains);
    return out;
  }

  const double pTerm = gains.Kp * e_k;
  const double dTerm = gains.Kd * delta_k;
  bool windupActive  = false;

  if (gains.Ki <= 0.0) {
    // Integration separation (HEATING / BRAKING): keep eta = 0
    eta_ = 0.0;
  } else {
    // TRACKING zone: Conditional integration + clamping anti-windup
    const double etaMax  = cfg_.oMaxPct / gains.Ki;
    const double etaCand = eta_ + (e_k * dt_s);
    const double oCand   = pTerm + (gains.Ki * etaCand) + dTerm + aiBiasPct;

    const bool upperWindup = (oCand > cfg_.oMaxPct) && (e_k > 0.0);
    const bool lowerWindup = (oCand < 0.0)          && (e_k < 0.0);

    if (upperWindup || lowerWindup) {
      // Inhibit integration that drives saturated actuator further into saturation
      eta_         = clampDouble(eta_, -etaMax, etaMax);
      windupActive = true;
    } else if (fabs(etaCand) > etaMax) {
      // Defense-in-depth integral ceiling
      eta_         = clampDouble(etaCand, -etaMax, etaMax);
      windupActive = true;
    } else {
      eta_ = etaCand;
    }
  }

  const double oRaw     = pTerm + (gains.Ki * eta_) + dTerm + aiBiasPct;
  const double oClamped = clampDouble(oRaw, 0.0, cfg_.oMaxPct);
  const bool saturated  = (fabs(oRaw - oClamped) > 1e-6);

  out.e_k           = e_k;
  out.eta           = eta_;
  out.delta_k       = delta_k;
  out.zone          = currentZone_;
  out.zoneChanged   = zoneChanged;
  out.integralReset = integralReset;
  out.gains         = gains;
  out.O_raw         = oRaw;
  out.O_clamped     = oClamped;
  out.t_on_ms       = computeTpcOnTimeMs(oClamped, t_cycle_ms, halfCycleMs);
  out.windupActive  = windupActive;
  out.saturated     = saturated;
  out.lyapunov      = checkLyapunovStability(plant_, gains);
  return out;
}

// =============================================================================
// StepTestIdentifier Implementation
// =============================================================================
StepTestIdentifier::StepTestIdentifier()
    : active_(false),
      T0_(25.0),
      latestTemp_(25.0),
      dutyPct_(50.0),
      oMaxPct_(100.0),
      sampleCount_(0),
      maxSlope_(0.0),
      tInfl_(0.0),
      TInfl_(25.0) {
  for (int i = 0; i < SLOPE_WIN; i++) {
    ringT_[i]    = 0.0;
    ringTime_[i] = 0.0;
  }
}

void StepTestIdentifier::start(double initialTempC, double dutyPct, double oMaxPct) {
  active_      = true;
  T0_          = initialTempC;
  latestTemp_  = initialTempC;
  dutyPct_     = dutyPct;
  oMaxPct_     = oMaxPct;
  sampleCount_ = 0;
  maxSlope_    = 0.0;
  tInfl_       = 0.0;
  TInfl_       = initialTempC;
  addSample(0.0, initialTempC);
}

void StepTestIdentifier::addSample(double elapsedS, double tempC) {
  if (!active_) return;
  latestTemp_ = tempC;

  const int idx   = sampleCount_ % SLOPE_WIN;
  ringT_[idx]     = tempC;
  ringTime_[idx]  = elapsedS;
  sampleCount_++;

  if (sampleCount_ >= SLOPE_WIN) {
    const int oldIdx = sampleCount_ % SLOPE_WIN;  // oldest element in 5-sample window
    const double dt  = elapsedS - ringTime_[oldIdx];
    if (dt > 0.5) {
      const double slope = (tempC - ringT_[oldIdx]) / dt;
      if (slope > maxSlope_) {
        maxSlope_ = slope;
        tInfl_    = 0.5 * (elapsedS + ringTime_[oldIdx]);
        TInfl_    = 0.5 * (tempC + ringT_[oldIdx]);
      }
    }
  }
}

PlantModel StepTestIdentifier::finishAndIdentify(double fallbackSteadyRiseC) const {
  const double du   = dutyPct_ / oMaxPct_;
  const double dTss = (fallbackSteadyRiseC > 0.0) ? fallbackSteadyRiseC : (latestTemp_ - T0_);

  if (maxSlope_ <= 1e-4 || dTss <= 1.0 || du <= 0.0) {
    PlantModel invalid = { 0.0, 0.0, 0.0, 0.0, 0.0, false };
    return invalid;
  }

  // Tangent-at-inflection method (Ziegler-Nichols open-loop reaction curve)
  double L = tInfl_ - ((TInfl_ - T0_) / maxSlope_);
  if (L < 1.0) L = 1.0;

  double T = dTss / maxSlope_;
  if (T < 5.0) T = 5.0;

  return ZonePIDController::identifyPlantFromStep(L, T, dTss, du, oMaxPct_);
}
