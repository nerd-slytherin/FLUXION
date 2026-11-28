#ifndef FLUXION_ZONE_PID_H
#define FLUXION_ZONE_PID_H

#include <stdint.h>

// =============================================================================
// FLUXION — Discrete-Time Zone-Scheduled PID with Anti-Windup & Lyapunov Check
//
// Thermal plant model:
//   dT/dt = -alpha * (T - T_amb) + beta * O,   O in [0, O_max] (%)
//
// Discrete-time controller at sample k:
//   e_k     = T_sp - T_k
//   delta_k = -(T_k - T_{k-1}) / dt_s   (derivative-on-measurement, no set-point kick)
//   (Kp, Ki, Kd) = getZoneGains(zone, ...)
//   O_raw   = Kp * e_k + Ki * eta_k + Kd * delta_k
//   O_clamp = clamp(O_raw, 0.0, O_max)
//
// Anti-windup:
//   1. Integration separation: Ki = 0 in HEATING, BRAKING, COOLING, FAULT.
//   2. Zone-transition integral reset: eta = 0 whenever control zone changes.
//   3. Conditional integration + clamping in TRACKING: integration is inhibited
//      whenever O_candidate exceeds [0, O_max] and e_k drives output deeper into
//      saturation, and |eta| is bounded by O_max / Ki.
// =============================================================================

enum ControlZone : uint8_t {
  ZONE_HEATING  = 0,  // Large positive error: high Kp, Ki = 0 (maximise ramp rate)
  ZONE_TRACKING = 1,  // Small error band: full PID with conditional-integration anti-windup
  ZONE_BRAKING  = 2,  // Approaching set-point rapidly or overshooting: Ki = 0, strong Kd
  ZONE_COOLING  = 3,  // Profile cooling / idle / done: heater OFF (O = 0)
  ZONE_FAULT    = 4   // Thermocouple open/short/glitch or over-temp: heater forced OFF (O = 0)
};

struct PIDGains {
  double Kp;
  double Ki;
  double Kd;
};

struct PlantModel {
  double L_s;    // Dead time L (s)
  double T_s;    // Thermal time constant T (s)
  double K_pl;   // Plant DC gain K_pl = dT_ss / du (degC per unit duty u in [0,1])
  double alpha;  // Cooling coefficient alpha = 1 / T (1/s)
  double beta;   // Heater gain beta = alpha * K_pl / O_max (degC / (s * %))
  bool   valid;
};

struct LyapunovResult {
  double denom;             // 1 + beta * Kd
  double A;                 // (alpha + beta * Kp) / (1 + beta * Kd)
  double C;                 // (beta * Ki) / (1 + beta * Kd)
  double omega_n;           // sqrt(C)
  double zeta;              // A / (2 * sqrt(C))
  double overdampedMargin;  // A^2 - 4*C (>= 0 implies overshoot-free tracking)
  bool   theorem1Valid;     // 1 + beta*Kd > 0, A > 0, and (C > 0 when Ki > 0)
  bool   isOverdamped;      // A^2 >= 4*C
};

struct ZonePIDConfig {
  double oMaxPct;              // Default 100.0 %
  double heatEnterErrC;        // Re-enter HEATING if e_k > 18.0 C (hysteresis)
  double heatExitErrC;         // Exit HEATING to TRACKING when e_k <= 14.0 C
  double brakeOvershootC;      // Enter BRAKING if e_k < -1.5 C (overshoot)
  double brakeApproachErrC;    // Enter BRAKING if 0 <= e_k <= 6.0 C and dT/dt >= brakeRateThresh
  double brakeRateThreshCs;    // Fast approach rate threshold (degC/s), e.g. 0.60 C/s
  double brakeExitOvershootC;  // Exit BRAKING back to TRACKING when e_k >= -0.8 C and rate < 0.35
  double brakeExitRateCs;      // Exit rate threshold (degC/s), e.g. 0.35 C/s
};

struct ZonePIDStep {
  double         e_k;
  double         eta;
  double         delta_k;
  ControlZone    zone;
  bool           zoneChanged;
  bool           integralReset;
  PIDGains       gains;
  double         O_raw;
  double         O_clamped;
  unsigned long  t_on_ms;
  bool           windupActive;  // True when conditional integration / clamping suppressed eta growth
  bool           saturated;     // True when O_raw != O_clamped
  LyapunovResult lyapunov;
};

class ZonePIDController {
public:
  explicit ZonePIDController(const ZonePIDConfig& cfg = defaultConfig());

  static ZonePIDConfig defaultConfig();
  static PlantModel    defaultPlantModel();
  static const char*   zoneName(ControlZone z);

  void reset(double initialTempC, ControlZone initialZone = ZONE_COOLING);
  void resetIntegral();

  void setPlantModel(const PlantModel& model);
  const PlantModel& getPlantModel() const { return plant_; }

  // Execute one discrete-time control step.
  ZonePIDStep step(double T_k,
                   double T_sp,
                   double dt_s,
                   bool allowHeating,
                   bool faultActive,
                   uint8_t modeId,
                   unsigned long t_cycle_ms,
                   unsigned long halfCycleMs,
                   double aiBiasPct = 0.0);

  // Zone classification and gain schedule
  ControlZone classifyZone(double e_k,
                           double dTdt,
                           bool allowHeating,
                           bool faultActive) const;

  static PIDGains getZoneGains(ControlZone zone,
                               uint8_t modeId,
                               double T_k,
                               double T_sp);

  // Time-Proportional Control window conversion:
  // t_on = (t_cycle * Output) / 100, aligned to 50 Hz mains half-cycles (10 ms).
  static unsigned long computeTpcOnTimeMs(double outputPct,
                                            unsigned long t_cycle_ms,
                                            unsigned long halfCycleMs);

  // Lyapunov stability verification (Theorem 1 & Remark 1: A > 0, C > 0, A^2 >= 4C)
  static LyapunovResult checkLyapunovStability(const PlantModel& plant,
                                               const PIDGains& gains);

  // Plant identification & Ziegler-Nichols helper from open-loop step test (Section 4.7)
  static PlantModel identifyPlantFromStep(double L_s,
                                          double T_s,
                                          double dT_ss,
                                          double du,
                                          double oMaxPct = 100.0);

  // Compute process-normalized ZN starting gains in % output units:
  // K_proc = K_pl / O_max, Kp = 1.2*T / (K_proc*L), Ki = Kp / (2*L), Kd = 0.5*L*Kp
  static PIDGains computeZieglerNicholsGains(const PlantModel& plant, double oMaxPct = 100.0);

  ControlZone currentZone() const { return currentZone_; }
  double      currentEta()  const { return eta_; }
  uint32_t    zoneTransitionCount() const { return zoneTransitions_; }

private:
  ZonePIDConfig cfg_;
  PlantModel    plant_;
  ControlZone   currentZone_;
  double        lastTempC_;
  double        eta_;
  bool          hasLastTemp_;
  uint32_t      zoneTransitions_;
};

// =============================================================================
// Online Open-Loop Step-Test Identifier (5-sample smoothed slope)
// =============================================================================
class StepTestIdentifier {
public:
  StepTestIdentifier();

  void start(double initialTempC, double dutyPct, double oMaxPct = 100.0);
  void addSample(double elapsedS, double tempC);
  PlantModel finishAndIdentify(double fallbackSteadyRiseC = -1.0) const;

  bool   isActive()     const { return active_; }
  void   stop()               { active_ = false; }
  double dutyPct()      const { return dutyPct_; }
  double startTempC()   const { return T0_; }
  double latestTempC()  const { return latestTemp_; }
  double maxSlopeCs()   const { return maxSlope_; }
  int    sampleCount()  const { return sampleCount_; }

private:
  static const int SLOPE_WIN = 5;
  bool   active_;
  double T0_;
  double latestTemp_;
  double dutyPct_;
  double oMaxPct_;
  double ringT_[SLOPE_WIN];
  double ringTime_[SLOPE_WIN];
  int    sampleCount_;
  double maxSlope_;
  double tInfl_;
  double TInfl_;
};

#endif // FLUXION_ZONE_PID_H
