// =============================================================================
// FLUXION — ESP32 Smart Reflow Oven Firmware (Zone-Scheduled Anti-Windup PID)
// Single-file Arduino sketch aligned with smart-oven/firmware/Reflow_Controller.ino
// Hardware: 20 L, 1280 W, 230 V AC / 50 Hz oven + Type-K TC + MAX31855 + SSR
// Replaces all AI/ML corrections (ai:+NNN) with 3-Layer Anti-Windup Zone-PID,
// 50 Hz TPC windowing, Step-Test identification, and Lyapunov verification.
// =============================================================================

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include "Adafruit_MAX31855.h"
#include "esp_task_wdt.h"
#include <stdlib.h>
#include <math.h>

// ─── Hardware Pinout (identical to smart-oven & Config.h) ─────────────────────
#define LCD_ADDR  0x27
#define LCD_COLS  16
#define LCD_ROWS  2
LiquidCrystal_I2C lcd(LCD_ADDR, LCD_COLS, LCD_ROWS);

#define MAXDO   19
#define MAXCS    5
#define MAXCLK  18
Adafruit_MAX31855 thermocouple(MAXCLK, MAXCS, MAXDO);

#define SSR_PIN   4
#define FAN_PIN  25
#define BTN_START 26
#define BTN_ABORT 27
#define BTN_MODE  14

#define FAN_LEDC_CH    0
#define FAN_LEDC_FREQ  25000
#define FAN_LEDC_BITS  8

// ─── Timing & 50 Hz TPC Constants ────────────────────────────────────────────
const unsigned long MAINS_HALF_CYCLE_MS = 10UL;
const unsigned long T_CYCLE_MS          = 2000UL;
const unsigned long SAMPLE_PERIOD_MS    = 1000UL;
const unsigned long TELEMETRY_PERIOD_MS = 1000UL;
const double        O_MAX_PCT           = 100.0;

// ─── Thermocouple Glitch Filter & Safety Limits ──────────────────────────────
const float GLITCH_ZERO_MAX_C   = 5.0f;
const float GLITCH_RATE_HEAT_C  = 15.0f;
const float GLITCH_RATE_COOL_C  = 35.0f;
const int   GLITCH_MAX_CONSEC   = 3;
const float ABSOLUTE_MAX_TEMP_C = 295.0f;
const float SAFE_COOL_TEMP_C    = 55.0f;

// ─── Reflow Profiles (IPC-7801A) ─────────────────────────────────────────────
const int NUM_POINTS = 6;
const float modeTemps[3][NUM_POINTS] = {
  { 25.0f, 150.0f, 175.0f, 200.0f, 245.0f, 25.0f },  // M1 SAC305
  { 25.0f, 130.0f, 150.0f, 175.0f, 220.0f, 25.0f },  // M2 Sn63Pb37
  { 25.0f, 100.0f, 125.0f, 138.0f, 170.0f, 25.0f }   // M3 Bismuth
};
const int modeSoaks[3][NUM_POINTS] = {
  { 0, 45, 40, 35, 25, 0 },
  { 0, 45, 35, 30, 20, 0 },
  { 0, 40, 30, 35, 20, 0 }
};
const int modeTimeouts[3][NUM_POINTS] = {
  { 60, 360, 240, 240, 360, 900 },
  { 60, 300, 240, 240, 300, 900 },
  { 60, 240, 200, 200, 260, 900 }
};

const char* modeNames[3]    = { "SAC305", "Sn63Pb37", "Bismuth" };
const float modeOverTemp[3] = { 280.0f, 250.0f, 205.0f };
const char* waypointLabel[NUM_POINTS] = { "START", "PREHEAT", "SOAK1", "SOAK2", "REFLOW", "COOLING" };
const char* waypointShort[NUM_POINTS] = { "START  ", "PREHEAT", "SOAK-1 ", "SOAK-2 ", "REFLOW ", "COOLING" };

// ─── Zone-Scheduled Anti-Windup PID Types ────────────────────────────────────
enum ControlZone : uint8_t {
  ZONE_HEATING = 0, ZONE_TRACKING = 1, ZONE_BRAKING = 2, ZONE_COOLING = 3, ZONE_FAULT = 4
};
struct PIDGains { double Kp, Ki, Kd; };
struct PlantModel { double L_s, T_s, K_pl, alpha, beta; bool valid; };
struct LyapunovResult {
  double denom, A, C, omega_n, zeta, overdampedMargin;
  bool theorem1Valid, isOverdamped;
};
struct ZonePIDStep {
  double e_k, eta, delta_k;
  ControlZone zone;
  bool zoneChanged, integralReset, windupActive, saturated;
  PIDGains gains;
  double O_raw, O_clamped;
  unsigned long t_on_ms;
  LyapunovResult lyapunov;
};

static inline double clampD(double v, double lo, double hi) {
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

const char* zoneName(ControlZone z) {
  switch (z) {
    case ZONE_HEATING:  return "HEATING";
    case ZONE_TRACKING: return "TRACKING";
    case ZONE_BRAKING:  return "BRAKING";
    case ZONE_COOLING:  return "COOLING";
    case ZONE_FAULT:    return "FAULT";
    default:            return "UNKNOWN";
  }
}

PlantModel identifyPlantFromStep(double L_s, double T_s, double dT_ss, double du) {
  PlantModel m;
  m.L_s = (L_s > 0.1) ? L_s : 0.1;
  m.T_s = (T_s > 0.1) ? T_s : 0.1;
  m.valid = (L_s > 0.0 && T_s > 0.0 && dT_ss > 0.0 && du > 0.0);
  if (!m.valid) { m.K_pl = m.alpha = m.beta = 0.0; return m; }
  m.K_pl  = dT_ss / du;
  m.alpha = 1.0 / m.T_s;
  m.beta  = (m.alpha * m.K_pl) / O_MAX_PCT;
  return m;
}

LyapunovResult checkLyapunovStability(const PlantModel& p, const PIDGains& g) {
  LyapunovResult r = { 1.0 + p.beta * g.Kd, 0, 0, 0, 0, 0, false, false };
  if (p.beta <= 0.0 || p.alpha < 0.0 || r.denom <= 0.0) return r;
  r.A = (p.alpha + p.beta * g.Kp) / r.denom;
  r.C = (p.beta * g.Ki) / r.denom;
  if (g.Ki > 0.0) {
    r.omega_n          = (r.C > 0.0) ? sqrt(r.C) : 0.0;
    r.zeta             = (r.omega_n > 0.0) ? (r.A / (2.0 * r.omega_n)) : 0.0;
    r.overdampedMargin = (r.A * r.A) - (4.0 * r.C);
    r.theorem1Valid    = (g.Kp > 0.0 && g.Ki > 0.0 && r.A > 0.0 && r.C > 0.0);
    r.isOverdamped     = (r.overdampedMargin >= 0.0);
  } else {
    r.zeta             = 99.9;
    r.overdampedMargin = r.A * r.A;
    r.theorem1Valid    = (g.Kp > 0.0 && r.A > 0.0);
    r.isOverdamped     = true;
  }
  return r;
}

PIDGains getZoneGains(ControlZone zone, uint8_t modeId, double T_k, double T_sp) {
  if (zone == ZONE_FAULT || zone == ZONE_COOLING) return { 0.0, 0.0, 0.0 };
  bool lowTemp = (modeId == 3);
  if (zone == ZONE_HEATING) {
    if (lowTemp) return (T_k < 90.0) ? PIDGains{ 8.0, 0.0, 4.0 } : PIDGains{ 9.5, 0.0, 5.0 };
    if (T_k < 100.0) return { 12.0, 0.0, 4.0 };
    if (T_sp > 200.0) return { 14.0, 0.0, 5.0 };
    return { 11.0, 0.0, 5.0 };
  }
  if (zone == ZONE_BRAKING) {
    if (lowTemp) return { 3.5, 0.0, 22.0 };
    if (T_sp > 200.0) return { 4.5, 0.0, 38.0 };
    return { 4.0, 0.0, 30.0 };
  }
  if (lowTemp) return { 6.5, 0.090, 14.0 };
  if (T_sp > 200.0) return { 9.0, 0.140, 18.0 };
  return { 7.8, 0.115, 16.0 };
}

unsigned long computeTpcOnTimeMs(double outputPct) {
  if (outputPct <= 0.0) return 0UL;
  if (outputPct >= 100.0) return T_CYCLE_MS;
  double rawMs = ((double)T_CYCLE_MS * outputPct) / 100.0;
  rawMs = floor((rawMs / (double)MAINS_HALF_CYCLE_MS) + 0.5) * (double)MAINS_HALF_CYCLE_MS;
  return (unsigned long)clampD(rawMs, 0.0, (double)T_CYCLE_MS);
}

// ─── Controller Runtime State ────────────────────────────────────────────────
PlantModel   plantModel   = identifyPlantFromStep(10.0, 140.0, 160.0, 0.50);
ControlZone  currentZone  = ZONE_COOLING;
double       etaState     = 0.0;
double       lastInputC   = 25.0;
ZonePIDStep  lastStep;

// ─── Cycle & Profile State ───────────────────────────────────────────────────
enum CycleState { IDLE, RAMPING, SOAKING, COOLING_DOWN, DONE, FAULT, STEPTEST };
CycleState cycleState = IDLE;

float   customLiquidus = 183.0f, customPeakTemp = 240.0f;
float   waypointTemp[NUM_POINTS];
int     waypointSoak[NUM_POINTS], waypointTimeout[NUM_POINTS];
uint8_t selectedMode = 1;

bool        pythonProfileLoaded = false;
const float REMOTE_PROFILE_MAX_TEMP = 250.0f;
float       pythonProfileTemp[NUM_POINTS];
int         pythonProfileSoak[NUM_POINTS], pythonProfileTimeout[NUM_POINTS];
char        pythonProfileName[20] = "PYTHON_PCB";

bool  selectingMode = true, idleReady = false, isRunning = false, fanForced = false;
float overTempLimitC = 280.0f, lastValidTemp = 25.0f;
double setpointC = 25.0;
unsigned long tOnMs = 0UL;
int waypointIndex = 0, soakCounter = 0, glitchCounter = 0, totalElapsed = 0;

unsigned long windowStartMs = 0, lastTickMs = 0, lastTelemetryMs = 0, lastLcdMs = 0;
unsigned long waypointStartMs = 0, cycleStartMs = 0;
char lcdLine0[17] = "", lcdLine1[17] = "";

// Step-test ring buffer
bool stepActive = false;
int stepDurationS = 180;
unsigned long stepStartMs = 0;
double stepDutyPct = 50.0, stepT0 = 25.0, stepMaxSlope = 0.0, stepTInfl = 0.0, stepTempInfl = 25.0;
double ringT[5] = {0}, ringTime[5] = {0};
int stepSamples = 0;

// Push buttons
struct Btn { uint8_t pin; bool lastState; bool pressed; unsigned long lastChange, lastPressTime; int clickCount; };
Btn btnStart = {BTN_START, HIGH, false, 0, 0, 0};
Btn btnAbort = {BTN_ABORT, HIGH, false, 0, 0, 0};
Btn btnMode  = {BTN_MODE,  HIGH, false, 0, 0, 0};
bool modeDblClick = false;
#define DEBOUNCE_MS 40
#define DBLCLICK_MS 400

// ─── Helpers ─────────────────────────────────────────────────────────────────
void setSSR(bool on)   { digitalWrite(SSR_PIN, on ? HIGH : LOW); }
void setFan(int speed) { ledcWrite(FAN_LEDC_CH, constrain(speed, 0, 255)); }

void lcdPrint(uint8_t row, const char* text) {
  char padded[17];
  snprintf(padded, 17, "%-16s", text);
  char* cached = (row == 0) ? lcdLine0 : lcdLine1;
  if (strncmp(padded, cached, 16) == 0) return;
  strncpy(cached, padded, 16); cached[16] = '\0';
  lcd.setCursor(0, row); lcd.print(padded);
}

const char* getModeName() {
  if (pythonProfileLoaded) return pythonProfileName;
  if (selectedMode >= 1 && selectedMode <= 3) return modeNames[selectedMode - 1];
  return "Custom";
}

void loadProfile(int m) {
  pythonProfileLoaded = false;
  if (m >= 0 && m < 3) {
    for (int i = 0; i < NUM_POINTS; i++) {
      waypointTemp[i] = modeTemps[m][i];
      waypointSoak[i] = modeSoaks[m][i];
      waypointTimeout[i] = modeTimeouts[m][i];
    }
    overTempLimitC = modeOverTemp[m];
  } else {
    waypointTemp[0] = 25.0f;
    waypointTemp[1] = (customLiquidus > 140.0f) ? (customLiquidus * 0.72f) : 100.0f;
    waypointTemp[2] = (customLiquidus > 155.0f) ? (customLiquidus - 33.0f) : (customLiquidus - 15.0f);
    waypointTemp[3] = customLiquidus;
    waypointTemp[4] = customPeakTemp;
    waypointTemp[5] = 25.0f;
    const int ds[NUM_POINTS]  = { 0, 45, 35, 30, 25, 0 };
    const int dto[NUM_POINTS] = { 60, 360, 240, 240, 360, 900 };
    for (int i = 0; i < NUM_POINTS; i++) { waypointSoak[i] = ds[i]; waypointTimeout[i] = dto[i]; }
    overTempLimitC = min(customPeakTemp + 35.0f, ABSOLUTE_MAX_TEMP_C);
  }
}

void loadPythonProfile() {
  if (!pythonProfileLoaded) return;
  for (int i = 0; i < NUM_POINTS; i++) {
    waypointTemp[i] = pythonProfileTemp[i];
    waypointSoak[i] = pythonProfileSoak[i];
    waypointTimeout[i] = pythonProfileTimeout[i];
  }
  overTempLimitC = min(pythonProfileTemp[4] + 35.0f, ABSOLUTE_MAX_TEMP_C);
  selectedMode   = 4;
  customLiquidus = pythonProfileTemp[3];
  customPeakTemp = pythonProfileTemp[4];
}

bool parseProfileNumber(const String& token, float& value) {
  if (token.length() == 0) return false;
  char* endPtr = nullptr;
  float parsed = strtof(token.c_str(), &endPtr);
  if (endPtr == token.c_str() || *endPtr != '\0' || !isfinite(parsed)) return false;
  value = parsed;
  return true;
}

bool handleProfileCommand(const String& line) {
  String fields[20];
  int fieldCount = 0, start = 0;
  while (start <= (int)line.length() && fieldCount < 20) {
    int comma = line.indexOf(',', start);
    if (comma < 0) { fields[fieldCount++] = line.substring(start); start = (int)line.length() + 1; }
    else           { fields[fieldCount++] = line.substring(start, comma); start = comma + 1; }
  }
  if (fieldCount != 20 || start <= (int)line.length() || !fields[0].equalsIgnoreCase("PROFILE")) {
    Serial.println(F("[PROFILE_ERR] Expected PROFILE,name,18_values"));
    return false;
  }
  String name = fields[1]; name.trim();
  if (name.length() == 0 || name.length() >= sizeof(pythonProfileName)) return false;

  float temps[NUM_POINTS]; int soaks[NUM_POINTS], timeouts[NUM_POINTS];
  for (int i = 0; i < NUM_POINTS; i++) {
    float sv, tov;
    if (!parseProfileNumber(fields[2 + i * 3], temps[i]) ||
        !parseProfileNumber(fields[3 + i * 3], sv) ||
        !parseProfileNumber(fields[4 + i * 3], tov)) return false;
    if (temps[i] < 0 || temps[i] > REMOTE_PROFILE_MAX_TEMP || sv < 0 || sv > 900 || tov < 30 || tov > 1800) return false;
    soaks[i] = (int)sv; timeouts[i] = (int)tov;
  }
  if (isRunning) { Serial.println(F("[PROFILE_ERR] Stop cycle first")); return false; }

  for (int i = 0; i < NUM_POINTS; i++) {
    pythonProfileTemp[i] = temps[i]; pythonProfileSoak[i] = soaks[i]; pythonProfileTimeout[i] = timeouts[i];
  }
  strncpy(pythonProfileName, name.c_str(), sizeof(pythonProfileName) - 1);
  pythonProfileName[sizeof(pythonProfileName) - 1] = '\0';
  pythonProfileLoaded = true;
  loadPythonProfile();
  Serial.print(F("[PROFILE_OK] Loaded ")); Serial.print(pythonProfileName);
  Serial.print(F(" | Peak=")); Serial.print(pythonProfileTemp[4], 1);
  Serial.println(F("C | Heater NOT started"));
  return true;
}

ZonePIDStep runAntiWindupStep(double T_k, double T_sp, double dt_s, bool allowHeating, bool faultActive) {
  double e_k     = T_sp - T_k;
  double delta_k = -(T_k - lastInputC) / dt_s;
  double dTdt    = -delta_k;
  lastInputC     = T_k;

  ControlZone nextZone = ZONE_TRACKING;
  if (faultActive)        nextZone = ZONE_FAULT;
  else if (!allowHeating) nextZone = ZONE_COOLING;
  else if ((currentZone == ZONE_HEATING && e_k > 8.0) || (currentZone != ZONE_HEATING && e_k > 12.0)) nextZone = ZONE_HEATING;
  else if (e_k < -1.5 || (e_k >= 0.0 && e_k <= 5.0 && dTdt >= 0.70)) nextZone = ZONE_BRAKING;
  else if (currentZone == ZONE_BRAKING && (e_k < -0.8 || dTdt >= 0.35)) nextZone = ZONE_BRAKING;

  bool zoneChanged = (nextZone != currentZone);
  bool integralReset = false;
  if (zoneChanged) { etaState = 0.0; currentZone = nextZone; integralReset = true; }

  PIDGains g = getZoneGains(currentZone, selectedMode, T_k, T_sp);
  ZonePIDStep out;
  out.e_k = e_k; out.delta_k = delta_k; out.zone = currentZone;
  out.zoneChanged = zoneChanged; out.integralReset = integralReset; out.gains = g;

  if (currentZone == ZONE_FAULT || currentZone == ZONE_COOLING) {
    etaState = 0.0; out.eta = 0.0; out.O_raw = 0.0; out.O_clamped = 0.0;
    out.t_on_ms = 0UL; out.windupActive = false; out.saturated = false;
    out.lyapunov = checkLyapunovStability(plantModel, g);
    return out;
  }

  double pTerm = g.Kp * e_k, dTerm = g.Kd * delta_k;
  bool windupActive = false;
  if (g.Ki <= 0.0) {
    etaState = 0.0;
  } else {
    double etaMax = O_MAX_PCT / g.Ki;
    double etaCand = etaState + e_k * dt_s;
    double oCand = pTerm + g.Ki * etaCand + dTerm;
    if ((oCand > O_MAX_PCT && e_k > 0.0) || (oCand < 0.0 && e_k < 0.0)) {
      etaState = clampD(etaState, -etaMax, etaMax); windupActive = true;
    } else if (fabs(etaCand) > etaMax) {
      etaState = clampD(etaCand, -etaMax, etaMax); windupActive = true;
    } else {
      etaState = etaCand;
    }
  }
  double oRaw = pTerm + g.Ki * etaState + dTerm;
  double oClamped = clampD(oRaw, 0.0, O_MAX_PCT);
  out.eta = etaState; out.O_raw = oRaw; out.O_clamped = oClamped;
  out.t_on_ms = computeTpcOnTimeMs(oClamped);
  out.windupActive = windupActive; out.saturated = (fabs(oRaw - oClamped) > 1e-6);
  out.lyapunov = checkLyapunovStability(plantModel, g);
  return out;
}

const char* getCanonicalPhase() {
  if (cycleState == IDLE) return "IDLE";
  if (cycleState == DONE) return "DONE";
  if (cycleState == FAULT) return "FAULT";
  if (cycleState == COOLING_DOWN) return "COOL-DOWN";
  if (cycleState == STEPTEST) return "STEPTEST";
  if (waypointIndex <= 1) return "PREHEAT";
  if (waypointIndex <= 3) return "SOAK";
  if (waypointIndex == 4) return (cycleState == SOAKING) ? "DWELL" : "REFLOW";
  return "COOL-DOWN";
}

void logTelemetry(float tempC, const ZonePIDStep& s) {
  Serial.print(F("T_c:"));           Serial.print(tempC, 2);
  Serial.print(F(",T_sp:"));         Serial.print(setpointC, 1);
  Serial.print(F(",zone:"));         Serial.print(zoneName(s.zone));
  Serial.print(F(",Phase:"));        Serial.print(getCanonicalPhase());
  Serial.print(F(",WP:"));           Serial.print(waypointIndex);
  Serial.print(F(",O_raw:"));        Serial.print(s.O_raw, 2);
  Serial.print(F(",O_clamped:"));    Serial.print(s.O_clamped, 2);
  Serial.print(F(",eta:"));          Serial.print(s.eta, 2);
  Serial.print(F(",windupActive:")); Serial.print(s.windupActive ? 1 : 0);
  Serial.print(F(",saturated:"));    Serial.print(s.saturated ? 1 : 0);
  Serial.print(F(",t_on_ms:"));      Serial.print(s.t_on_ms);
  Serial.print(F(",Kp:"));           Serial.print(s.gains.Kp, 2);
  Serial.print(F(",Ki:"));           Serial.print(s.gains.Ki, 4);
  Serial.print(F(",Kd:"));           Serial.print(s.gains.Kd, 1);
  Serial.print(F(",e:"));            Serial.print(s.e_k, 2);
  Serial.print(F(",delta:"));        Serial.print(s.delta_k, 2);
  Serial.print(F(",A:"));            Serial.print(s.lyapunov.A, 4);
  Serial.print(F(",C:"));            Serial.print(s.lyapunov.C, 5);
  Serial.print(F(",lyapOk:"));       Serial.print(s.lyapunov.theorem1Valid ? 1 : 0);
  Serial.print(F(",overdamped:"));   Serial.print(s.lyapunov.isOverdamped ? 1 : 0);
  Serial.print(F(",t:"));            Serial.println(totalElapsed);
}

void printLyapunovReport() {
  const ControlZone zones[3] = { ZONE_HEATING, ZONE_TRACKING, ZONE_BRAKING };
  for (int i = 0; i < 3; i++) {
    PIDGains g = getZoneGains(zones[i], selectedMode, 160.0, 185.0);
    LyapunovResult r = checkLyapunovStability(plantModel, g);
    Serial.print(F("[LYAP] ")); Serial.print(zoneName(zones[i]));
    Serial.print(F(" A="));     Serial.print(r.A, 4);
    Serial.print(F(" C="));     Serial.print(r.C, 5);
    Serial.print(F(" Thm1="));  Serial.print(r.theorem1Valid ? "PASS" : "FAIL");
    Serial.print(F(" A^2>=4C=")); Serial.println(r.isOverdamped ? "PASS" : "WARN");
  }
}

void latchFault(const char* reason) {
  setSSR(false); setFan(255);
  isRunning = false; fanForced = true; idleReady = false; tOnMs = 0UL;
  cycleState = FAULT;
  lastStep = runAntiWindupStep(lastValidTemp, setpointC, 1.0, false, true);
  Serial.print(F("[FAULT] ")); Serial.println(reason);
  logTelemetry(lastValidTemp, lastStep);
}

void startCycle(float bootTemp) {
  waypointIndex = 1;
  for (int i = 1; i < NUM_POINTS - 1; i++) {
    if (bootTemp >= waypointTemp[i] - 5.0f) waypointIndex = i + 1;
    else break;
  }
  if (waypointIndex >= NUM_POINTS - 1) {
    waypointIndex = NUM_POINTS - 1; cycleState = COOLING_DOWN; setpointC = 25.0; currentZone = ZONE_COOLING;
  } else {
    setpointC = waypointTemp[waypointIndex];
    cycleState = (bootTemp >= setpointC - 4.0f) ? SOAKING : RAMPING;
    soakCounter = 0; currentZone = ZONE_HEATING;
  }
  etaState = 0.0; lastInputC = bootTemp; isRunning = true; fanForced = false; idleReady = false; selectingMode = false;
  tOnMs = 0UL; totalElapsed = 0;
  cycleStartMs = waypointStartMs = lastTickMs = lastTelemetryMs = windowStartMs = millis();
  Serial.print(F("[START] M")); Serial.print(selectedMode); Serial.print(F(" ")); Serial.println(getModeName());
}

void abortCycle() {
  setSSR(false); setFan(255);
  isRunning = false; fanForced = true; idleReady = false; tOnMs = 0UL; etaState = 0.0;
  currentZone = ZONE_COOLING; cycleState = IDLE;
  Serial.println(F("[ABORT] Aborted. Fan running."));
}

void advanceWaypoint(const char* reason) {
  waypointIndex++; etaState = 0.0; soakCounter = 0; waypointStartMs = millis();
  if (waypointIndex >= NUM_POINTS - 1) {
    waypointIndex = NUM_POINTS - 1; setSSR(false); setFan(255);
    tOnMs = 0UL; fanForced = true; isRunning = true; cycleState = COOLING_DOWN; setpointC = 25.0;
    Serial.println(F("[COOL] Reflow peak complete. Heater OFF, cooling."));
    return;
  }
  setpointC = waypointTemp[waypointIndex]; cycleState = RAMPING;
  Serial.print(F("[ADV] WP")); Serial.print(waypointIndex); Serial.print(F(" -> ")); Serial.println(setpointC, 1);
}

float readTempFiltered() {
  if (thermocouple.readError()) { if (++glitchCounter >= GLITCH_MAX_CONSEC) return -1.0f; return lastValidTemp; }
  float raw = thermocouple.readCelsius();
  if (isnan(raw) || raw < GLITCH_ZERO_MAX_C) { if (++glitchCounter >= GLITCH_MAX_CONSEC) return -1.0f; return lastValidTemp; }
  float maxDelta = fanForced ? GLITCH_RATE_COOL_C : GLITCH_RATE_HEAT_C;
  if (fabsf(raw - lastValidTemp) > maxDelta) { if (++glitchCounter >= GLITCH_MAX_CONSEC) return -1.0f; return lastValidTemp; }
  glitchCounter = 0; lastValidTemp = raw; return raw;
}

void updateLcd() {
  char l0[17], l1[17];
  if (cycleState == FAULT) { lcdPrint(0, "!! FAULT !!     "); lcdPrint(1, "ABT=Reset ChkTC "); return; }
  if (fanForced && !isRunning) { snprintf(l0, 17, "T=%-5.1f COOLING ", lastValidTemp); lcdPrint(0, l0); lcdPrint(1, "Fan ON  Wait... "); return; }
  if (selectingMode && !isRunning) {
    snprintf(l0, 17, pythonProfileLoaded ? "[PY] %-11s" : "[M%d] %-11s", pythonProfileLoaded ? (int)0 : selectedMode, getModeName());
    lcdPrint(0, l0); lcdPrint(1, "STR=OK ABT <<MOD"); return;
  }
  if (isRunning) {
    snprintf(l0, 17, "T=%-5.1f %s", lastValidTemp, waypointShort[waypointIndex]);
    snprintf(l1, 17, "Sp:%-3.0fC %s", setpointC, lastStep.windupActive ? "AW:CLM " : "AW:OK  ");
    lcdPrint(0, l0); lcdPrint(1, l1); return;
  }
  snprintf(l0, 17, "T=%-5.1f  IDLE   ", lastValidTemp); lcdPrint(0, l0); lcdPrint(1, "STR=Start MOD=Md");
}

void updateButtons() {
  unsigned long now = millis(); modeDblClick = false;
  auto scan = [&](Btn& b) {
    bool cur = digitalRead(b.pin); b.pressed = false;
    if (cur != b.lastState && (now - b.lastChange) > DEBOUNCE_MS) {
      b.lastChange = now; b.lastState = cur; if (cur == LOW) b.pressed = true;
    }
  };
  scan(btnStart); scan(btnAbort);
  bool curM = digitalRead(btnMode.pin); btnMode.pressed = false;
  if (curM != btnMode.lastState && (now - btnMode.lastChange) > DEBOUNCE_MS) {
    btnMode.lastChange = now; btnMode.lastState = curM;
    if (curM == LOW) {
      btnMode.pressed = true;
      if (++btnMode.clickCount == 1) btnMode.lastPressTime = now;
      else { if ((now - btnMode.lastPressTime) <= DBLCLICK_MS) modeDblClick = true; btnMode.clickCount = 0; }
    }
  }
  if (btnMode.clickCount == 1 && (now - btnMode.lastPressTime) > DBLCLICK_MS) btnMode.clickCount = 0;
}

void setup() {
  Serial.begin(115200); delay(250);
  esp_task_wdt_init(12, true); esp_task_wdt_add(NULL);
  pinMode(SSR_PIN, OUTPUT); setSSR(false);
  ledcSetup(FAN_LEDC_CH, FAN_LEDC_FREQ, FAN_LEDC_BITS); ledcAttachPin(FAN_PIN, FAN_LEDC_CH); setFan(0);
  pinMode(BTN_START, INPUT_PULLUP); pinMode(BTN_ABORT, INPUT_PULLUP); pinMode(BTN_MODE, INPUT_PULLUP);
  Wire.begin(); lcd.init(); lcd.backlight(); lcd.clear();
  lcdPrint(0, "FLUXION REFLOW  "); lcdPrint(1, "ZonePID AW v5.0 "); delay(1000);
  float bootTemp = thermocouple.readCelsius();
  if (isnan(bootTemp) || bootTemp < GLITCH_ZERO_MAX_C) bootTemp = 25.0f;
  lastValidTemp = bootTemp; lastInputC = bootTemp;
  loadProfile(0);
  windowStartMs = lastTickMs = lastTelemetryMs = lastLcdMs = millis();
  Serial.println(F("=== FLUXION Reflow_Controller v5.0 (Anti-Windup ZonePID, No AI/ML) ==="));
  printLyapunovReport();
}

void loop() {
  esp_task_wdt_reset();
  updateButtons();
  if (selectingMode && !isRunning) {
    if (modeDblClick) { selectedMode = (selectedMode % 4) + 1; loadProfile(selectedMode - 1); }
    if (btnStart.pressed) { selectingMode = false; idleReady = true; }
  } else if (!isRunning) {
    if (btnStart.pressed && idleReady) startCycle(lastValidTemp);
    else if (btnAbort.pressed) selectingMode = true;
  } else if (btnAbort.pressed) {
    abortCycle();
  }

  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n'); cmd.trim();
    String lower = cmd; lower.toLowerCase();
    if (lower.startsWith("profile,")) handleProfileCommand(cmd);
    else if (lower == "start" && !isRunning) { if (pythonProfileLoaded) loadPythonProfile(); startCycle(lastValidTemp); }
    else if (lower == "stop" || lower == "abort") abortCycle();
    else if (lower == "reset" && !isRunning) { cycleState = IDLE; glitchCounter = 0; selectingMode = true; idleReady = true; fanForced = false; setFan(0); setSSR(false); etaState = 0; Serial.println(F("[RESET] Ready.")); }
    else if (lower == "status") {
      Serial.print(F("[STATUS] phase=")); Serial.print(getCanonicalPhase());
      Serial.print(F(" zone=")); Serial.print(zoneName(currentZone));
      Serial.print(F(" mode=M")); Serial.print(selectedMode);
      Serial.print(F(" python_loaded=")); Serial.print(pythonProfileLoaded ? "yes" : "no");
      Serial.print(F(" profile=")); Serial.println(pythonProfileLoaded ? pythonProfileName : getModeName());
    }
    else if (lower == "lyapunov") printLyapunovReport();
    else if (lower == "mode1") { selectedMode = 1; loadProfile(0); selectingMode = true; }
    else if (lower == "mode2") { selectedMode = 2; loadProfile(1); selectingMode = true; }
    else if (lower == "mode3") { selectedMode = 3; loadProfile(2); selectingMode = true; }
    else if (lower == "mode4") { selectedMode = 4; loadProfile(3); selectingMode = true; }
    else if (lower.startsWith("custom:")) {
      int sep = cmd.indexOf(':', 7);
      if (sep > 7) {
        float l = cmd.substring(7, sep).toFloat(), p = cmd.substring(sep + 1).toFloat();
        if (l > 50.0f && p > l && p <= 285.0f) { customLiquidus = l; customPeakTemp = p; selectedMode = 4; loadProfile(3); }
      }
    }
  }

  unsigned long now = millis();
  unsigned long winElapsed = now - windowStartMs;
  if (winElapsed >= T_CYCLE_MS) { windowStartMs = now; winElapsed = 0; }
  bool allowHeat = isRunning && (cycleState == RAMPING || cycleState == SOAKING);
  setSSR(allowHeat && (tOnMs > winElapsed));

  if (!isRunning) {
    if (fanForced && now - lastLcdMs >= 500) {
      float t = thermocouple.readCelsius();
      if (!isnan(t) && t <= SAFE_COOL_TEMP_C) { setFan(0); fanForced = false; selectingMode = true; }
      updateLcd(); lastLcdMs = now;
    } else if (now - lastLcdMs >= 1000) { updateLcd(); lastLcdMs = now; }
    delay(10); return;
  }

  if (now - lastTickMs < SAMPLE_PERIOD_MS) { delay(5); return; }
  double dt_s = (double)(now - lastTickMs) / 1000.0;
  lastTickMs = now; totalElapsed = (int)((now - cycleStartMs) / 1000UL);

  float tempC = readTempFiltered();
  if (tempC < 0) { latchFault("Thermocouple fault"); return; }
  if (tempC >= overTempLimitC || tempC >= ABSOLUTE_MAX_TEMP_C) { latchFault("Over-temp limit"); return; }

  if (cycleState == RAMPING && ((int)((now - waypointStartMs) / 1000UL) > waypointTimeout[waypointIndex])) {
    advanceWaypoint("timeout");
  }
  if (cycleState == RAMPING) {
    setpointC = waypointTemp[waypointIndex];
    if (tempC >= (float)setpointC - 4.0f) { cycleState = SOAKING; soakCounter = 0; etaState = 0.0; }
  } else if (cycleState == SOAKING) {
    if (++soakCounter >= waypointSoak[waypointIndex]) advanceWaypoint("soak_complete");
  } else if (cycleState == COOLING_DOWN) {
    setpointC = 25.0;
    if (tempC <= SAFE_COOL_TEMP_C) { setSSR(false); setFan(0); fanForced = false; isRunning = false; tOnMs = 0; cycleState = DONE; Serial.println(F("[DONE] Cycle complete.")); }
  }

  lastStep = runAntiWindupStep(tempC, setpointC, dt_s, (cycleState == RAMPING || cycleState == SOAKING), (cycleState == FAULT));
  tOnMs = lastStep.t_on_ms;
  if (cycleState == COOLING_DOWN) setFan(255);
  else if (tempC > (float)setpointC + 6.0f) setFan(180);
  else setFan(0);

  if (now - lastTelemetryMs >= TELEMETRY_PERIOD_MS) { lastTelemetryMs = now; logTelemetry(tempC, lastStep); }
  if (now - lastLcdMs >= 500) { updateLcd(); lastLcdMs = now; }
}
