// =============================================================================
// FLUXION — ESP32 Smart Reflow Oven Firmware (Zone-Scheduled Anti-Windup PID)
// Hardware: 20 L, 1280 W, 230 V AC / 50 Hz oven + Type-K TC + MAX31855 + SSR
// Mirrors smart-oven serial/profile workflow while replacing AI/ML bias with
// 3-layer Anti-Windup Zone-PID + Lyapunov stability verification.
// =============================================================================

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include "Adafruit_MAX31855.h"
#include "esp_task_wdt.h"
#include <math.h>
#include <stdlib.h>

#include "Config.h"
#include "Profiles.h"
#include "ZonePID.h"

// ─── Peripherals ─────────────────────────────────────────────────────────────
LiquidCrystal_I2C lcd(LCD_ADDR, LCD_COLS, LCD_ROWS);
Adafruit_MAX31855 thermocouple(MAX31855_CLK_PIN, MAX31855_CS_PIN, MAX31855_DO_PIN);

// ─── Controller & Step-Test State ────────────────────────────────────────────
ZonePIDController pidCtrl;
StepTestIdentifier stepId;
ZonePIDStep lastStep;

// ─── Profile Working Arrays ──────────────────────────────────────────────────
float   waypointTemp[NUM_WAYPOINTS];
int     waypointSoak[NUM_WAYPOINTS];
int     waypointTimeout[NUM_WAYPOINTS];
uint8_t selectedMode     = PROFILE_SAC305;
float   customLiquidus   = 183.0f;
float   customPeakTemp   = 240.0f;
float   overTempLimitC   = 280.0f;

// ─── Remote Backend / Python Profile Storage (matching smart-oven contract) ──
bool        pythonProfileLoaded = false;
const float REMOTE_PROFILE_MAX_TEMP = 250.0f;
float       pythonProfileTemp[NUM_WAYPOINTS];
int         pythonProfileSoak[NUM_WAYPOINTS];
int         pythonProfileTimeout[NUM_WAYPOINTS];
char        pythonProfileName[20] = "PYTHON_PCB";

// ─── Firmware State Machine ──────────────────────────────────────────────────
enum CycleState : uint8_t {
  STATE_IDLE = 0,
  STATE_RAMPING,
  STATE_SOAKING,
  STATE_COOLING_DOWN,
  STATE_DONE,
  STATE_FAULT,
  STATE_STEPTEST
};

CycleState cycleState    = STATE_IDLE;
bool       selectingMode = true;
bool       idleReady     = false;
bool       isRunning     = false;
bool       fanForced     = false;

int        waypointIndex = 0;
int        soakCounter   = 0;
int        glitchCounter = 0;
int        totalElapsed  = 0;

float      lastValidTemp = 25.0f;
double     setpointC     = 25.0;
unsigned long tOnMs      = 0UL;

// ─── Step-Test Runtime ───────────────────────────────────────────────────────
int           stepTestDurationS = STEPTEST_DEFAULT_S;
unsigned long stepTestStartMs   = 0UL;

// ─── Timing ──────────────────────────────────────────────────────────────────
unsigned long windowStartMs   = 0UL;
unsigned long lastTickMs      = 0UL;
unsigned long lastTelemetryMs = 0UL;
unsigned long lastLcdMs       = 0UL;
unsigned long waypointStartMs = 0UL;
unsigned long cycleStartMs    = 0UL;

char lcdLine0[17] = "";
char lcdLine1[17] = "";

// ─── Debounced Push Buttons ──────────────────────────────────────────────────
struct ButtonState {
  uint8_t pin;
  bool lastLevel;
  bool pressed;
  unsigned long lastEdgeMs;
  unsigned long lastPressMs;
  uint8_t clickCount;
};

ButtonState btnStart = { BTN_START_PIN, HIGH, false, 0, 0, 0 };
ButtonState btnAbort = { BTN_ABORT_PIN, HIGH, false, 0, 0, 0 };
ButtonState btnMode  = { BTN_MODE_PIN,  HIGH, false, 0, 0, 0 };
bool modeDblClick    = false;

// ─── Forward Declarations ────────────────────────────────────────────────────
void setSSR(bool on);
void setFan(int speed);
void lcdPrint(uint8_t row, const char* text);
void updateLcd();
void updateButtons();
void handleButtons();
void loadProfile(uint8_t modeId);
void loadPythonProfile();
bool parseProfileNumber(const String& token, float& value);
bool handleProfileCommand(const String& line);
void startCycle(float bootTemp);
void abortCycle(const char* reason);
void latchFault(const char* reason);
void startStepTest(float dutyPct, int durationS);
void finishStepTest(const char* reason);
void advanceWaypoint(const char* reason);
float readTempFiltered(uint8_t* outFaultBits = nullptr);
const char* getCanonicalPhase();
void logTelemetry(float tempC, const ZonePIDStep& stepRes);
void printLyapunovReport();
void handleSerialCommand(String cmd);

// =============================================================================
// Hardware Helpers
// =============================================================================
void setSSR(bool on) {
  digitalWrite(SSR_PIN, on ? HIGH : LOW);
}

void setFan(int speed) {
  int clamped = speed;
  if (clamped < 0) clamped = 0;
  if (clamped > 255) clamped = 255;
  ledcWrite(FAN_LEDC_CH, clamped);
}

void lcdPrint(uint8_t row, const char* text) {
  char padded[17];
  snprintf(padded, sizeof(padded), "%-16s", text);
  char* cached = (row == 0) ? lcdLine0 : lcdLine1;
  if (strncmp(padded, cached, 16) == 0) return;
  strncpy(cached, padded, 16);
  cached[16] = '\0';
  lcd.setCursor(0, row);
  lcd.print(padded);
}

// =============================================================================
// Profile Loaders & Remote PROFILE Command
// =============================================================================
void loadProfile(uint8_t modeId) {
  if (modeId >= PROFILE_SAC305 && modeId <= PROFILE_BISMUTH) {
    pythonProfileLoaded = false;
    const ReflowProfile& p = BUILTIN_PROFILES[modeId - 1];
    for (int i = 0; i < NUM_WAYPOINTS; i++) {
      waypointTemp[i]    = p.temps[i];
      waypointSoak[i]    = p.soakSeconds[i];
      waypointTimeout[i] = p.timeoutSeconds[i];
    }
    overTempLimitC = p.overTempC;
  } else {
    pythonProfileLoaded = false;
    waypointTemp[0] = 25.0f;
    waypointTemp[1] = (customLiquidus > 140.0f) ? (customLiquidus * 0.72f) : 100.0f;
    waypointTemp[2] = (customLiquidus > 155.0f) ? (customLiquidus - 33.0f) : (customLiquidus - 15.0f);
    waypointTemp[3] = customLiquidus;
    waypointTemp[4] = customPeakTemp;
    waypointTemp[5] = 25.0f;

    const int defSoak[NUM_WAYPOINTS]    = { 0, 45, 35, 30, 25, 0 };
    const int defTimeout[NUM_WAYPOINTS] = { 60, 360, 240, 240, 360, 900 };
    for (int i = 0; i < NUM_WAYPOINTS; i++) {
      waypointSoak[i]    = defSoak[i];
      waypointTimeout[i] = defTimeout[i];
    }
    float candidateOver = customPeakTemp + 35.0f;
    overTempLimitC = (candidateOver < ABSOLUTE_MAX_TEMP_C) ? candidateOver : ABSOLUTE_MAX_TEMP_C;
  }
}

void loadPythonProfile() {
  if (!pythonProfileLoaded) return;
  for (int i = 0; i < NUM_WAYPOINTS; i++) {
    waypointTemp[i]    = pythonProfileTemp[i];
    waypointSoak[i]    = pythonProfileSoak[i];
    waypointTimeout[i] = pythonProfileTimeout[i];
  }
  float candidateOver = pythonProfileTemp[4] + 35.0f;
  overTempLimitC = (candidateOver < ABSOLUTE_MAX_TEMP_C) ? candidateOver : ABSOLUTE_MAX_TEMP_C;
  selectedMode   = PROFILE_CUSTOM;
  customLiquidus = pythonProfileTemp[3];
  customPeakTemp = pythonProfileTemp[4];
}

bool parseProfileNumber(const String& token, float& value) {
  if (token.length() == 0) return false;
  char* endPtr = nullptr;
  const char* startPtr = token.c_str();
  float parsed = strtof(startPtr, &endPtr);
  if (endPtr == startPtr || *endPtr != '\0' || !isfinite(parsed)) return false;
  value = parsed;
  return true;
}

// Format: PROFILE,name,T0,S0,TO0,T1,S1,TO1,...,T5,S5,TO5
bool handleProfileCommand(const String& line) {
  String fields[20];
  int fieldCount = 0;
  int start = 0;

  while (start <= (int)line.length() && fieldCount < 20) {
    int comma = line.indexOf(',', start);
    if (comma < 0) {
      fields[fieldCount++] = line.substring(start);
      start = (int)line.length() + 1;
    } else {
      fields[fieldCount++] = line.substring(start, comma);
      start = comma + 1;
    }
  }

  if (fieldCount != 20 || start <= (int)line.length() ||
      !fields[0].equalsIgnoreCase("PROFILE")) {
    Serial.println(F("[PROFILE_ERR] Expected PROFILE,name,18_values"));
    return false;
  }

  String name = fields[1];
  name.trim();
  if (name.length() == 0 || name.length() >= sizeof(pythonProfileName)) {
    Serial.println(F("[PROFILE_ERR] Name must be 1-19 characters"));
    return false;
  }

  float temps[NUM_WAYPOINTS];
  int soaks[NUM_WAYPOINTS];
  int timeouts[NUM_WAYPOINTS];

  for (int i = 0; i < NUM_WAYPOINTS; i++) {
    float soakValue, timeoutValue;
    if (!parseProfileNumber(fields[2 + i * 3], temps[i]) ||
        !parseProfileNumber(fields[3 + i * 3], soakValue) ||
        !parseProfileNumber(fields[4 + i * 3], timeoutValue)) {
      Serial.println(F("[PROFILE_ERR] Invalid numeric field"));
      return false;
    }
    if (temps[i] < 0.0f || temps[i] > REMOTE_PROFILE_MAX_TEMP ||
        soakValue < 0.0f || soakValue > 900.0f ||
        timeoutValue < 30.0f || timeoutValue > 1800.0f ||
        floorf(soakValue) != soakValue || floorf(timeoutValue) != timeoutValue) {
      Serial.println(F("[PROFILE_ERR] Value outside permitted range"));
      return false;
    }
    soaks[i]    = (int)soakValue;
    timeouts[i] = (int)timeoutValue;
  }

  if (temps[0] > 40.0f || temps[5] > 60.0f ||
      temps[1] < temps[0] || temps[2] < temps[1] ||
      temps[3] < temps[2] || temps[4] < temps[3]) {
    Serial.println(F("[PROFILE_ERR] Invalid waypoint order"));
    return false;
  }

  if (isRunning) {
    Serial.println(F("[PROFILE_ERR] Stop cycle before loading profile"));
    return false;
  }

  for (int i = 0; i < NUM_WAYPOINTS; i++) {
    pythonProfileTemp[i]    = temps[i];
    pythonProfileSoak[i]    = soaks[i];
    pythonProfileTimeout[i] = timeouts[i];
  }
  strncpy(pythonProfileName, name.c_str(), sizeof(pythonProfileName) - 1);
  pythonProfileName[sizeof(pythonProfileName) - 1] = '\0';
  pythonProfileLoaded = true;
  loadPythonProfile();

  Serial.print(F("[PROFILE_OK] Loaded "));
  Serial.print(pythonProfileName);
  Serial.print(F(" | Peak="));
  Serial.print(pythonProfileTemp[4], 1);
  Serial.println(F("C | Heater NOT started"));
  return true;
}

const char* getModeName() {
  if (pythonProfileLoaded) return pythonProfileName;
  if (selectedMode >= PROFILE_SAC305 && selectedMode <= PROFILE_BISMUTH) {
    return BUILTIN_PROFILES[selectedMode - 1].name;
  }
  return "Custom";
}

// =============================================================================
// Setup
// =============================================================================
void setup() {
  Serial.begin(115200);
  delay(250);

  esp_task_wdt_init(WDT_TIMEOUT_S, true);
  esp_task_wdt_add(NULL);

  pinMode(SSR_PIN, OUTPUT);
  setSSR(false);

  ledcSetup(FAN_LEDC_CH, FAN_LEDC_FREQ, FAN_LEDC_BITS);
  ledcAttachPin(FAN_PIN, FAN_LEDC_CH);
  setFan(0);

  pinMode(BTN_START_PIN, INPUT_PULLUP);
  pinMode(BTN_ABORT_PIN, INPUT_PULLUP);
  pinMode(BTN_MODE_PIN,  INPUT_PULLUP);

  Wire.begin();
  lcd.init();
  lcd.backlight();
  lcd.clear();

  lcdPrint(0, "FLUXION REFLOW  ");
  lcdPrint(1, "ZonePID AW v5.0 ");
  delay(1200);

  float bootTemp = thermocouple.readCelsius();
  uint8_t tcErr  = thermocouple.readError();
  if (tcErr || isnan(bootTemp) || bootTemp < GLITCH_ZERO_MAX_C) {
    bootTemp = 25.0f;
  }
  lastValidTemp = bootTemp;
  pidCtrl.reset(bootTemp, ZONE_COOLING);

  char buf[17];
  snprintf(buf, sizeof(buf), "Boot:%5.1fC OK  ", bootTemp);
  lcdPrint(0, buf);
  if (bootTemp > 60.0f) {
    lcdPrint(1, "Hot! Cooling... ");
    setFan(255);
    fanForced     = true;
    selectingMode = false;
    idleReady     = false;
  } else {
    lcdPrint(1, "Select Mode     ");
  }
  delay(800);

  loadProfile(selectedMode);
  windowStartMs   = millis();
  lastTickMs      = millis();
  lastTelemetryMs = millis();
  lastLcdMs       = millis();

  Serial.println(F("=== FLUXION v5.0 (Zone-Scheduled Anti-Windup PID + Lyapunov) ==="));
  Serial.println(F("Commands: PROFILE,name,T0..TO5|start|stop|reset|status|mode1-4|custom:Liq:Peak|steptest:Duty:Sec|identify:L:T:dT:du|plant:a:b|lyapunov"));
  printLyapunovReport();
}

// =============================================================================
// Main Loop
// =============================================================================
void loop() {
  esp_task_wdt_reset();

  updateButtons();
  handleButtons();

  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd.length() > 0) handleSerialCommand(cmd);
  }

  const unsigned long now = millis();

  // ── 1. Time-Proportional Control (TPC) SSR Window (50 Hz half-cycle aligned)
  unsigned long winElapsed = now - windowStartMs;
  if (winElapsed >= T_CYCLE_MS) {
    windowStartMs = now;
    winElapsed    = 0UL;
  }

  const bool heatingAllowed =
    (isRunning &&
     cycleState != STATE_FAULT &&
     cycleState != STATE_COOLING_DOWN &&
     cycleState != STATE_DONE &&
     cycleState != STATE_IDLE);

  setSSR(heatingAllowed && (tOnMs > winElapsed));

  // ── 2. Post-cycle / hot-boot fan cooldown supervisor
  if (!isRunning && fanForced) {
    if (now - lastLcdMs >= 500UL) {
      float t = thermocouple.readCelsius();
      if (!isnan(t) && t > GLITCH_ZERO_MAX_C) lastValidTemp = t;
      if (!isnan(t) && t <= SAFE_COOL_TEMP_C) {
        setFan(0);
        fanForced = false;
        idleReady = true;
        if (cycleState != STATE_FAULT) selectingMode = true;
      }
      updateLcd();
      lastLcdMs = now;
    }
    delay(5);
    return;
  }

  // ── 3. Idle / Mode selection LCD refresh
  if (!isRunning) {
    if (now - lastLcdMs >= 1000UL) {
      float t = thermocouple.readCelsius();
      if (!isnan(t) && t > GLITCH_ZERO_MAX_C) lastValidTemp = t;
      updateLcd();
      lastLcdMs = now;
    }
    delay(10);
    return;
  }

  // ── 4. Fixed Discrete-Time Control Tick (SAMPLE_PERIOD_MS = 1000 ms)
  if (now - lastTickMs < SAMPLE_PERIOD_MS) {
    if (now - lastLcdMs >= 250UL) {
      updateLcd();
      lastLcdMs = now;
    }
    delay(5);
    return;
  }

  const double dt_s = (double)(now - lastTickMs) / 1000.0;
  lastTickMs   = now;
  totalElapsed = (int)((now - cycleStartMs) / 1000UL);

  // ── A. Read & filter Type-K thermocouple via MAX31855
  uint8_t tcFaultBits = 0;
  float tempC = readTempFiltered(&tcFaultBits);
  if (tempC < 0.0f) {
    if      (tcFaultBits & 0x01) latchFault("MAX31855 TC_OPEN");
    else if (tcFaultBits & 0x02) latchFault("MAX31855 TC_SHORT_GND");
    else if (tcFaultBits & 0x04) latchFault("MAX31855 TC_SHORT_VCC");
    else                         latchFault("Thermocouple read/rate fault");
    return;
  }

  // ── B. Over-temperature safety interlock
  const float activeOverTemp = (cycleState == STATE_STEPTEST)
                                 ? STEPTEST_MAX_TEMP_C
                                 : overTempLimitC;
  if (tempC >= activeOverTemp || tempC >= ABSOLUTE_MAX_TEMP_C) {
    latchFault("Over-temperature limit exceeded");
    return;
  }

  // ── C. Step-test open-loop mode
  if (cycleState == STATE_STEPTEST) {
    const double stepElapsedS = (double)(now - stepTestStartMs) / 1000.0;
    stepId.addSample(stepElapsedS, tempC);

    lastStep.e_k           = 0.0;
    lastStep.eta           = 0.0;
    lastStep.delta_k       = 0.0;
    lastStep.zone          = ZONE_HEATING;
    lastStep.zoneChanged   = false;
    lastStep.integralReset = false;
    lastStep.gains         = { 0.0, 0.0, 0.0 };
    lastStep.O_raw         = stepId.dutyPct();
    lastStep.O_clamped     = stepId.dutyPct();
    lastStep.t_on_ms       = ZonePIDController::computeTpcOnTimeMs(
                               lastStep.O_clamped, T_CYCLE_MS, MAINS_HALF_CYCLE_MS);
    lastStep.windupActive  = false;
    lastStep.saturated     = false;
    lastStep.lyapunov      = ZonePIDController::checkLyapunovStability(
                               pidCtrl.getPlantModel(), { 1.0, 0.0, 0.0 });
    tOnMs = lastStep.t_on_ms;

    if ((int)stepElapsedS >= stepTestDurationS) {
      finishStepTest("duration_complete");
      return;
    }

    if (now - lastTelemetryMs >= TELEMETRY_PERIOD_MS) {
      lastTelemetryMs = now;
      logTelemetry(tempC, lastStep);
    }
    if (now - lastLcdMs >= 500UL) { updateLcd(); lastLcdMs = now; }
    return;
  }

  // ── D. Reflow Profile State Machine
  const int wpElapsed = (int)((now - waypointStartMs) / 1000UL);
  if (cycleState == STATE_RAMPING && wpElapsed > waypointTimeout[waypointIndex]) {
    advanceWaypoint("timeout");
  }

  if (cycleState == STATE_RAMPING) {
    setpointC = waypointTemp[waypointIndex];
    if (tempC >= (float)setpointC - 4.0f) {
      cycleState     = STATE_SOAKING;
      soakCounter    = 0;
      pidCtrl.resetIntegral();  // Layer 2 anti-windup: clear integral upon entering soak/dwell hold
      lcdNeedsRedraw = true;
    }
  } else if (cycleState == STATE_SOAKING) {
    soakCounter++;
    if (soakCounter >= waypointSoak[waypointIndex]) {
      advanceWaypoint("soak_complete");
    }
  } else if (cycleState == STATE_COOLING_DOWN) {
    setpointC = 25.0;
    if (tempC <= SAFE_COOL_TEMP_C) {
      setSSR(false);
      setFan(0);
      fanForced  = false;
      isRunning  = false;
      tOnMs      = 0UL;
      cycleState = STATE_DONE;
      idleReady  = true;
      Serial.println(F("[DONE] Cycle complete."));
    }
  }

  // ── E. Zone-Scheduled Discrete-Time PID with Anti-Windup
  const bool allowPidHeat = (cycleState == STATE_RAMPING || cycleState == STATE_SOAKING);

  lastStep = pidCtrl.step(
    (double)tempC,
    setpointC,
    dt_s,
    allowPidHeat,
    (cycleState == STATE_FAULT),
    selectedMode,
    T_CYCLE_MS,
    MAINS_HALF_CYCLE_MS
  );
  tOnMs = lastStep.t_on_ms;

  if (lastStep.zoneChanged) {
    Serial.print(F("[ZONE] -> "));
    Serial.print(ZonePIDController::zoneName(lastStep.zone));
    Serial.println(F(" (eta reset to 0)"));
  }

  // ── F. Cooling Fan Control
  if (cycleState == STATE_COOLING_DOWN) {
    setFan(255);
  } else if (tempC > (float)setpointC + 6.0f) {
    setFan(180);
  } else {
    setFan(0);
  }

  // ── G. Telemetry & LCD
  if (now - lastTelemetryMs >= TELEMETRY_PERIOD_MS) {
    lastTelemetryMs = now;
    logTelemetry(tempC, lastStep);
  }
  if (now - lastLcdMs >= 500UL) {
    updateLcd();
    lastLcdMs = now;
  }
}

// =============================================================================
// Cycle Control & Fault Handling
// =============================================================================
void startCycle(float bootTemp) {
  waypointIndex = 1;
  for (int i = 1; i < NUM_WAYPOINTS - 1; i++) {
    if (bootTemp >= waypointTemp[i] - 5.0f) waypointIndex = i + 1;
    else break;
  }

  if (waypointIndex >= NUM_WAYPOINTS - 1) {
    waypointIndex = NUM_WAYPOINTS - 1;
    cycleState    = STATE_COOLING_DOWN;
    setpointC     = 25.0;
    pidCtrl.reset(bootTemp, ZONE_COOLING);
  } else {
    setpointC = waypointTemp[waypointIndex];
    if (bootTemp >= (float)setpointC - 4.0f) {
      cycleState  = STATE_SOAKING;
      soakCounter = 0;
    } else {
      cycleState = STATE_RAMPING;
    }
    pidCtrl.reset(bootTemp, ZONE_HEATING);
  }

  isRunning     = true;
  fanForced     = false;
  idleReady     = false;
  selectingMode = false;
  tOnMs         = 0UL;
  totalElapsed  = 0;

  const unsigned long now = millis();
  cycleStartMs    = now;
  waypointStartMs = now;
  lastTickMs      = now;
  lastTelemetryMs = now;
  windowStartMs   = now;

  Serial.print(F("[START] M")); Serial.print(selectedMode);
  Serial.print(F(" ")); Serial.print(getModeName());
  Serial.print(F(" WP")); Serial.print(waypointIndex);
  Serial.print(F(" target=")); Serial.println(setpointC, 1);
}

void abortCycle(const char* reason) {
  setSSR(false);
  setFan(255);
  isRunning     = false;
  fanForced     = true;
  idleReady     = false;
  tOnMs         = 0UL;
  if (stepId.isActive()) stepId.stop();
  pidCtrl.reset(lastValidTemp, ZONE_COOLING);
  cycleState = STATE_IDLE;

  Serial.print(F("[ABORT] "));
  Serial.println(reason);
}

void latchFault(const char* reason) {
  setSSR(false);
  setFan(255);
  isRunning     = false;
  fanForced     = true;
  idleReady     = false;
  tOnMs         = 0UL;
  if (stepId.isActive()) stepId.stop();
  cycleState = STATE_FAULT;

  lastStep = pidCtrl.step(
    (double)lastValidTemp, setpointC, 1.0,
    false, true, selectedMode, T_CYCLE_MS, MAINS_HALF_CYCLE_MS
  );

  Serial.print(F("[FAULT] "));
  Serial.println(reason);
  logTelemetry(lastValidTemp, lastStep);
  updateLcd();
}

void advanceWaypoint(const char* reason) {
  waypointIndex++;
  pidCtrl.resetIntegral();
  waypointStartMs = millis();
  soakCounter     = 0;

  if (waypointIndex >= NUM_WAYPOINTS - 1) {
    waypointIndex = NUM_WAYPOINTS - 1;
    setSSR(false);
    setFan(255);
    tOnMs      = 0UL;
    fanForced  = true;
    isRunning  = true;
    cycleState = STATE_COOLING_DOWN;
    setpointC  = 25.0;
    Serial.println(F("[COOL] Reflow peak complete. Heater OFF, cooling."));
    return;
  }

  setpointC  = waypointTemp[waypointIndex];
  cycleState = STATE_RAMPING;
  Serial.print(F("[ADV] WP")); Serial.print(waypointIndex);
  Serial.print(F(" ")); Serial.print(WAYPOINT_LABELS[waypointIndex]);
  Serial.print(F(" -> ")); Serial.print(setpointC, 1);
  Serial.print(F("C (")); Serial.print(reason); Serial.println(F(")"));
}

// =============================================================================
// Step-Test & Plant Identification
// =============================================================================
void startStepTest(float dutyPct, int durationS) {
  if (dutyPct < 5.0f) dutyPct = 5.0f;
  if (dutyPct > STEPTEST_MAX_DUTY_PCT) dutyPct = STEPTEST_MAX_DUTY_PCT;
  if (durationS < 30) durationS = 30;
  if (durationS > 600) durationS = 600;

  float t0 = thermocouple.readCelsius();
  if (isnan(t0) || t0 < GLITCH_ZERO_MAX_C) t0 = lastValidTemp;
  lastValidTemp = t0;

  stepTestDurationS = durationS;
  stepId.start((double)t0, (double)dutyPct, O_MAX_PCT);

  isRunning     = true;
  selectingMode = false;
  fanForced     = false;
  idleReady     = false;
  cycleState    = STATE_STEPTEST;
  setpointC     = t0;
  totalElapsed  = 0;
  tOnMs         = ZonePIDController::computeTpcOnTimeMs(dutyPct, T_CYCLE_MS, MAINS_HALF_CYCLE_MS);

  const unsigned long now = millis();
  stepTestStartMs = now;
  cycleStartMs    = now;
  lastTickMs      = now;
  lastTelemetryMs = now;
  windowStartMs   = now;

  Serial.print(F("[STEPTEST] Started duty=")); Serial.print(dutyPct, 1);
  Serial.print(F("% duration=")); Serial.print(durationS);
  Serial.print(F("s T0=")); Serial.println(t0, 2);
}

void finishStepTest(const char* reason) {
  setSSR(false);
  setFan(255);
  tOnMs      = 0UL;
  isRunning  = false;
  fanForced  = true;
  cycleState = STATE_IDLE;

  PlantModel identified = stepId.finishAndIdentify();
  stepId.stop();

  Serial.print(F("[STEPTEST] Finished (")); Serial.print(reason); Serial.println(F(")"));
  if (identified.valid) {
    pidCtrl.setPlantModel(identified);
    PIDGains zn = ZonePIDController::computeZieglerNicholsGains(identified, O_MAX_PCT);
    LyapunovResult lyap = ZonePIDController::checkLyapunovStability(identified, zn);

    Serial.print(F("[IDENT] L="));     Serial.print(identified.L_s, 2);
    Serial.print(F("s T="));           Serial.print(identified.T_s, 2);
    Serial.print(F("s K_pl="));        Serial.print(identified.K_pl, 2);
    Serial.print(F(" alpha="));        Serial.print(identified.alpha, 5);
    Serial.print(F(" beta="));         Serial.println(identified.beta, 5);

    Serial.print(F("[ZN] Kp="));       Serial.print(zn.Kp, 3);
    Serial.print(F(" Ki="));           Serial.print(zn.Ki, 4);
    Serial.print(F(" Kd="));           Serial.print(zn.Kd, 2);
    Serial.print(F(" | A="));          Serial.print(lyap.A, 4);
    Serial.print(F(" C="));            Serial.print(lyap.C, 5);
    Serial.print(F(" A^2-4C="));       Serial.print(lyap.overdampedMargin, 6);
    Serial.println(lyap.isOverdamped ? F(" [OVERDAMPED]") : F(" [UNDERDAMPED]"));

    printLyapunovReport();
  } else {
    Serial.println(F("[IDENT] Insufficient temperature rise for automatic fit."));
  }
}

void printLyapunovReport() {
  const PlantModel& p = pidCtrl.getPlantModel();
  Serial.print(F("[PLANT] alpha=")); Serial.print(p.alpha, 5);
  Serial.print(F(" beta="));         Serial.print(p.beta, 5);
  Serial.print(F(" L="));            Serial.print(p.L_s, 1);
  Serial.print(F("s T="));           Serial.print(p.T_s, 1);
  Serial.print(F("s K_pl="));        Serial.println(p.K_pl, 1);

  const ControlZone zones[3] = { ZONE_HEATING, ZONE_TRACKING, ZONE_BRAKING };
  for (int i = 0; i < 3; i++) {
    PIDGains g = ZonePIDController::getZoneGains(zones[i], selectedMode, 160.0, 185.0);
    LyapunovResult r = ZonePIDController::checkLyapunovStability(p, g);
    Serial.print(F("[LYAP] "));
    Serial.print(ZonePIDController::zoneName(zones[i]));
    Serial.print(F(" Kp="));    Serial.print(g.Kp, 2);
    Serial.print(F(" Ki="));    Serial.print(g.Ki, 4);
    Serial.print(F(" Kd="));    Serial.print(g.Kd, 1);
    Serial.print(F(" | A="));   Serial.print(r.A, 4);
    Serial.print(F(" C="));     Serial.print(r.C, 5);
    Serial.print(F(" zeta="));  Serial.print(r.zeta, 2);
    Serial.print(F(" Thm1="));  Serial.print(r.theorem1Valid ? "PASS" : "FAIL");
    Serial.print(F(" Overdamped(A^2>=4C)="));
    Serial.println(r.isOverdamped ? "PASS" : "WARN");
  }
}

// =============================================================================
// Thermocouple Glitch Filter
// =============================================================================
float readTempFiltered(uint8_t* outFaultBits) {
  uint8_t fault = thermocouple.readError();
  if (outFaultBits) *outFaultBits = fault;
  if (fault) {
    glitchCounter++;
    if (glitchCounter >= GLITCH_MAX_CONSEC) return -1.0f;
    return lastValidTemp;
  }

  float raw = thermocouple.readCelsius();
  if (isnan(raw) || raw < GLITCH_ZERO_MAX_C) {
    glitchCounter++;
    if (glitchCounter >= GLITCH_MAX_CONSEC) return -1.0f;
    return lastValidTemp;
  }

  float maxDelta = fanForced ? GLITCH_RATE_COOL_C : GLITCH_RATE_HEAT_C;
  if (fabsf(raw - lastValidTemp) > maxDelta) {
    glitchCounter++;
    if (glitchCounter >= GLITCH_MAX_CONSEC) return -1.0f;
    return lastValidTemp;
  }

  glitchCounter = 0;
  lastValidTemp = raw;
  return raw;
}

// =============================================================================
// Serial Telemetry & Commands
// =============================================================================
const char* getCanonicalPhase() {
  switch (cycleState) {
    case STATE_IDLE:         return "IDLE";
    case STATE_DONE:         return "DONE";
    case STATE_FAULT:        return "FAULT";
    case STATE_COOLING_DOWN: return "COOL-DOWN";
    case STATE_STEPTEST:     return "STEPTEST";
    case STATE_RAMPING:
    case STATE_SOAKING:
      if (waypointIndex <= 1) return "PREHEAT";
      if (waypointIndex <= 3) return "SOAK";
      if (waypointIndex == 4) return (cycleState == STATE_SOAKING) ? "DWELL" : "REFLOW";
      return "COOL-DOWN";
    default: return "IDLE";
  }
}

void logTelemetry(float tempC, const ZonePIDStep& s) {
  Serial.print(F("T_c:"));           Serial.print(tempC, 2);
  Serial.print(F(",T_sp:"));         Serial.print(setpointC, 1);
  Serial.print(F(",zone:"));         Serial.print(ZonePIDController::zoneName(s.zone));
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

void handleSerialCommand(String cmd) {
  String lower = cmd;
  lower.toLowerCase();

  if (lower.startsWith("profile,")) {
    handleProfileCommand(cmd);
  } else if (lower == "start") {
    if (cycleState == STATE_FAULT) {
      Serial.println(F("[WARN] Clear FAULT first with 'reset'"));
      return;
    }
    if (!isRunning) {
      float t = thermocouple.readCelsius();
      if (isnan(t) || t < GLITCH_ZERO_MAX_C) t = lastValidTemp;
      if (pythonProfileLoaded) loadPythonProfile();
      startCycle(t);
    }
  } else if (lower == "stop" || lower == "abort") {
    abortCycle("serial_stop");
  } else if (lower == "reset") {
    if (!isRunning) {
      cycleState    = STATE_IDLE;
      glitchCounter = 0;
      selectingMode = true;
      idleReady     = true;
      fanForced     = false;
      setFan(0);
      setSSR(false);
      pidCtrl.reset(lastValidTemp, ZONE_COOLING);
      Serial.println(F("[RESET] Controller ready."));
    }
  } else if (lower == "status") {
    Serial.print(F("[STATUS] phase="));        Serial.print(getCanonicalPhase());
    Serial.print(F(" zone="));                 Serial.print(ZonePIDController::zoneName(pidCtrl.currentZone()));
    Serial.print(F(" mode=M"));                Serial.print(selectedMode);
    Serial.print(F(" python_loaded="));        Serial.print(pythonProfileLoaded ? "yes" : "no");
    Serial.print(F(" profile="));              Serial.print(pythonProfileLoaded ? pythonProfileName : getModeName());
    Serial.print(F(" T_c="));                  Serial.print(lastValidTemp, 1);
    Serial.print(F(" T_sp="));                 Serial.print(setpointC, 1);
    Serial.print(F(" eta="));                  Serial.print(pidCtrl.currentEta(), 2);
    Serial.print(F(" t_on_ms="));              Serial.println(tOnMs);
  } else if (lower == "lyapunov") {
    printLyapunovReport();
  } else if (lower == "mode1" || lower == "mode2" || lower == "mode3" || lower == "mode4") {
    if (isRunning) { Serial.println(F("[WARN] Stop cycle before changing mode")); return; }
    selectedMode = (uint8_t)(lower.charAt(4) - '0');
    loadProfile(selectedMode);
    selectingMode = true;
    Serial.print(F("[MODE] Selected M")); Serial.print(selectedMode);
    Serial.print(F(" ")); Serial.println(getModeName());
  } else if (lower.startsWith("custom:")) {
    if (isRunning) { Serial.println(F("[WARN] Stop cycle before editing custom mode")); return; }
    String rest = cmd.substring(7);
    int sep = rest.indexOf(':');
    if (sep > 0) {
      float liq  = rest.substring(0, sep).toFloat();
      float peak = rest.substring(sep + 1).toFloat();
      if (liq > 50.0f && peak > liq && peak <= 285.0f) {
        customLiquidus = liq;
        customPeakTemp = peak;
        selectedMode   = PROFILE_CUSTOM;
        loadProfile(PROFILE_CUSTOM);
        Serial.print(F("[CUSTOM] Liq=")); Serial.print(customLiquidus, 0);
        Serial.print(F(" Peak=")); Serial.println(customPeakTemp, 0);
      } else {
        Serial.println(F("[CUSTOM] Invalid limits (require 50 < Liq < Peak <= 285)"));
      }
    }
  } else if (lower.startsWith("steptest")) {
    if (isRunning) { Serial.println(F("[WARN] Stop active run before step test")); return; }
    float duty = 50.0f;
    int dur    = STEPTEST_DEFAULT_S;
    int c1 = cmd.indexOf(':');
    if (c1 > 0) {
      int c2 = cmd.indexOf(':', c1 + 1);
      if (c2 > 0) {
        duty = cmd.substring(c1 + 1, c2).toFloat();
        dur  = cmd.substring(c2 + 1).toInt();
      } else {
        duty = cmd.substring(c1 + 1).toFloat();
      }
    }
    startStepTest(duty, dur);
  } else if (lower.startsWith("identify:")) {
    float vals[4] = { 0, 0, 0, 0 };
    int idx = 0;
    int startPos = 9;
    while (idx < 4 && startPos < (int)cmd.length()) {
      int sep = cmd.indexOf(':', startPos);
      if (sep < 0) sep = cmd.length();
      vals[idx++] = cmd.substring(startPos, sep).toFloat();
      startPos = sep + 1;
    }
    if (idx == 4) {
      PlantModel pm = ZonePIDController::identifyPlantFromStep(
        vals[0], vals[1], vals[2], vals[3] / 100.0, O_MAX_PCT);
      if (pm.valid) {
        pidCtrl.setPlantModel(pm);
        PIDGains zn = ZonePIDController::computeZieglerNicholsGains(pm, O_MAX_PCT);
        Serial.print(F("[IDENT] alpha=")); Serial.print(pm.alpha, 5);
        Serial.print(F(" beta=")); Serial.print(pm.beta, 5);
        Serial.print(F(" K_pl=")); Serial.print(pm.K_pl, 2);
        Serial.print(F(" | ZN Kp=")); Serial.print(zn.Kp, 3);
        Serial.print(F(" Ki=")); Serial.print(zn.Ki, 4);
        Serial.print(F(" Kd=")); Serial.println(zn.Kd, 2);
        printLyapunovReport();
      } else {
        Serial.println(F("[IDENT] Invalid step parameters"));
      }
    }
  } else if (lower.startsWith("plant:")) {
    int sep = cmd.indexOf(':', 6);
    if (sep > 6) {
      double a = cmd.substring(6, sep).toDouble();
      double b = cmd.substring(sep + 1).toDouble();
      if (a >= 0.0 && b > 0.0) {
        PlantModel pm = pidCtrl.getPlantModel();
        pm.alpha = a;
        pm.beta  = b;
        pm.valid = true;
        pidCtrl.setPlantModel(pm);
        printLyapunovReport();
      }
    }
  }
}

// =============================================================================
// LCD & Push Buttons
// =============================================================================
void updateLcd() {
  char l0[17], l1[17];

  if (cycleState == STATE_FAULT) {
    lcdPrint(0, "!! FAULT !!     ");
    lcdPrint(1, "ABT=Reset ChkTC ");
    return;
  }
  if (fanForced && !isRunning) {
    snprintf(l0, sizeof(l0), "T=%-5.1f COOLING ", lastValidTemp);
    snprintf(l1, sizeof(l1), "Fan ON  Wait... ");
    lcdPrint(0, l0); lcdPrint(1, l1);
    return;
  }
  if (selectingMode && !isRunning) {
    if (pythonProfileLoaded) {
      snprintf(l0, sizeof(l0), "[PY] %-11s", pythonProfileName);
    } else if (selectedMode <= 3) {
      snprintf(l0, sizeof(l0), "[M%d] %-11s", selectedMode, getModeName());
    } else {
      snprintf(l0, sizeof(l0), "[M4] L%3.0f P%3.0f  ", customLiquidus, customPeakTemp);
    }
    lcdPrint(0, l0);
    lcdPrint(1, "STR=OK ABT <<MOD");
    return;
  }
  if (cycleState == STATE_DONE && !isRunning) {
    snprintf(l0, sizeof(l0), "T=%-5.1f  DONE!  ", lastValidTemp);
    lcdPrint(0, l0);
    lcdPrint(1, "STR=Again CHG-M ");
    return;
  }
  if (!isRunning && idleReady) {
    snprintf(l0, sizeof(l0), "T=%-5.1f  M%d     ", lastValidTemp, selectedMode);
    lcdPrint(0, l0);
    lcdPrint(1, "STR=Go ABT CHG-M");
    return;
  }
  if (cycleState == STATE_STEPTEST) {
    snprintf(l0, sizeof(l0), "T=%-5.1f STEPTEST", lastValidTemp);
    snprintf(l1, sizeof(l1), "D=%3.0f%% t+%4ds  ", stepId.dutyPct(), totalElapsed);
    lcdPrint(0, l0); lcdPrint(1, l1);
    return;
  }
  if (isRunning) {
    snprintf(l0, sizeof(l0), "T=%-5.1f %s", lastValidTemp, WAYPOINT_SHORT[waypointIndex]);
    if (cycleState == STATE_SOAKING && waypointSoak[waypointIndex] > 0) {
      int soakLeft = waypointSoak[waypointIndex] - soakCounter;
      snprintf(l1, sizeof(l1), "Soak:%-3ds %s", soakLeft,
               lastStep.windupActive ? "AW:CLM" : "AW:OK ");
    } else {
      snprintf(l1, sizeof(l1), "Sp:%-3.0fC O:%3.0f%%  ", setpointC, lastStep.O_clamped);
    }
    lcdPrint(0, l0); lcdPrint(1, l1);
    return;
  }

  snprintf(l0, sizeof(l0), "T=%-5.1f  IDLE   ", lastValidTemp);
  lcdPrint(0, l0);
  lcdPrint(1, "STR=Start MOD=Md");
}

void updateButtons() {
  const unsigned long now = millis();
  modeDblClick = false;

  auto scan = [&](ButtonState& b) {
    bool cur = digitalRead(b.pin);
    b.pressed = false;
    if (cur != b.lastLevel && (now - b.lastEdgeMs) > DEBOUNCE_MS) {
      b.lastEdgeMs = now;
      b.lastLevel  = cur;
      if (cur == LOW) b.pressed = true;
    }
  };
  scan(btnStart);
  scan(btnAbort);

  bool curM = digitalRead(btnMode.pin);
  btnMode.pressed = false;
  if (curM != btnMode.lastLevel && (now - btnMode.lastEdgeMs) > DEBOUNCE_MS) {
    btnMode.lastEdgeMs = now;
    btnMode.lastLevel  = curM;
    if (curM == LOW) {
      btnMode.pressed = true;
      btnMode.clickCount++;
      if (btnMode.clickCount == 1) {
        btnMode.lastPressMs = now;
      } else if (btnMode.clickCount == 2) {
        if ((now - btnMode.lastPressMs) <= DBLCLICK_MS) modeDblClick = true;
        btnMode.clickCount = 0;
      }
    }
  }
  if (btnMode.clickCount == 1 && (now - btnMode.lastPressMs) > DBLCLICK_MS) {
    btnMode.clickCount = 0;
  }
}

void handleButtons() {
  if (cycleState == STATE_FAULT) {
    if (btnAbort.pressed) {
      cycleState    = STATE_IDLE;
      glitchCounter = 0;
      selectingMode = true;
      fanForced     = false;
      setFan(0);
      pidCtrl.reset(lastValidTemp, ZONE_COOLING);
      Serial.println(F("[RESET] Fault cleared by button."));
    }
    return;
  }

  if (selectingMode && !isRunning) {
    if (modeDblClick) {
      selectedMode = (selectedMode % 4) + 1;
      loadProfile(selectedMode);
      Serial.print(F("[MODE] Switched to M")); Serial.println(selectedMode);
    }
    if (btnStart.pressed) {
      selectingMode = false;
      idleReady     = true;
      Serial.print(F("[MODE] Confirmed M")); Serial.println(selectedMode);
    }
    return;
  }

  if (!isRunning) {
    if (btnStart.pressed && idleReady) {
      float t = thermocouple.readCelsius();
      if (isnan(t) || t < GLITCH_ZERO_MAX_C) t = lastValidTemp;
      startCycle(t);
    } else if (btnAbort.pressed) {
      selectingMode = true;
    } else if (modeDblClick) {
      selectedMode = (selectedMode % 4) + 1;
      loadProfile(selectedMode);
    }
    return;
  }

  if (btnAbort.pressed) {
    abortCycle("button_abort");
  }
}
