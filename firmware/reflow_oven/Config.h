#ifndef FLUXION_CONFIG_H
#define FLUXION_CONFIG_H

// =============================================================================
// FLUXION — Hardware & Control Configuration
// Target: ESP32 DevKit V1 + 20 L, 1280 W, 230 V AC / 50 Hz Retrofitted Oven
// =============================================================================

// ─── I2C 16x2 LCD ────────────────────────────────────────────────────────────
#define LCD_ADDR              0x27
#define LCD_COLS              16
#define LCD_ROWS              2

// ─── MAX31855 Type-K Thermocouple (VSPI) ─────────────────────────────────────
#define MAX31855_DO_PIN       19    // MISO
#define MAX31855_CS_PIN        5    // Chip Select
#define MAX31855_CLK_PIN      18    // SCLK

// ─── Actuators & User Inputs ─────────────────────────────────────────────────
#define SSR_PIN                4    // Solid-State Relay control (active HIGH)
#define FAN_PIN               25    // Optional cooling fan PWM output (LEDC)
#define BTN_START_PIN         26    // Active LOW with INPUT_PULLUP
#define BTN_ABORT_PIN         27    // Active LOW with INPUT_PULLUP
#define BTN_MODE_PIN          14    // Active LOW with INPUT_PULLUP

#define FAN_LEDC_CH            0
#define FAN_LEDC_FREQ      25000
#define FAN_LEDC_BITS          8

// ─── Time-Proportional Control (TPC) Aligned to 50 Hz Mains ──────────────────
// At 50 Hz AC mains, one half-cycle = 10 ms.
// T_CYCLE_MS must be an integer multiple of 10 ms and << oven time constant tau.
// 2000 ms = 200 mains half-cycles (100 full AC cycles).
#define MAINS_HALF_CYCLE_MS   10UL
#define T_CYCLE_MS          2000UL
#define SAMPLE_PERIOD_MS    1000UL  // Discrete-time PID sample period (dt = 1.0 s)
#define TELEMETRY_PERIOD_MS 1000UL  // Serial telemetry output period

static_assert((T_CYCLE_MS % MAINS_HALF_CYCLE_MS) == 0,
              "T_CYCLE_MS must be an integer multiple of 50 Hz half-cycles (10 ms)");

// ─── Controller Saturation & Anti-Windup Limits ──────────────────────────────
#define O_MAX_PCT           100.0   // Maximum controller output (%)
#define O_MIN_PCT             0.0   // Minimum controller output (%)

// ─── Thermocouple Glitch Filter & Safety Limits ──────────────────────────────
#define GLITCH_ZERO_MAX_C     5.0f  // Reject bogus near-zero spikes (< 5 C)
#define GLITCH_RATE_HEAT_C   15.0f  // Max plausible rise per 1 s sample (heating)
#define GLITCH_RATE_COOL_C   35.0f  // Max plausible drop per 1 s sample (cooling)
#define GLITCH_MAX_CONSEC     3     // Consecutive errors before latching FAULT
#define ABSOLUTE_MAX_TEMP_C 295.0f  // Hard safety ceiling regardless of profile
#define SAFE_COOL_TEMP_C     55.0f  // Safe chamber threshold after cooling

// ─── Step-Test Safety Limits ─────────────────────────────────────────────────
#define STEPTEST_MAX_DUTY_PCT 80.0f
#define STEPTEST_MAX_TEMP_C  230.0f
#define STEPTEST_DEFAULT_S   180

// ─── Watchdog & UI Timings ───────────────────────────────────────────────────
#define WDT_TIMEOUT_S         12
#define DEBOUNCE_MS           40UL
#define DBLCLICK_MS          400UL

#endif // FLUXION_CONFIG_H
