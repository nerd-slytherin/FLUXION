#ifndef FLUXION_PROFILES_H
#define FLUXION_PROFILES_H

#include <stdint.h>

// =============================================================================
// FLUXION — Solder Paste Reflow Profiles (IPC-7801A / Table I Reference Limits)
// =============================================================================

static const int NUM_WAYPOINTS = 6;

enum ReflowProfileId : uint8_t {
  PROFILE_SAC305   = 1,
  PROFILE_SN63PB37 = 2,
  PROFILE_BISMUTH  = 3,
  PROFILE_CUSTOM   = 4
};

struct ReflowProfile {
  ReflowProfileId id;
  const char* name;
  const char* shortName;
  float liquidusC;
  float overTempC;
  float temps[NUM_WAYPOINTS];
  int   soakSeconds[NUM_WAYPOINTS];
  int   timeoutSeconds[NUM_WAYPOINTS];
};

// Waypoint labels matching canonical 5-phase reflow structure:
// WP0: START, WP1: PREHEAT, WP2: SOAK 1, WP3: SOAK 2, WP4: REFLOW/DWELL, WP5: COOL-DOWN
static const char* const WAYPOINT_LABELS[NUM_WAYPOINTS] = {
  "START", "PREHEAT", "SOAK1", "SOAK2", "REFLOW", "COOLING"
};

static const char* const WAYPOINT_SHORT[NUM_WAYPOINTS] = {
  "START  ", "PREHEAT", "SOAK-1 ", "SOAK-2 ", "REFLOW ", "COOLING"
};

// Built-in profiles aligned to IPC-7801A / Project Report Table I:
// 1. SAC305 (Lead-Free): Liquidus 217 C, Peak 245 C (limit <= 260 C, 20-40 s hold)
// 2. Sn63Pb37 (Leaded):  Liquidus 183 C, Peak 220 C (limit <= 235 C, 10-30 s hold)
// 3. Low-Temp Bismuth:   Liquidus 138 C, Peak 170 C
static const ReflowProfile BUILTIN_PROFILES[3] = {
  {
    PROFILE_SAC305,
    "SAC305",
    "SAC305",
    217.0f,
    280.0f,
    { 25.0f, 150.0f, 175.0f, 200.0f, 245.0f, 25.0f },
    { 0,     45,     40,     35,     25,     0     },
    { 60,    360,    240,    240,    360,    900   }
  },
  {
    PROFILE_SN63PB37,
    "Sn63Pb37",
    "Sn63Pb",
    183.0f,
    250.0f,
    { 25.0f, 130.0f, 150.0f, 175.0f, 220.0f, 25.0f },
    { 0,     45,     35,     30,     20,     0     },
    { 60,    300,    240,    240,    300,    900   }
  },
  {
    PROFILE_BISMUTH,
    "Bismuth",
    "LowTmp",
    138.0f,
    205.0f,
    { 25.0f, 100.0f, 125.0f, 138.0f, 170.0f, 25.0f },
    { 0,     40,     30,     35,     20,     0     },
    { 60,    240,    200,    200,    260,    900   }
  }
};

#endif // FLUXION_PROFILES_H
