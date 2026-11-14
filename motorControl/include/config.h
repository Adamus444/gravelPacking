#pragma once
/*
 * config.h -- MACHINE configuration. Set once per machine, rarely touched.
 * Everything here is compile-time. The show itself (timings, positions)
 * lives in choreography.h.
 *
 * Note: the arrays below are only read at runtime by stepper.cpp. Other
 * files use them in compile-time checks only, so the compiler keeps a single
 * copy in RAM. Keep it that way (don't index these arrays from main.cpp).
 */

#include <Arduino.h>

//        PIN MAP
struct MotorPins { uint8_t step; uint8_t dir; };

const MotorPins MOTOR_PINS[5][2] = {
  /* A */ { {47, 46}, {45, 44} },
  /* B */ { {43, 42}, {41, 40} },
  /* C */ { {39, 38}, {37, 36} },
  /* D */ { {35, 34}, {33, 32} },
  /* E */ { {31, 30}, {29, 28} },
};

const uint8_t START_BUTTON_PIN = 2;   // wired to GND, uses INPUT_PULLUP
const char    PRE_BYTE   = 'P';       // serial: run PRE_SEQUENCE  (only accepted at 0)
const char    START_BYTE = 'S';       // serial / button: run MAIN_SEQUENCE (only at base)
const char    POST_BYTE  = 'Z';       // serial: run POST_SEQUENCE (only at base)
const char    HOME_BYTE  = 'R';       // serial: rezero, go to switches on D and E. only accepted at 0

//      MECHANICAL CONFIG (all compile-time)
constexpr float STEPS_PER_MM[5]   = { 13.333f, 13.333f, 13.333f, 13.333f, 13.333f };
constexpr float MAX_SPEED_MM_S[5] = { 100, 100, 100, 100, 100 };
// Higher = shorter ramps but more stall
// risk. Rule 3 rejects moves too short for this accel.
constexpr float ACCEL_MM_S2[5]    = { 150, 150, 150, 150, 150 };

// Manual jog (serial 'J' command): cruise speed and per-command distance cap.
// Jogs use ACCEL_MM_S2 for their ramps and never change the tracked position.
constexpr float JOG_SPEED_MM_S = 10;   // keep modest: you are positioning by eye
constexpr float JOG_MAX_MM     = 100;  // reject typos like JA0 5000
constexpr uint32_t JOG_LINE_TIMEOUT_MS = 2000; // max gap between typed chars of a J line

// Per-motor direction sign, for mirrored mounting on a given axis.
const int8_t DIR_SIGN[5][2] = {
  { -1, 1 },
  { 1, -1 },
  { 1, -1 },
  { -1, -1 },
  { 1, -1 },
};




// TIMER / ISR CONFIG
// Max achievable step rate per axis is ISR_FREQ_HZ / 2.
constexpr uint32_t ISR_FREQ_HZ = 5000; // 50us tick -> 2.5kHz max step rate/axis

// ---------------------------------------------------------------------
// 4. DERIVED HELPERS + CONFIG SANITY CHECKS (compile-time; C++11 constexpr)
// ---------------------------------------------------------------------
constexpr int32_t toSteps(float mm, int ax) {
  return (int32_t)(mm * STEPS_PER_MM[ax] + (mm >= 0 ? 0.5f : -0.5f));
}
constexpr int32_t absI(int32_t x) { return x < 0 ? -x : x; }
constexpr float   minF(float a, float b) { return a < b ? a : b; }
constexpr float   vLimitSteps(int ax) {
  return minF(MAX_SPEED_MM_S[ax] * STEPS_PER_MM[ax], ISR_FREQ_HZ / 2.0f);
}

constexpr bool cfgOk(int a) {
  return a >= 5 ? true : (STEPS_PER_MM[a] > 0 && MAX_SPEED_MM_S[a] > 0 && ACCEL_MM_S2[a] > 0 && cfgOk(a + 1));
}
static_assert(cfgOk(0), "STEPS_PER_MM, MAX_SPEED_MM_S and ACCEL_MM_S2 must all be > 0");

constexpr bool jogOk(int a) {
  return a >= 5 ? true : (JOG_SPEED_MM_S * STEPS_PER_MM[a] <= vLimitSteps(a) && jogOk(a + 1));
}
static_assert(JOG_SPEED_MM_S > 0 && JOG_MAX_MM > 0, "JOG_SPEED_MM_S and JOG_MAX_MM must be > 0");
static_assert(jogOk(0), "JOG_SPEED_MM_S exceeds MAX_SPEED_MM_S or the ISR step-rate limit on some axis");

// Homing, rezero config
// #ifndef HOME_BYTE
// #define HOME_BYTE 'R'
// #endif

#define HOME_E0_PIN       18       // <-- your real pins: switch for E motor 0
#define HOME_E1_PIN       19       //                      switch for E motor 1
#define HOME_DIR_E        (-1)    // sign of "towards D / the switches"; swap if it runs away
#define HOME_STEP_MM      0.2f    // increment between switch checks (= max overshoot)
#define HOME_MAX_MM       200.0f  // per motor: give up if its switch isn't found by then