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

// Per-motor direction sign, for mirrored mounting on a given axis.
const int8_t DIR_SIGN[5][2] = {
  { -1, 1 },
  { 1, -1 },
  { 1, -1 },
  { -1, -1 },
  { 1, -1 },
};


// SERIAL COMMANDS. Capital letters only, all single bytes.
// Commands taking arguments (J, M, R, F, V, I) are followed by the argument and Enter.
//
// 1. AUTOMATIC: run the tables in choreography.h
const uint8_t START_BUTTON_PIN = 2;   // wired to GND, uses INPUT_PULLUP
const char    PRE_BYTE   = 'P';       // run PRE_SEQUENCE  (only at 0)
const char    START_BYTE = 'S';       // run MAIN_SEQUENCE (only at base). The button sends this too
const char    POST_BYTE  = 'Z';       // run POST_SEQUENCE (only at base)

// 2. MANUAL: you drive the machine
const char    HOME_BYTE  = 'R';       // R<D|B> + Enter: square opposing axes against their switches (only at 0)
const char    CLAMP_BYTE = 'F';       // F<D|E|C> + Enter: move 1 axis to the switches, keep the other still (only at 0)
const char    MOVE_BYTE  = 'M';       // M<axis><pos in mm> + Enter: move normally (position is remembered)
const char    JOG_BYTE   = 'J';       // J<axis><motor><mm> + Enter: move without remembering (shifts zero)
const char    CLAMP_DEPTH_BYTE = 'V'; // V<mm> + Enter: set runtime clamp depth used by CLAMP_DEPTH rows (V + Enter reads it)
const char    ZERO_BYTE  = 'C';       // go to 0 mm on every axis
const char    STOP_BYTE  = 0x18;      // Ctrl+X: scram, ramp down whatever is running, then stop

const char    INFO_BYTE  = 'I';       // I<P|S[0|1]> + Enter: print machine info (works even while moving)
const char    INFO_POS_BYTE    = 'P'; // IP: print position of every axis
const char    INFO_SWITCH_BYTE = 'S'; // IS / IS0 / IS1: print switch states (1 = closed, 0 = open)

const char    CANCEL_BYTE = 'X';      // X: scrap the multi-byte command line being typed

// Runtime clamp depth for { start, end, AXIS, CLAMP_DEPTH } rows in choreography.h.
// Compile-time checks use the default value; 'V' changes it in RAM until reset.
constexpr float CLAMP_DEPTH_DEFAULT_MM = -2.0f;
constexpr float CLAMP_DEPTH_MAX_MM     = 20.0f; // reject typos like V-200

// Uncomment to print every row of a running sequence as it starts, e.g. "A -> 270.0 mm in 7500 ms".
#define REPORT_MOVES

//      MECHANICAL CONFIG (all compile-time)
constexpr float STEPS_PER_MM[5]   = { 13.333f, 13.333f, 13.333f, 13.333f, 13.333f };
constexpr float MAX_SPEED_MM_S[5] = { 100, 100, 100, 100, 100 };
// Higher = shorter ramps but more stall
// risk. Rule 3 rejects moves too short for this accel.
constexpr float ACCEL_MM_S2[5]    = { 150, 150, 150, 150, 150 };

// Manual jog (serial 'J' command), also the speed of homing and of 'C': cruise speed and per-command distance cap.
// Jogs use ACCEL_MM_S2 for their ramps and never change the tracked position.
constexpr float JOG_SPEED_MM_S = 10;   // keep modest: you are positioning by eye
constexpr float JOG_MAX_MM     = 100;  // reject typos like JA0 5000
constexpr uint32_t JOG_LINE_TIMEOUT_MS = 2000; // max gap between typed chars of a J or R line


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

// HOMING / SQUARING. D and E face each other; each has two motors (0 and 1).
// Switch m closes when motor m of D and motor m of E have met on that side.
// Homing is a loop of small jogs (HOME_STEP_MM) towards the switches, checking
// them between jogs. A side stops when its switch closes, the other keeps going
// until its own does: that is the squaring. Jogs are not remembered, so the
// spot where it ends becomes the new zero.
#define HOME_E0_PIN       18       // switch on side 0
#define HOME_E1_PIN       19       // switch on side 1
#define HOME_DIR_E        (-1)     // sign of "E towards D"
#define HOME_DIR_D        (1)      // sign of "D towards E" 
#define HOME_STEP_MM      0.2f     // increment between switch checks (= max overshoot)
#define HOME_MAX_MM       200.0f   // per side: give up if its switch isn't found by then
