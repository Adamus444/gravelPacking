#pragma once
/*
 * choreography.h -- THE SHOW. This is the file you edit for a new routine.
 *
 * Every row is   { start_ms, end_ms, AXIS, target_position_mm }
 *   "Move AXIS so it is AT target_position_mm at end_ms, starting the motion
 *    at start_ms." Positions are ABSOLUTE (0 = power-up position). Times are
 *    ms from that sequence's own trigger. Speed is derived from distance and
 *    duration. Axes not mentioned hold position.
 *   A row   { start_ms, CLAMP_D }   clamps D onto E mid-sequence: D only,
 *   E stays (see doc/sequence_homing.md).
 *   A row   { start_ms, end_ms, AXIS, CLAMP_DEPTH }   moves AXIS to the
 *   runtime clamp depth (default CLAMP_DEPTH_DEFAULT_MM, changed via serial 'V').
*/
#include <Arduino.h>
#include "config.h"


// Global time scale for ALL rows of ALL sequences.
// Too small a value makes rule 3 (achievable move) fail to compile.
constexpr float TIME_MULT = 1.5f;
static_assert(TIME_MULT > 0, "TIME_MULT must be > 0");
 


constexpr uint32_t scaleMs(float t) { return (uint32_t)(t * TIME_MULT + 0.5f); }
// HOME_NONE is internal: the "axis" of a CLAMP_D row (it belongs to no single axis).
enum AxisId { A = 0, B = 1, C = 2, D = 3, E = 4, HOME_NONE = 5 };

// CLAMP_D: use in place of the target position to insert a clamp step, e.g.
//     { 6000, CLAMP_D },
// At that time D is jogged towards E until both switches close, with E held
// still (the R command is different: there both D and E move). The zero of D
// shifts to that point. No end time and no position: the duration depends on
// where the switches are. See doc/sequence_homing.md.
struct ClampTag {};
constexpr ClampTag CLAMP_D = {};

// CLAMP_DEPTH: use in place of a fixed target position (e.g. -2) so you can
// change how far the axis pushes past 0 over serial with 'V<mm>' + Enter.
// Compile-time checks use CLAMP_DEPTH_DEFAULT_MM from config.h.
struct ClampDepthTag {};
constexpr ClampDepthTag CLAMP_DEPTH = {};

struct Move {
  uint32_t start_ms;        // motion begins, ms after this sequence's trigger (already scaled)
  uint32_t end_ms;          // motion ends (axis is at pos_mm), ms after trigger (already scaled)
  AxisId   axis;
  float    pos_mm;          // ABSOLUTE target position, 0 = power-up position
  bool     is_home;         // CLAMP_D row: start_ms is when clamping begins; end_ms/pos_mm unused
  bool     use_clamp_depth; // true: use runtime clampDepthMm instead of pos_mm

  constexpr Move(float start, float end, AxisId a, float pos)
    : start_ms(scaleMs(start)), end_ms(scaleMs(end)), axis(a), pos_mm(pos), is_home(false), use_clamp_depth(false) {}
  constexpr Move(float start, ClampTag)
    : start_ms(scaleMs(start)), end_ms(scaleMs(start)), axis(HOME_NONE), pos_mm(0), is_home(true), use_clamp_depth(false) {}
  constexpr Move(float start, float end, AxisId a, ClampDepthTag)
    : start_ms(scaleMs(start)), end_ms(scaleMs(end)), axis(a), pos_mm(CLAMP_DEPTH_DEFAULT_MM), is_home(false), use_clamp_depth(true) {}
};
constexpr float BASE = 40;

// PRE: power-up (0) -> base. The base is whatever this leaves each axis at.
constexpr Move PRE_SEQUENCE[] = {
  { 0, 2000, B, BASE },
  { 0, 2000, C, BASE },
  { 0, 2000, D, BASE },
  { 0, 2000, E, BASE },
};

// MAIN: starts at base, must end at base (rule 4) so it can repeat.
constexpr Move MAIN_SEQUENCE[] = {
    { 0000, 5000, A,  270 },
    { 7000, 13000, A,  0 },
    
    { 8000, 9000, B, -1},
    { 8000, 9000, C, -1},
    
    { 11000, 12000, B, BASE},
    { 11000, 12000, C, BASE},

    { 5000, 6000, D, 0},
    { 5000, 6000, E, 0},
    { 6000, CLAMP_D },
    { 6500, 7000, D, CLAMP_DEPTH },


    { 14000, 15000, D, BASE},
    { 14000, 15000, E, BASE},
};

// POST: base -> 0 on every axis (rule 4). Axes already at 0 need no row.
constexpr Move POST_SEQUENCE[] = {
  { 0, 2000, B, 0 },
  { 0, 2000, C, 0 },
  { 0, 2000, D, 0 },
  { 0, 2000, E, 0 },
};


// dont touch
constexpr int PRE_LEN  = sizeof(PRE_SEQUENCE)  / sizeof(PRE_SEQUENCE[0]);
constexpr int MAIN_LEN = sizeof(MAIN_SEQUENCE) / sizeof(MAIN_SEQUENCE[0]);
constexpr int POST_LEN = sizeof(POST_SEQUENCE) / sizeof(POST_SEQUENCE[0]);

// Sequence ids used throughout: 0 = PRE, 1 = MAIN, 2 = POST
constexpr const Move* rowsOf(int id) {
  return id == 0 ? PRE_SEQUENCE : id == 1 ? MAIN_SEQUENCE : POST_SEQUENCE;
}
constexpr int lenOf(int id) { return id == 0 ? PRE_LEN : id == 1 ? MAIN_LEN : POST_LEN; }
constexpr int MAX_LEN =
  (PRE_LEN > MAIN_LEN ? (PRE_LEN > POST_LEN ? PRE_LEN : POST_LEN)
                      : (MAIN_LEN > POST_LEN ? MAIN_LEN : POST_LEN));
