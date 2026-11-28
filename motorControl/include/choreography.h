#pragma once
/*
 * choreography.h -- THE SHOW. This is the file you edit for a new routine.
 *
 * Every row is   { start_ms, end_ms, AXIS, target_position_mm }
 *   "Move AXIS so it is AT target_position_mm at end_ms, starting the motion
 *    at start_ms." Positions are ABSOLUTE (0 = power-up position). Times are
 *    ms from that sequence's own trigger. Speed is derived from distance and
 *    duration. Axes not mentioned hold position.
 *   A row   { start_ms, HOME_DE }   clamps E down onto D mid-sequence: E only,
 *   D stays (see doc/sequence_homing.md).
*/
#include <Arduino.h>


// Global time scale for ALL rows of ALL sequences.
// Too small a value makes rule 3 (achievable move) fail to compile.
constexpr float TIME_MULT = 1.5f;
static_assert(TIME_MULT > 0, "TIME_MULT must be > 0");
 


constexpr uint32_t scaleMs(float t) { return (uint32_t)(t * TIME_MULT + 0.5f); }
// HOME_NONE is internal: the "axis" of a HOME row (it belongs to no single axis).
enum AxisId { A = 0, B = 1, C = 2, D = 3, E = 4, HOME_NONE = 5 };

// HOME_DE: use in place of the target position to insert a homing step, e.g.
//     { 7000, HOME_DE },
// At that time E is jogged towards D until both switches close, with D held
// still (the R command is different: there D moves too). The zero of E shifts
// to that point. No end time and no position:
// the duration depends on where the switches are. See doc/sequence_homing.md.
struct HomeTag {};
constexpr HomeTag HOME_DE = {};

struct Move {
  uint32_t start_ms;   // motion begins, ms after this sequence's trigger (already scaled)
  uint32_t end_ms;     // motion ends (axis is at pos_mm), ms after trigger (already scaled)
  AxisId   axis;
  float    pos_mm;     // ABSOLUTE target position, 0 = power-up position
  bool     is_home;    // HOME row: start_ms is when homing begins; end_ms/pos_mm unused

  constexpr Move(float start, float end, AxisId a, float pos)
    : start_ms(scaleMs(start)), end_ms(scaleMs(end)), axis(a), pos_mm(pos), is_home(false) {}
  constexpr Move(float start, HomeTag)
    : start_ms(scaleMs(start)), end_ms(scaleMs(start)), axis(HOME_NONE), pos_mm(0), is_home(true) {}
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
    { 6000, HOME_DE},
    // { 6000, 7000, D, -2},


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
