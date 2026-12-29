#pragma once
/*
 * sequence_checks.h -- compile-time verification of the three sequences.
 * Pure static_assert code: nothing here exists at runtime. Include it from
 * ONE file only (main.cpp) so each check runs once.
 *
 * "base" is derived, not configured: base = where PRE leaves each axis
 * (0 for axes PRE doesn't touch). A failure shows a message and, in the
 * "In instantiation of 'struct SeqError<INDEX, RULE, SEQ>'" line, the
 * INDEX (row, or axis number 0-4 for rule 4), the RULE and SEQ
 * (0 = PRE, 1 = MAIN, 2 = POST). Row numbers count rows AFTER PAIR()
 * expansion, in table order, starting at 0.
 *   1. end_ms > start_ms.
 *   2. Rows of the same axis are in chronological order in the table and
 *      do not overlap (start_ms >= previous end_ms; touching is fine).
 *      Rows of different axes may be in any order / overlap freely.
 *   3. The move is physically achievable from the position the axis is at
 *      when the row starts: the duration is long enough for the axis
 *      accel (a trapezoid/triangle profile exists) and the peak speed
 *      stays <= MAX_SPEED_MM_S and <= the ISR limit.
 *      Fix: lengthen the duration (or lower TIME_MULT's speed-up), shorten
 *      the distance, or raise the limits in config.h.
 *   4. End positions: MAIN must end every axis where MAIN started it
 *      (= base), so it can repeat. POST must end every axis at 0 mm.
 *      (PRE has no end rule.)
 *   5. CLAMP_D rows ({ start_ms, CLAMP_D }) are a barrier for D and E: every D or
 *      E row that starts before it must also END by its start_ms (D and E must
 *      be stopped when homing begins). A-C rows are unrestricted. HOME rows are exempt from rules 1 and 3
 *      (no end time, no distance) and don't affect any axis's tracked position.
 * Config sanity checks (positive STEPS_PER_MM etc.) live in config.h.
 * Needs C++11 constexpr (Arduino AVR default). The recursion depth limit
 * (-fconstexpr-depth, default 512) caps a table at roughly 200 rows;
 * raise the flag if you need more.
 */
#include "config.h"
#include "choreography.h"

// previous row (before row i) in sequence id on the same axis, or -1
constexpr int prevRow(int id, int i, int j) {
  return j < 0 ? -1 : (rowsOf(id)[j].axis == rowsOf(id)[i].axis ? j : prevRow(id, i, j - 1));
}
constexpr int prevRow(int id, int i) { return prevRow(id, i, i - 1); }
// last row in sequence id using axis ax, or -1
constexpr int lastRow(int id, int ax, int j) {
  return j < 0 ? -1 : (rowsOf(id)[j].axis == ax ? j : lastRow(id, ax, j - 1));
}

// Where each axis is when a sequence starts / ends, in steps.
// PRE starts at 0; MAIN starts where PRE ended; POST starts where MAIN ended.
constexpr int32_t baseSteps(int id, int ax);  // defined below (mutual recursion)
constexpr int32_t endSteps(int id, int ax) {
  return lastRow(id, ax, lenOf(id) - 1) < 0
           ? baseSteps(id, ax)
           : toSteps(rowsOf(id)[lastRow(id, ax, lenOf(id) - 1)].pos_mm, ax);
}
constexpr int32_t baseSteps(int id, int ax) { return id == 0 ? 0 : endSteps(id - 1, ax); }

// where the axis of row i is when row i starts
constexpr int32_t startSteps(int id, int i) {
  return prevRow(id, i) < 0
           ? baseSteps(id, rowsOf(id)[i].axis)
           : toSteps(rowsOf(id)[prevRow(id, i)].pos_mm, rowsOf(id)[i].axis);
}

// A profile of accel A (steps/s^2), peak <= vlim, covering D steps in T s
// exists iff (triangle fits) T^2*A >= 4D and the smaller root of
// v^2 - A*T*v + A*D = 0 is <= vlim.
constexpr bool feasible(float D, float T, float A, float vlim) {
  return (T * T * A >= 4 * D) && (vlim >= A * T / 2 || vlim * vlim - A * T * vlim + A * D <= 0);
}

constexpr bool rule1(int id, int i) {
  return rowsOf(id)[i].is_home || rowsOf(id)[i].end_ms > rowsOf(id)[i].start_ms;
}
constexpr bool rule2(int id, int i) {
  return prevRow(id, i) < 0 || rowsOf(id)[i].start_ms >= rowsOf(id)[prevRow(id, i)].end_ms;
}
constexpr bool rule3(int id, int i) {
  return rowsOf(id)[i].is_home ||
         feasible((float)absI(toSteps(rowsOf(id)[i].pos_mm, rowsOf(id)[i].axis) - startSteps(id, i)),
                  (rowsOf(id)[i].end_ms - rowsOf(id)[i].start_ms) * 0.001f,
                  ACCEL_MM_S2[rowsOf(id)[i].axis] * STEPS_PER_MM[rowsOf(id)[i].axis],
                  vLimitSteps(rowsOf(id)[i].axis));
}
// per axis: PRE free; MAIN ends where it began; POST ends at 0
constexpr bool rule4(int id, int ax) {
  return id == 0 ? true
       : id == 1 ? endSteps(1, ax) == baseSteps(1, ax)
                 : endSteps(2, ax) == 0;
}
// HOME row i: every D or E row j (from j down to 0) that starts before it also ends by its start
constexpr bool homeBarrierOk(int id, int i, int j) {
  return j < 0 ? true
       : (((rowsOf(id)[j].axis != D && rowsOf(id)[j].axis != E)
           || rowsOf(id)[j].start_ms >= rowsOf(id)[i].start_ms || rowsOf(id)[j].end_ms <= rowsOf(id)[i].start_ms)
          && homeBarrierOk(id, i, j - 1));
}
constexpr bool rule5(int id, int i) {
  return !rowsOf(id)[i].is_home || homeBarrierOk(id, i, lenOf(id) - 1);
}
constexpr bool rowOk(int rule, int id, int i) {
  return rule == 1 ? rule1(id, i) : rule == 2 ? rule2(id, i) : rule == 3 ? rule3(id, i) : rule5(id, i);
}
// first row of sequence id breaking rule 1, 2, 3 or 5, or -1
constexpr int firstBadRow(int id, int rule, int i) {
  return i >= lenOf(id) ? -1 : (rowOk(rule, id, i) ? firstBadRow(id, rule, i + 1) : i);
}
// first axis breaking rule 4, or -1
constexpr int firstBadAxis(int id, int ax) {
  return ax >= 5 ? -1 : (rule4(id, ax) ? firstBadAxis(id, ax + 1) : ax);
}

// Instantiating this with a bad Index triggers a static_assert whose compiler
// output names Index (row, or axis for rule 4), Rule and Seq (0=PRE 1=MAIN 2=POST).
template <int Index, int Rule, int Seq> struct SeqError {
  static_assert(Index < 0 || Rule != 1, "SEQUENCE rule 1: end_ms must be greater than start_ms (see <row, rule, seq> in the instantiation line; seq 0=PRE 1=MAIN 2=POST)");
  static_assert(Index < 0 || Rule != 2, "SEQUENCE rule 2: same-axis rows overlap or are out of order (see <row, rule, seq>; seq 0=PRE 1=MAIN 2=POST)");
  static_assert(Index < 0 || Rule != 3, "SEQUENCE rule 3: move too fast/short for ACCEL_MM_S2, MAX_SPEED_MM_S or ISR rate - lengthen it (see <row, rule, seq>; seq 0=PRE 1=MAIN 2=POST)");
  static_assert(Index < 0 || Rule != 5, "SEQUENCE rule 5: a D or E row starts before this HOME row but ends after it - D and E must be stopped when homing starts (see <row, rule, seq>; row = the HOME row; seq 0=PRE 1=MAIN 2=POST)");
  static_assert(Index < 0 || Rule != 4 || Seq != 1, "SEQUENCE rule 4: MAIN_SEQUENCE must end this axis (index = axis 0-4) where it started, i.e. at the PRE end position, so it can repeat");
  static_assert(Index < 0 || Rule != 4 || Seq != 2, "SEQUENCE rule 4: POST_SEQUENCE must end this axis (index = axis 0-4) at 0 mm");
};
#define SEQ_CHECK(id)                                                                  \
  static_assert(sizeof(SeqError<firstBadRow(id, 1, 0), 1, id>) > 0, "rule 1 failed"); \
  static_assert(sizeof(SeqError<firstBadRow(id, 2, 0), 2, id>) > 0, "rule 2 failed"); \
  static_assert(sizeof(SeqError<firstBadRow(id, 3, 0), 3, id>) > 0, "rule 3 failed"); \
  static_assert(sizeof(SeqError<firstBadRow(id, 5, 0), 5, id>) > 0, "rule 5 failed"); \
  static_assert(sizeof(SeqError<firstBadAxis(id, 0),   4, id>) > 0, "rule 4 failed")
SEQ_CHECK(0);
SEQ_CHECK(1);
SEQ_CHECK(2);
