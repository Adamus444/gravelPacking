/*
 * stepper.cpp -- step generation: Timer1 ISR, motion profile, jog.
 * This is the ONLY file that touches the step/dir pins. The rest of the
 * program talks to it through stepper.h.
 *
 * ---------------------------------------------------------------------
 * MOTION PROFILE
 * ---------------------------------------------------------------------
 *  Each move is a symmetric trapezoid (triangle if too short to cruise):
 *  accelerate at A = ACCEL_MM_S2, cruise, decelerate at A. Given distance
 *  D (steps) and duration T (s), the cruise speed that covers D in exactly
 *  T is the smaller root of v^2 - A*T*v + A*D = 0:
 *        v = 2D / (T + sqrt(T^2 - 4D/A))            (computed in startAxisMove())
 *  The ISR does not know about time, only about steps: it ramps the rate
 *  up by a fixed amount per tick, and starts ramping down when
 *  stepsRemaining <= decelSteps (= v^2 / 2A). The move therefore always
 *  emits exactly the right number of steps. The last step lands at or
 *  slightly BEFORE end_ms, never after: host simulation of this exact ISR
 *  logic gave 3-20 ms early on 0.2-10 s moves (the ramp starts at a
 *  non-zero floor speed and the final step precedes the ideal stop).
 *  Set ACCEL_MM_S2 huge to get (almost) constant-speed moves: ramps vanish
 *  because the ramp floor then exceeds the cruise speed.
 *  The ramp starts/ends at a small non-zero speed (sqrt(A) steps/s) so the
 *  last step is never stuck waiting on a rate that has decayed to zero.
 *
 * ---------------------------------------------------------------------
 * DESIGN
 * ---------------------------------------------------------------------
 *  - Step/dir pins are resolved to raw AVR port register + bitmask ONCE in
 *    stepperInit(); hot paths use direct register writes, not digitalWrite().
 *  - All step pulses come from a Timer1 Compare-Match ISR at ISR_FREQ_HZ.
 *    Each axis has a 32-bit phase accumulator (Q0.32 steps/tick): every tick
 *    phase += rate, and a carry out of the top bit emits one step. Rate is
 *    also Q0.32 steps/tick and is ramped inside the ISR with integer adds.
 *  - Max step rate is ISR_FREQ_HZ / 2 (a step takes a high tick and a low
 *    tick). The ISR runs 5 axes x (3-4 32-bit ops + volatile loads/stores)
 *    per tick, so ISR_FREQ_HZ is a CPU-budget tradeoff: 10 kHz was chosen
 *    to leave headroom with all 5 axes moving at once. If you raise it,
 *    measure ISR time (toggle a spare pin) first.
 *  - Sequence moves pulse both motors of an axis; per-motor direction is
 *    handled by DIR_SIGN (mirrored mounting). A jog can pulse just one
 *    motor (AxisState.motorMask).
 *
 * ---------------------------------------------------------------------
 * HAZARDS / NOTES FOR FUTURE EDITS
 * ---------------------------------------------------------------------
 *  - Many step/dir pins share one AVR PORT (e.g. pins 46 and 47 are both
 *    PORTL). `*reg |= mask` is a non-atomic read-modify-write on the Mega's
 *    extended I/O registers, so ANY write to a motor pin register from
 *    outside the ISR must be inside noInterrupts()/interrupts(), or the ISR
 *    can be interrupted mid-RMW and a step edge gets lost or stuck.
 *  - startAxisMove()/jogAxis() refuse (return false) while the axis is still
 *    finishing the previous move. Float math (sqrtf etc.) is done BEFORE
 *    interrupts are disabled.
 *  - No soft travel limits are enforced. Moves into negative positions are
 *    allowed and intentional.
 */
#include <Arduino.h>
#include "stepper.h"
#include "config.h"

// ---------------------------------------------------------------------
// Runtime state (private to this file)
// ---------------------------------------------------------------------
static volatile uint8_t *stepReg[5][2];
static uint8_t stepMask[5][2];
static volatile uint8_t *dirReg[5][2];
static uint8_t dirMask[5][2];

// Rates are Q0.32 steps/tick (2^32 = one step per tick; max used is 2^31).
struct AxisState {
  volatile int32_t  stepsRemaining; // steps still to emit
  volatile int32_t  decelSteps;     // start ramping down at this many remaining
  volatile uint32_t phase;          // accumulator; carry out = step
  volatile uint32_t v;              // current rate
  volatile uint32_t vCruise;        // peak rate
  volatile uint32_t vFloor;         // start/end rate
  volatile uint32_t accel;          // rate change per tick
  volatile uint8_t  motorMask;      // bit0 = motor 0, bit1 = motor 1: which get step pulses
  volatile bool     pulseHigh;
  volatile bool     active;
};
static volatile AxisState axisState[5];

// Loop-side only
static int32_t posSteps[5] = {0, 0, 0, 0, 0};  // commanded absolute position, steps
static int8_t  moveDir[5]  = {0, 0, 0, 0, 0};  // direction of the running remembered move; 0 for a jog

// ---------------------------------------------------------------------
// Fast pin resolution: bind once at init, use raw register writes after.
// ---------------------------------------------------------------------
static void resolveFastPin(uint8_t pin, volatile uint8_t *&reg, uint8_t &mask) {
  reg  = portOutputRegister(digitalPinToPort(pin));
  mask = digitalPinToBitMask(pin);
}

void stepperInit() {
  for (uint8_t axis = 0; axis < 5; axis++) {
    for (uint8_t m = 0; m < 2; m++) {
      pinMode(MOTOR_PINS[axis][m].step, OUTPUT);
      pinMode(MOTOR_PINS[axis][m].dir, OUTPUT);
      resolveFastPin(MOTOR_PINS[axis][m].step, stepReg[axis][m], stepMask[axis][m]);
      resolveFastPin(MOTOR_PINS[axis][m].dir,  dirReg[axis][m],  dirMask[axis][m]);
    }
    axisState[axis].stepsRemaining = 0;
    axisState[axis].decelSteps = 0;
    axisState[axis].phase = 0;
    axisState[axis].v = 0;
    axisState[axis].vCruise = 0;
    axisState[axis].vFloor = 0;
    axisState[axis].accel = 0;
    axisState[axis].motorMask = 3;
    axisState[axis].pulseHigh = false;
    axisState[axis].active = false;
  }

  // Timer1 CTC, prescaler 8: OCR1A = F_CPU/8/ISR_FREQ_HZ - 1
  noInterrupts();
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1  = 0;
  OCR1A  = (F_CPU / 8UL / ISR_FREQ_HZ) - 1;
  TCCR1B |= (1 << WGM12);  // CTC mode
  TCCR1B |= (1 << CS11);   // prescaler 8
  TIMSK1 |= (1 << OCIE1A);
  interrupts();
}

// ---------------------------------------------------------------------
// Step ISR -- keep this short: integer add/compare only, no division/float.
// Per tick, per active axis: lower last tick's pulse, update the rate
// (ramp down once stepsRemaining <= decelSteps, else ramp up to vCruise),
// then phase += rate and emit a step on carry.
// ---------------------------------------------------------------------
ISR(TIMER1_COMPA_vect) {
  for (uint8_t axis = 0; axis < 5; axis++) {
    volatile AxisState &s = axisState[axis];
    if (!s.active) continue;

    if (s.pulseHigh) {
      *stepReg[axis][0] &= ~stepMask[axis][0];
      *stepReg[axis][1] &= ~stepMask[axis][1];
      s.pulseHigh = false;
    }

    if (s.stepsRemaining > 0) {
      uint32_t v = s.v;
      uint32_t a = s.accel;
      if (s.stepsRemaining <= s.decelSteps) {
        v = (v - s.vFloor > a) ? v - a : s.vFloor;
      } else {
        v = (s.vCruise - v > a) ? v + a : s.vCruise;
      }
      s.v = v;

      uint32_t old = s.phase;
      uint32_t p = old + v;
      s.phase = p;
      if (p < old) { // carry -> step
        uint8_t mm = s.motorMask;
        if (mm & 1) *stepReg[axis][0] |= stepMask[axis][0];
        if (mm & 2) *stepReg[axis][1] |= stepMask[axis][1];
        s.pulseHigh = true;
        s.stepsRemaining--;
      }
    } else if (!s.pulseHigh) {
      s.active = false; // all steps emitted and last pulse lowered
    }
  }
}

// steps/s -> Q0.32 steps/tick, clamped to 2^31 (the ISR_FREQ_HZ/2 limit)
static uint32_t toFix(float stepsPerSec) {
  float f = stepsPerSec * (4294967296.0f / (float)ISR_FREQ_HZ);
  if (f > 2147483648.0f) f = 2147483648.0f;
  return (uint32_t)f;
}

// ---------------------------------------------------------------------
// Shared arming code: emit |delta| steps on one axis (sign = direction) with
// a trapezoid/triangle of peak vPeak (steps/s) and accel A (steps/s^2).
// motorMask selects the motors that move (bit0 = motor 0, bit1 = motor 1);
// the other motor's step AND dir pins are left alone.
// Does NOT touch posSteps -- callers decide whether the move is "remembered".
// Float math first; interrupts are off only for the short commit.
// Caller guarantees the axis is idle and delta != 0.
// ---------------------------------------------------------------------
static void commitMove(uint8_t axis, uint8_t motorMask, int32_t delta, float vPeak, float A) {
  float vFloor = sqrtf(A);
  if (vFloor > vPeak) vFloor = vPeak;
  int32_t decelSteps = (int32_t)(vPeak * vPeak / (2.0f * A) + 0.5f);

  uint32_t accelFix = toFix(A / (float)ISR_FREQ_HZ);    // (steps/s)/tick
  if (accelFix == 0) accelFix = 1;
  uint32_t cruiseFix = toFix(vPeak);
  uint32_t floorFix  = toFix(vFloor);
  if (floorFix == 0) floorFix = 1;
  if (cruiseFix < floorFix) cruiseFix = floorFix;

  int8_t dir = (delta > 0) ? 1 : -1;

  noInterrupts();
  for (uint8_t m = 0; m < 2; m++) {
    if (!(motorMask & (1 << m))) continue;
    if (dir * DIR_SIGN[axis][m] >= 0) *dirReg[axis][m] |= dirMask[axis][m];
    else                              *dirReg[axis][m] &= ~dirMask[axis][m];
  }
  axisState[axis].stepsRemaining = labs(delta);
  axisState[axis].decelSteps = decelSteps;
  axisState[axis].phase = 0;
  axisState[axis].v = floorFix;
  axisState[axis].vCruise = cruiseFix;
  axisState[axis].vFloor = floorFix;
  axisState[axis].accel = accelFix;
  axisState[axis].motorMask = motorMask;
  axisState[axis].pulseHigh = false;
  axisState[axis].active = true;
  interrupts();
}

// ---------------------------------------------------------------------
// Arm a move: go to absolute target_mm, taking duration_ms. Returns false
// if the axis is still busy (caller retries). Updates the tracked position.
// ---------------------------------------------------------------------
bool startAxisMove(uint8_t axis, float target_mm, uint32_t duration_ms) {
  if (axisState[axis].active) return false;

  int32_t target = toSteps(target_mm, axis);
  int32_t delta  = target - posSteps[axis];
  if (delta == 0) return true;

  float D = (float)labs(delta);                         // steps
  float T = (float)duration_ms * 0.001f;                // s
  float A = ACCEL_MM_S2[axis] * STEPS_PER_MM[axis];     // steps/s^2

  float disc = T * T - 4.0f * D / A;
  if (disc < 0) disc = 0;                               // rule 3 rules this out at compile time
  float vPeak  = 2.0f * D / (T + sqrtf(disc));          // steps/s

  commitMove(axis, 3, delta, vPeak, A);                 // both motors
  posSteps[axis] = target;
  moveDir[axis] = (delta > 0) ? 1 : -1;
  return true;
}

// ---------------------------------------------------------------------
// JOG: step one motor (motorMask 1 = motor 0, 2 = motor 1) or both (3) of an
// axis by a relative distance WITHOUT updating posSteps, so the firmware's
// idea of "where the axis is" stays put while the metal moves. Net effect:
// the machine's 0 / base reference shifts by the jogged amount.
// Returns false if the axis is busy. Constant JOG_SPEED_MM_S, shortened to a
// triangle profile for tiny jogs.
// ---------------------------------------------------------------------
bool jogAxis(uint8_t axis, uint8_t motorMask, float mm, int32_t &stepsOut) {
  stepsOut = 0;
  if (axisState[axis].active) return false;

  int32_t delta = toSteps(mm, axis);
  stepsOut = delta;
  if (delta == 0) return true;

  float D = (float)labs(delta);
  float A = ACCEL_MM_S2[axis] * STEPS_PER_MM[axis];
  float vPeak = JOG_SPEED_MM_S * STEPS_PER_MM[axis];
  float vTri  = sqrtf(A * D);                           // peak of a pure triangle over D
  if (vTri < vPeak) vPeak = vTri;

  commitMove(axis, motorMask, delta, vPeak, A);         // posSteps deliberately NOT updated
  moveDir[axis] = 0;
  return true;
}

// posSteps is where the running move ends up; the steps not yet emitted are
// still to come.
float axisPositionMm(uint8_t axis) {
  noInterrupts();
  int32_t remaining = axisState[axis].stepsRemaining;
  interrupts();
  return (float)(posSteps[axis] - moveDir[axis] * remaining) / STEPS_PER_MM[axis];
}

// ---------------------------------------------------------------------
// Graceful stop. The ISR starts ramping down once stepsRemaining <= decelSteps,
// so cutting stepsRemaining (and decelSteps) down to the steps the ramp needs
// from the current speed makes it brake at once, with the normal accel.
// posSteps already holds the END of the move, so it is pulled back by the
// steps that will never be emitted.
// ---------------------------------------------------------------------
void stopAllAxes() {
  for (uint8_t axis = 0; axis < 5; axis++) {
    noInterrupts();
    uint32_t v = axisState[axis].v;
    bool moving = axisState[axis].active && axisState[axis].stepsRemaining > 0;
    interrupts();
    if (!moving) continue;

    float vs = (float)v * ((float)ISR_FREQ_HZ / 4294967296.0f);        // steps/s
    float A  = ACCEL_MM_S2[axis] * STEPS_PER_MM[axis];
    int32_t brake = (int32_t)(vs * vs / (2.0f * A)) + 2;               // ramp-down steps (+2 margin)

    noInterrupts();
    int32_t remaining = axisState[axis].stepsRemaining;
    if (brake < remaining) {
      axisState[axis].stepsRemaining = brake;
      axisState[axis].decelSteps = brake;
      posSteps[axis] -= moveDir[axis] * (remaining - brake);
    }
    interrupts();
  }
}

bool axisActive(uint8_t axis) {
  return axisState[axis].active;
}

bool anyAxisActive() {
  for (uint8_t axis = 0; axis < 5; axis++) {
    if (axisState[axis].active) return true;
  }
  return false;
}
