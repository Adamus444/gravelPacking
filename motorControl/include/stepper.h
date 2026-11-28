#pragma once
/*
 * stepper.h -- the only interface to the step generator (see stepper.cpp).
 * Axes are numbered 0-4 (A-E); an AxisId converts implicitly.
 */
#include <Arduino.h>

// Call once from setup(): configures pins and starts the Timer1 step ISR.
void stepperInit();

// Move `axis` to the ABSOLUTE position target_mm, arriving duration_ms from
// now, and remember the new position. Returns false if the axis is still
// busy with a previous move (caller retries); true once armed (or if the
// axis is already there).
bool startAxisMove(uint8_t axis, float target_mm, uint32_t duration_ms);

// JOG: step one motor (motorMask 1 = motor 0, 2 = motor 1) or both (3) by a
// signed distance WITHOUT updating the remembered position, which shifts the
// machine's zero reference. stepsOut = the whole steps actually commanded.
// Returns false if the axis is busy.
bool jogAxis(uint8_t axis, uint8_t motorMask, float mm, int32_t &stepsOut);

// Where `axis` is right now, in mm from the current zero (accounts for steps
// of a move that are still to come, so it is right mid-move too).
float axisPositionMm(uint8_t axis);

// Graceful stop of every moving axis: each one ramps down with its normal
// accel and then halts. No steps are lost, and the remembered positions are
// corrected for the part of a move that was cut off. Returns immediately;
// poll anyAxisActive() to see when everything has stopped.
void stopAllAxes();

// True while `axis` is still emitting steps.
bool axisActive(uint8_t axis);

// True while any axis is still emitting steps.
bool anyAxisActive();
