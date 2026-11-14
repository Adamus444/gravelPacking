
 Choreography sequencer (PRE / MAIN / POST), ISR-driven stepping (grbl-style).
 Arduino Mega 2560, 5 dual-motor axes (A-E) on TB6600 drivers.

!!! Just modify the choreography.h and config.h. The rest is backend and should work. The math checked by itself, it will throw a comiple time error when something tries too move too fast. Jog doesnt count into memory, so effectivly you move the point zero.

 ---------------------------------------------------------------------
 FILE LAYOUT
 ---------------------------------------------------------------------
  include/config.h           pins, steps/mm, speed/accel limits, jog settings,
                             ISR rate (set once per machine)
  include/choreography.h     THE SHOW: TIME_MULT and the PRE/MAIN/POST tables
  include/sequence_checks.h  compile-time checks of those tables (static_assert)
  include/stepper.h          the interface to the step generator
  src/stepper.cpp            Timer1 ISR, motion profile, jog. The only code
                             that touches step/dir pins.
  src/main.cpp               (this file) serial/button commands, jog parser,
                             sequence state machine

 ---------------------------------------------------------------------
 HOW TO USE (read this first)
 ---------------------------------------------------------------------
  Three tables in choreography.h, all with the same row format:
        { start_ms, end_ms, AXIS, target_position_mm }
  "Move AXIS so it is AT target_position_mm at end_ms, starting the
  motion at start_ms." Positions are ABSOLUTE. Speed is NOT an input: it
  is derived from distance and duration (see MOTION PROFILE in
  stepper.cpp). Times are ms from that sequence's own trigger, scaled by
  TIME_MULT. Axes not mentioned hold position.

    PRE_SEQUENCE   serial 'P'   Power-up (0 mm everywhere) -> production
                                start position ("base"). Run once, at the
                                very start of production.
    MAIN_SEQUENCE  serial 'S'   The show. Repeatable any number of times.
                  or button     Starts at base and must END at base.
    POST_SEQUENCE  serial 'Z'   base -> 0 mm on every axis (end of
                                production / before power-off).

  Every axis is assumed to be at 0 mm at power-up / reset. Home the
  machine by hand BEFORE powering on. Position is tracked in steps in RAM
  only (no feedback), so a reset forgets where the machine is.

  Allowed order (a human drives it; anything else is ignored with a
  message on Serial @115200):
        at 0 --P--> at base --S--> at base --S--> ... --Z--> at 0
  P is only accepted at 0, S and Z only at base, and nothing is accepted
  while a sequence is running. Bytes received mid-run are discarded when
  the run ends (no queued surprise runs). Other bytes (e.g. '\n') are
  ignored. Serial prints "START <name>" and "DONE <name>".
  The button triggers MAIN only, once per press.

  JOG (re-zeroing):  J<axis><motor><mm>   then newline, e.g.
        JA0 5      JB1-2.5      Jc0 0.3      JD2 1
    Physically steps ONE motor of one axis by a signed distance in mm, at
    JOG_SPEED_MM_S, WITHOUT updating the tracked position. axis = A-E,
    motor = 0 or 1 (the first / second entry of that axis in MOTOR_PINS),
    or 2 for both motors together. Positive = the direction that motor
    would turn for a positive position (DIR_SIGN is applied per motor).
    A space between the motor digit and the distance is optional.
    The firmware still believes the axis is where it was, so the 0 mm
    (and base) reference moves by the jogged amount. Use it to nudge
    the machine onto its true zero before 'P', or to fine-tune base.
    NOTE: jogging a single motor of a dual-motor axis changes the
    alignment between its two motors (that is the point, e.g. squaring a
    gantry); all later moves keep that offset.
    Only accepted while no sequence is running, and only if that axis is
    not already moving. Serial prints "JOG <axis><motor> <mm> (<n> steps)"
    and "JOG DONE". The line MUST end with a newline (set the Serial
    Monitor to "Newline"); it is dropped if more than JOG_LINE_TIMEOUT_MS
    (2 s) passes between typed characters. Moves are limited to
    +/- JOG_MAX_MM per command; send several for longer jogs.
    While any axis is jogging, P/S/Z/button are ignored.
  There is NO abort/e-stop in firmware: a running sequence always
  finishes. Cut driver power for an emergency.
  Each table needs at least one row. For a no-op PRE/POST, use a
  zero-distance row, e.g. { 0, 1000, A, 0 } (a move to where it already is
  does nothing).

  HOMING IN A SEQUENCE: a row `{ start_ms, HOME_DE }` homes E against D
  mid-sequence (same motion as serial 'R'), shifting E's zero. See
  doc/sequence_homing.md.

  Sequence checks (see sequence_checks.h) run at compile time; a failure
  names the row, the rule and the sequence.

  Change log: v2 absolute positions + start/end timestamps; dir-pin RMW
    race fixed. v3 trapezoidal accel/decel, compile-time sequence checks
    (replaced boot-time validation), re-runnable sequence, ISR 20k ->
    10 kHz. v4 PRE/MAIN/POST sequences with serial commands P/S/Z and
    position-state gating; MAIN no longer has to end at 0 (it must end at
    base); button is now edge-triggered (one trigger per press). v5 serial
    JOG command ('JA0 5', 'JB1-2.5'): steps one motor (or both) of an axis
    without updating the tracked position, shifting the machine's zero;
    startAxisMove split into commitMove() + wrapper; per-motor step mask in
    the ISR (AxisState.motorMask); jog line timeout 2 s. v6 split into
    config.h / choreography.h / sequence_checks.h / stepper.h+.cpp / main.cpp;
    Move constructor applies TIME_MULT (no casts in the tables); PAIR()
    shorthand for two axes with the same window and target.

 No AccelStepper/MultiStepper dependency - self-contained beyond avr/io.h,
 which Arduino.h already pulls in.