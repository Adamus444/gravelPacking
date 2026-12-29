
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
  src/stepper.cpp            Timer1 ISR, motion profile, jog, graceful stop. The
                             only code that touches step/dir pins.
  src/main.cpp               commands, jog, homing, go-to-zero, sequence state
                             machine (numbered sections, one per feature)
  doc/sequence_homing.md     homing: the R command and HOME_DE rows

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

  COMMANDS. Serial @115200, capital letters only. The bytes are set in
  config.h. Two groups (a convention, nothing in the code):

  1. AUTOMATIC: run the tables.
        at 0 --P--> at base --S--> at base --S--> ... --Z--> at 0
     P only at 0, S and Z only at base (the button is S). Anything else is
     refused with a message that says where the machine is and where it
     needs to be. Serial prints "START <name>" / "DONE <name>"; turn on
     REPORT_MOVES in config.h to also see every row as it starts.

  2. MANUAL: you drive the machine. Only when nothing is running.
     X  scram. Works at any time, on a sequence, jog, R or C, even in the
        middle of typing a line. Every moving axis ramps down with its normal
        accel (no lost steps), then stops. If a sequence or C was cut off the
        machine is "lost": P/S/Z/R are refused until C. (A jog or R scram
        keeps the state.) It is a software stop; real safety is electrical.
     C  go to 0 mm on every axis, all arriving together, at about
        JOG_SPEED_MM_S. Typical use: X, jog the machine onto the right
        coordinates, C, P.
     I  print the position of every axis in mm (also while moving).
     J  jog, see below.
     R  homing, see doc/sequence_homing.md. RD squares D and E against the
        switches, RB (B and C) is a placeholder. Only at 0.
     J and R take an argument line: type it and press Enter. A line left for
     more than JOG_LINE_TIMEOUT_MS between characters is dropped, and Ctrl+X
     (CANCEL_BYTE) scraps it at once so you can type a new one.

  Commands received while something runs are refused ("IGNORED ...: busy"),
  never queued. Quick reference of all the bytes: doc/serial_commands.md.

  JOG (re-zeroing):  J<axis><motor><mm>   then Enter, e.g.
        JA0 5      JB1-2.5      JC0 0.3      JD2 1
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
    Serial prints "JOG <axis><motor> <mm> (<n> steps)" and "JOG DONE".
    Moves are limited to +/- JOG_MAX_MM per command; send several for
    longer jogs.
  Sequences are never aborted on their own except when a HOME_DE row fails;
  use X.
  Each table needs at least one row. For a no-op PRE/POST, use a
  zero-distance row, e.g. { 0, 1000, A, 0 } (a move to where it already is
  does nothing).

  HOMING IN A SEQUENCE: a row `{ start_ms, HOME_DE }` clamps E down onto D
  mid-sequence (only E moves, until both switches click), shifting E's
  zero. See doc/sequence_homing.md.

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
    v7 main.cpp reorganised into sections; HOME_DE rows (mid-sequence E
    homing); R<letter> homing command (RD squares D and E); X graceful
    scram (stopAllAxes), C go to 0, I position info (axisPositionMm),
    Ctrl+X cancels a typed J/R line, REPORT_MOVES; capital letters only.

  No AccelStepper/MultiStepper dependency - self-contained beyond avr/io.h,
  which Arduino.h already pulls in.

 ---------------------------------------------------------------------
 UPDATE (28.12.2026) -- CLAMP (F), MOVE (M), INFO (I), CLAMP_DEPTH (V)
 ---------------------------------------------------------------------
  - STOP and CANCEL swapped: Ctrl+X (0x18) is now scram (stops running
    motion safely). Plain 'X' cancels a multi-byte command line you are
    still typing.
  - F<D|E|C> (clamp): moves only one axis toward the switches while the
    other stays still (preferred over R so motors do not collide).
  - HOME_DE in choreography.h is now CLAMP_D (clamps D onto E).
  - CLAMP_DEPTH in choreography.h lets a row (e.g. { 6500, 7000, D,
    CLAMP_DEPTH }) take its target mm from RAM. Change it over serial
    with V<mm> + Enter (or V + Enter to read it). Resets to
    CLAMP_DEPTH_DEFAULT_MM on reboot.
  - M<axis><mm> + Enter: normal move where the position is remembered
    (unlike J, which shifts zero).
  - I is now multi-byte: IP prints axis positions, IS prints both
    switches, IS0 / IS1 prints one switch. Letters are set in config.h.
  - Previous doc versions are saved in doc/backup/.
  - Full byte list: doc/serial_commands.md. Clamping details:
    doc/sequence_homing.md.