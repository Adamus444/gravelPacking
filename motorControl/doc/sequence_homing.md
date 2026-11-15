# Homing inside a sequence (HOME_DE)

A HOME row lets a PRE / MAIN / POST table re-zero the E axis against the D axis
part-way through the show. It is the same motion as the serial `R` command, just
triggered from the table.

## Usage

In `choreography.h`, use `HOME_DE` where a row normally has an end time and a
target position:

```cpp
{ start_ms, HOME_DE },
```

Example (inside MAIN_SEQUENCE):

```cpp
{ 6000, 7000, D, 0 },        // normal moves: D and E go to 0
{ 6000, 7000, E, 0 },
{ 7000, HOME_DE },           // E jogs until both switches close -> new zero
{ 7000, 8000, D, -4 },       // normal moves again, now relative to the new zero
{ 7000, 8000, E, -4 },       // negative = clamp down on whatever sits between D and E
```

Rows can be placed anywhere in the table (like all rows), and work in any of
the three sequences. `start_ms` is scaled by `TIME_MULT` like every other time.

## What happens at run time

1. Rows that start before the HOME time run as usual. Rows that start at or
   after it are held, on every axis.
2. When the HOME time is reached and D and E have stopped, the controller
   prints `HOME START` and homes exactly like `R`. Only D and E are waited
   for: A, B and C moves that are already under way keep running during
   homing and finish on their own.
   - D does not move.
   - E's two motors jog toward their switches in `HOME_STEP_MM` steps. Each
     motor stops when its own switch closes (pins `HOME_E0_PIN` = 18 and
     `HOME_E1_PIN` = 19 in `config.h`, active LOW, `INPUT_PULLUP`).
   - Jogs are not added to the tracked position, so wherever E stops becomes
     its new zero. If a switch is already closed, that motor does not move.
3. When both switches have closed it prints `HOME DONE`. The sequence timeline
   resumes as if the HOME row had taken no time: the held rows (all axes) start
   at their own `start_ms` measured from the end of homing. The homing time is
   extra time on top of the table, so A-C rows after the HOME row are delayed by
   it too. Their moves that began before the HOME row are not affected.
4. Normal moves then use the new zero. A move to a negative position pushes E
   further past the switches than the tracked 0, which is what holds the part
   between D and E.

The homing parameters (`HOME_DIR_E`, `HOME_STEP_MM`, `HOME_MAX_MM`, pins) are
the same ones `R` uses; change them in `config.h`.

Tracked positions are not changed by a HOME row, so the existing rule 4 (MAIN
must end where it started) still applies unchanged. Because every MAIN run re-homes
E, the zero is re-referenced to the switches each cycle and does not drift.

## Compile-time rule (rule 5)

HOME is a barrier for D and E only: they must be stopped when homing starts.
Every D or E row that starts before the HOME row must also end by the HOME row's
`start_ms` (touching is fine). A, B and C rows are not restricted. Otherwise
the build fails with
`SEQUENCE rule 5 ...`; the `SeqError<row, 5, seq>` line gives the HOME row's
index and the sequence (0 = PRE, 1 = MAIN, 2 = POST).

HOME rows have no end time or distance, so rules 1 and 3 do not apply to them.
Rule 2 still requires HOME rows to be in chronological order relative to each
other.

## Failure

If a motor does not reach its switch within `HOME_MAX_MM`, the controller prints
`HOME ERR: ...` and then `ABORT <name>: homing failed, sequence stopped`. The
sequence does not continue (A-C moves already under way still finish). E has been jogged up to `HOME_MAX_MM` away from where
the firmware thinks it is, so check the wiring/switch, jog E back by hand
(`J` command) or reset before the next run. `atBase` is left unchanged.

## Limits

- Only E is homed (against D), and only at the one fixed switch pair. Other
  axes are not homed, and keep moving if they were already moving.
- Homing is jog-based and slow (`JOG_SPEED_MM_S`, stepped by `HOME_STEP_MM`),
  so it can add noticeable time to a sequence.
- Like the rest of the sequencer, there is no abort command during a run.
- Not tested on hardware; the code compiles and the rule 5 check was verified
  with good and bad tables.
