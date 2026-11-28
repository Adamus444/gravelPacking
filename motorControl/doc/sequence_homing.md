# Homing

Homing is a loop of small jogs towards the switches. Jogs are not remembered
by the stepper, so wherever the axes end up becomes the new zero. There is
one homing routine in `main.cpp` (section 2); it is used in two ways:

| | what moves | when |
|---|---|---|
| `RD` command (manual) | D **and** E close in on each other, both squared | at 0, typed by you |
| `HOME_DE` row (automatic) | **only E** moves towards D, D stays | inside PRE / MAIN / POST |

## The routine

D and E face each other and each has two motors. Switch 0 (`HOME_E0_PIN`, 18)
closes when motor 0 of D and motor 0 of E have met; switch 1 (`HOME_E1_PIN`, 19)
is the same for motor 1 ("side 0" and "side 1" in the messages).

Each step of the loop: wait for the last jog to finish, read both switches, then
jog every axis of the set by `HOME_STEP_MM` on the sides whose switch is still
open. A side stops when its switch closes; the other keeps going until its own
does. That is the squaring. If a side finds no switch within `HOME_MAX_MM` it
stops with `HOME ERR`; the axes have moved, so the zero is no longer true.

The sets of axes are two small tables in `main.cpp`:

```cpp
static const HomeAxis SQUARE_DE[] = { { D, HOME_DIR_D }, { E, HOME_DIR_E } };  // RD
static const HomeAxis CLAMP_E[]   = { { E, HOME_DIR_E } };                     // HOME_DE row
```

Directions and pins are in `config.h`. `HOME_DIR_D` has not been tested on the
machine: try `RD` with a short `HOME_MAX_MM` first, and flip its sign if D moves
away from E.

## R command (manual)

`R<letter>` then Enter, within `JOG_LINE_TIMEOUT_MS` of typing (same as `J`).
Ctrl+X (`CANCEL_BYTE`) scraps a half-typed line.

| input | does |
|---|---|
| `RD` | squares D and E against their switches. Only accepted at 0 |
| `RB` | nothing yet: prints that B and C have no switches |

To add homing for B and C later: put their axes in a new `HomeAxis` table and
point the `'B'` row of `HOME_TARGETS` at it. The switch pins are the two in
`config.h` for now; if B and C get their own, `HOME_PIN` and `homeStep()` are
the places to look.

## HOME_DE row (automatic)

In `choreography.h`, in place of an end time and a position:

```cpp
{ 5000, 6000, D, 0 },        // normal moves: D and E go to 0
{ 5000, 6000, E, 0 },
{ 6000, HOME_DE },           // E closes in on D until both switches click: new zero for E
{ 6000, 7000, D, -4 },       // normal moves again, now from the new zero
{ 6000, 7000, E, -4 },       // negative = clamp down on what sits between D and E
```

Works in any of the three sequences. `start_ms` is scaled by `TIME_MULT` like
every other time.

At run time:

1. The sequence clock never stops. A, B and C rows run at exactly the times in
   the table, whatever D and E are doing.
2. D and E rows that start before the HOME time run as usual. At the HOME time,
   once D and E have stopped, homing runs (`HOME START`).
3. D and E rows that start at or after the HOME time wait until homing is done
   (`HOME DONE`), then start at once if their time has already passed (so they
   run late by however long homing overran), or at their own time if it is
   still ahead. Homing is never shorter or longer than it needs to be; the
   other axes simply do not wait for it.
4. If a switch is not found, the sequence is stopped (all axes ramp down),
   `ABORT <name>` is printed and the machine is "lost": send `C`.

Tracked positions are not changed by a HOME row, so rule 4 (MAIN must end where
it started) is unchanged.

### Compile-time rule 5

HOME is a barrier for D and E: every D or E row that starts before the HOME row
must also end by the HOME row's `start_ms` (touching is fine). A, B and C rows
are not restricted. The error is `SeqError<row, 5, seq>`, where row is the HOME
row and seq is 0 = PRE, 1 = MAIN, 2 = POST. HOME rows are exempt from rules 1
and 3 (no end time, no distance).

## Not tested on the machine

The logic was run against a simulated stepper and switches on a PC, not on the
hardware.
