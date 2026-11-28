# Serial commands (as of 28.11.2026)

Serial @115200, send the byte then Enter if the command takes an argument.
**Capital letters only** for commands (the axis letter inside an argument is
case-insensitive). The bytes are set in `config.h`. Unknown bytes (newlines
etc.) are ignored.

While anything runs, a new command is refused (`IGNORED <cmd>: busy`), never
queued. Exceptions that always work: `X`, `I`.

Machine place, tracked in firmware: **at 0** (power-up, after `Z`/`C`),
**at base** (after `P`/`S`), **lost** (after `X` cut off a sequence or `C`).

## 1. Automatic: run the tables in `choreography.h`

| byte | does | accepted when |
|---|---|---|
| `P` | PRE: 0 -> base | at 0 |
| `S` | MAIN: base -> base (repeatable). The start button sends this too | at base |
| `Z` | POST: base -> 0 | at base |

Replies: `START <name>`, `DONE <name>`. With `#define REPORT_MOVES` in
`config.h` every row prints as it starts (`A -> 270.0 mm in 7500 ms`).
Refusals say where the machine is and where it needs to be.

## 2. Manual: you drive the machine

| input | does | accepted when |
|---|---|---|
| `J<axis A-E><motor 0-2><mm>` + Enter | jog: moves without remembering, so it **shifts the zero**. Motor 0, 1 or 2 = both. e.g. `JA0 5`, `JB1-2.5`. Max `JOG_MAX_MM` per command | idle, any place |
| `RD` + Enter | home: D and E close in on each other until the switches click, each side squares on its own switch. New zero where it ends | idle, at 0 |
| `RB` + Enter | placeholder for B and C: prints that there is nothing to do yet | idle |
| `X` | scram: every axis ramps down with its normal accel (no lost steps) and stops. Cancels sequence, jog, R, C and a half-typed line. If a sequence or `C` was cut off, the machine is **lost** | always |
| `C` | go to 0 mm on every axis, all arrive together, at about `JOG_SPEED_MM_S`. Sets place to at 0 | idle, any place (also when lost) |
| `I` | print `POS A=.. B=.. C=.. D=.. E=.. mm` (right mid-move too) | always |
| Ctrl+X (0x18) | scrap the `J` / `R` line you are typing, then type a new one | while typing a line |

`J` and `R` lines: type the rest within `JOG_LINE_TIMEOUT_MS` (2 s) between
characters or the line is dropped (`LINE ERR`).

Replies: `JOG ... ` / `JOG DONE`, `HOME START`, `HOME side n: switch closed
after x mm`, `HOME DONE`, `HOME ERR` (no switch within `HOME_MAX_MM`),
`GO ZERO`, `DONE ZERO`, `SCRAM: ...`, `CANCELLED`.

## Typical recoveries

- Something went wrong mid-run: `X`, jog the machine onto the right spot, `C`,
  then `P`.
- Re-zero after power-up: jog / `RD` at 0, then `P`.

See also: `sequence_homing.md` (homing details, `HOME_DE` rows), `general.md`.
