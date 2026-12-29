# Serial commands (as of 28.12.2026)

Serial @115200. **Capital letters only** for commands (axis letters inside
arguments can be lower or upper case). All command bytes are set in `config.h`.
Multi-byte commands (`J`, `M`, `R`, `F`, `V`, `I`) end with Enter.

If the machine is busy, new commands are refused (`IGNORED <cmd>: busy`).
Exceptions that always work: `Ctrl+X` (scram) and `I` (info).

Machine place: **at 0** (power-up, after `Z` or `C`), **at base** (after `P`
or `S`), **floating** (after `Ctrl+X` stopped a sequence or `C`).

## 1. Automatic: run the tables in `choreography.h`

| byte | does | when |
|---|---|---|
| `P` | PRE: 0 -> base | at 0 |
| `S` | MAIN: base -> base (repeatable). Start button sends this too | at base |
| `Z` | POST: base -> 0 | at base |

Replies: `START <name>`, `DONE <name>`. With `#define REPORT_MOVES` in
`config.h` every row prints as it starts (`A -> 270.0 mm in 7500 ms`).

## 2. Manual: you drive the machine

| input | does | when |
|---|---|---|
| `F<D\|E\|C>` + Enter | clamp: move **one** axis toward the switches, keep the other still. `FD` moves D, `FE` moves E, `FC` is a placeholder. New zero where it stops | idle, at 0 |
| `R<D\|B>` + Enter | home: both opposing axes move toward each other until switches click (`RD` = D & E, `RB` placeholder). Prefer `F` when axes should not drive into each other | idle, at 0 |
| `M<axis A-E><mm>` + Enter | move axis to an absolute position in mm. Position **is remembered**. e.g. `MA 20`, `MD-2` | idle, any place |
| `J<axis A-E><motor 0-2><mm>` + Enter | jog by signed mm **without remembering** (shifts zero). Motor `0`, `1`, or `2` = both. Max `JOG_MAX_MM`. e.g. `JA0 5`, `JB1-2.5` | idle, any place |
| `V<mm>` + Enter | set the runtime clamp depth used by `CLAMP_DEPTH` rows in `choreography.h` (e.g. `V-3.5`). Send `V` + Enter alone to print the current value. Resets to `CLAMP_DEPTH_DEFAULT_MM` on reboot | idle |
| `C` | go to 0 mm on every axis (all arrive together at about `JOG_SPEED_MM_S`). Sets place to at 0 | idle, any place |
| `IP` + Enter | print position of every axis in mm | always |
| `IS` + Enter | print both switch states (`1` = closed, `0` = open) | always |
| `IS0` / `IS1` + Enter | print just switch 0 or switch 1 | always |
| `X` | cancel the multi-byte command line you are currently typing | while typing a line |
| `Ctrl+X` (`0x18`) | scram: ramp every moving axis down safely and stop. Cancels sequence, jog, move, `R`, `F`, `C`, and any half-typed line | always |

Multi-byte lines time out after `JOG_LINE_TIMEOUT_MS` (2 s) between characters
(`LINE ERR`).

## Typical recoveries

- Stopped mid-run with `Ctrl+X`: jog/move to the right spot, send `C`, then `P`.
- Change how tightly D clamps in `MAIN_SEQUENCE`: send `V-3` (or another value)
  before running `S`, check with `V`.
- Previous versions of the docs are saved in `doc/backup/`.
