# Clamping and homing

Both `F` (clamp) and `R` (home) work by taking small jogs toward the switches
(`HOME_STEP_MM` at a time). Because jogs are not remembered by the stepper,
wherever the axis stops becomes the new zero.

| | what moves | when |
|---|---|---|
| `FD` / `FE` (manual) | **one axis** moves toward the switches, the other stays still | idle, at 0 |
| `CLAMP_D` row (automatic) | **only D** moves toward E, E stays still | inside PRE / MAIN / POST |
| `RD` (manual) | both D and E move toward each other | idle, at 0 |

Prefer clamping (`F` / `CLAMP_D`) over `R` so two motors never drive into each
other.

## Switches

Switch 0 (`HOME_E0_PIN`, pin 18) and switch 1 (`HOME_E1_PIN`, pin 19) are
checked between jogs. Each side stops as soon as its own switch closes, and the
other keeps going until its switch closes. If a switch is not found within
`HOME_MAX_MM`, it stops with `HOME ERR`.

To check switches by hand: `IS`, `IS0`, or `IS1` + Enter (`1` = closed, `0` = open).

## `F` command (manual clamp)

`F<letter>` + Enter (same 2 s timeout as `J`; press `X` to scrap the line):

- `FD`: moves only D toward E.
- `FE`: moves only E toward D.
- `FC`: placeholder for C (no switches yet).

## `CLAMP_D` row (inside a sequence)

In `choreography.h`, replace the end time and target position with `CLAMP_D`:

```cpp
{ 5000, 6000, D, 0 },
{ 5000, 6000, E, 0 },
{ 6000, CLAMP_D },               // D jogs to the switches, E stays put
{ 6500, 7000, D, CLAMP_DEPTH },  // D pushes to the runtime clamp depth
```

At run time:

1. A, B, and C keep running on the normal sequence clock without waiting.
2. D and E rows before `CLAMP_D` must finish by its `start_ms` (rule 5).
3. Once D and E stop, D jogs to the switches (`HOME START` -> `HOME DONE`).
4. D and E rows after `CLAMP_D` wait until `HOME DONE`, then start right away
   if their time already passed (or on schedule if it is still ahead).
5. If a switch is not found, all axes ramp down (`ABORT <name>`) and the
   machine becomes "floating" — send `C` to recover.

## Runtime clamp depth (`CLAMP_DEPTH` / `V`)

Use `CLAMP_DEPTH` instead of a fixed number like `-2` in a sequence row.

- Default value is `CLAMP_DEPTH_DEFAULT_MM` in `config.h` (e.g `-2.0` mm). Compile-time
  checks use this default.
- At runtime, send `V<mm>` + Enter over serial (e.g. `V-3.5`). It must stay
  within `+/- CLAMP_DEPTH_MAX_MM`.
- Send `V` + Enter with no number to print the current value.
- The value lives in RAM, so it resets to the default when the board restarts.
