# sim/ — PID simulation lab

A host-side simulation bench for the PID library. No hardware is required.

## Quick start

Linux / WSL / macOS:

```bash
make
./motor_sim             # ASCII response curve over 50+ control periods
./param_lab 5 0.5 0     # one-line metrics: peak / settling time / final value
```

Windows (MinGW/gcc): run `build.bat`.

## Programs

| Program | Purpose |
|---|---|
| `motor_sim` | First-order motor response from 0 to target 100; prints an ASCII plot and metrics |
| `param_lab` | Parameter lab: `./param_lab kp ki kd` prints peak, settling time and final value |

Example:

```text
$ ./param_lab 5 0.5 0
kp=5     ki=0.5   kd=0     | peak=    100.0 trough=      0.0 | settle=   7 | final=   100.00
```

## Plant model

The simulated plant is a first-order lag: `speed += 0.1 * (u - speed)`, i.e. speed moves 10% toward the control output each period. Change the `0.1f` coefficient in `motor_step()` to model a different time constant.

Recorded parameter comparisons are in [EXPERIMENTS.md](EXPERIMENTS.md) and can be reproduced with `param_lab`.
