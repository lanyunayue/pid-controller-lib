# pid-controller-lib

[English](README.md) | [简体中文](README.zh-CN.md)

A small, platform-independent C PID controller library with positional and incremental forms, output/integral clamping, integral separation, derivative-on-measurement and anti-windup. A host-side simulation harness is included for exploring step responses without hardware.

> **Status:** learning-oriented control library with examples and a first-order motor simulation. It has not been tuned or validated on a real motor in this repository; verify gains on the target plant.

## Features

- Positional PID and incremental PID in the same handle type
- Output limits and integral limits
- Integral separation (disable integration when `|error|` exceeds a threshold)
- Derivative-on-measurement mode to reduce setpoint-change kick
- Anti-windup (conditional integration near output saturation)
- Pure C implementation with no RTOS or HAL dependency; `dt` is passed to the controller
- Step-response motor simulation and parameter-sweep lab under `sim/`

## Files

```
pid-controller-lib/
├── pid.h / pid.c              # library implementation
├── examples/basic_example.c   # minimal usage example
├── examples/motor_speed_control.c
├── docs/tuning-guide.md       # tuning notes
└── sim/                       # host simulation: first-order motor plant
    ├── motor_sim.c            # ASCII response plot
    ├── param_lab.c            # one-line metrics for a (kp, ki, kd) triple
    ├── Makefile / build.bat
    └── EXPERIMENTS.md
```

## Quick start

### 1. Use the library

```c
#include "pid.h"

pid_t pid;
pid_init(&pid, PID_POSITION, /*kp*/ 2.0f, /*ki*/ 0.5f, /*kd*/ 0.0f, /*dt*/ 0.01f);
pid_set_output_limit(&pid, 0.0f, 100.0f);
pid_set_integral_limit(&pid, -50.0f, 50.0f);
pid_set_integral_separation(&pid, 20.0f);      /* 0 disables */
pid_set_derivative_on_measurement(&pid, 1);    /* derivative on feedback */
pid_set_anti_windup(&pid, 1);
pid_set_target(&pid, 100.0f);

float output = pid_compute(&pid, measured_speed);  /* call every dt */
```

Return values of configuration functions are `0` on success and `-1` on invalid arguments. `pid_reset()` clears the integral and error history; `pid_get_output()` and `pid_get_error()` return the latest state.

### 2. Run the host simulation

Linux / WSL / macOS:

```bash
cd sim
make
./motor_sim             # ASCII step response curve
./param_lab 5 0.5 0     # peak / settling / final value for one parameter set
```

Windows with MinGW: run `sim\build.bat` or compile `motor_sim.c` and `param_lab.c` with `pid.c` as shown in `sim/Makefile`.

The simulated plant is a first-order lag: `speed += 0.1 * (u - speed)` with target speed 100. See [`sim/EXPERIMENTS.md`](sim/EXPERIMENTS.md) for recorded parameter comparisons (for example, pure P has steady-state error; increasing I removes it but adds overshoot; a small D reduces overshoot).

## API overview

| Function | Purpose |
|---|---|
| `pid_init()` | Initialize type, gains and sample time |
| `pid_set_params()` / `pid_get_params()` | Change or read gains |
| `pid_set_output_limit()` / `pid_set_integral_limit()` | Clamp output and integral term |
| `pid_set_integral_separation()` | Stop integration when error is large |
| `pid_set_derivative_on_measurement()` | Choose derivative on feedback or error |
| `pid_set_anti_windup()` | Enable conditional integration |
| `pid_set_target()` / `pid_compute()` / `pid_get_output()` / `pid_get_error()` / `pid_reset()` | Runtime control |

## Limitations and notes

- Single-precision floating point only; not tuned for fixed-point MCUs.
- No auto-tuning, cascade/feed-forward loop manager or actuator saturation model beyond output clamping.
- Simulation parameters demonstrate trends only; real motors, loads, encoders and supply limits require re-tuning on hardware.
- See [`docs/tuning-guide.md`](docs/tuning-guide.md) for the tuning checklist.

## License

MIT — see [`LICENSE`](LICENSE).
