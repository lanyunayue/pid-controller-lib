# pid-controller-lib

[English](README.md) | [简体中文](README.zh-CN.md)

一个平台无关的 C 语言 PID 控制库，支持位置式和增量式两种形式，包含输出/积分限幅、积分分离、微分先行和抗积分饱和。仓库同时提供主机端一阶电机仿真，可以在没有硬件的情况下观察阶跃响应和参数趋势。

> **项目状态：** 学习型控制算法库，附带示例与一阶惯性电机仿真；仓库内没有在真实电机上整定或验证，实际参数需要在目标对象上重新调整。

## 功能

- 同一套句柄支持位置式与增量式 PID
- 输出限幅、积分限幅
- 积分分离（误差超过阈值时停止积分）
- 微分先行（微分作用于反馈量，减小设定值突变冲击）
- 抗积分饱和（输出饱和附近条件积分）
- 纯 C 实现，不依赖 RTOS/HAL，`dt` 由调用方采样周期传入
- `sim/` 下带一阶电机阶跃响应仿真和参数实验台

## 文件结构

```
pid-controller-lib/
├── pid.h / pid.c              # 算法库实现
├── examples/basic_example.c   # 最小使用示例
├── examples/motor_speed_control.c
├── docs/tuning-guide.md       # 调参说明
└── sim/                       # 主机仿真：一阶惯性电机模型
    ├── motor_sim.c            # ASCII 响应曲线
    ├── param_lab.c            # 一组 (kp, ki, kd) 的峰值/稳定时间/终值
    ├── Makefile / build.bat
    └── EXPERIMENTS.md
```

## 快速开始

### 1. 在代码中使用

```c
#include "pid.h"

pid_t pid;
pid_init(&pid, PID_POSITION, /*kp*/ 2.0f, /*ki*/ 0.5f, /*kd*/ 0.0f, /*dt*/ 0.01f);
pid_set_output_limit(&pid, 0.0f, 100.0f);
pid_set_integral_limit(&pid, -50.0f, 50.0f);
pid_set_integral_separation(&pid, 20.0f);      /* 0 表示关闭 */
pid_set_derivative_on_measurement(&pid, 1);    /* 微分作用于反馈量 */
pid_set_anti_windup(&pid, 1);
pid_set_target(&pid, 100.0f);

float output = pid_compute(&pid, measured_speed);  /* 每个 dt 周期调用一次 */
```

配置函数返回 `0` 表示成功，参数非法返回 `-1`；`pid_reset()` 清除积分与历史误差，`pid_get_output()`、`pid_get_error()` 读取最新状态。

### 2. 运行主机仿真

Linux / WSL / macOS：

```bash
cd sim
make
./motor_sim             # ASCII 阶跃响应曲线
./param_lab 5 0.5 0     # 输出一组参数的峰值 / 稳定时间 / 终值
```

Windows + MinGW 可直接运行 `sim\build.bat`，或按 `sim/Makefile` 的编译命令编译 `motor_sim.c` / `param_lab.c`。

仿真对象是一阶惯性环节：`speed += 0.1 × (u - speed)`，目标转速 100。不同参数组的记录见 [`sim/EXPERIMENTS.md`](sim/EXPERIMENTS.md)（例如纯 P 存在稳态误差，加入 I 可消除稳态误差但会增加超调，小剂量 D 可压低超调）。

## 接口概览

| 函数 | 作用 |
|---|---|
| `pid_init()` | 初始化类型、增益和采样周期 |
| `pid_set_params()` / `pid_get_params()` | 修改或读取参数 |
| `pid_set_output_limit()` / `pid_set_integral_limit()` | 设置输出限幅和积分限幅 |
| `pid_set_integral_separation()` | 误差大时停止积分 |
| `pid_set_derivative_on_measurement()` | 选择微分作用于反馈或误差 |
| `pid_set_anti_windup()` | 开启抗积分饱和 |
| `pid_set_target()` / `pid_compute()` / `pid_get_output()` / `pid_get_error()` / `pid_reset()` | 运行期控制与状态读取 |

## 限制与说明

- 仅使用单精度浮点，未针对定点 MCU 优化。
- 不包含自动整定、串级/前馈控制或更复杂的执行器饱和模型。
- 仿真只用于观察趋势；实际电机、负载、编码器和电源限制都需要在实物上重新整定。
- 调参步骤见 [`docs/tuning-guide.md`](docs/tuning-guide.md)。

## 许可证

MIT，见 [`LICENSE`](LICENSE)。
