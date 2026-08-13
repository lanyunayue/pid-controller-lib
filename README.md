# pid-controller-lib

通用 PID 控制算法 C 语言库，支持位置式和增量式 PID，集成积分分离、抗积分饱和、微分先行等高级特性。

## 项目简介

本项目提供一个功能完善、易于使用的 PID 控制器库，适用于电机调速、温度控制、位置控制等各种嵌入式控制场景。库代码采用纯 C 实现，无外部依赖，可直接集成到任意 MCU 工程中。

## 特性

- 支持位置式 PID（Position PID）和增量式 PID（Incremental PID）
- 输出限幅保护，防止控制量超出执行机构范围
- 积分限幅，限制积分项累积上限
- 积分分离，大偏差时停止积分，减小超调
- 抗积分饱和（积分遇限削弱），输出饱和时停止积分累积
- 微分先行，微分项作用于反馈量，抑制设定值突变冲击
- 支持运行中动态修改 PID 参数
- 详细的中文注释，代码结构清晰
- 平台无关，纯 C 实现，无外部依赖

## 文件结构

```
pid-controller-lib/
├── README.md                  # 项目说明文档
├── LICENSE                    # MIT 开源协议
├── pid.h                      # PID 控制器头文件
├── pid.c                      # PID 控制器实现
└── examples/
    ├── basic_example.c        # 基本使用示例（可在 PC 上运行）
    └── motor_speed_control.c  # 电机速度控制示例（STM32）
```

## 快速开始

### 1. 添加文件到工程

将 `pid.h` 和 `pid.c` 添加到你的工程中。

### 2. 基本使用（位置式 PID）

```c
#include "pid.h"

pid_t pid;

/* 初始化：位置式 PID，Kp=2.0, Ki=0.5, Kd=0.1, 采样周期 10ms */
pid_init(&pid, PID_POSITION, 2.0f, 0.5f, 0.1f, 0.01f);

/* 设置输出限幅 */
pid_set_output_limit(&pid, -100.0f, 100.0f);

/* 设置目标值 */
pid_set_target(&pid, 50.0f);

/* 在定时器中断或主循环中周期调用 */
float feedback = get_sensor_value();   /* 获取反馈值 */
float output = pid_compute(&pid, feedback);  /* 计算 PID 输出 */
set_actuator_output(output);           /* 输出到执行机构 */
```

### 3. 增量式 PID

```c
#include "pid.h"

pid_t pid;

/* 初始化增量式 PID */
pid_init(&pid, PID_INCREMENTAL, 1.8f, 0.3f, 0.05f, 0.01f);

pid_set_output_limit(&pid, 0.0f, 100.0f);
pid_set_target(&pid, target_value);

/* 周期调用，output 为绝对输出值（内部自动累积增量） */
float output = pid_compute(&pid, feedback);
```

## API 说明

### 初始化与配置

| 函数名 | 功能 |
|--------|------|
| `pid_init` | 初始化 PID 控制器，指定类型和参数 |
| `pid_set_params` | 动态设置 Kp、Ki、Kd 参数 |
| `pid_get_params` | 获取当前 PID 参数 |
| `pid_set_target` | 设置目标值（设定值） |

### 限幅配置

| 函数名 | 功能 |
|--------|------|
| `pid_set_output_limit` | 设置输出限幅范围 |
| `pid_set_integral_limit` | 设置积分项限幅范围 |

### 高级功能

| 函数名 | 功能 |
|--------|------|
| `pid_set_integral_separation` | 设置积分分离阈值（0 为禁用） |
| `pid_set_derivative_on_measurement` | 设置微分先行模式 |
| `pid_set_anti_windup` | 设置抗积分饱和开关 |

### 核心运算

| 函数名 | 功能 |
|--------|------|
| `pid_compute` | 执行一次 PID 计算，返回输出值 |
| `pid_reset` | 重置 PID 状态（清除积分和历史误差） |
| `pid_get_output` | 获取当前输出值 |
| `pid_get_error` | 获取当前误差值 |

## 功能详解

### 位置式 vs 增量式

| 特性 | 位置式 PID | 增量式 PID |
|------|-----------|-----------|
| 输出 | 控制量绝对值 | 控制量增量 |
| 适用场景 | 大多数控制场景 | 步进电机、阀门等增量执行机构 |
| 抗干扰 | 一般 | 较好（误动作影响小） |
| 积分饱和 | 需要处理 | 不明显 |
| 手动/自动切换 | 有冲击 | 无冲击 |

### 积分分离

当误差绝对值大于设定阈值时，暂停积分项累积，避免系统在启动或大幅调整时积分项过大导致的超调。

```c
/* 误差超过 20 时停止积分 */
pid_set_integral_separation(&pid, 20.0f);
```

### 抗积分饱和

当输出已经达到限幅值时，如果误差方向仍然使输出继续增大，则停止积分累加，防止积分项继续饱和。

```c
pid_set_anti_windup(&pid, 1);  /* 启用 */
```

### 微分先行

标准 PID 的微分项作用于误差，当设定值突变时会产生很大的微分冲击。微分先行将微分项改为作用于反馈量，可以有效抑制设定值变化时的输出冲击。

```c
pid_set_derivative_on_measurement(&pid, 1);  /* 启用微分先行 */
```

## PID 参数调试指南

### 调试步骤（试凑法）

1. **先调比例（P）**
   - 设置 Ki = 0，Kd = 0
   - 从小到大调整 Kp，直到系统出现等幅振荡
   - 取此时 Kp 的 0.6~0.8 作为最终值

2. **再加积分（I）**
   - 保持 Kp 不变，从小到大增加 Ki
   - 观察系统消除静差的速度和超调量
   - 直到稳态误差满足要求且超调可接受

3. **最后加微分（D）**
   - 保持 Kp、Ki 不变，从小到大增加 Kd
   - 微分会加快响应速度但会放大噪声
   - 根据系统超调量和响应速度折中选择

### 参数影响规律

| 参数 | 增大 | 减小 |
|------|------|------|
| Kp | 响应变快，超调增大 | 响应变慢，超调减小 |
| Ki | 消除静差加快，超调增大 | 消除静差变慢，超调减小 |
| Kd | 抑制超调，抗干扰变差 | 超调增大，抗干扰变好 |

### 常见问题

- **系统振荡**：Kp 过大或 Kd 过小，减小 Kp 或增大 Kd
- **响应太慢**：Kp 太小，增大 Kp；或 Ki 太小，增大 Ki
- **超调太大**：Kp 或 Ki 过大，减小之；或启用积分分离
- **稳态误差大**：Ki 太小，增大 Ki；或积分限幅太小
- **输出抖动**：Kd 太大，减小 Kd；或反馈信号噪声大，增加滤波

## 使用示例

### 电机调速

```c
pid_t motor_pid;

/* 初始化 */
pid_init(&motor_pid, PID_POSITION, 0.5f, 2.0f, 0.01f, 0.01f);
pid_set_output_limit(&motor_pid, 0.0f, 100.0f);  /* PWM 0~100% */
pid_set_integral_separation(&motor_pid, 50.0f);   /* 积分分离 */
pid_set_derivative_on_measurement(&motor_pid, 1); /* 微分先行 */

/* 设置目标转速 */
pid_set_target(&motor_pid, 200.0f);  /* 200 RPM */

/* 在 10ms 定时器中断中 */
float speed = encoder_get_speed();
float pwm = pid_compute(&motor_pid, speed);
motor_set_pwm(pwm);
```

更多示例请参考 `examples/` 目录。

## 注意事项

1. **采样周期一致性**：`pid_compute` 的调用周期必须与初始化时设定的 `dt` 严格一致，否则积分和微分项会不准确。
2. **浮点运算**：本库使用 float 类型，在没有 FPU 的 MCU 上运行速度较慢，可根据需要改为定点数实现。
3. **积分项初值**：系统首次启动时积分项为 0，达到稳态需要一定时间。如需快速启动，可手动设置积分项初值。
4. **微分噪声**：微分项对噪声敏感，如果反馈信号噪声较大，建议先对反馈信号进行滤波再送入 PID。
5. **正作用 vs 反作用**：本库默认正作用（输出随误差增大而增大）。如果是反作用系统（如制冷控制），将 Kp、Ki、Kd 取负值即可。

## 许可证

MIT License - 详见 [LICENSE](LICENSE) 文件

## 作者

- **巫伟鑫** - 初始版本
- 日期：2024-06-20
