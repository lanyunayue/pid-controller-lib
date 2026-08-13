/**
 ******************************************************************************
 * @file    pid.h
 * @brief   通用 PID 控制算法库头文件
 * @author  巫伟鑫
 * @date    2024-06-20
 * @version V1.0.0
 *
 * @details
 * 本文件提供通用 PID 控制器的接口声明，支持：
 * - 位置式 PID（Position PID）
 * - 增量式 PID（Incremental PID）
 * - 输出限幅、积分限幅、积分分离
 * - 微分先行（微分作用于反馈量而非误差）
 * - 抗积分饱和（积分遇限削弱）
 *
 * @note
 * - 本库采用纯 C 实现，平台无关，可在任意 MCU 上运行
 * - 支持浮点运算，也可通过修改类型适配整数运算
 ******************************************************************************
 */

#ifndef __PID_H
#define __PID_H

#ifdef __cplusplus
extern "C" {
#endif

/* 包含头文件 ---------------------------------------------------------------*/
#include <stdint.h>

/* 类型定义 -----------------------------------------------------------------*/

/**
 * @brief PID 控制器类型枚举
 */
typedef enum {
    PID_POSITION   = 0,   /* 位置式 PID */
    PID_INCREMENTAL = 1   /* 增量式 PID */
} pid_type_t;

/**
 * @brief PID 参数结构体
 */
typedef struct {
    float kp;   /* 比例系数 */
    float ki;   /* 积分系数 */
    float kd;   /* 微分系数 */
} pid_params_t;

/**
 * @brief PID 控制器句柄结构体
 */
typedef struct {
    pid_type_t  type;         /* PID 类型（位置式/增量式） */

    /* PID 参数 */
    float       kp;           /* 比例系数 */
    float       ki;           /* 积分系数 */
    float       kd;           /* 微分系数 */

    /* 状态量 */
    float       target;       /* 目标值（设定值 Setpoint） */
    float       last_input;   /* 上一次输入值（反馈量） */
    float       last_error;   /* 上一次误差（仅增量式使用） */
    float       prev_error;   /* 上上次误差（仅增量式使用） */
    float       integral;     /* 积分累积值（位置式使用） */
    float       output;       /* 当前输出值 */
    float       last_output;  /* 上一次输出值（增量式使用） */

    /* 输出限幅 */
    float       out_min;      /* 输出最小值 */
    float       out_max;      /* 输出最大值 */

    /* 积分限幅 */
    float       integral_min; /* 积分项最小值 */
    float       integral_max; /* 积分项最大值 */

    /* 积分分离阈值（误差超过此值时停止积分）
     * 设为 0 表示禁用积分分离 */
    float       integral_sep_threshold;

    /* 微分先行开关
     * 1: 微分作用于反馈量（抑制设定值突变引起的冲击）
     * 0: 微分作用于误差（标准形式） */
    uint8_t     derivative_on_measurement;

    /* 抗积分饱和开关
     * 1: 启用积分遇限削弱（输出饱和时停止积分）
     * 0: 禁用 */
    uint8_t     anti_windup;

    /* 采样周期（秒） */
    float       dt;
} pid_t;

/* 函数声明 -----------------------------------------------------------------*/

/**
 * @brief  初始化 PID 控制器
 * @param  pid       PID 控制器句柄指针
 * @param  type      PID 类型（位置式/增量式）
 * @param  kp        比例系数
 * @param  ki        积分系数
 * @param  kd        微分系数
 * @param  dt        采样周期 (秒)
 * @return 0: 成功, -1: 失败
 */
int8_t pid_init(pid_t *pid, pid_type_t type,
                float kp, float ki, float kd, float dt);

/**
 * @brief  设置 PID 参数
 * @param  pid  PID 控制器句柄指针
 * @param  kp   比例系数
 * @param  ki   积分系数
 * @param  kd   微分系数
 * @return 0: 成功, -1: 失败
 */
int8_t pid_set_params(pid_t *pid, float kp, float ki, float kd);

/**
 * @brief  获取当前 PID 参数
 * @param  pid     PID 控制器句柄指针
 * @param  params  输出参数结构体指针
 * @return 0: 成功, -1: 失败
 */
int8_t pid_get_params(const pid_t *pid, pid_params_t *params);

/**
 * @brief  设置输出限幅
 * @param  pid      PID 控制器句柄指针
 * @param  out_min  输出最小值
 * @param  out_max  输出最大值
 * @return 0: 成功, -1: 失败
 */
int8_t pid_set_output_limit(pid_t *pid, float out_min, float out_max);

/**
 * @brief  设置积分限幅
 * @param  pid           PID 控制器句柄指针
 * @param  integral_min  积分项最小值
 * @param  integral_max  积分项最大值
 * @return 0: 成功, -1: 失败
 */
int8_t pid_set_integral_limit(pid_t *pid, float integral_min, float integral_max);

/**
 * @brief  设置积分分离阈值
 * @param  pid         PID 控制器句柄指针
 * @param  threshold   积分分离阈值（设为0禁用）
 * @return 0: 成功, -1: 失败
 */
int8_t pid_set_integral_separation(pid_t *pid, float threshold);

/**
 * @brief  设置微分先行模式
 * @param  pid                        PID 控制器句柄指针
 * @param  derivative_on_measurement  1: 微分作用于反馈量, 0: 微分作用于误差
 * @return 0: 成功, -1: 失败
 */
int8_t pid_set_derivative_on_measurement(pid_t *pid, uint8_t derivative_on_measurement);

/**
 * @brief  设置抗积分饱和
 * @param  pid          PID 控制器句柄指针
 * @param  anti_windup  1: 启用, 0: 禁用
 * @return 0: 成功, -1: 失败
 */
int8_t pid_set_anti_windup(pid_t *pid, uint8_t anti_windup);

/**
 * @brief  设置目标值（设定值）
 * @param  pid     PID 控制器句柄指针
 * @param  target  目标值
 * @return 0: 成功, -1: 失败
 */
int8_t pid_set_target(pid_t *pid, float target);

/**
 * @brief  PID 计算（核心函数，每个采样周期调用一次）
 * @param  pid      PID 控制器句柄指针
 * @param  feedback 反馈值（当前测量值）
 * @return PID 输出值
 *
 * @details
 * 位置式 PID 公式：
 *   output = Kp*e(k) + Ki*∑e(i)*dt + Kd*(e(k)-e(k-1))/dt
 *
 * 增量式 PID 公式：
 *   Δu(k) = Kp*(e(k)-e(k-1)) + Ki*e(k)*dt + Kd*(e(k)-2e(k-1)+e(k-2))/dt
 *   u(k)  = u(k-1) + Δu(k)
 */
float pid_compute(pid_t *pid, float feedback);

/**
 * @brief  重置 PID 控制器（清除积分项、历史误差等）
 * @param  pid  PID 控制器句柄指针
 * @return 0: 成功, -1: 失败
 */
int8_t pid_reset(pid_t *pid);

/**
 * @brief  获取当前输出值
 * @param  pid  PID 控制器句柄指针
 * @return 当前输出值
 */
float pid_get_output(const pid_t *pid);

/**
 * @brief  获取当前误差值
 * @param  pid  PID 控制器句柄指针
 * @return 当前误差 (target - feedback)
 */
float pid_get_error(const pid_t *pid);

#ifdef __cplusplus
}
#endif

#endif /* __PID_H */
