/**
 ******************************************************************************
 * @file    motor_speed_control.c
 * @brief   电机速度 PID 控制示例
 * @author  巫伟鑫
 * @date    2024-06-20
 * @version V1.0.0
 *
 * @details
 * 本示例演示如何使用 PID 控制器实现直流电机的速度闭环控制。
 * 硬件平台：STM32 + 直流减速电机 + 编码器
 *
 * 控制方案：
 * - 使用位置式 PID
 * - 目标值：设定转速 (RPM)
 * - 反馈值：编码器测得的实际转速 (RPM)
 * - 输出值：PWM 占空比 (0~100%)
 *
 * 功能特性：
 * - 速度采样周期 10ms
 * - 积分分离防止启动超调
 * - 输出限幅保护电机
 * - 微分先行抑制设定值突变冲击
 ******************************************************************************
 */

#include <stdint.h>
#include "pid.h"

/* 宏定义 -------------------------------------------------------------------*/

#define MOTOR_PWM_MAX         100.0f   /* PWM 最大占空比 (%) */
#define MOTOR_PWM_MIN         0.0f     /* PWM 最小占空比 (%) */
#define MOTOR_SPEED_MAX       300.0f   /* 电机最大转速 (RPM) */
#define SPEED_SAMPLE_DT       0.01f    /* 速度采样周期 (s) = 10ms */

/* 全局变量 -----------------------------------------------------------------*/

static pid_t motor_pid;           /* 电机速度 PID 控制器 */
static volatile float current_speed = 0.0f;  /* 当前转速 (RPM) */
static volatile float target_speed = 0.0f;   /* 目标转速 (RPM) */

/* 函数声明 -----------------------------------------------------------------*/

/* === 以下为硬件相关函数，需根据实际平台实现 === */

/**
 * @brief  设置电机 PWM 占空比
 * @param  duty  占空比 (0~100%)
 * @note   需根据实际硬件实现，如使用 TIM PWM 输出
 */
static void motor_set_pwm(float duty);

/**
 * @brief  读取编码器脉冲数并计算转速
 * @return 当前转速 (RPM)
 * @note   需根据实际编码器配置计算
 *         RPM = (脉冲数 / 编码器线数 / 减速比) * 60 / 采样时间
 */
static float encoder_get_speed_rpm(void);

/**
 * @brief  电机方向控制
 * @param  forward  1: 正转, 0: 反转
 */
static void motor_set_direction(uint8_t forward);

/* === 以下为 PID 控制相关函数 === */

/**
 * @brief  电机速度 PID 初始化
 */
void motor_speed_pid_init(void)
{
    /* 初始化位置式 PID 控制器
     * 参数说明（需根据实际电机调试）：
     *   Kp = 0.5   ：比例系数，响应速度
     *   Ki = 2.0   ：积分系数，消除静差
     *   Kd = 0.01  ：微分系数，抑制超调
     *   dt = 0.01  ：采样周期 10ms */
    pid_init(&motor_pid, PID_POSITION, 0.5f, 2.0f, 0.01f, SPEED_SAMPLE_DT);

    /* 设置输出限幅（PWM 占空比范围） */
    pid_set_output_limit(&motor_pid, MOTOR_PWM_MIN, MOTOR_PWM_MAX);

    /* 设置积分限幅（防止积分饱和） */
    pid_set_integral_limit(&motor_pid, -50.0f, 50.0f);

    /* 设置积分分离（误差超过 50 RPM 时停止积分，减少启动超调） */
    pid_set_integral_separation(&motor_pid, 50.0f);

    /* 启用微分先行（抑制设定值突变引起的输出冲击） */
    pid_set_derivative_on_measurement(&motor_pid, 1);

    /* 启用抗积分饱和 */
    pid_set_anti_windup(&motor_pid, 1);
}

/**
 * @brief  设置电机目标转速
 * @param  speed_rpm  目标转速 (RPM)
 */
void motor_set_speed(float speed_rpm)
{
    /* 限制目标转速范围 */
    if (speed_rpm > MOTOR_SPEED_MAX) {
        speed_rpm = MOTOR_SPEED_MAX;
    } else if (speed_rpm < -MOTOR_SPEED_MAX) {
        speed_rpm = -MOTOR_SPEED_MAX;
    }

    target_speed = speed_rpm;

    /* 设置方向 */
    if (speed_rpm >= 0.0f) {
        motor_set_direction(1);  /* 正转 */
        pid_set_target(&motor_pid, speed_rpm);
    } else {
        motor_set_direction(0);  /* 反转 */
        pid_set_target(&motor_pid, -speed_rpm);  /* PID 内部用正值计算 */
    }
}

/**
 * @brief  电机速度控制周期任务
 * @note   应在定时器中断中每 SPEED_SAMPLE_DT 秒调用一次
 */
void motor_speed_control_task(void)
{
    float pwm_output;
    float abs_speed;

    /* 读取当前转速（取绝对值，方向由方向引脚控制） */
    current_speed = encoder_get_speed_rpm();
    abs_speed = (current_speed >= 0) ? current_speed : -current_speed;

    /* PID 计算 */
    pwm_output = pid_compute(&motor_pid, abs_speed);

    /* 输出 PWM（死区保护：小于最小占空比时直接输出 0） */
    if (pwm_output < 1.0f) {
        pwm_output = 0.0f;
    }
    motor_set_pwm(pwm_output);
}

/**
 * @brief  电机停止（带刹车）
 */
void motor_stop(void)
{
    /* 停止 PWM 输出 */
    motor_set_pwm(0.0f);

    /* 重置 PID 状态 */
    pid_reset(&motor_pid);

    target_speed = 0.0f;
    current_speed = 0.0f;
}

/**
 * @brief  获取当前转速
 * @return 当前转速 (RPM)
 */
float motor_get_current_speed(void)
{
    return current_speed;
}

/**
 * @brief  获取目标转速
 * @return 目标转速 (RPM)
 */
float motor_get_target_speed(void)
{
    return target_speed;
}

/* === 硬件相关函数示例实现（STM32 HAL 库） === */

#ifdef USE_STM32_HAL

#include "stm32f1xx_hal.h"

extern TIM_HandleTypeDef htim1;   /* PWM 定时器 */
extern TIM_HandleTypeDef htim2;   /* 编码器定时器 */

#define ENCODER_LINES       13    /* 编码器线数 */
#define GEAR_RATIO          30    /* 减速比 */
#define PULSES_PER_REV      (ENCODER_LINES * GEAR_RATIO * 4)  /* 每转脉冲数（4倍频） */

static int16_t last_encoder_count = 0;

/**
 * @brief  设置电机 PWM 占空比
 */
static void motor_set_pwm(float duty)
{
    if (duty < 0.0f) duty = 0.0f;
    if (duty > 100.0f) duty = 100.0f;

    /* 计算 PWM 比较值
     * 假设定时器自动重装载值为 999（即 0~999 对应 0~100%） */
    uint32_t pulse = (uint32_t)(duty * 10.0f);  /* 1000 * duty / 100 */

    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pulse);
}

/**
 * @brief  读取编码器并计算转速
 */
static float encoder_get_speed_rpm(void)
{
    int16_t current_count;
    int16_t delta_count;
    float speed_rpm;

    /* 读取编码器计数值 */
    current_count = (int16_t)__HAL_TIM_GET_COUNTER(&htim2);

    /* 计算脉冲增量 */
    delta_count = current_count - last_encoder_count;
    last_encoder_count = current_count;

    /* 计算转速 (RPM)
     * RPM = (脉冲增量 / 每转脉冲数) * 60 / 采样时间
     * 采样时间 = SPEED_SAMPLE_DT 秒 */
    speed_rpm = (float)delta_count / PULSES_PER_REV * 60.0f / SPEED_SAMPLE_DT;

    return speed_rpm;
}

/**
 * @brief  设置电机方向
 */
static void motor_set_direction(uint8_t forward)
{
    /* 假设方向控制引脚为 GPIOA_PIN_0 */
    if (forward) {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, GPIO_PIN_SET);
    } else {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, GPIO_PIN_RESET);
    }
}

#endif /* USE_STM32_HAL */

/* === 当没有硬件时，提供空实现以便编译 === */

#ifndef USE_STM32_HAL

static void motor_set_pwm(float duty)
{
    (void)duty;
    /* 空实现，实际使用时请替换为硬件代码 */
}

static float encoder_get_speed_rpm(void)
{
    return 0.0f;  /* 空实现，实际使用时请替换为硬件代码 */
}

static void motor_set_direction(uint8_t forward)
{
    (void)forward;
    /* 空实现，实际使用时请替换为硬件代码 */
}

#endif
