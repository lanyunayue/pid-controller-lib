/**
 ******************************************************************************
 * @file    basic_example.c
 * @brief   PID 控制器基本使用示例
 * @author  巫伟鑫
 * @date    2024-06-20
 * @version V1.0.0
 *
 * @details
 * 本示例演示 PID 控制器的基本使用方法：
 * 1. 初始化 PID 控制器
 * 2. 设置参数和限幅
 * 3. 在循环中调用 pid_compute 计算输出
 * 4. 读取输出并施加到被控对象
 *
 * 本示例不依赖具体硬件，可在 PC 上编译运行以验证算法。
 ******************************************************************************
 */

#include <stdio.h>
#include "pid.h"

/**
 * @brief  模拟被控对象（一阶惯性环节 + 延迟）
 * @param  input  控制输入
 * @return 系统输出（模拟反馈值）
 *
 * @details
 * 简单模拟一个一阶惯性系统：
 *   y(k) = y(k-1) + (input - y(k-1)) * alpha
 * 其中 alpha 决定系统响应速度，alpha 越小响应越慢
 */
static float simulate_plant(float input, float *state, float alpha)
{
    *state += (input - *state) * alpha;
    return *state;
}

/**
 * @brief  位置式 PID 示例
 */
void position_pid_example(void)
{
    pid_t pid;
    float feedback = 0.0f;   /* 反馈值（被控对象输出） */
    float plant_state = 0.0f;/* 被控对象状态 */
    float output;
    int i;

    printf("========== 位置式 PID 示例 ==========\n");

    /* 1. 初始化位置式 PID
     *    Kp = 2.0, Ki = 0.5, Kd = 0.1, 采样周期 10ms */
    pid_init(&pid, PID_POSITION, 2.0f, 0.5f, 0.1f, 0.01f);

    /* 2. 设置输出限幅 */
    pid_set_output_limit(&pid, -100.0f, 100.0f);

    /* 3. 设置积分限幅（防止积分饱和） */
    pid_set_integral_limit(&pid, -50.0f, 50.0f);

    /* 4. 设置目标值 */
    pid_set_target(&pid, 50.0f);

    /* 5. 模拟 100 个采样周期（1秒） */
    printf("时间(ms)\t目标值\t反馈值\t输出值\t误差\n");
    for (i = 0; i < 100; i++) {
        /* PID 计算 */
        output = pid_compute(&pid, feedback);

        /* 输出作用于被控对象，获取新的反馈值 */
        feedback = simulate_plant(output, &plant_state, 0.05f);

        /* 每 10 个周期打印一次 */
        if (i % 10 == 0) {
            printf("%6d\t%.2f\t%.2f\t%.2f\t%.2f\n",
                   i * 10,
                   pid.target,
                   feedback,
                   output,
                   pid_get_error(&pid));
        }
    }

    printf("\n最终稳态误差: %.4f\n\n", pid_get_error(&pid));
}

/**
 * @brief  增量式 PID 示例
 */
void incremental_pid_example(void)
{
    pid_t pid;
    float feedback = 0.0f;
    float plant_state = 0.0f;
    float output;
    int i;

    printf("========== 增量式 PID 示例 ==========\n");

    /* 1. 初始化增量式 PID */
    pid_init(&pid, PID_INCREMENTAL, 1.8f, 0.3f, 0.05f, 0.01f);

    /* 2. 设置输出限幅 */
    pid_set_output_limit(&pid, 0.0f, 100.0f);

    /* 3. 设置积分分离阈值（误差超过 20 时停止积分） */
    pid_set_integral_separation(&pid, 20.0f);

    /* 4. 设置目标值 */
    pid_set_target(&pid, 80.0f);

    /* 5. 模拟运行 */
    printf("时间(ms)\t目标值\t反馈值\t输出值\n");
    for (i = 0; i < 150; i++) {
        output = pid_compute(&pid, feedback);
        feedback = simulate_plant(output, &plant_state, 0.03f);

        if (i % 15 == 0) {
            printf("%6d\t%.2f\t%.2f\t%.2f\n",
                   i * 10, pid.target, feedback, output);
        }
    }

    printf("\n");
}

/**
 * @brief  PID 参数动态调整示例
 */
void param_tuning_example(void)
{
    pid_t pid;
    float feedback = 0.0f;
    float plant_state = 0.0f;
    float output;
    int i;

    printf("========== 参数动态调整示例 ==========\n");

    pid_init(&pid, PID_POSITION, 1.0f, 0.1f, 0.0f, 0.01f);
    pid_set_output_limit(&pid, -100.0f, 100.0f);
    pid_set_target(&pid, 50.0f);

    /* 第一阶段：Kp=1.0，响应较慢 */
    printf("--- 阶段1: Kp=1.0, Ki=0.1 ---\n");
    for (i = 0; i < 50; i++) {
        output = pid_compute(&pid, feedback);
        feedback = simulate_plant(output, &plant_state, 0.05f);
    }
    printf("反馈值: %.2f, 误差: %.2f\n\n", feedback, pid_get_error(&pid));

    /* 第二阶段：增大 Kp 和 Ki，加快响应 */
    printf("--- 阶段2: 调整为 Kp=3.0, Ki=1.0 ---\n");
    pid_set_params(&pid, 3.0f, 1.0f, 0.0f);
    pid_reset(&pid);  /* 重置 PID 状态 */
    pid_set_target(&pid, 50.0f);
    plant_state = 0.0f;
    feedback = 0.0f;

    for (i = 0; i < 50; i++) {
        output = pid_compute(&pid, feedback);
        feedback = simulate_plant(output, &plant_state, 0.05f);
    }
    printf("反馈值: %.2f, 误差: %.2f\n\n", feedback, pid_get_error(&pid));
}

/**
 * @brief  主函数
 */
int main(void)
{
    position_pid_example();
    incremental_pid_example();
    param_tuning_example();

    printf("所有示例运行完成！\n");
    return 0;
}
