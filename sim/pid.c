#include "pid.h"

void pid_init(pid_t *pid, float kp, float ki, float kd,
              float out_min, float out_max)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->out_min = out_min;
    pid->out_max = out_max;
}

/* 位置式 PID：输出直接就是控制量的绝对值 */
float pid_update(pid_t *pid, float setpoint, float measured)
{
    float error = setpoint - measured;            /* 偏差 = 目标 - 实际 */

    pid->integral += error;                       /* I：误差累积 */
    float derivative = error - pid->prev_error;   /* D：误差变化量 */
    pid->prev_error = error;

    float out = pid->kp * error
              + pid->ki * pid->integral
              + pid->kd * derivative;

    if (out > pid->out_max) out = pid->out_max;   /* 输出限幅 */
    if (out < pid->out_min) out = pid->out_min;
    return out;
}
