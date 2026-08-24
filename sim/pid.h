#ifndef PID_H
#define PID_H

/*
 * PID 控制器 —— 一个结构体就是一个独立的控制器实例
 * 智能车上：速度环一个实例、转向环一个实例，互不干扰
 */
typedef struct {
    float kp;          /* 比例：对"现在"的误差做反应 */
    float ki;          /* 积分：累积"过去"的误差，消除稳态误差 */
    float kd;          /* 微分：预测误差的变化趋势，抑制超调 */

    float integral;    /* 误差累积和（I 项的记忆） */
    float prev_error;  /* 上一次的误差（D 项算变化量要用） */

    float out_min;     /* 输出下限（对应执行器的物理极限） */
    float out_max;     /* 输出上限 */
} pid_t;

void  pid_init(pid_t *pid, float kp, float ki, float kd,
               float out_min, float out_max);
float pid_update(pid_t *pid, float setpoint, float measured);

#endif /* PID_H */
