#include "pid.h"

void pid_init(pid_ctrl_t *pid, float kp, float ki, float kd,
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

/* Positional PID: output is the absolute control value. */
float pid_update(pid_ctrl_t *pid, float setpoint, float measured)
{
    float error = setpoint - measured;

    pid->integral += error;
    float derivative = error - pid->prev_error;
    pid->prev_error = error;

    float out = pid->kp * error
              + pid->ki * pid->integral
              + pid->kd * derivative;

    if (out > pid->out_max) out = pid->out_max;
    if (out < pid->out_min) out = pid->out_min;
    return out;
}
