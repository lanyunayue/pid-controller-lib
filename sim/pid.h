#ifndef PID_H
#define PID_H

/*
 * Simplified PID controller used by the host simulation lab.
 * One struct is one independent controller instance.
 */
typedef struct {
    float kp;          /* proportional gain */
    float ki;          /* integral gain */
    float kd;          /* derivative gain */

    float integral;    /* accumulated error */
    float prev_error;  /* previous error for derivative */

    float out_min;     /* output lower limit */
    float out_max;     /* output upper limit */
} pid_ctrl_t;

void  pid_init(pid_ctrl_t *pid, float kp, float ki, float kd,
               float out_min, float out_max);
float pid_update(pid_ctrl_t *pid, float setpoint, float measured);

#endif /* PID_H */
