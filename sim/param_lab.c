#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "pid.h"

/* Parameter lab: param_lab kp ki kd -- metrics for one parameter set. */
static float motor_step(float speed, float u)
{
    return speed + 0.1f * (u - speed);
}

int main(int argc, char **argv)
{
    if (argc < 4) {
        printf("usage: param_lab kp ki kd\n");
        return 1;
    }
    float kp = (float)atof(argv[1]);
    float ki = (float)atof(argv[2]);
    float kd = (float)atof(argv[3]);

    pid_ctrl_t p;
    pid_init(&p, kp, ki, kd, -1000.0f, 1000.0f);

    float speed = 0.0f, peak = 0.0f, trough = 0.0f;
    int stable_cnt = 0, settle = -1, diverged = 0;

    for (int t = 1; t <= 400; t++) {
        float u = pid_update(&p, 100.0f, speed);
        speed = motor_step(speed, u);
        if (speed > peak)   peak   = speed;
        if (speed < trough) trough = speed;
        if (fabsf(speed) > 5000.0f) { diverged = 1; break; }
        if (fabsf(speed - 100.0f) < 2.0f) {
            stable_cnt++;
            if (stable_cnt >= 10 && settle < 0) settle = t - 9;
        } else {
            stable_cnt = 0;
        }
    }

    printf("kp=%-5g ki=%-5g kd=%-5g | peak=%9.1f trough=%9.1f | settle=%4d | final=%9.2f\n",
           kp, ki, kd, peak, trough, settle, speed);
    if (diverged) printf("                                  ^^^ diverged: oscillation grows without bound\n");
    return 0;
}
