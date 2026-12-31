#include <stdio.h>
#include "pid.h"

#define TARGET  100.0f    /* target speed */
#define STEPS   50        /* number of control periods */

/* First-order motor model: speed moves 10% toward control input u each step. */
static float motor_step(float speed, float u)
{
    return speed + 0.1f * (u - speed);
}

int main(void)
{
    pid_ctrl_t speed_pid;
    float speed = 0.0f;

    pid_init(&speed_pid, 2.0f, 0.0f, 0.0f, -1000.0f, 1000.0f);

    printf("Target speed = 100 (the | marks column 50)\n\n");

    for (int t = 1; t <= STEPS; t++) {
        float u = pid_update(&speed_pid, TARGET, speed);
        speed = motor_step(speed, u);

        printf("t=%2d  speed=%7.2f  out=%8.2f  ", t, speed, u);
        int bar = (int)(speed / 2.0f + 0.5f);
        if (bar < 0) bar = 0;
        for (int i = 0; i < bar; i++)
            putchar(i == 50 ? '|' : '#');
        putchar('\n');
    }
    return 0;
}
