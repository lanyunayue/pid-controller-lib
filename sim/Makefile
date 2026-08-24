CC = gcc
CFLAGS = -Wall -Wextra -O2

all: motor_sim param_lab

motor_sim: motor_sim.c pid.c pid.h
	$(CC) $(CFLAGS) motor_sim.c pid.c -o motor_sim

param_lab: param_lab.c pid.c pid.h
	$(CC) $(CFLAGS) param_lab.c pid.c -o param_lab -lm

clean:
	rm -f motor_sim param_lab

.PHONY: clean
