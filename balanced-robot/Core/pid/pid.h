/*
 * pid.h
 *
 *  Created on: Feb 27, 2026
 *      Author: sifu
 */

#ifndef PID_PID_H_
#define PID_PID_H_

typedef struct
{
    float kp;
    float ki;
    float kd;

    float prev_error;
    float integral;

    float output;
} PID_t;

void pid_init(PID_t *pid, float kp, float ki, float kd);
float pid_update(PID_t *pid, float setpoint, float measurement, float dt);

#endif /* PID_PID_H_ */
