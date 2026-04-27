/*
 * motor.h
 *
 *  Created on: Feb 26, 2026
 *      Author: sifu
 */

#ifndef MOTOR_MOTOR_H_
#define MOTOR_MOTOR_H_

#include <stdint.h>

void motor_left_dir(uint32_t direction);
void motor_right_dir(uint32_t direction);

void motor_left_speed(uint32_t speed);
void motor_right_speed(uint32_t speed);

#endif /* MOTOR_MOTOR_H_ */
