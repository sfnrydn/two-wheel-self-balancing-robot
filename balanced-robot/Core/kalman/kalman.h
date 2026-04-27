/*
 * kalman.h
 *
 *  Created on: Feb 24, 2026
 *      Author: sifu
 */

#ifndef KALMAN_KALMAN_H_
#define KALMAN_KALMAN_H_

#include "mpu6050.h"

void kalman_init();

void kalman_update(const mpu6050_t *p_data, double *p_angle, float dt);

#endif /* KALMAN_KALMAN_H_ */
