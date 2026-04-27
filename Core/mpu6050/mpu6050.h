/*
 * mpu6050.h
 *
 *  Created on: Feb 24, 2026
 *      Author: sifu
 */

#ifndef MPU6050_H_
#define MPU6050_H_

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
	double acc_x;
	double acc_y;
	double acc_z;
	double gyro_x;
	double gyro_y;
	double gyro_z;

} mpu6050_t;

// Initialize the MPU
bool mpu6050_init(void);

// Read MPU 6-axis data
bool mpu6050_read(mpu6050_t *p_data);

void mpu6050_print(void);

#endif // MPU6050_H_
