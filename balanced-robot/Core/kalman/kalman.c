/*
 * kalman.c
 *
 *  Created on: Feb 24, 2026
 *      Author: sifu
 */
#include "kalman.h"

#include <math.h>

#define RAD_TO_DEG (57.295779513082320876798154814105)

typedef struct
{
	double angle;
	double q_angle;
	double bias;
	double q_bias;
	double matrix_p[2][2];
	double r_measure;
} kalman_t;

static double get_angle(kalman_t *p_kalman, double new_angle, double new_rate, double dt);

static kalman_t kalman;

void kalman_init()
{
	kalman.q_angle = 0.001;
	kalman.q_bias = 0.003;
	kalman.r_measure = 0.1;
	kalman.matrix_p[0][0] = 0;
	kalman.matrix_p[0][1] = 0;
	kalman.matrix_p[1][0] = 0;
	kalman.matrix_p[1][1] = 0;
}

void kalman_update(const mpu6050_t *p_data, double *p_angle, float dt)
{
    static uint8_t first_run = 1;

	double pitch = atan2(p_data->acc_y, -p_data->acc_z) * RAD_TO_DEG;

    if (first_run)
    {
        kalman.angle = pitch;
        *p_angle = pitch;

        first_run = 0;
        return;
    }

	*p_angle = get_angle(&kalman, pitch, -p_data->gyro_x, dt);
}

static double get_angle(kalman_t *p_kalman, double new_angle, double new_rate, double dt)
{
    double rate = new_rate - p_kalman->bias;

    p_kalman->angle += dt * rate;

    p_kalman->matrix_p[0][0] += dt * (dt * p_kalman->matrix_p[1][1] - p_kalman->matrix_p[0][1] - p_kalman->matrix_p[1][0] + p_kalman->q_angle);
    p_kalman->matrix_p[0][1] -= dt * p_kalman->matrix_p[1][1];
    p_kalman->matrix_p[1][0] -= dt * p_kalman->matrix_p[1][1];
    p_kalman->matrix_p[1][1] += p_kalman->q_bias * dt;

    double s = p_kalman->matrix_p[0][0] + p_kalman->r_measure;
    double matrix_k[2] = {p_kalman->matrix_p[0][0] / s, p_kalman->matrix_p[1][0] / s};
    double y = new_angle - p_kalman->angle;

    p_kalman->angle += matrix_k[0] * y;
    p_kalman->bias += matrix_k[1] * y;

    double temp_00 = p_kalman->matrix_p[0][0];
    double temp_01 = p_kalman->matrix_p[0][1];

    p_kalman->matrix_p[0][0] -= matrix_k[0] * temp_00;
    p_kalman->matrix_p[0][1] -= matrix_k[0] * temp_01;
    p_kalman->matrix_p[1][0] -= matrix_k[1] * temp_00;
    p_kalman->matrix_p[1][1] -= matrix_k[1] * temp_01;

    return p_kalman->angle;
}
