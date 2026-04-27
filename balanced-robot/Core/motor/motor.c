/*
 * app.c
 *
 *  Created on: Feb 26, 2026
 *      Author: sifu
 */
#include "motor.h"

#include "timer.h"

#include "stm32f4xx_hal.h"

static bool is_motor_left_stop = true;
static bool is_motor_right_stop = true;

void motor_left_dir(uint32_t direction)
{
	//timer_pwm_stop(1U);
	//is_motor_left_stop = true;

	// zaman olmadığından şimdilik hal çağrıları var
	if (1U == direction)
	{
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_5, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_12, GPIO_PIN_SET);
	}
	else if (2U == direction)
	{
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_12, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_5, GPIO_PIN_SET);
	}
}

void motor_right_dir(uint32_t direction)
{
	//timer_pwm_stop(2U);
	//is_motor_right_stop = true;

	if (1U == direction)
	{
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_6, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_8, GPIO_PIN_SET);
	}
	else if (2U == direction)
	{
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_8, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_6, GPIO_PIN_SET);
	}
}

void motor_left_speed(uint32_t speed)
{
	timer_pwm_set(1U, speed);

	if (is_motor_left_stop)
	{
		timer_pwm_start(1U);
		is_motor_left_stop = false;
	}
}

void motor_right_speed(uint32_t speed)
{
	timer_pwm_set(2U, speed);

	if (is_motor_right_stop)
	{
		timer_pwm_start(2U);
		is_motor_right_stop = false;
	}
}
