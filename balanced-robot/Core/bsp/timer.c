/*
 * timer.c
 *
 *  Created on: Feb 26, 2026
 *      Author: sifu
 */
#include "timer.h"

#include "stm32f4xx_hal.h"

static TIM_HandleTypeDef htim2;

bool timer_init(void)
{
	__HAL_RCC_TIM2_CLK_ENABLE();

	TIM_MasterConfigTypeDef sMasterConfig = {0};
	TIM_OC_InitTypeDef sConfigOC = {0};

	htim2.Instance = TIM2;
	htim2.Init.Prescaler = 4 - 1;
	htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim2.Init.Period = 1024 - 1;
	htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

	if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
	{
		return false;
	}

	sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
	sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;

	if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
	{
		return false;
	}

	sConfigOC.OCMode = TIM_OCMODE_PWM1;
	sConfigOC.Pulse = 0;
	sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
	sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;

	if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
	{
		return false;
	}

	if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
	{
		return false;
	}

	return true;
}

void timer_pwm_start(uint32_t channel)
{
	if (1U == channel)
	{
		HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
	}
	else if (2U == channel)
	{
		HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
	}
}

void timer_pwm_stop(uint32_t channel)
{
	if (1U == channel)
	{
		HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_1);
	}
	else if (2U == channel)
	{
		HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_2);
	}
}

void timer_pwm_set(uint32_t channel, uint32_t cnt)
{
	if (1U == channel)
	{
		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, cnt);
	}
	else if (2U == channel)
	{
		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, cnt);
	}
}
