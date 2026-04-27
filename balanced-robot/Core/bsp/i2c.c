/*
 * i2c.c
 *
 *  Created on: Feb 24, 2026
 *      Author: sifu
 */

#include "i2c.h"

#include "stm32f4xx_hal.h"

static I2C_HandleTypeDef hi2c1;

bool i2c_init(void)
{
    __HAL_RCC_I2C1_CLK_ENABLE();

	hi2c1.Instance = I2C1;
	hi2c1.Init.ClockSpeed = 400000;
	hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
	hi2c1.Init.OwnAddress1 = 0;
	hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
	hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
	hi2c1.Init.OwnAddress2 = 0;
	hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
	hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;

	if (HAL_I2C_Init(&hi2c1) != HAL_OK)
	{
		return false;
	}

	return true;
}

bool i2c_mem_read(uint16_t dev_addr, uint16_t mem_addr, uint16_t mem_add_size, uint8_t *p_data, uint16_t size)
{
	HAL_StatusTypeDef stat = HAL_I2C_Mem_Read(&hi2c1, dev_addr, mem_addr, mem_add_size, p_data, size, 1000);

	return (HAL_OK == stat);
}

bool i2c_mem_write(uint16_t dev_addr, uint16_t mem_addr, uint16_t mem_add_size, uint8_t *p_data, uint16_t size)
{
	HAL_StatusTypeDef stat = HAL_I2C_Mem_Write(&hi2c1, dev_addr, mem_addr, mem_add_size, p_data, size, 1000);

	return (HAL_OK == stat);
}
