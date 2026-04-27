#include "mpu6050.h"

#include "i2c.h"

#include <stdio.h>

#define MPU6050_ADDR       (0xD0U)
#define SMPLRT_DIV_REG     (0x19U)
#define CONFIGURATION_REG  (0x1AU)
#define GYRO_CONFIG_REG    (0x1BU)
#define ACCEL_CONFIG_REG   (0x1CU)
#define ACCEL_XOUT_H_REG   (0x3BU)
#define TEMP_OUT_H_REG     (0x41U)
#define GYRO_XOUT_H_REG    (0x43U)
#define PWR_MGMT_1_REG     (0x6BU)
#define WHO_AM_I_REG       (0x75U)

#define MPU6050_I2C_ADDR (0x68U) // or 0x69

#define MPU6050_OFFSET_ACC_X (0.030652)
#define MPU6050_OFFSET_ACC_Y (0.0259735)
#define MPU6050_OFFSET_ACC_Z (-1.172269 + 1.0)
#define MPU6050_OFFSET_GYRO_X (-0.971928)
#define MPU6050_OFFSET_GYRO_Y (-0.54297)
#define MPU6050_OFFSET_GYRO_Z (-0.84979)

bool mpu6050_init(void)
{
    uint8_t check = 0U;
    bool ret = i2c_mem_read(MPU6050_ADDR, WHO_AM_I_REG, 1U, &check, 1U);

	if (MPU6050_I2C_ADDR == check)
	{
		uint8_t data;

		data = 0x00U;
		i2c_mem_write(MPU6050_ADDR, PWR_MGMT_1_REG, 1U, &data, 1U);

		data = 0x07U;
		i2c_mem_write(MPU6050_ADDR, SMPLRT_DIV_REG, 1U, &data, 1U);

		data = 0x00U;
		i2c_mem_write(MPU6050_ADDR, CONFIGURATION_REG, 1U, &data, 1U);

		data = 0x00U;
		i2c_mem_write(MPU6050_ADDR, ACCEL_CONFIG_REG, 1U, &data, 1U);

		data = 0x00U;
		i2c_mem_write(MPU6050_ADDR, GYRO_CONFIG_REG, 1U, &data, 1U);

		ret = true;
	}

	return ret;
}

bool mpu6050_read(mpu6050_t *p_data)
{
	uint8_t raw_data[14];

	bool ret = i2c_mem_read(MPU6050_ADDR, ACCEL_XOUT_H_REG, 1U, raw_data, 14U);

	if (ret)
	{
		p_data->acc_x = ((int16_t)(raw_data[0] << 8 | raw_data[1])) / 16384.0;
		p_data->acc_y = ((int16_t)(raw_data[2] << 8 | raw_data[3])) / 16384.0;
		p_data->acc_z = ((int16_t)(raw_data[4] << 8 | raw_data[5])) / 16384.0;

		p_data->gyro_x = ((int16_t)(raw_data[8] << 8 | raw_data[9])) / 131.0;
		p_data->gyro_y = ((int16_t)(raw_data[10] << 8 | raw_data[11])) / 131.0;
		p_data->gyro_z = ((int16_t)(raw_data[12] << 8 | raw_data[13])) / 131.0;

		p_data->acc_x -= MPU6050_OFFSET_ACC_X;
		p_data->acc_y -= MPU6050_OFFSET_ACC_Y;
		p_data->acc_z -= MPU6050_OFFSET_ACC_Z;

		p_data->gyro_x -= MPU6050_OFFSET_GYRO_X;
		p_data->gyro_y -= MPU6050_OFFSET_GYRO_Y;
		p_data->gyro_z -= MPU6050_OFFSET_GYRO_Z;
	}

    return ret;
}

void mpu6050_print(void)
{
	mpu6050_t data = {0};
	uint8_t raw_data[14];

	bool ret = i2c_mem_read(MPU6050_ADDR, ACCEL_XOUT_H_REG, 1U, raw_data, 14U);

	if (ret)
	{
		data.acc_x = ((int16_t)(raw_data[0] << 8 | raw_data[1])) / 16384.0;
		data.acc_y = ((int16_t)(raw_data[2] << 8 | raw_data[3])) / 16384.0;
		data.acc_z = ((int16_t)(raw_data[4] << 8 | raw_data[5])) / 16384.0;

		data.gyro_x = ((int16_t)(raw_data[8] << 8 | raw_data[9])) / 131.0;
		data.gyro_y = ((int16_t)(raw_data[10] << 8 | raw_data[11])) / 131.0;
		data.gyro_z = ((int16_t)(raw_data[12] << 8 | raw_data[13])) / 131.0;
		data.acc_x -= MPU6050_OFFSET_ACC_X;
		data.acc_y -= MPU6050_OFFSET_ACC_Y;
		data.acc_z -= MPU6050_OFFSET_ACC_Z;

		data.gyro_x -= MPU6050_OFFSET_GYRO_X;
		data.gyro_y -= MPU6050_OFFSET_GYRO_Y;
		data.gyro_z -= MPU6050_OFFSET_GYRO_Z;

		printf("acc_x %9.5f, acc_y %9.5f, acc_z %9.5f, gyro_x %9.5f, gyro_y %9.5f, gyro_z %9.5f\r\n",
				data.acc_x, data.acc_y, data.acc_z, data.gyro_x, data.gyro_y, data.gyro_z);
	}
}

