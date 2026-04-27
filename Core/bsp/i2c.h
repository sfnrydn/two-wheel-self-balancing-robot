/*
 * i2c.h
 *
 *  Created on: Feb 24, 2026
 *      Author: sifu
 */

#ifndef BSP_I2C_H_
#define BSP_I2C_H_

#include <stdbool.h>
#include <stdint.h>

bool i2c_init(void);

bool i2c_mem_read(uint16_t dev_addr, uint16_t mem_addr, uint16_t mem_add_size, uint8_t *p_data, uint16_t size);

bool i2c_mem_write(uint16_t dev_addr, uint16_t mem_addr, uint16_t mem_add_size, uint8_t *p_data, uint16_t size);

#endif /* BSP_I2C_H_ */
