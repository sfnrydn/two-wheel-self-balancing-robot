/*
 * uart.h
 *
 *  Created on: Feb 24, 2026
 *      Author: sifu
 */

#ifndef BSP_UART_H_
#define BSP_UART_H_

#include <stdbool.h>
#include "stm32f4xx_hal.h"

bool uart_init(void);
bool uart_receive_start(void);
char uart_read_cmd(void);

#endif /* BSP_UART_H_ */
