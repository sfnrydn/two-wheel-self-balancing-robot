/*
 * system.h
 *
 *  Created on: Feb 24, 2026
 *      Author: sifu
 */

#ifndef BSP_SYSTEM_H_
#define BSP_SYSTEM_H_

#include <stdint.h>

void system_init(void);

uint32_t system_tick_get(void);

void system_delay(uint32_t delay);

#endif /* BSP_SYSTEM_H_ */
