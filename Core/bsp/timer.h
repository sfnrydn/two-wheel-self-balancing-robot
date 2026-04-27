/*
 * timer.h
 *
 *  Created on: Feb 26, 2026
 *      Author: sifu
 */

#ifndef BSP_TIMER_H_
#define BSP_TIMER_H_

#include <stdbool.h>
#include <stdint.h>

bool timer_init(void);
void timer_pwm_start(uint32_t channel);
void timer_pwm_stop(uint32_t channel);
void timer_pwm_set(uint32_t channel, uint32_t cnt);

#endif /* BSP_TIMER_H_ */
