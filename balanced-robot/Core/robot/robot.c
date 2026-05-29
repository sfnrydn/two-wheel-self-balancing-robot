/*
 * robot.c
 *
 *  Created on: Feb 26, 2026
 *      Author: sifu
 */
#include "kalman.h"
#include "mpu6050.h"
#include "i2c.h"
#include "gpio.h"
#include "pid.h"
#include "uart.h"
#include "timer.h"
#include "system.h"
#include "motor.h"
#include "btcom.h"

#include <stdbool.h>
#include <stdio.h>
#include <stdint.h>

#define DEAD_ZONE (590)//610
#define PWM_LIMIT (1000)
#define LOOP_PERIOD_MS (5)

// #define MPU6050_PRINT

#ifndef MPU6050_PRINT
static PID_t balance_pid;
#endif

void robot_init(void)
{
    system_init();

    /////////////////////////////////////////////

    gpio_init();

    /////////////////////////////////////////////

    bool ret = uart_init();

    if (false == ret)
    {
        printf("uart_init failed\r\n");

        return;
    }

    printf("uart_init initialized\r\n");

    /////////////////////////////////////////////

    btcom_init();

    /////////////////////////////////////////////

    ret = i2c_init();

    if (false == ret)
    {
        printf("i2c_init failed\r\n");

        return;
    }

    printf("i2c_init initialized\r\n");

    /////////////////////////////////////////////

    ret = timer_init();

    if (false == ret)
    {
        printf("timer_init failed\r\n");

        return;
    }

    printf("timer_init initialized\r\n");

    /////////////////////////////////////////////

    ret = mpu6050_init();

    if (false == ret)
    {
        printf("mpu6050_init failed\r\n");

        return;
    }

    printf("mpu6050_init initialized\r\n");

    /////////////////////////////////////////////

#ifndef MPU6050_PRINT
    kalman_init();

    motor_left_dir(1U);
    motor_right_dir(1U);

    pid_init(&balance_pid, 45.0f, 0.2f, 1.65f);
#endif
}

void robot_loop(void)
{
#ifndef MPU6050_PRINT
    double angle = 0.0;
    double base_setpoint = 0.0;
    mpu6050_t mpu6050_data;
#endif

    double angle_sum = 0.0;
    uint32_t angle_count = 0;
    bool is_calibrating = true;
    uint32_t prev_tick = system_tick_get();
    uint32_t calibration_start_tick = system_tick_get();

    for (;;)
    {
        uint32_t now = system_tick_get();

        if ((now - prev_tick) < LOOP_PERIOD_MS)
        {
            continue;
        }

        char cmd = btcom_get_cmd();
        double setpoint = base_setpoint;
        int32_t yaw_offset = 0;

        if (cmd == 'F')
        {
            setpoint += 0.5;//0.5
        }
        else if (cmd == 'B')
        {
            setpoint -= 0.5;
        }
        else if (cmd == 'L')
        {
            yaw_offset = 45;//50
        }
        else if (cmd == 'R')
        {
            yaw_offset = -45;
        }


#ifndef MPU6050_PRINT
        float dt = LOOP_PERIOD_MS / 1000.0f;
#endif

        prev_tick = system_tick_get();

#ifdef MPU6050_PRINT
        mpu6050_print();
#else
        mpu6050_read(&mpu6050_data);

        kalman_update(&mpu6050_data, &angle, dt);

        if (is_calibrating)
        {
            if ((now - calibration_start_tick) <= 5000)
            {
                ; // empty
            }
            else if ((now - calibration_start_tick) <= 10000)
            {
                angle_sum += angle;
                angle_count++;
            }
            else
            {
                base_setpoint = angle_sum / angle_count;
                is_calibrating = false;
                // printf("Setpoint: %.4f\r\n", base_setpoint);
            }

            continue;
        }

        // Yıkılma Koruması (Örn: +- 45 dereceden fazlaysa düşmüştür)
        if (angle > 45.0f || angle < -45.0f)
        {
            motor_left_speed(0);
            motor_right_speed(0);

            balance_pid.integral = 0.0f;
            balance_pid.prev_error = 0.0f;

            continue;
        }

        float pid_output = pid_update(&balance_pid, setpoint, angle, dt);

        int32_t motor_pwm = (int32_t)pid_output;

        if (motor_pwm > 0)
        {
            motor_pwm += DEAD_ZONE; // Çıktıyı doğrudan ölü bölgeden başlat
        }
        else if (motor_pwm < 0)
        {
            motor_pwm -= DEAD_ZONE;
        }

        /*
        if ((motor_pwm > 0) && (motor_pwm < DEAD_ZONE))
        {
            motor_pwm = DEAD_ZONE;
        }

        if ((motor_pwm < 0) && (motor_pwm > -DEAD_ZONE))
        {
            motor_pwm = -DEAD_ZONE;
        }
        */

        int32_t motor_left_pwm = motor_pwm + yaw_offset;
        int32_t motor_right_pwm = motor_pwm - yaw_offset;

        if (motor_left_pwm > PWM_LIMIT)
        {
            motor_left_pwm = PWM_LIMIT;
        }

        if (motor_left_pwm < -PWM_LIMIT)
        {
            motor_left_pwm = -PWM_LIMIT;
        }

        if (motor_right_pwm > PWM_LIMIT)
        {
            motor_right_pwm = PWM_LIMIT;
        }

        if (motor_right_pwm < -PWM_LIMIT)
        {
            motor_right_pwm = -PWM_LIMIT;
        }

        /*
        {
            static uint32_t counter = 0;
            counter++;
            if (100 == counter)
            {
                counter = 0U;

                printf("x, y: %9.4f, %9.4f\r\n", angle_x, angle_y);
            }
        }
        */

        if (motor_left_pwm >= 0)
        {
            motor_left_dir(2U);
            motor_left_speed((uint32_t)motor_left_pwm);
        }
        else
        {
            motor_left_dir(1U);
            motor_left_speed((uint32_t)-motor_left_pwm);
        }

        if (motor_right_pwm >= 0)
        {
            motor_right_dir(2U);
            motor_right_speed((uint32_t)motor_right_pwm);
        }
        else
        {
            motor_right_dir(1U);
            motor_right_speed((uint32_t)-motor_right_pwm);
        }
#endif
    }
}
