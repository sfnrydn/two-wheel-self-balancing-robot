/*
 * btcom.c
 *
 *  Created on: Apr 28, 2026
 *      Author: sifu
 */
#include "btcom.h"

#include "uart.h"

void btcom_init(void)
{
    uart_receive_start();
}

char btcom_get_cmd(void)
{
    char cmd = uart_read_cmd();

    if (cmd == 'F' || cmd == 'B' || cmd == 'L' || cmd == 'R' || cmd == 'S')
        return cmd;

    return 'S';
}
