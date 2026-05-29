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

    if (cmd == 'F' || cmd == 'B' || cmd == 'L' || cmd == 'R' || cmd == 'S' ||
        cmd == 'f' || cmd == 'b' || cmd == 'l' || cmd == 'r' || cmd == 's')
    {
        if (cmd == 'f') return 'F';
        if (cmd == 'b') return 'B';
        if (cmd == 'l') return 'L';
        if (cmd == 'r') return 'R';
        if (cmd == 's') return 'S';
        
        return cmd;
    }

    return 'S';
}
