#ifndef REFEREE_H
#define REFEREE_H

#include "main.h"
#include "fifo.h"
#include "protocol.h"
#include "refereeData_v1.7.h"
#include "stdio.h"
#include "string.h"
#include "tim.h"

#define USART_RX_BUF_LENGHT     255
#define REFEREE_FIFO_BUF_LENGTH 1024

void RefereeInit(UART_HandleTypeDef *huart_referee);
void referee_unpack_fifo_data(void);
static void referee_usart_rx_callback(uint16_t Size);


#endif
