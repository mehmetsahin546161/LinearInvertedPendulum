#ifndef _ASYN_UART_H_
#define _ASYN_UART_H_

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "stdbool.h"
#include "cmsis_os2.h"

/* Exported define -----------------------------------------------------------*/
#define UART_SEND_BUFFER_MAX_SIZE			128

/* Exported macro ------------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/
typedef void (*AsynUartRxCallback)(uint8_t * rxBuff, uint8_t rxLen);

/* Exported variables --------------------------------------------------------*/

typedef struct
{
	uint8_t buff[UART_SEND_BUFFER_MAX_SIZE];
	uint8_t length;

}AsynUart_QueueHandler;

typedef struct
{
	UART_HandleTypeDef * huart;

}AsynUART_HW;

typedef struct
{
	osThreadId_t  TID_Send;
	osThreadId_t	TID_Receive;
	
	osEventFlagsId_t	EVT_Send;
	osEventFlagsId_t	EVT_Receive;

	osMessageQueueId_t MSG_Send;
	osMessageQueueId_t MSG_Receive;
	
}AsynUART_OS;

typedef struct
{
	AsynUART_HW hw;
	AsynUART_OS os;
	
	AsynUartRxCallback rxCallback;

}AsynUART_Handle;

/* Exported functions --------------------------------------------------------*/
void AsynUART_Init(AsynUART_Handle * asynUart);
void AsynUART_SendData(AsynUART_Handle * asynUart, uint8_t * txData, uint16_t size);


#endif /* _ASYN_UART_H_ */
