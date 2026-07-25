/* Includes ------------------------------------------------------------------*/
#include "asyn_uart.h"
#include "app_main.h"
#include "string.h"
#include "stdio.h"

/* Private define ------------------------------------------------------------*/
#define ASYN_UART_MAX_WAIT_DURATION						100

#define ASYN_UART_EVENT_TX_REQUEST						(1<<0)
#define ASYN_UART_EVENT_RX_REQUEST						(1<<1)
#define ASYN_UART_EVENT_TX_SUCCESS						(1<<2)
#define ASYN_UART_EVENT_RX_SUCCESS						(1<<3)

#define ASYN_UART_SEND_QUEUE_SIZE				10
#define ASYN_UART_RECEIVE_QUEUE_SIZE		10

/* Private macro -------------------------------------------------------------*/

/* Private typedef -----------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/
static osEventFlagsAttr_t asynUartSendEventAttr = 
{
	.name = "Asyn_UART_Send_Event"
};

static osEventFlagsAttr_t asynUartReceiveEventAttr = 
{
	.name = "Asyn_UART_Receive_Event"
};

static osMessageQueueAttr_t asynUartSendQueueAttr = 
{
	.name = "Asyn_UART_Send_Queue"
};

static osMessageQueueAttr_t asynUartReceiveQueueAttr = 
{
	.name = "Asyn_UART_Receive_Queue"
};

static osThreadAttr_t asynUartSendThreadAttr = 
{
	.name = "Asyn_UART_Send_Thread",
};

static osThreadAttr_t asynUartReceiveThreadAttr = 
{
	.name = "Asyn_UART_Receive_Thread"
};

uint8_t tempRxBuff[UART_SEND_BUFFER_MAX_SIZE];
AsynUart_QueueHandler tempRxMessage;


/* Private function prototypes -----------------------------------------------*/
static void AsynUART_SendThreadFunc(void * arg);
static void AsynUART_ReceiveThreadFunc(void * arg);
static bool AsynUART_WaitSending(AsynUART_Handle * asynUart);

/* Exported functions --------------------------------------------------------*/

/**--------------------------------------------------------------------------------------------------------------------------------------------------------------
  * @brief				RTOS instances are created for async UART Tx and Rx
	* @note					none
	*	@param[IN]  	uartComHandle		Uart communication handle.
	*	@param[OUT]		none
  * @retval 			none
  *--------------------------------------------------------------------------------------------------------------------------------------------------------------*/
void AsynUART_Init(AsynUART_Handle * asynUart)
{
	asynUart->os.EVT_Send 		= osEventFlagsNew(&asynUartSendEventAttr);
	asynUart->os.EVT_Receive 	= osEventFlagsNew(&asynUartReceiveEventAttr);
	
	asynUart->os.MSG_Send 		= osMessageQueueNew(ASYN_UART_SEND_QUEUE_SIZE, sizeof(AsynUart_QueueHandler), &asynUartSendQueueAttr);	
	asynUart->os.MSG_Receive 	= osMessageQueueNew(ASYN_UART_RECEIVE_QUEUE_SIZE, sizeof(AsynUart_QueueHandler), &asynUartReceiveQueueAttr);
	
	asynUart->os.TID_Send 		= osThreadNew(AsynUART_SendThreadFunc, asynUart, &asynUartSendThreadAttr);
	asynUart->os.TID_Receive 	= osThreadNew(AsynUART_ReceiveThreadFunc, asynUart, &asynUartReceiveThreadAttr);
	
	HAL_UARTEx_ReceiveToIdle_DMA(asynUart->hw.huart, tempRxBuff, UART_SEND_BUFFER_MAX_SIZE);
	__HAL_DMA_DISABLE_IT(asynUart->hw.huart->hdmarx, DMA_IT_HT);
}

/**--------------------------------------------------------------------------------------------------------------------------------------------------------------
  * @brief
	* @note				
	*	@param[IN]  	
	*	@param[OUT]		
  * @retval 		
  *--------------------------------------------------------------------------------------------------------------------------------------------------------------*/
void AsynUART_SendData(AsynUART_Handle * asynUart, uint8_t * txData, uint16_t size)
{
	AsynUart_QueueHandler tempTxMessage;
	
	/* Clear previous data. */
	memset(&tempTxMessage, 0, sizeof(AsynUart_QueueHandler));
		
	/* Copy to global temp variable to put the RX queue. */
	tempTxMessage.length = size;
	memcpy(tempTxMessage.buff, txData, size);
	
	/* Put the RX queue and notify to RX thread. */
	osMessageQueuePut(AsynUart6.os.MSG_Send, &tempTxMessage, 0, 0);
	osEventFlagsSet(AsynUart6.os.EVT_Send, ASYN_UART_EVENT_TX_REQUEST);
}

/* Private functions ---------------------------------------------------------*/

/**--------------------------------------------------------------------------------------------------------------------------------------------------------------
  * @brief				UART Send thread
	* @note					none
	*	@param[IN]  	arg UART_Com_Handle to store class content
	*	@param[OUT]		none
  * @retval 			none
  *--------------------------------------------------------------------------------------------------------------------------------------------------------------*/
static void AsynUART_SendThreadFunc(void * arg)
{
	AsynUART_Handle * asynUart = (AsynUART_Handle *)arg;
	AsynUart_QueueHandler tempTxQueue;
	
	while(true)
	{
		/* Clear previous data. */
		memset(&tempTxQueue, 0, sizeof(AsynUart_QueueHandler));

		if(osMessageQueueGetCount(asynUart->os.MSG_Send) > 0)
		{
			osMessageQueueGet(asynUart->os.MSG_Send, &tempTxQueue, NULL, NULL);
		
			HAL_UART_Transmit_DMA(asynUart->hw.huart, tempTxQueue.buff, tempTxQueue.length);
			AsynUART_WaitSending(asynUart);
		}
		else
		{
			osEventFlagsWait(asynUart->os.EVT_Send, ASYN_UART_EVENT_TX_REQUEST, osFlagsWaitAny, osWaitForever);
		}
	}
}

/**--------------------------------------------------------------------------------------------------------------------------------------------------------------
  * @brief				UART Receiving thread
	* @note					none
	*	@param[IN]  	arg UART_Com_Handle to store class content
	*	@param[OUT]		none
  * @retval 			none
  *--------------------------------------------------------------------------------------------------------------------------------------------------------------*/
static void AsynUART_ReceiveThreadFunc(void * arg)
{
	AsynUART_Handle * asynUart = (AsynUART_Handle *)arg;
	
	AsynUart_QueueHandler tempRxQueue;
	uint32_t evtFlagStatus;
	
	while(true)
	{
		/* Clear previous data. */
		memset(&tempRxQueue, 0, sizeof(AsynUart_QueueHandler));
		
		if(osMessageQueueGetCount(asynUart->os.MSG_Receive) > 0)
		{
			osMessageQueueGet(asynUart->os.MSG_Receive, &tempRxQueue, NULL, NULL);
		
			if(asynUart->rxCallback != NULL)
			{
				asynUart->rxCallback(tempRxQueue.buff, tempRxQueue.length);
			}
		}
		else
		{
			osEventFlagsWait(asynUart->os.EVT_Receive, ASYN_UART_EVENT_RX_SUCCESS, osFlagsWaitAny, osWaitForever);
		}
	}
}

/**--------------------------------------------------------------------------------------------------------------------------------------------------------------
  * @brief
	* @note				
	*	@param[IN]  	
	*	@param[OUT]		
  * @retval 		
  *--------------------------------------------------------------------------------------------------------------------------------------------------------------*/
static bool AsynUART_WaitSending(AsynUART_Handle * asynUart)
{
	bool status = false;
	
	uint32_t eventFlag = osEventFlagsWait(asynUart->os.EVT_Send, ASYN_UART_EVENT_TX_SUCCESS, osFlagsWaitAny, ASYN_UART_MAX_WAIT_DURATION );
	
	/* Returns event flags before clearing or error code if highest bit set.*/
	if(!(eventFlag & 0x80000000))
	{
		/* No error happened */
		if(eventFlag & ASYN_UART_EVENT_TX_SUCCESS)
		{
			status = true;
		}
	}
	
	return status;
}

/**--------------------------------------------------------------------------------------------------------------------------------------------------------------
  * @brief				Tx Transfer completed callbacks.
	* @note					
	*	@param[IN]  	huart  Pointer to a UART_HandleTypeDef structure that contains
  * 									   the configuration information for the specified UART module.
	*	@param[OUT]		
  * @retval 		
  *--------------------------------------------------------------------------------------------------------------------------------------------------------------*/
void HAL_UART_TxCpltCallback(UART_HandleTypeDef * huart)
{
	if(huart->Instance == USART6)
	{
		osEventFlagsSet(AsynUart6.os.EVT_Send, ASYN_UART_EVENT_TX_SUCCESS);
	}
}

/**--------------------------------------------------------------------------------------------------------------------------------------------------------------
  * @brief				Rx Transfer completed callbacks.
	* @note					
	*	@param[IN]  	huart  Pointer to a UART_HandleTypeDef structure that contains
  *                	 		 the configuration information for the specified UART module.
	*	@param[OUT]		
  * @retval 		
  *--------------------------------------------------------------------------------------------------------------------------------------------------------------*/
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	if(huart->Instance == USART6)
	{
		uint8_t rxLength = AsynUart6.hw.huart->RxXferSize - AsynUart6.hw.huart->RxXferCount;
		
		/* Clear previous data. */
		memset(&tempRxMessage, 0, sizeof(AsynUart_QueueHandler));
		
		/* Copy to global temp variable to put the RX queue. */
		tempRxMessage.length = rxLength;
		memcpy(tempRxMessage.buff, tempRxBuff, rxLength);
		
		/* Put the RX queue and notify to RX thread. */
		osMessageQueuePut(AsynUart6.os.MSG_Receive, &tempRxMessage, 0, 0);
		osEventFlagsSet(AsynUart6.os.EVT_Receive, ASYN_UART_EVENT_RX_SUCCESS);
		
		HAL_UARTEx_ReceiveToIdle_DMA(AsynUart6.hw.huart, tempRxBuff, UART_SEND_BUFFER_MAX_SIZE);
		__HAL_DMA_DISABLE_IT(AsynUart6.hw.huart->hdmarx, DMA_IT_HT);
	}
}
