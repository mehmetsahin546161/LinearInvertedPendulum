#ifndef _VNH2SP_H_
#define _VNH2SP_H_

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include "stdbool.h"
#include "main.h"

/* Exported define -----------------------------------------------------------*/

/* Exported macro ------------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/

/* Exported variables --------------------------------------------------------*/

typedef enum
{
	MOTOR_TURN_LEFT,
	MOTOR_TURN_RIGHT

}VNH2SP_MotorDirection;

typedef struct
{
	GPIO_TypeDef * dirGPIO;
	uint16_t dirPinA;
	uint16_t dirPinB;
	TIM_HandleTypeDef * timer;
	uint32_t timerChannel;
	uint32_t timerPeriod;		/* In STM devices, it is ARR value */
	
}VNH2SP_HW;

typedef struct
{
	VNH2SP_HW hw;
	
}VNH2SP_Handle;


/* Exported functions --------------------------------------------------------*/
void VNH2SP_Init(VNH2SP_Handle * vnh2sp);
void VNH2SP_SetDirection(VNH2SP_Handle * vnh2sp, VNH2SP_MotorDirection direction);
void VNH2SP_SetSpeed(VNH2SP_Handle * vnh2sp, float percSpeed);

#endif /* _VNH2SP_H_ */
