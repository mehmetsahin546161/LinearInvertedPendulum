#ifndef _ENCODER_H_
#define _ENCODER_H_

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include "stdbool.h"
#include "main.h"
#include "lowpass_filter.h"
#include "cmsis_os2.h"

/* Exported define -----------------------------------------------------------*/

/* Exported macro ------------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/
typedef struct
{
	osTimerId_t 			TIM_PeriodicReading;

}Encoder_OS;

typedef struct
{
	TIM_HandleTypeDef * timHandle;
	uint32_t timChannels;
	
}Encoder_HW;

typedef struct
{
	Encoder_HW hw;
	Encoder_OS os;
	
	uint16_t cpr;
	int16_t  count;
	
	float gain;
	float angOffset;
	float period;
	
	/* Position */
	float currAng;
	float prevAng;
	
	/* Raw Velocity */
	float rawPrevVel;
	float rawCurrVel;
	
	/* Filtered Velocity */
	float currVel;
	float prevVel;
	
	/* Raw Acceleration */
	float rawPrevAccel;
	float rawCurrAccel;
	
	/* Filtered Acceleration */
	float currAccel;
	float prevAccel;
	
	/* Lowpass Filter Constants */
	LowPassFilter_Handle * velFilter;
	LowPassFilter_Handle * accelFilter;

}Encoder_Handle;


/* Exported variables --------------------------------------------------------*/

/* Exported functions --------------------------------------------------------*/
void ENC_Init(Encoder_Handle* encoder);
void ENC_GetAngularData(Encoder_Handle* encoder);

#endif /* _ENCODER_H_ */
