#ifndef _STATE_FEEDBACK_H_
#define _STATE_FEEDBACK_H_

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include "cmsis_os2.h"
#include "stdbool.h"

/* Exported define -----------------------------------------------------------*/
#define STATE_SIGNAL_COUNT				4
#define INPUT_SIGNAL_COUNT				1
#define OUTPUT_SIGNAL_COUNT				1

/* Exported macro ------------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/
typedef struct
{
	osThreadId_t 			TID_DiscController;
	osTimerId_t 			TIM_DiscController;
	osEventFlagsId_t 	EVT_DiscController;

}StateFeedback_OS_Resource;

typedef struct
{
	float uc;								/* Friction compensation magnitude */
	float epsilon;   				/* Smoothing factor for tanh */
	float vThresh;  				/* Low-speed threshold */
	float posDeadband;			/* Position Deadband */

}StateFeedback_FrictionCompensation;

typedef struct
{
	bool 	enabled;
	float samplingTime;	//Second
	
	/*

							-------------------------------
							|                             |
							|   x[n+1] = A*x[n] + B*u[n]  |
	u[n] ------>|                             |------> y[n]
							|   y[n] = C*x[n] + D*u[n]    |
							|                            	|
							-------------------------------
	*/
	
	float inputVector[INPUT_SIGNAL_COUNT];					// u[n]
	float * stateVector[STATE_SIGNAL_COUNT];				// x[n]
	float * outputVector[OUTPUT_SIGNAL_COUNT];			// y[n]
	float ref[OUTPUT_SIGNAL_COUNT];									// r[n]
	
	float prevErrorSum[OUTPUT_SIGNAL_COUNT];
	
	/* State feedback gains */
	float K[INPUT_SIGNAL_COUNT][STATE_SIGNAL_COUNT];
	
	/* Integrator gains */
	float Ki[INPUT_SIGNAL_COUNT][OUTPUT_SIGNAL_COUNT];
	
	/* RTOS related resources */
	StateFeedback_OS_Resource osResource;
	
	StateFeedback_FrictionCompensation frictionCompensation;
	
}StateFeedback_Handle;

/* Exported variables --------------------------------------------------------*/

/* Exported functions --------------------------------------------------------*/
void StateFeedback_Init(StateFeedback_Handle * controller);
void StateFeedback_EnableController(StateFeedback_Handle * controller);
void StateFeedback_DisableController(StateFeedback_Handle * controller);
bool StateFeedback_IsControllerEnabled(StateFeedback_Handle * controller);
void StateFeedback_SetLinearPosReference(uint8_t * rxBuff, uint8_t rxLen);

#endif /* _STATE_FEEDBACK_H_ */
