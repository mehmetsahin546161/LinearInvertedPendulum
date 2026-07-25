#ifndef _APP_H_
#define _APP_H_

/* Includes ------------------------------------------------------------------*/
#include "state_feedback.h"
#include "gpio.h"
#include "tim.h"
#include "asyn_uart.h"
#include "encoder.h"
#include "vnh2sp.h"

/* Exported define -----------------------------------------------------------*/

/* Exported macro ------------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/

/* Exported variables --------------------------------------------------------*/
extern LowPassFilter_Handle LinearVelLowPass;
extern LowPassFilter_Handle LinearAccelLowPass;
extern LowPassFilter_Handle AngVelLowPass;
extern LowPassFilter_Handle AngAccelLowPass;
extern Encoder_Handle MotorEncoder;
extern Encoder_Handle PendulumEncoder;
extern VNH2SP_Handle VNH2SP;
extern StateFeedback_Handle StateFeedback;
extern AsynUART_Handle AsynUart6;

/* Exported functions --------------------------------------------------------*/
void APP_Main(void* arg); 


#endif /* _APP_H_ */
