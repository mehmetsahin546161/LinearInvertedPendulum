/* Includes ------------------------------------------------------------------*/
#include "app_main.h"
#include "defines.h"
#include "cmsis_os2.h"
#include <stdio.h>
#include "helper_math.h"
#include "string.h"
#include "usart.h"
#include "i2c.h"
#include "math.h"

/* Private define ------------------------------------------------------------*/

/* Private macro -------------------------------------------------------------*/

/* Private typedef -----------------------------------------------------------*/

/* Private function prototypes -----------------------------------------------*/

/* Exported variables --------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/
LowPassFilter_Handle LinearVelLowPass;
LowPassFilter_Handle LinearAccelLowPass;
LowPassFilter_Handle AngVelLowPass;
LowPassFilter_Handle AngAccelLowPass;

Encoder_Handle MotorEncoder = 
{
	.hw.timHandle = &htim3,
	.hw.timChannels = TIM_CHANNEL_1|TIM_CHANNEL_2,
	.cpr = MOTOR_ENCODER_CPR,
	.gain = -0.0095/19.1, /* teta_out = teta_in/n & x=teta_out*rw => gain = rw/n */
	.angOffset = 0,
	.period = ENCODER_READING_PERIOD,
	.velFilter = &LinearVelLowPass,
	.accelFilter = &LinearAccelLowPass
};

Encoder_Handle PendulumEncoder = 
{
	.hw.timHandle = &htim1,
	.hw.timChannels = TIM_CHANNEL_1|TIM_CHANNEL_2,
	.cpr = PENDULUM_ENCODER_CPR,
	.gain = 1*92.0/90.0,//90 derecede, 2 derece sapiyor.
	.angOffset = -PI,  
	.period = ENCODER_READING_PERIOD,
	.velFilter = &AngVelLowPass,
	.accelFilter = &AngAccelLowPass
};

VNH2SP_Handle VNH2SP = 
{
	.hw.timer = &htim2,
	.hw.timerChannel = TIM_CHANNEL_2,
	.hw.timerPeriod = 1000,
	.hw.dirGPIO = GPIOA,
	.hw.dirPinA = MOTOR_DIR_A_Pin,
	.hw.dirPinB = MOTOR_DIR_B_Pin
};

StateFeedback_Handle StateFeedback =
{
	.samplingTime = DISC_CTRL_PERIOD,

	.stateVector[0] = &(MotorEncoder.currAng),
	.stateVector[1] = &(MotorEncoder.currVel),
	.stateVector[2] = &(PendulumEncoder.currAng),
	.stateVector[3] = &(PendulumEncoder.currVel),
	
	.outputVector[0] = &(MotorEncoder.currAng),
	
	.ref[0] = 0,
	
	.K[0][0] = -42.6246,
	.K[0][1] = -41.4515,
	.K[0][2] = 105.4244,
	.K[0][3] = 18.9875,
	
	.Ki[0][0] = -30,
	
	/* Motor friction compensation parameters */
	.frictionCompensation.uc = 0.2,
	.frictionCompensation.epsilon = 0.02,
	.frictionCompensation.vThresh = 0.01,
	.frictionCompensation.posDeadband = 0.005
};

AsynUART_Handle AsynUart6 = 
{
	.rxCallback = StateFeedback_SetLinearPosReference,
	.hw.huart = &huart6
};

/* Private functions ---------------------------------------------------------*/

/* Exported functions --------------------------------------------------------*/

/**------------------------------------------------------------------------------
  * @brief
	* @note				
	*	@param[IN]  	
	*	@param[OUT]		
  * @retval 		
  *------------------------------------------------------------------------------*/
void APP_Main(void* arg)
{
	/* Motor and Pendulum Encoder Lowpass Filters. */
	LowPassFilter_Init(&LinearVelLowPass, 0.25);
	LowPassFilter_Init(&LinearAccelLowPass, 0.15);
	
	LowPassFilter_Init(&AngVelLowPass, 0.25);
	LowPassFilter_Init(&AngAccelLowPass, 0.15);
	
	AsynUART_Init(&AsynUart6);
	
	VNH2SP_Init(&VNH2SP);

	ENC_Init(&MotorEncoder);
	ENC_Init(&PendulumEncoder);
	
	osDelay(1000);
	
	StateFeedback_Init(&StateFeedback);
	
  while(1)
	{
		
  }

}