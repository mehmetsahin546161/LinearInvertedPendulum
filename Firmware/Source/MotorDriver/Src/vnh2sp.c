/* Includes ------------------------------------------------------------------*/
#include "vnh2sp.h"

/* Private define ------------------------------------------------------------*/

/* Private macro -------------------------------------------------------------*/

/* Private typedef -----------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function prototypes -----------------------------------------------*/

/* Private functions ---------------------------------------------------------*/

/* Exported functions --------------------------------------------------------*/

/**------------------------------------------------------------------------------
  * @brief
	* @note				
	*	@param[IN]  	
	*	@param[OUT]		
  * @retval 		
  *------------------------------------------------------------------------------*/
void VNH2SP_Init(VNH2SP_Handle * vnh2sp)
{
	HAL_TIM_PWM_Start(vnh2sp->hw.timer, vnh2sp->hw.timerChannel);
	VNH2SP_SetSpeed(vnh2sp, 0);
	VNH2SP_SetDirection(vnh2sp, MOTOR_TURN_RIGHT);
}

/**------------------------------------------------------------------------------
  * @brief
	* @note				
	*	@param[IN]  	
	*	@param[OUT]		
  * @retval 		
  *------------------------------------------------------------------------------*/
void VNH2SP_SetDirection(VNH2SP_Handle * vnh2sp, VNH2SP_MotorDirection direction)
{
	GPIO_PinState pinAState = (direction==MOTOR_TURN_LEFT)?GPIO_PIN_RESET:GPIO_PIN_SET;
	GPIO_PinState pinBState = (direction==MOTOR_TURN_LEFT)?GPIO_PIN_SET:GPIO_PIN_RESET;
	
	HAL_GPIO_WritePin(vnh2sp->hw.dirGPIO, vnh2sp->hw.dirPinA, pinAState);
	HAL_GPIO_WritePin(vnh2sp->hw.dirGPIO, vnh2sp->hw.dirPinB, pinBState);
}

/**------------------------------------------------------------------------------
  * @brief
	* @note				
	*	@param[IN]  	percSpeed Must be between 0 and 1.
	*	@param[OUT]		
  * @retval 		
  *------------------------------------------------------------------------------*/
void VNH2SP_SetSpeed(VNH2SP_Handle * vnh2sp, float percSpeed)
{
	percSpeed = (percSpeed<0)?0:percSpeed;
	percSpeed = (percSpeed>1)?1:percSpeed;
	
	uint32_t cntVal = vnh2sp->hw.timerPeriod * percSpeed;
		
	__HAL_TIM_SET_COMPARE(vnh2sp->hw.timer, vnh2sp->hw.timerChannel, cntVal);	
}