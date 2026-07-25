/* Includes ------------------------------------------------------------------*/
#include "state_feedback.h"
#include "defines.h"
#include "stdio.h"
#include "string.h"
#include "math.h"
#include "helper_math.h"
#include "app_main.h"
#include "tim.h"
#include "usart.h"
#include "utility.h"

/* Private define ------------------------------------------------------------*/
#define STATE_FEEDBACK_THREAD_STACK_SIZE	512

#define EVT_FLAG_STATE_FEEDBACK_PERIOD_ELAPSED		(1<<0)
#define EVT_FLAG_STATE_FEEDBACK_FAULT							(1<<1)

#define MIN_POSITION		-0.4
#define MAX_POSITION		 0.3

#define MIN_POSITION_REFERENCE		-0.35
#define MAX_POSITION_REFERENCE		 0.25
/* Private macro -------------------------------------------------------------*/

/* Private typedef -----------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/
osThreadAttr_t stateFeedbackThreadAttr = 
{
	.name = "State_Feedback_Thread",
	.priority = osPriorityNormal2,
};

char UART_TX_Buff[128];
char UART_RX_Buff[128];

/* Exported variables --------------------------------------------------------*/

/* Private function prototypes -----------------------------------------------*/
static void StateFeedback_ThreadFunc(void* arg);
static void StateFeedback_PeriodicTimerFunc(void* arg);
static void StateFeedback_CalculateControlSignal(StateFeedback_Handle * controller);
static void StateFeedback_SwingUpController(StateFeedback_Handle * controller);
static void StateFeedback_Stabilization(StateFeedback_Handle * controller);

/* Exported functions --------------------------------------------------------*/

/**--------------------------------------------------------------------------------------------------------------------------------------------------------------
  * @brief
	* @note				
	*	@param[IN]  	
	*	@param[OUT]		
  * @retval 		
  *--------------------------------------------------------------------------------------------------------------------------------------------------------------*/
void StateFeedback_Init(StateFeedback_Handle * controller)
{
	/* Create OS resources */
	controller->osResource.EVT_DiscController = osEventFlagsNew(NULL);
	controller->osResource.TIM_DiscController = osTimerNew(StateFeedback_PeriodicTimerFunc, osTimerPeriodic, controller, NULL);
	controller->osResource.TID_DiscController = osThreadNew(StateFeedback_ThreadFunc, controller, &stateFeedbackThreadAttr);
	
	StateFeedback_EnableController(controller);
}

/**--------------------------------------------------------------------------------------------------------------------------------------------------------------
  * @brief
	* @note				
	*	@param[IN]  	
	*	@param[OUT]		
  * @retval 		
  *--------------------------------------------------------------------------------------------------------------------------------------------------------------*/
void StateFeedback_EnableController(StateFeedback_Handle * controller)
{
	controller->enabled = true;
	osTimerStart(controller->osResource.TIM_DiscController, (uint32_t)SEC_TO_MS(controller->samplingTime));
}

/**--------------------------------------------------------------------------------------------------------------------------------------------------------------
  * @brief
	* @note				
	*	@param[IN]  	
	*	@param[OUT]		
  * @retval 		
  *--------------------------------------------------------------------------------------------------------------------------------------------------------------*/
void StateFeedback_DisableController(StateFeedback_Handle * controller)
{
	osTimerStop(controller->osResource.TIM_DiscController);
	controller->enabled = false;
}

/**--------------------------------------------------------------------------------------------------------------------------------------------------------------
  * @brief
	* @note				
	*	@param[IN]  	
	*	@param[OUT]		
  * @retval 		
  *--------------------------------------------------------------------------------------------------------------------------------------------------------------*/
bool StateFeedback_IsControllerEnabled(StateFeedback_Handle * controller)
{
	return controller->enabled;
}

/**--------------------------------------------------------------------------------------------------------------------------------------------------------------
  * @brief
	* @note				
	*	@param[IN]  	
	*	@param[OUT]		
  * @retval 		
  *--------------------------------------------------------------------------------------------------------------------------------------------------------------*/
void StateFeedback_SetLinearPosReference(uint8_t * rxBuff, uint8_t rxLen)
{
	float ref;
	sscanf((char*)rxBuff, "%f", &ref);
	
	if(ref >= MIN_POSITION_REFERENCE && ref <= MAX_POSITION_REFERENCE)
	{
		StateFeedback.ref[0] = ref;	
	}
}

/* Private functions ---------------------------------------------------------*/

/**--------------------------------------------------------------------------------------------------------------------------------------------------------------
  * @brief
	* @note				
	*	@param[IN]  	
	*	@param[OUT]		
  * @retval 		
  *--------------------------------------------------------------------------------------------------------------------------------------------------------------*/
static void StateFeedback_ThreadFunc(void* arg)
{
	StateFeedback_Handle * controller = (StateFeedback_Handle *)arg;
	uint32_t eventFlags = 0;
	
	while(true)
	{
		eventFlags = osEventFlagsWait(controller->osResource.EVT_DiscController, EVT_FLAG_STATE_FEEDBACK_PERIOD_ELAPSED|EVT_FLAG_STATE_FEEDBACK_FAULT, osFlagsWaitAny, osWaitForever);
		
		if(StateFeedback_IsControllerEnabled(controller) == true)
		{
			if(eventFlags & EVT_FLAG_STATE_FEEDBACK_PERIOD_ELAPSED)
			{
				if(MotorEncoder.currAng >= MIN_POSITION && MotorEncoder.currAng <= MAX_POSITION)
				{
					if(fabs(RADIAN_TO_DEGREE(PendulumEncoder.currAng)) <= 15.0)
					{
						StateFeedback_Stabilization(controller);
					}
					else
					{
						StateFeedback_SwingUpController(controller);
					}
				}
				else
				{
					VNH2SP_SetSpeed(&VNH2SP, 0);
				}
				
				memset(UART_TX_Buff, 0, 128);
				sprintf(UART_TX_Buff, "%.3f %.3f\r\n", MotorEncoder.currAng, PendulumEncoder.currAng);
				AsynUART_SendData(&AsynUart6, (uint8_t*)UART_TX_Buff, strlen(UART_TX_Buff));
			}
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
static void StateFeedback_PeriodicTimerFunc(void* arg)
{
	StateFeedback_Handle * controller = (StateFeedback_Handle *)arg;
	
	osEventFlagsSet(controller->osResource.EVT_DiscController, EVT_FLAG_STATE_FEEDBACK_PERIOD_ELAPSED);
}

/**--------------------------------------------------------------------------------------------------------------------------------------------------------------
  * @brief				u[n] = -K*StateVariable + Ki*SumOfError
	* @note			 
	*	@param[IN]  	
	*	@param[OUT]		
  * @retval 		
  *--------------------------------------------------------------------------------------------------------------------------------------------------------------*/
static void StateFeedback_CalculateControlSignal(StateFeedback_Handle * controller)
{
	float err;
	float sumErrors[OUTPUT_SIGNAL_COUNT] = {0};
	
	float uFF = 0;
	float uLQR = 0;
	float integralCtrSignal = 0;
	float stateCtrSignal = 0;
	
	/* Calculate Errors */
	for(uint8_t i=0; i<OUTPUT_SIGNAL_COUNT; i++)
	{
		err = controller->ref[i] - *(controller->outputVector[i]);
		sumErrors[i] = GetDiscreteIntegral(err, &(controller->prevErrorSum[i]), controller->samplingTime);
	}
	
	/* Calculate control signal */
	for(uint8_t j=0; j<INPUT_SIGNAL_COUNT; j++)
	{
		/* -Ki*SumOfError */
		for(uint8_t k=0; k<OUTPUT_SIGNAL_COUNT; k++)
		{
			if(fabsf(sumErrors[k]) > controller->frictionCompensation.posDeadband)
				integralCtrSignal += controller->Ki[j][k]*sumErrors[k];
		}
		
		/* -K*StateVariable */
		for(uint8_t h=0; h<STATE_SIGNAL_COUNT; h++)
		{
			stateCtrSignal += -1*(controller->K[j][h])*(*(controller->stateVector[h]));
		}
		
		uLQR = integralCtrSignal + stateCtrSignal;
		
		if(fabsf(*(controller->stateVector[1])) < controller->frictionCompensation.vThresh)
    {
        /* Near zero velocity: use control direction */
        if (uLQR > 0.0f)
            uFF = controller->frictionCompensation.uc;
        else if (uLQR < 0.0f)
            uFF = -controller->frictionCompensation.uc;
        else
            uFF = 0.0f;
    }
    else
    {
        /* Smooth compensation */
        uFF = controller->frictionCompensation.uc * tanhf(*(controller->stateVector[1]) / controller->frictionCompensation.epsilon);
    }
		
		controller->inputVector[j] = uLQR + uFF;
		
		integralCtrSignal = 0;
		stateCtrSignal = 0;
	}
}

/**--------------------------------------------------------------------------------------------------------------------------------------------------------------
  * @brief
	* @note				
	*	@param[IN]  	
	*	@param[OUT]		
  * @retval 		
  *--------------------------------------------------------------------------------------------------------------------------------------------------------------*/
static void StateFeedback_SwingUpController(StateFeedback_Handle * controller)
{
	float mp = 0.08;
	float mc = 0.3;
	float g = 9.81;
	float Lp = 0.18;
	float Jp = 0.0020;
	float Jm = 1.77e-6;
	float n = 19.1;
	float p = 0.013;
	float ke = 0.0018;
	float kb = 0.0078;
	float Rm = 0.8343;
	float Jeq = Jp + (mp*Lp*Lp);
	
	float c5 = (ke*n)/(p*Rm);
	float c2 = (ke*kb*n*n)/(p*p*Rm);
	float c9 = (Jm*n*n)/(p*p);
	float E0 = 0;
	
	float g1 = 50;
	float g2 = 6;
	
	float alpha = PendulumEncoder.currAng;
	float alpha_dot = PendulumEncoder.currVel;

	float E = (0.5*Jeq*alpha_dot*alpha_dot) + (mp*g*Lp*(cos(alpha) - 1));
	float mu = (E-E0)*alpha_dot*mp*Lp*cos(alpha);
	float f1 = mp + mc + ((-mp*mp*Lp*Lp*cos(alpha)*cos(alpha))/Jeq);
	float f2 = ((-mp*mp*g*Lp*Lp*sin(alpha)*cos(alpha))/Jeq) + (alpha_dot*alpha_dot*mp*Lp*sin(alpha));
	float h1 = 1.0/f1;
	float h2 = -f2/f1;
	float h3 = -h2/h1;

	float Fm = h3 - g1*tanh(g2*mu*h1);

	float u = (Fm + MotorEncoder.currVel*c2 + MotorEncoder.currAccel*c9)/c5;

	if(u >= 0)
	{
		VNH2SP_SetDirection(&VNH2SP, MOTOR_TURN_LEFT);
	}
	else
	{
		u *= -1;
		VNH2SP_SetDirection(&VNH2SP, MOTOR_TURN_RIGHT);
	}

	VNH2SP_SetSpeed(&VNH2SP, u/12.0);
}

/**--------------------------------------------------------------------------------------------------------------------------------------------------------------
  * @brief
	* @note				
	*	@param[IN]  	
	*	@param[OUT]		
  * @retval 		
  *--------------------------------------------------------------------------------------------------------------------------------------------------------------*/
static void StateFeedback_Stabilization(StateFeedback_Handle * controller)
{
	StateFeedback_CalculateControlSignal(controller);
	float u = controller->inputVector[0];
	
	if(u >= 0)
	{
		VNH2SP_SetDirection(&VNH2SP, MOTOR_TURN_LEFT);
	}
	else
	{
		u *= -1;
		VNH2SP_SetDirection(&VNH2SP, MOTOR_TURN_RIGHT);
	}
	
	VNH2SP_SetSpeed(&VNH2SP, u/12.0);
}
