#include "helper_math.h"
/* Exported functions --------------------------------------------------------*/

/**------------------------------------------------------------------------------
  * @brief  			Calcuulates discrete derivative based on Euler backward method.
	*	@param[IN]  	
	*	@param[OUT]		
  * @retval 		
  *------------------------------------------------------------------------------*/
float GetDiscreteDerivative(float currVal, float * prevVal, float samplingTime)
{
	//              ----------------
	//							|						   |
	//	u[n] ---->  |  Derivative  |  ----> y[n]
	//              |              |
	//							----------------
	// 
	//   				 u[n] - u[n-1]
	//  y[n] =	---------------
	//					       T         
	
	float out = (currVal - *prevVal)/samplingTime;
	*prevVal = currVal;
	return out;
}

/**------------------------------------------------------------------------------
  * @brief  			Calculates discrete integral based on Euler backward method.
	*	@param[IN]  	
	*	@param[OUT]		
  * @retval 		
  *------------------------------------------------------------------------------*/
float GetDiscreteIntegral(float currVal, float * prevSum, float samplingTime)
{
	//              --------------
	//							|					   |
	//	u[n] ---->  |  Integral  |  ----> y[n]
	//              |            |
	//							--------------
	//
	//  y[n] = y[n-1] + T*u[n]
	
	float out = (*prevSum) + ( samplingTime * (currVal) );
	*prevSum = out;
	return out;
}

/**------------------------------------------------------------------------------
  * @brief  			Calculates discrete integral based on Euler backward method.
	*	@param[IN]  	
	*	@param[OUT]		
  * @retval 		
  *------------------------------------------------------------------------------*/
long Map(long x, long in_min, long in_max, long out_min, long out_max) 
{
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}
