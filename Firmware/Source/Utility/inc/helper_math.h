#ifndef _HELPER_MATH_H_
#define _HELPER_MATH_H_

#include "stdint.h"

/* Exported constants --------------------------------------------------------*/
#define PI  (3.141592)

#define SIGN_BIT_IN_BYTE  		7
#define SIGN_BIT_IN_HALFWORD  15
#define SIGN_BIT_IN_WORD  		31

#define SIGN_BIT_MASK_IN_BYTE  			(1<<SIGN_BIT_IN_BYTE)
#define SIGN_BIT_MASK_IN_HALFWORD  	(1<<SIGN_BIT_IN_HALFWORD)
#define SIGN_BIT_MASK_IN_WORD  			(1<<SIGN_BIT_IN_WORD)

/* Exported macro ------------------------------------------------------------*/
#define RADIAN_TO_DEGREE(X)  		(X*180.0/PI)
#define DEGREE_TO_RADIAN(X)  		(X*PI/180.0)

/* Exported types ------------------------------------------------------------*/

/* Exported functions --------------------------------------------------------*/
float GetDiscreteDerivative(float currVal, float * prevVal, float samplingTime);
float GetDiscreteIntegral(float currVal, float * prevSum, float samplingTime);
long Map(long x, long in_min, long in_max, long out_min, long out_max);

#endif	/* _HELPER_MATH_H_ */