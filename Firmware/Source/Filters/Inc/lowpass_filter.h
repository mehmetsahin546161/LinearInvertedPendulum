#ifndef _LOWPASS_FILTER_H_
#define _LOWPASS_FILTER_H_

/* Includes ------------------------------------------------------------------*/

/* Exported define -----------------------------------------------------------*/

/* Exported macro ------------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/
typedef struct
{
	float alpha;
	float prevFilteredData;
	
}LowPassFilter_Handle;;

/* Exported variables --------------------------------------------------------*/
void LowPassFilter_Init(LowPassFilter_Handle * lowPass, float alpha);
float LowPassFilter_Update(LowPassFilter_Handle * lowPass, float rawData);

/* Exported functions --------------------------------------------------------*/


#endif /* _LOWPASS_FILTER_H_ */
