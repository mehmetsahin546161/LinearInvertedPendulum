#ifndef _DEFINES_H_
#define _DEFINES_H_


/* Exported defines ----------------------------------------------------------*/
#define PENDULUM_ENCODER_CPR						4096
#define MOTOR_ENCODER_CPR								48

#define	AHRS_READING_FREQ								(150.0)											/* Hz   */
#define AHRS_READING_PERIOD							(1.0/AHRS_READING_FREQ) 			/* Sec. */

#define	ENCODER_READING_FREQ						(150.0)											/* Hz   */
#define ENCODER_READING_PERIOD					(1.0/ENCODER_READING_FREQ) 		/* Sec. */

#define DISC_CTRL_FREQ									(150.0)											/* Hz   */
#define DISC_CTRL_PERIOD								(1.0/DISC_CTRL_FREQ)					/* Sec  */

#define MADGWICK_FREQ										(150.0)											/* Hz   */
#define MADGWICK_PERIOD									(1.0/MADGWICK_FREQ)					/* Sec  */

#define MAHONY_FREQ											(150.0)											/* Hz   */
#define MAHONY_PERIOD										(1.0/MAHONY_FREQ)						/* Sec  */

#define KALMAN_FREQ											(150.0)											/* Hz   */
#define KALMAN_PERIOD										(1.0/MAHONY_FREQ)						/* Sec  */

/* Exported macro ------------------------------------------------------------*/
#define MS_TO_SEC(X)		(X/1000.0)
#define SEC_TO_MS(X)		(X*1000.0)

/* Exported types ------------------------------------------------------------*/




#endif /* _DEFINES_H_ */
