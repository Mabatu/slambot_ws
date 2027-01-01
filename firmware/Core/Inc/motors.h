/*
 * motors.h
 */

#ifndef INC_MOTORS_H_
#define INC_MOTORS_H_
#include "main.h"

#define PWM_MAX 0.95f
#define MAX_TIMER_COUNTS 3199

#define DIR_STOP    0x0
#define DIR_REVERSE 0x1
#define DIR_FORWARD 0x2

void setMotors(float frontRightPWM, float backRightPWM, float backLeftPWM, float frontLeftPWM);
void resetMotors(void);

#endif /* INC_MOTORS_H_ */
