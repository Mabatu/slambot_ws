/*
 * motors.c
 */

#include "motors.h"
#include <math.h>


static float limitPWM(float pwm) {
	if (pwm > PWM_MAX)
		return PWM_MAX;
	else if (pwm < -PWM_MAX)
		return -PWM_MAX;
	return pwm;
}

static uint8_t direction(float pwm){
		if(pwm > 0.0f){
			return DIR_FORWARD;
		}
		else if(pwm < 0.0f){
			return DIR_REVERSE;
		}
		else {
			return DIR_STOP;
		}
}

static uint32_t pwmToCounts(float pwm) {
	return (uint32_t) (fabsf(limitPWM(pwm)) * MAX_TIMER_COUNTS);
}

static void HC595write(uint8_t val) {
	for (int i = 7; i >= 0; i--) {
		HAL_GPIO_WritePin(SERIAL_OUT_GPIO_Port, SERIAL_OUT_Pin, (val & (1 << i)) ? GPIO_PIN_SET : GPIO_PIN_RESET);
		HAL_GPIO_WritePin(SRCLK_GPIO_Port, SRCLK_Pin, GPIO_PIN_SET);
		HAL_GPIO_WritePin(SRCLK_GPIO_Port, SRCLK_Pin, GPIO_PIN_RESET);
	}
	HAL_GPIO_WritePin(RCLK_GPIO_Port, RCLK_Pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(RCLK_GPIO_Port, RCLK_Pin, GPIO_PIN_RESET);
}

void setMotors(float frontRightPWM, float backRightPWM, float backLeftPWM, float frontLeftPWM){

	uint8_t directionByte = (
			(direction(-frontRightPWM)) << 0)
					| ((direction(backRightPWM)) << 2)
					| ((direction(backLeftPWM)) << 4)
					| ((direction(-frontLeftPWM)) << 6);

	HC595write(directionByte);

	TIM5->CCR1 = pwmToCounts(frontRightPWM);
	TIM5->CCR2 = pwmToCounts(backRightPWM);
	TIM5->CCR3 = pwmToCounts(backLeftPWM);
	TIM5->CCR4 = pwmToCounts(frontLeftPWM);
}

void resetMotors(void) {
	setMotors(0.0, 0.0, 0.0, 0.0);
}
