/*encoders.c*/


#include "main.h"
#include "encoders.h"

int16_t getRightForwardCounts(){
	return (int16_t)(-(int16_t)TIM2->CNT);
}
int16_t getRightBackCounts(){
	return (int16_t)(-(int16_t)TIM3->CNT);
}
int16_t getLeftBackCounts(){
	return (int16_t)(-(int16_t)TIM4->CNT);
}
int16_t getLeftForwardCounts(){
	return (int16_t)TIM1->CNT;
}
/*int16_t getLeftForwardCounts(){

}*/
void resetEncoders(void){
	TIM1->CNT = (int16_t) 0;
	TIM2->CNT = (int16_t) 0;
	TIM3->CNT = (int16_t) 0;
	TIM4->CNT = (int16_t) 0;
	//TIM3->CNT = (int16_t) 0;
}
