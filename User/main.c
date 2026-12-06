#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "OLED.h"
#include "PCA9685.h"	
#include "Controller.h"
#include "Encoder.h"

float tarPosition[3]={0,110,90};
float tarOrientation[2]={0,0};
extern float Postion[];
int main(void){
	SysTick_Init();
	delay_ms(500);
	OLED_Init();
	
	OLED_Clear();
	Console_Init();
	PCA9685_Init();
	while(1){
		OLED_ShowString(1,1,"X:");
		OLED_ShowString(2,1,"Y:");
		OLED_ShowString(3,1,"Z:");
		Console_GetTar(tarPosition);
		OLED_ShowSignedNum(1,3,tarPosition[0],3);
		OLED_ShowSignedNum(2,3,tarPosition[1],3);
		OLED_ShowSignedNum(3,3,tarPosition[2],3);
		Controller();
	}
}
