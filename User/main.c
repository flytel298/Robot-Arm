#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "OLED.h"
#include "PCA9685.h"	
#include "Controller.h"
#include "PCA9685_Reg.h"

float tarPosition[3]={0,90,90};
float tarOrientation[2]={0,0};
	
int main(void){
	SysTick_Init();
	OLED_Init();
	OLED_ShowString(1,1,"Welcome Back");
	PCA9685_Init();
	uint16_t i=0;
	while(1){
		Controller();
		i++;
		if(i>150 && i<1000){
			tarPosition[2]=110;
		}
		if(i>500 && i<1000){
			tarPosition[2]=30;
		}

	}
}
