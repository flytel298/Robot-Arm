#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "OLED.h"
#include "PCA9685.h"	
#include "Controller.h"

float tarPosition[3]={0,95,110};
float tarOrientation[2]={0,0};
	
int main(void){
	SysTick_Init();
	OLED_Init();
	OLED_ShowString(1,1,"Welcome Back");
	while(1){
		Controller();
	}
}
