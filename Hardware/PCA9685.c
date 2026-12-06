#include "stm32f10x.h"                  // Device header
#include "PCA9685.h"
#include "PCA9685_Reg.h"
#include "Delay.h"
void PCA9685_WaitEvent(I2C_TypeDef* I2Cx,uint32_t I2C_EVENT){
	uint32_t Timeout=10000;
	while(I2C_CheckEvent(I2C2,I2C_EVENT_MASTER_MODE_SELECT)!=SUCCESS){
		Timeout--;
		if(Timeout<=0)
			break;
	}
}

void PCA9685_WriteReg(uint8_t RegAddress,uint8_t Data){
	I2C_GenerateSTART(I2C2,ENABLE);
	PCA9685_WaitEvent(I2C2,I2C_EVENT_MASTER_MODE_SELECT);
	I2C_Send7bitAddress(I2C2,PCA9685_ADDRESS,I2C_Direction_Transmitter);
	while(I2C_CheckEvent(I2C2,I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED)!=SUCCESS);
	I2C_SendData(I2C2,RegAddress);
	while(I2C_CheckEvent(I2C2,I2C_EVENT_MASTER_BYTE_TRANSMITTING)!=SUCCESS);
	I2C_SendData(I2C2,Data);
	while(I2C_CheckEvent(I2C2,I2C_EVENT_MASTER_BYTE_TRANSMITTED)!=SUCCESS);
	I2C_GenerateSTOP(I2C2,ENABLE);
}

uint8_t PCA9685_ReadReg(uint8_t RegAddress){
	I2C_GenerateSTART(I2C2,ENABLE);
	while(I2C_CheckEvent(I2C2,I2C_EVENT_MASTER_MODE_SELECT)!=SUCCESS);
	I2C_Send7bitAddress(I2C2,PCA9685_ADDRESS,I2C_Direction_Transmitter);
	while(I2C_CheckEvent(I2C2,I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED)!=SUCCESS);
	I2C_SendData(I2C2,RegAddress);
	while(I2C_CheckEvent(I2C2,I2C_EVENT_MASTER_BYTE_TRANSMITTED)!=SUCCESS);
	I2C_GenerateSTOP(I2C2,ENABLE);
	
	I2C_GenerateSTART(I2C2,ENABLE);
	while(I2C_CheckEvent(I2C2,I2C_EVENT_MASTER_MODE_SELECT)!=SUCCESS);
	I2C_Send7bitAddress(I2C2,PCA9685_ADDRESS,I2C_Direction_Receiver);
	while(I2C_CheckEvent(I2C2,I2C_EVENT_MASTER_RECEIVER_MODE_SELECTED)!=SUCCESS);
	I2C_AcknowledgeConfig(I2C2,DISABLE);
	I2C_GenerateSTOP(I2C2,ENABLE);
	while(I2C_CheckEvent(I2C2,I2C_EVENT_MASTER_BYTE_RECEIVED)!=SUCCESS);
	uint8_t Data=I2C_ReceiveData(I2C2);
	I2C_AcknowledgeConfig(I2C2,ENABLE);
	
	return Data;
}

void PCA9685_Init(void){
	/* Wait for the PCA9685 power-on reset, otherwise the very first I2C
	   access may get no ACK and block forever in the event wait below. */
	delay_ms(10);

	RCC_APB1PeriphClockCmd(RCC_APB1Periph_I2C2,ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB,ENABLE);
	
	GPIO_InitTypeDef GPIO_Structure;
    GPIO_Structure.GPIO_Mode=GPIO_Mode_AF_OD;
    GPIO_Structure.GPIO_Pin=GPIO_Pin_10 | GPIO_Pin_11;
    GPIO_Structure.GPIO_Speed=GPIO_Speed_50MHz;
	GPIO_Init(GPIOB,&GPIO_Structure);
	
	I2C_InitTypeDef I2C_InitStructure;
	I2C_InitStructure.I2C_Ack=I2C_Ack_Enable;
	I2C_InitStructure.I2C_AcknowledgedAddress=I2C_AcknowledgedAddress_7bit;
	I2C_InitStructure.I2C_ClockSpeed=50000;
	I2C_InitStructure.I2C_DutyCycle=I2C_DutyCycle_2;
	I2C_InitStructure.I2C_Mode=I2C_Mode_I2C;
	I2C_InitStructure.I2C_OwnAddress1=0xFF;
	I2C_Init(I2C2,&I2C_InitStructure);
	
	I2C_Cmd(I2C2,ENABLE);
	
	PCA9685_WriteReg(MODE1,0x10);
	PCA9685_WriteReg(PRE_SCALE,121);
	PCA9685_WriteReg(MODE1,0x20);
	PCA9685_WriteReg(MODE2,0x04);
	
}

void PCA9685_SetAngle(uint8_t RegAddress,float Theta){
	uint16_t SetData=(uint16_t)(4096*(Theta/(180-0)*(25-5)+5)/200);
	PCA9685_WriteReg(RegAddress,(uint8_t)(SetData & 0xFF));
	PCA9685_WriteReg(RegAddress+1,(uint8_t)((SetData>>8) & 0x0F));
}
