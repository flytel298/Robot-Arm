#ifndef __PCA9685_H
#define __PCA9685_H

void PCA9685_WriteReg(uint8_t RegAddress,uint8_t Data);
uint8_t PCA9685_ReadReg(uint8_t RegAddress);
void PCA9685_Init(void);
void PCA9685_SetAngle(uint8_t RegAddress,float Theta);

#endif
