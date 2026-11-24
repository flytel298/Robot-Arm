#ifndef __PCA9685_REG_H
#define __PCA9685_REG_H

#define PCA9685_ADDRESS         0x80

#define MODE1                   0x00
#define MODE2                   0x01
#define PRE_SCALE               0xFE
                                
#define BASE                    0x08
#define LED0_ON_L               0x06
#define LED0_ON_H               0x07
#define LED0_OFF_L              0x08
#define LED0_OFF_H              0x09
                                
#define POSITION_ARM1           0x18  
#define LED4_ON_L               0x16
#define LED4_ON_H               0x17
#define LED4_OFF_L              0x18
#define LED4_OFF_H              0x19

#define POSITION_ARM2           0x20
#define LED6_ON_L               0x1E
#define LED6_ON_H               0x1F
#define LED6_OFF_L              0x20
#define LED6_OFF_H              0x21

#define ORIENTATION_ARM1        0x28
#define LED8_ON_L               0x26
#define LED8_ON_H               0x27
#define LED8_OFF_L              0x28
#define LED8_OFF_H              0x29
                      
#define ORIENTATION_ARM2        0x30					  
#define LED10_ON_L              0x2E
#define LED10_ON_H              0x2F
#define LED10_OFF_L             0x30
#define LED10_OFF_H             0x31

#define CLAW                    0x38
#define LED12_ON_L              0x36
#define LED12_ON_H              0x37
#define LED12_OFF_L             0x38
#define LED12_OFF_H             0x39

#endif
