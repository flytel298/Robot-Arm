#ifndef __CONTROLLER_H
#define __CONTROLLER_H

typedef struct {
	float Theta_Base;
    float Theta_P1;    
    float Theta_P2;    
    float Theta_O1; 
    float Theta_O2; 
}Angle;

typedef struct{
    float X;           
    float Y;           
    float Z;           
    float Theta_Pitch; 
    float Theta_Roll;  
}Pose;

static inline float clampf(float v);
Angle Transform(float X,float Y,float Z,float Theta_Pitch,float Theta_Roll);
Pose Response(float tarX,float tarY,float tarZ,float tarTheta_Pitch,float tarTheta_Roll);
uint8_t ExtremeProtect(Angle Response);
void Controller(void);

#endif
