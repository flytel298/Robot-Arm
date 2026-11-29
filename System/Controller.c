#include "stm32f10x.h"                  // Device header
#include "Controller.h"
#include "Transform_Rule.h"
#include "PCA9685.h"
#include "PCA9685_Reg.h"
#include "Delay.h"

#include <math.h>

//溢出纠正
static inline float clampf(float v){
    if (v < -1.0f) return -1.0f;
    if (v > 1.0f) return 1.0f;
    return v;
}

Angle Transform(float X,float Y,float Z,float Theta_Pitch,float Theta_Roll){
	float R=sqrtf(X*X+Y*Y)-L3*cosf(Theta_Pitch*PI/180)-E;
	float H=Z-BASE_HEIGHT-L3*sinf(Theta_Pitch*PI/180);
	float D_SQ=R*R+H*H;
	
	Angle Angle_Structure;
	
	if(X<=0.1 && -0.1<=X)
		Angle_Structure.Theta_Base=90;
	else if(X<-0.1)
		Angle_Structure.Theta_Base=atanf(Y/X)*180/PI+180;
	else
		Angle_Structure.Theta_Base=atanf(Y/X)*180/PI;
	
	if(R<=0.05 && -0.05<=R)
		Angle_Structure.Theta_P1=180-(acosf(clampf((-L2SQ+L1SQ+D_SQ)/(2*L1*sqrtf(D_SQ))))+PI/2)*180/PI;
	else if(R<-0.05)
		Angle_Structure.Theta_P1=180-((acosf(clampf((-L2SQ+L1SQ+D_SQ)/(2*L1*sqrtf(D_SQ))))+atanf(H/R)+PI)*180/PI);
	else
		Angle_Structure.Theta_P1=180-((acosf(clampf((-L2SQ+L1SQ+D_SQ)/(2*L1*sqrtf(D_SQ))))+atanf(H/R))*180/PI);
	
	Angle_Structure.Theta_P2=180-(acosf(clampf((L1SQ+L2SQ-D_SQ)/(2*L1*L2)))*180/PI-90);
	
	Angle_Structure.Theta_O1=360-Theta_Pitch-Angle_Structure.Theta_P1-Angle_Structure.Theta_P2+15;//+15消除松动下垂和装配误差
	
	Angle_Structure.Theta_O2=90+Theta_Roll;

	return Angle_Structure;
}

float Kmax=0.5;
float Kmin=0.0005;
float Kacc=0.0005;
float Svalve=100;
static float K=0.0005;
static float Position[3]={0,90,90};
static float Orientation[2]={0,0};

Pose Response(float tarX,float tarY,float tarZ,float tarTheta_Pitch,float tarTheta_Roll){
	float S=(powf(tarX-Position[0],2)+powf(tarY-Position[1],2)+powf(tarZ-Position[2],2));
	
	if(S>Svalve*1.2 && K<Kmax)
		K+=Kacc;
	else if(S<Svalve*0.8 && K>Kmin)
		K-=Kacc;
	
	Pose Pos_Structure;
	Pos_Structure.X=Position[0]+K*(tarX-Position[0]);
	Pos_Structure.Y=Position[1]+K*(tarY-Position[1]);
	Pos_Structure.Z=Position[2]+K*(tarZ-Position[2]);
	Pos_Structure.Theta_Pitch=Orientation[0]+K*9*(tarTheta_Pitch-Orientation[0]);
	Pos_Structure.Theta_Roll=Orientation[1]+K*9*(tarTheta_Roll-Orientation[1]);
	
	Position[0] = Pos_Structure.X;
	Position[1] = Pos_Structure.Y;
	Position[2] = Pos_Structure.Z;
	Orientation[0] = Pos_Structure.Theta_Pitch;
	Orientation[1] = Pos_Structure.Theta_Roll;
	
	return Pos_Structure;
}

extern float tarPosition[];
extern float tarOrientation[];

uint8_t ExtremeProtect(Angle Response){
    const float *p=&Response.Theta_Base;                 
    for (uint8_t i=0;i<sizeof(Angle)/sizeof(float);i++)
        if (p[i]<0.0f || p[i]>180.0f) 
			return 0; 
    return 1;
}

void Controller(void){
	Pose DiscreteResponse_Pose=Response(tarPosition[0],tarPosition[1],tarPosition[2],tarOrientation[0],tarOrientation[1]);
	
	Angle DiscreteResponse_Theta=Transform(DiscreteResponse_Pose.X,DiscreteResponse_Pose.Y,DiscreteResponse_Pose.Z,
	DiscreteResponse_Pose.Theta_Pitch,DiscreteResponse_Pose.Theta_Roll);
	
	if(ExtremeProtect(DiscreteResponse_Theta)){
		PCA9685_SetAngle(BASE,DiscreteResponse_Theta.Theta_Base);
		PCA9685_SetAngle(POSITION_ARM1,DiscreteResponse_Theta.Theta_P1);
		PCA9685_SetAngle(POSITION_ARM2,DiscreteResponse_Theta.Theta_P2);
		PCA9685_SetAngle(ORIENTATION_ARM1,DiscreteResponse_Theta.Theta_O1);
		PCA9685_SetAngle(ORIENTATION_ARM2,DiscreteResponse_Theta.Theta_O2);
	}
	else{
		tarPosition[0]=Position[0];  
        tarPosition[1]=Position[1];
        tarPosition[2]=Position[2];
        tarOrientation[0]=Orientation[0];
        tarOrientation[1]=Orientation[1];
	}
	delay_us(1000);
}
