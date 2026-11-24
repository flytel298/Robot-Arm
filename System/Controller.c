#include "stm32f10x.h"                  // Device header
#include "Controller.h"
#include "Transform_Rule.h"
#include "PCA9685.h"
#include "PCA9685_Reg.h"
#include "Delay.h"

#include <math.h>

//Òç³ö¾ÀÕý
static inline float clampf(float v){
    if (v < -1.0f) return 1.0f;
    if (v > 1.0f) return 1.0f;
    return v;
}

Angle Transform(float X,float Y,float Z,float Theta_Pitch,float Theta_Roll){
	float R=sqrtf(powf(X,2)+powf(Y,2))-L3*cosf(Theta_Pitch*PI/180)-E;
	float H=Z-BASE_HEIGHT-L3*sinf(Theta_Pitch*PI/180);
	float D_SQ=powf(R,2)+powf(H,2);
	
	Angle Angle_Structure;
	
	if(X<=0.1 && -0.1<=X)
		Angle_Structure.Theta_Base=90;
	else if(X<-0.1)
		Angle_Structure.Theta_Base=atanf(Y/X)*180/PI+180;
	else
		Angle_Structure.Theta_Base=atanf(Y/X)*180/PI;
	
	if(R<=0.1 && -0.1<=R)
		Angle_Structure.Theta_P1=(acosf(clampf((-L2SQ+L1SQ+D_SQ)/(2*L1*sqrtf(D_SQ))))+PI/2)*180/PI;
	else if(R<-0.1)
		Angle_Structure.Theta_P1=(acosf(clampf((-L2SQ+L1SQ+D_SQ)/(2*L1*sqrtf(D_SQ))))+atanf(H/R)+PI)*180/PI;
	else
		Angle_Structure.Theta_P1=(acosf(clampf((-L2SQ+L1SQ+D_SQ)/(2*L1*sqrtf(D_SQ))))+atanf(H/R))*180/PI;
	
	Angle_Structure.Theta_P2=acosf(clampf((L1SQ+L2SQ-D_SQ)/(2*L1*L2)))*180/PI-90;
	
	Angle_Structure.Theta_O1=180+Theta_Pitch-Angle_Structure.Theta_P1-Angle_Structure.Theta_P2;
	
	Angle_Structure.Theta_O2=90+Theta_Roll;

	return Angle_Structure;
}

float Kmax=3;
float Kmin=0.5;
float Kacc=0.1;
float Svalve=400;
static float K=0.5;
static float Position[3]={0,95,110};
static float Orientation[2]={0,0};

Pose Response(float tarX,float tarY,float tarZ,float tarTheta_Pitch,float tarTheta_Roll){
	float S=(powf(tarX-Position[0],2)+powf(tarY-Position[1],2)+powf(tarZ-Position[2],2));
	
	if(S>Svalve && K<Kmax)
		K+=Kacc;
	else if(S<Svalve && K>Kmin)
		K-=Kacc;
	
	Pose Pos_Structure;
	Pos_Structure.X=Position[0]+K*(tarX-Position[0]);
	Pos_Structure.Y=Position[1]+K*(tarY-Position[1]);
	Pos_Structure.Z=Position[2]+K*(tarZ-Position[2]);
	Pos_Structure.Theta_Pitch=Orientation[0]+K*(tarTheta_Pitch-Orientation[0]);
	Pos_Structure.Theta_Roll=Orientation[1]+K*(tarTheta_Roll-Orientation[1]);
	
	Position[0] = Pos_Structure.X;
	Position[1] = Pos_Structure.Y;
	Position[2] = Pos_Structure.Z;
	Orientation[0] = Pos_Structure.Theta_Pitch;
	Orientation[1] = Pos_Structure.Theta_Roll;
	
	return Pos_Structure;
}

extern float tarPosition[];
extern float tarOrientation[];

void Controller(void){
	Pose DiscreteResponse_Pose=Response(tarPosition[0],tarPosition[1],tarPosition[2],tarOrientation[0],tarOrientation[1]);
	
	Angle DiscreteResponse_Theta=Transform(DiscreteResponse_Pose.X,DiscreteResponse_Pose.Y,DiscreteResponse_Pose.Z,
	DiscreteResponse_Pose.Theta_Pitch,DiscreteResponse_Pose.Theta_Roll);
	
	PCA9685_SetAngle(BASE,DiscreteResponse_Theta.Theta_Base);
	PCA9685_SetAngle(POSITION_ARM1,DiscreteResponse_Theta.Theta_P1);
	PCA9685_SetAngle(POSITION_ARM2,DiscreteResponse_Theta.Theta_P2);
	PCA9685_SetAngle(ORIENTATION_ARM1,DiscreteResponse_Theta.Theta_O1);
	PCA9685_SetAngle(ORIENTATION_ARM2,DiscreteResponse_Theta.Theta_O2);
	
	delay_us(100);
}
