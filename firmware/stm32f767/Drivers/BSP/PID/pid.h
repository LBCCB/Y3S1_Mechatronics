#ifndef _PID_H
#define  _PID_H

#include "main.h"




int myabs(int a);
int Balance_PD(float Angle,float Gyro);
int Velocity_PI(int encoder_left,int encoder_right);
int Turn_PD(float gyro, float yaw);  // 修改：增加yaw参数用于点动转向



























#endif






















