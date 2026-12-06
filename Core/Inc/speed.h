#ifndef _SPEED_H
#define _SPEED_H

#define PI 3.1415926535
#define WHEEL_RADIUS 0.3f        //轮子半径          
#define HAL_W  0.0875     //前面轮子距离/2，单位m
#define rx1 0             //右前车内坐标
#define ry1 -0.088        //右前车内坐标
#define rx2 0             //左前车内坐标
#define ry2 0.088         //左前车内坐标       
#define rx3 0.152         //后面车内坐标
#define ry3 0             //后面车内坐标
#define theta1 30         //右前    
#define theta2 150           //左前             
#define theta3 270           //后面             



float get_wheel_omega(float vx,float vy,float w,float rx,float ry, float theta, float s);
void CountSpeed(float Set_vx,float Set_vy,float w);
#endif
