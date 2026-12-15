#ifndef _SPEED_H
#define _SPEED_H

#define WHEEL_RADIUS 0.03f        //轮子半径 单位：m         
#define HAL_W  0.0970     //前面轮子距离/2，单位m

#define rx1 0.0560             //右前车内坐标
#define ry1 -0.0970        //右前车内坐标

#define rx2 0.0560             //左前车内坐标
#define ry2 0.0970        //左前车内坐标  

#define rx3 -0.112        //后面车内坐标
#define ry3 0             //后面车内坐标

#define theta1 30         //右前    
#define theta2 150           //左前             
#define theta3 270           //后面             



float get_wheel_omega(float vx,float vy,float w,float rx,float ry, float theta, float s);
void CountSpeed(float Set_vx,float Set_vy,float w);
#endif
 