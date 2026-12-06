#include "speed.h"
#include <math.h>
#include"MyCan.h"
#include "can.h"
#include "pid.h"
float rmp1;
float rmp2;
float rmp3;
extern QD4310_t motor1;
float get_wheel_omega(float vx,float vy,float w,float rx,float ry, float theta, float s)
{   
    float theta_rad = theta * PI / 180.0;                                                       //转换弧度制
    float omega = ((vx - w * ry) * cos(theta_rad) + (vy + w * rx) * sin(theta_rad)) / WHEEL_RADIUS;        //速度公式
    //float rpm = omega * (60.0f / (2.0f * PI));                                                  //单位是转/分
    //QD4310_SetSpeed(QD4310_t *motor,float rpm)
    return omega ;
}

void CountSpeed(float Set_vx,float Set_vy,float w)
{
    float vx = -Set_vx;
    float vy = Set_vy;


    float omega1 = get_wheel_omega(vx,vy,w,rx1,ry1,theta1,  WHEEL_RADIUS);    //轮子vy1
    float omega2 = get_wheel_omega(vx,vy,w,rx2,ry2,theta2,  WHEEL_RADIUS);    //轮子vy2
    float omega3 = get_wheel_omega(vx,vy,w,rx3,ry3,theta3,  WHEEL_RADIUS);    //轮子vy3

    rmp1 = omega1*60.0f/(2.0f*PI);                                                    
    rmp2 = omega2*60.0f/(2.0f*PI);                                                    
    rmp3 = omega3*60.0f/(2.0f*PI);   

    QD4310_SetSpeed(&motor1, rmp1);
    QD4310_SetSpeed(&motor2, rmp2);
    QD4310_SetSpeed(&motor3, rmp3);
}