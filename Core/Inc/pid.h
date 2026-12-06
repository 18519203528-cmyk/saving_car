#ifndef _PID_H
#define _PID_H

struct _pid{
    float SetSpeed;           //定义设定值
    float ActualSpeed;        //定义实际值
    float err;                //定义偏差值
    float err_last;           //定义上一个偏差值
    float Kp,Ki,Kd;           //定义比例、积分、微分系数
    float current;            //定义电压值（控制执行器的变量）
    float integral;           //定义积分值
    float umax;
    float umin;
};


void PID_init(int id);
float PID_realize(int id, float speed, float actual_speed);
#endif